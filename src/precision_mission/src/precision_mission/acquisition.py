"""Use live bearings to centre first. Only a new, stationary burst can lock a pad."""
import cv2
import numpy as np

from .geometry import pose_at


def horizontal_fix(guide, sample, pixel, auxiliary=False):
    """Intersect the calibrated board-centre ray with the expected plane, for XY only."""
    model = guide.model
    u, v = pixel
    if not (0 <= u < model.width and 0 <= v < model.height):
        # A visible side tag can put the extrapolated centre just off screen.
        # Steer only to the calibrated edge, never trust an off-image metric fix.
        margin = .15 * min(model.width, model.height)
        if (not auxiliary or not -margin <= u < model.width+margin
                or not -margin <= v < model.height+margin):
            raise ValueError("center_outside")
        u, v = np.clip([u, v], 0., [model.width-1, model.height-1])
    uv = cv2.undistortPoints(np.array([[[u, v]]], dtype=float), model.k, model.d)[0, 0]
    rotation = sample.rotation
    camera = sample.xyz + rotation @ guide.offset
    ray = rotation @ guide.rotation @ np.array([*uv, 1.])
    height = camera[2] - guide.cfg["pad_z_m"]
    if not np.isfinite(ray).all() or ray[2] >= -.25 or height <= 0:
        raise ValueError("invalid_ground_ray")
    return camera[:2] + height * ray[:2] / -ray[2]


class PadAcquisition:
    """Keep one fixed height/heading from POSE_REF acceptance through the peer wait."""
    def __init__(self, guide, pose, after):
        self.guide, self.cfg = guide, guide.cfg
        self.reference = (*pose.xyz, pose.yaw_deg)
        self.last_step = pose.stamp
        self.after = after
        self.phase = "COARSE"
        self.reason = "waiting_for_marker"
        self.far_fix = None
        self.check_pose(pose)

    def check_pose(self, pose):
        self.guide.check_radius(pose)
        if pose.xyz[2] - self.cfg["pad_z_m"] <= self.cfg["handoff_height_m"] + .08:
            raise ValueError("Insufficient height for visual acquisition")

    def _advance(self, pose, xy):
        # Advance once per new frame. Bound both dt and the distance the
        # aircraft can still travel toward the reference after losing sight.
        dt = np.clip(pose.stamp - self.last_step, 0., .10)
        self.last_step = pose.stamp
        ref = np.asarray(self.reference[:2])
        gap = xy - ref
        remaining = np.linalg.norm(gap)
        if remaining < 1e-8:
            return
        speed = min(self.cfg["coarse_speed_mps"], self.cfg["max_xy_mps"])
        step = min(speed * dt, remaining)
        lead = min(.05, self.guide.axis_lead)
        lag = np.linalg.norm(ref - pose.xyz[:2])
        if (ref - pose.xyz[:2]) @ gap >= 0.:
            step = min(step, max(0., lead - lag))
        candidate = ref + gap * (step / remaining)
        if np.linalg.norm(candidate - pose.xyz[:2]) > max(lead, lag) + 1e-9:
            return
        # The estimated depth may be wrong. Bound the command, never clamp a pad
        # measurement into the valid area or mistake the boundary for the centre.
        margin = min(self.cfg["coarse_tolerance_m"] / 2., self.cfg["max_radius_m"] * .2)
        distance = np.linalg.norm(candidate - self.guide.center)
        if distance > self.cfg["max_radius_m"] - margin and distance > np.linalg.norm(ref - self.guide.center):
            self.reason = "coarse_radius_limit " + self.reason
            return
        self.reference = (*candidate, *self.reference[2:])

    def update(self, pose, speed, fresh, obs, history, ros_now):
        """Consume at most one (the newest) distinct frame per control tick."""
        cfg, guide = self.cfg, self.guide
        self.check_pose(pose)
        if not fresh or pose.tilt_deg > cfg["max_tilt_deg"]:
            self.after = max(self.after, ros_now)
            self.reason = "stale_navigation" if not fresh else "camera_tilt"
            return
        if obs is None:
            if ros_now - self.after > cfg["max_age_s"]:
                self.reason = "waiting_for_fresh_image"
            return
        stamp = obs.header.stamp.to_sec()
        if not self.after < stamp or not -.03 <= ros_now - stamp <= cfg["max_age_s"]:
            self.reason = "stale_target"
            return
        self.after = stamp
        drift = np.linalg.norm(pose.xyz - self.reference[:3])
        if self.phase == "FINE_SAMPLE" and (speed > cfg["acquire_max_speed_mps"] or drift > guide.hold_tolerance):
            # Reject this frame only. Moving the cutoff to reception time would
            # discard other valid exposures still in the camera pipeline.
            self.reason = "unstable_hover speed=%.3f/%.3f m/s hold_error=%.3f/%.3f m" % (
                speed, cfg["acquire_max_speed_mps"], drift, guide.hold_tolerance)
            return
        if obs.header.frame_id != guide.frame:
            self.reason = "wrong_frame"
            return
        ids = set(obs.ids)
        if not obs.detected:
            self.reason = obs.reason or "no_detection"
            return
        has_center = len(ids) >= 2 or bool(ids & {2, 524})
        metric = obs.reason == "ok" and obs.metric_valid and has_center
        auxiliary = obs.reason == "single_satellite" and len(ids) == 1 and ids <= {1, 3, 4, 5}
        pixel_only = obs.reason == "pixels_only" and has_center
        if (len(ids) != len(obs.ids) or not ids <= {1, 2, 3, 4, 5, 524}
                or not (metric or auxiliary or pixel_only)
                or not 0 <= obs.reprojection_px <= guide.board.max_reprojection_px):
            self.reason = "invalid_observation"
            return
        sample = pose_at(history, stamp, cfg["max_pose_skew_s"])
        if sample is None or sample.tilt_deg > cfg["max_tilt_deg"]:
            self.reason = "pose_gap" if sample is None else "camera_tilt"
            return
        try:
            xy = horizontal_fix(guide, sample, (obs.u, obs.v), auxiliary)
        except (ValueError, cv2.error) as exc:
            self.reason = str(exc)
            return
        error = np.linalg.norm(xy - pose.xyz[:2])
        tolerance = cfg["coarse_tolerance_m"]
        self.reason = "%s XY=(%.3f,%.3f) error=%.3f/%.3f m" % (obs.reason, *xy, error, tolerance)
        if self.phase == "FINE_SAMPLE" and metric:
            # A single spurious far detection must not erase a good burst or
            # move a stationary vehicle. Initial COARSE needs no confirmation.
            if error > 1.5 * tolerance:
                previous = self.far_fix
                self.far_fix = (stamp, xy)
                if (previous is None or stamp - previous[0] > cfg["max_sample_gap_s"]
                        or np.linalg.norm(xy - previous[1]) > tolerance):
                    self.reason = "verify_drift " + self.reason
                    return
                self.phase = "COARSE"
                guide.reset_hover()
            self.far_fix = None
        if self.phase == "COARSE":
            if error > tolerance:
                self._advance(pose, xy)
            elif metric:
                self.phase = "FINE_SAMPLE"
                # Discard even in-flight frames captured before this hold.
                self.after = max(stamp, ros_now)
            return
        if not metric or np.linalg.norm(sample.xyz - self.reference[:3]) > guide.hold_tolerance:
            self.reason = "need_metric_frame" if not metric else "moving_at_capture"
            return
        guide.observe(stamp, obs.header.frame_id, obs.ids, obs.corners_px, history, ros_now)
        self.reason = guide.reason
