"""Image-time geometry, new-frame acquisition, alignment and descent gates."""
from dataclasses import dataclass

import numpy as np

from .geometry import optical_to_flu, pose_at, target_in_map


@dataclass(frozen=True)
class Guidance:
    phase: str
    velocity: tuple = (0., 0., 0.)
    error_m: float = float("nan")


class LandingGuide:
    def __init__(self, config, camera, last_waypoint):
        self.cfg = config
        self.center = np.array(last_waypoint[:2])
        self.offset = np.array(camera["position_flu_m"])
        self.rotation = optical_to_flu(camera["correction_rpy_deg"])
        self.frame = camera["frame_id"]
        self.stamp = 0.
        self.last_valid_wall = None
        self.clear("waiting")

    def clear(self, reason):
        self.reason = reason
        self.count = 0
        self.target = None
        self.last_primary = None
        self.auxiliary = False
        self.last_error = None
        self.relative_velocity = np.zeros(2)
        self.trim = np.zeros(2)
        self.aligned_since = None
        self.low_since = None
        self.descending = False
        return False

    def observe(self, stamp, frame, point, history, ros_now, wall, auxiliary=False):
        """An invalid frame removes descent permission immediately. No pose extrapolation."""
        if stamp <= self.stamp:
            return False
        gap = stamp - self.stamp
        self.stamp = stamp
        cfg = self.cfg
        if point is None or frame != self.frame:
            return self.clear("invalid_target")
        if not -0.03 <= ros_now - stamp <= cfg["max_age_s"]:
            return self.clear("stale_target")
        if (gap > cfg["max_age_s"] or self.last_valid_wall is None
                or wall - self.last_valid_wall > cfg["max_age_s"]):
            self.clear("gap")
        pose = pose_at(history, stamp)
        if pose is None:
            return self.clear("pose_gap")
        if not np.isfinite(point).all() or point[2] <= 0:
            return self.clear("invalid_point")
        target = target_in_map(pose, self.offset, self.rotation, np.asarray(point))
        if (abs(target[2] - cfg["pad_z_m"]) > cfg["max_plane_error_m"]
                or np.linalg.norm(target[:2] - self.center) > cfg["max_radius_m"]):
            return self.clear("outside_pad_area")
        if auxiliary:
            if (self.count < cfg["min_frames"] or self.last_primary is None
                    or stamp - self.last_primary > min(1.2, cfg["loss_timeout_s"])
                    or np.linalg.norm(target - self.target) > 0.07):
                return self.clear("unconfirmed_satellite")
            self.descending = False
            self.aligned_since = self.low_since = None
        else:
            self.last_primary = stamp
        self.auxiliary = auxiliary
        if self.target is not None:
            if np.linalg.norm(target[:2] - self.target[:2]) > 0.12:
                return self.clear("target_jump")
            self.target = 0.55 * self.target + 0.45 * target
        else:
            self.target = target
        relative = target[:2] - pose.xyz[:2]
        if self.last_error is not None and gap >= 0.005:
            alpha = 1. - np.exp(-gap / 0.20)
            self.relative_velocity += alpha * ((relative - self.last_error) / gap
                                               - self.relative_velocity)
            # Integrate only on distinct primary frames, near the goal and out
            # of saturation. Shed accumulated trim if the error reverses.
            if not auxiliary and np.linalg.norm(relative) < 0.12:
                self.trim[self.trim * relative < 0.] *= np.exp(-gap / 0.4)
                self.trim += cfg["ki_xy"] * gap * relative
                limit = min(0.055, 0.25 * cfg["max_xy_mps"])
                self.trim *= min(1., limit / max(np.linalg.norm(self.trim), 1e-8))
            else:
                self.trim.fill(0.)
        self.last_error = relative
        self.count += 1
        self.reason = "ok"
        self.last_valid_wall = wall
        return True

    def locked(self, ros_now, wall):
        if self.count and (wall - self.last_valid_wall > self.cfg["max_age_s"]
                           or not -0.03 <= ros_now - self.stamp <= self.cfg["max_age_s"]):
            self.clear("stale_target")
        return self.count >= self.cfg["min_frames"]

    def command(self, pose, speed, ros_now, wall):
        cfg = self.cfg
        if np.linalg.norm(pose.xyz[:2] - self.center) > cfg["max_radius_m"]:
            raise ValueError("Aircraft outside landing area")
        if not self.locked(ros_now, wall):
            return Guidance("HOLD_LOST")
        # Use the actual observed plane and compensate for movement since the
        # camera exposure. Configured pad_z_m is only a plausibility check.
        height = pose.xyz[2] - self.target[2]
        if height < cfg["handoff_height_m"] - 0.10:
            raise ValueError("Below visual handoff floor")
        error = self.target[:2] - pose.xyz[:2]
        distance = float(np.linalg.norm(error))
        v = cfg["kp_xy"] * error + self.trim + cfg["damping_xy"] * self.relative_velocity
        v *= min(1., cfg["max_xy_mps"] / max(np.linalg.norm(v), 1e-8))
        if self.auxiliary:
            v *= min(1., 0.08 / max(np.linalg.norm(v), 1e-8))
            return Guidance("RECENTER", (float(v[0]), float(v[1]), 0.), distance)
        if distance > cfg["pause_m"]:
            self.descending = False
        if distance <= cfg["align_m"] and speed <= 0.10:
            if self.aligned_since is None:
                self.aligned_since = self.stamp
            if self.stamp - self.aligned_since >= cfg["stable_s"]:
                self.descending = True
        else:
            self.aligned_since = None

        dz = height - cfg["handoff_height_m"]
        vz = -min(cfg["descent_mps"], max(0., dz * 0.95)) if self.descending else 0.
        if (self.descending and dz <= 0.025 and distance <= cfg["handoff_xy_m"]
                and speed <= 0.075 and np.linalg.norm(self.relative_velocity) < 0.045):
            if self.low_since is None:
                self.low_since = self.stamp
            if self.stamp - self.low_since >= cfg["stable_s"]:
                return Guidance("HANDOFF", error_m=distance)
        else:
            self.low_since = None
        phase = "DESCEND" if self.descending else "ALIGN"
        return Guidance(phase, (float(v[0]), float(v[1]), float(vz)), distance)
