"""Lock one horizontal ArUco board and follow bounded, continuous map positions."""
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

from precision_vision.model import Board, Camera
from precision_vision.plane import estimate_pad
from .geometry import body_xy, camera_rotation, pose_at, wrap_deg


@dataclass(frozen=True)
class Guidance:
    phase: str
    reference: tuple  # map x, y, z, yaw in degrees. None means no heading control.
    error_m: float
    height_m: float
    yaw_error_deg: float


class LandingGuide:
    hold_tolerance = .09  # measured XYZ relative to the post-coarse hold, in metres

    def __init__(self, config, vehicle, last_waypoint, max_lead=.6, *, offset_flu=(0., 0.), vision_enabled=True):
        self.cfg = config
        self.center = np.asarray(last_waypoint[:2])
        self.axis_lead = min(.15, max_lead * .6)  # leave room for horizontal and vertical lag together
        self.samples = deque(maxlen=512)
        self.stamp = 0.
        self.reason = "waiting"
        self.target = self.yaw_deg = self.aim_xy = None
        self.offset_flu = offset_flu
        self.count = 0
        self.span = self.scatter = 0.
        self.reference = self.previous = None
        self.descending = self.descent_started = False
        self.stage = None
        self.stable_count = 0
        if not vision_enabled:
            # A surveyed map point replaces the observation, never the descent controller.
            self.target = np.array([*self.center, config["pad_z_m"]], dtype=float)
            self.target.setflags(write=False)
            self.yaw_deg = last_waypoint[3]
            self.cfg = dict(config, align_yaw=True, yaw_offset_deg=0.)
            self.reason = "configured"
            return
        camera = vehicle["camera"]
        self.model = camera.get("intrinsics") or Camera.from_yaml(camera["calibration_file"])
        self.board = Board(**vehicle["board"])
        self.offset = np.asarray(camera["position_flu_m"])
        self.rotation = camera_rotation(camera)
        self.frame = camera["frame_id"]

    @property
    def locked(self):
        return self.target is not None

    def reject(self, reason):
        self.reason = reason
        return False

    def reset_hover(self):
        if not self.locked:
            self.samples.clear()
            self.count = 0
            self.reason = "unstable_hover"

    def observe(self, stamp, frame, ids, pixels, history, ros_now):
        """Accept distinct metric observations from the current hover, never extrapolate."""
        if self.locked or not np.isfinite(stamp) or stamp <= self.stamp:
            return False
        cfg = self.cfg
        if not -.03 <= ros_now - stamp <= cfg["max_age_s"]:
            return self.reject("stale_target")
        self.stamp = stamp
        if frame != self.frame:
            return self.reject("wrong_frame")
        pose = pose_at(history, stamp, cfg["max_pose_skew_s"])
        if pose is None:
            return self.reject("pose_gap")
        if pose.tilt_deg > cfg["max_tilt_deg"]:
            return self.reject("camera_tilt")
        rotation = pose.rotation
        try:
            target, yaw = estimate_pad(self.board, self.model, ids, pixels,
                                       pose.xyz + rotation @ self.offset, rotation @ self.rotation)
        except (cv2.error, ValueError) as exc:
            return self.reject(str(exc))
        if not np.isfinite(target).all() or not np.isfinite(yaw):
            return self.reject("nonfinite_pad")
        radius = np.linalg.norm(target[:2] - self.center)
        dz = abs(target[2] - cfg["pad_z_m"])
        if radius > cfg["max_radius_m"] or dz > cfg["max_plane_error_m"]:
            return self.reject("outside_pad_area XYZ=(%.3f,%.3f,%.3f) radius=%.3f/%.3f m "
                               "dz=%.3f/%.3f m expected_z=%.3f m" % (
                                   *target, radius, cfg["max_radius_m"], dz,
                                   cfg["max_plane_error_m"], cfg["pad_z_m"]))
        if pose.xyz[2] - target[2] <= cfg["handoff_height_m"] + .08:
            return self.reject("low_acquisition_height")
        # Permit missed frames, but do not splice two separate observation bursts.
        if self.samples and stamp-self.samples[-1][0] > cfg["max_sample_gap_s"]:
            self.reset_hover()
        self.samples.append((stamp, target, yaw))
        while stamp - self.samples[0][0] > cfg["sample_window_s"]:
            self.samples.popleft()
        self._estimate()
        return True

    def _estimate(self):
        times, positions, angles = map(np.asarray, zip(*self.samples))
        radii = np.linalg.norm(positions - np.median(positions, axis=0), axis=1)
        good = radii <= self.cfg["max_scatter_m"]
        # Compute a circular centre so -179 and +179 are two degrees apart.
        headings = np.exp(1j * np.radians(angles))
        if good.any():
            anchor = np.angle(headings[good].mean(), deg=True)
            median = anchor + np.median(wrap_deg(angles[good] - anchor))
            good &= np.abs(wrap_deg(angles - median)) <= self.cfg["max_yaw_scatter_deg"]
        self.count = int(good.sum())
        if self.count < self.cfg["min_frames"]:
            self.reason = "insufficient_inliers"
            return
        if self.count * 10 < len(times) * 7 or not good[-1]:
            self.reason = "inconsistent_pad"
            return
        self.span = times[good][-1] - times[good][0]
        if self.span < self.cfg["min_sample_span_s"]:
            self.reason = "short_sample_span"
            return
        self.scatter = float(radii[good].max())
        self.target = positions[good].mean(axis=0)
        self.target.setflags(write=False)
        self.yaw_deg = float(np.angle(headings[good].mean(), deg=True))
        self.reason = "locked"

    def check_radius(self, pose):
        if np.linalg.norm(pose.xyz[:2] - self.center) > self.cfg["max_radius_m"]:
            raise ValueError("Aircraft outside landing area")

    def _check_area(self, pose):
        if not self.locked:
            raise ValueError("No fixed landing point")
        self.check_radius(pose)
        if pose.xyz[2] - self.target[2] < self.cfg["handoff_height_m"] - .10:
            raise ValueError("Below landing handoff floor")

    def _stable(self, stage, stamp):
        if stage != self.stage:
            self.stage, self.since, self.last, self.stable_count = stage, stamp, stamp, 1
        elif stamp > self.last:
            self.stable_count += 1
            self.last = stamp
        return (self.stable_count >= self.cfg["stable_poses"]
                and stamp - self.since >= self.cfg["stable_s"])

    def _reset(self):
        self.descending = False
        self.stage = None
        self.stable_count = 0

    def start_reference(self, pose, hold=None):
        """Continue the coarse hold without jumping to a new XYZ or heading."""
        self._check_area(pose)
        if pose.tilt_deg > self.cfg["max_tilt_deg"]:
            raise ValueError("Tilt too large at position handover")
        if self.reference is None:
            height = min(pose.xyz[2], hold[2]) if hold is not None else pose.xyz[2]
            if height-self.target[2] <= self.cfg["handoff_height_m"]+.05:
                raise ValueError("Insufficient height at position handover")
            self.reference = hold if hold is not None else (*pose.xyz, pose.yaw_deg)
            self.yaw_goal = (wrap_deg(self.yaw_deg + self.cfg["yaw_offset_deg"])
                             if self.cfg["align_yaw"] else self.reference[3])
            # Keep the measured board immutable. Only the airframe aim changes for delivery.
            self.aim_xy = np.asarray(body_xy(self.target, self.yaw_goal, self.offset_flu))
            if np.linalg.norm(self.aim_xy - self.center) > self.cfg["max_radius_m"]:
                raise ValueError("Compensated landing point outside landing area")
            self.aim_xy.setflags(write=False)
        self.previous = pose
        return self.reference

    def hold_ready(self, pose, speed, fresh):
        """No reference motion until both fixed pads are ready."""
        self._check_area(pose)
        self.previous = pose
        return (fresh and speed <= self.cfg["track_max_speed_mps"]
                and pose.tilt_deg <= self.cfg["max_tilt_deg"]
                and np.linalg.norm(pose.xyz - self.reference[:3]) <= self.hold_tolerance)

    def handoff_valid(self, pose, speed):
        """Recheck both measured state and the reference before starting terminal OFFBOARD descent."""
        self._check_area(pose)
        cfg = self.cfg
        return (self.descending and self.stage == "HANDOFF" and
                self.stable_count >= cfg["stable_poses"] and pose.stamp-self.since >= cfg["stable_s"]
                and speed <= cfg["track_max_speed_mps"] and pose.tilt_deg <= cfg["max_tilt_deg"]
                and np.linalg.norm(self.aim_xy - pose.xyz[:2]) <= cfg["handoff_xy_m"]
                and pose.xyz[2] - self.target[2] <= cfg["handoff_height_m"] + .05
                and self.reference[2] <= self.target[2] + cfg["handoff_height_m"] + 1e-6)

    def command(self, pose, speed, fresh=True):
        cfg = self.cfg
        self._check_area(pose)
        if self.reference is None:
            self.start_reference(pose)
        dt = pose.stamp - self.previous.stamp
        if dt < 0 or dt > .35:
            raise ValueError("Discontinuous local position after pad lock")
        # Callback-level checks see all adjacent poses, including samples between ticks.
        dt = min(dt, .10)
        self.previous = pose
        xy, height = pose.xyz[:2], pose.xyz[2] - self.target[2]
        error = float(np.linalg.norm(self.aim_xy - xy))
        yaw_error = wrap_deg(self.yaw_goal - pose.yaw_deg)
        if not fresh or pose.tilt_deg > cfg["max_tilt_deg"]:
            self._reset()
            self.reference = (*pose.xyz, None if self.descent_started else pose.yaw_deg)
            return Guidance("HOLD", self.reference, error, height, yaw_error)

        # Advance from the previous reference. Never accumulate a backlog during a pause.
        rxy = np.asarray(self.reference[:2])
        z, yaw = self.reference[2:]
        gap = self.aim_xy - rxy
        step = cfg["max_xy_mps"] * dt
        remaining = float(np.linalg.norm(gap))
        # Limit excess lead, but still advance when that brings the reference
        # closer to a vehicle that has drifted ahead of it.
        if remaining > 0. and (rxy - xy) @ gap >= 0.:
            step = min(step, max(0., self.axis_lead - np.linalg.norm(rxy-xy)))
        if remaining <= step + 1e-9:
            rxy = self.aim_xy
        else:
            rxy = rxy + step * gap / remaining
        if not self.descent_started:
            turn = cfg["max_yaw_rate_deg_s"] * dt
            yaw = wrap_deg(yaw + np.clip(wrap_deg(self.yaw_goal-yaw), -turn, turn))
        if self.descending and error > cfg["pause_m"]:
            self._reset()
            z = pose.xyz[2]  # brake at measured altitude, not a lower leading setpoint

        slow = speed <= cfg["track_max_speed_mps"]
        if not self.descending:
            yaw_ok = (self.descent_started or
                      (abs(yaw_error) <= cfg["yaw_tolerance_deg"] and abs(wrap_deg(self.yaw_goal-yaw)) < 1e-6))
            if remaining > step + 1e-9 or error > cfg["align_m"] or not slow or not yaw_ok:
                self._reset()
            elif self._stable("DESCEND", pose.stamp):
                self.descending = True

        phase = "ALIGN"
        floor = self.target[2] + cfg["handoff_height_m"]
        if self.descending:
            if z > floor:
                z = min(z, max(floor, z - cfg["descent_mps"]*dt, pose.xyz[2] - self.axis_lead))
                self.descent_started = True
                yaw = None  # zero quaternion on cmd_pose_ref releases heading control
            phase = "DESCEND"
            if z <= floor + 1e-6 and height <= cfg["handoff_height_m"] + .05:
                phase = "SETTLE"
                if error > cfg["handoff_xy_m"] or not slow:
                    self.stage, self.stable_count = None, 0
                elif self._stable("HANDOFF", pose.stamp):
                    phase = "HANDOFF"
            else:
                self.stage, self.stable_count = None, 0
        self.reference = (*rxy, z, yaw)
        return Guidance(phase, self.reference, error, height, yaw_error)
