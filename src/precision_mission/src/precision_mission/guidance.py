"""Estimate a stationary landing pad once, then guide from FCU telemetry only."""
from collections import deque
from dataclasses import dataclass

import numpy as np

from .geometry import camera_rotation, pose_at, target_in_map


@dataclass(frozen=True)
class Guidance:
    phase: str
    velocity: tuple = (0., 0., 0.)
    error_m: float = float("nan")


class LandingGuide:
    def __init__(self, config, camera, last_waypoint):
        self.cfg = config
        self.center = np.asarray(last_waypoint[:2])
        self.offset = np.asarray(camera["position_flu_m"])
        self.rotation = camera_rotation(camera)
        self.frame = camera["frame_id"]
        self.samples = deque(maxlen=512)
        self.stamp = 0.
        self.reason = "waiting"
        self.target = None
        self.count = 0
        self.span = self.scatter = 0.
        self.previous = None
        self.relative_velocity = np.zeros(2)
        self.trim = np.zeros(2)
        self.aligned_since = self.low_since = None
        self.descending = False

    @property
    def locked(self):
        return self.target is not None

    def reject(self, reason):
        # A missed or rejected frame does not invalidate other recent measurements.
        self.reason = reason
        return False

    def observe(self, stamp, frame, point, history, ros_now):
        """Accept each raw image once, using only a matching or interpolated map pose."""
        if self.locked or not np.isfinite(stamp) or stamp <= self.stamp:
            return False
        cfg = self.cfg
        if not -.03 <= ros_now - stamp <= cfg["max_age_s"]:
            return self.reject("stale_target")
        self.stamp = stamp
        if frame != self.frame or point is None:
            return self.reject("invalid_target")
        if not np.isfinite(point).all() or point[2] <= 0:
            return self.reject("invalid_point")
        pose = pose_at(history, stamp, cfg["max_pose_skew_s"])
        if pose is None:
            return self.reject("pose_gap")
        target = target_in_map(pose, self.offset, self.rotation, np.asarray(point))
        if (not np.isfinite(target).all() or
                abs(target[2] - cfg["pad_z_m"]) > cfg["max_plane_error_m"] or
                np.linalg.norm(target[:2] - self.center) > cfg["max_radius_m"]):
            return self.reject("outside_pad_area")
        self.samples.append((stamp, target))
        while stamp - self.samples[0][0] > cfg["sample_window_s"]:
            self.samples.popleft()
        self._estimate()
        return True

    def _estimate(self):
        times, positions = map(np.asarray, zip(*self.samples))
        median = np.median(positions, axis=0)
        radii = np.linalg.norm(positions - median, axis=1)
        good = radii <= self.cfg["max_scatter_m"]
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
        self.reason = "locked"

    def _in_handoff_zone(self, pose, speed):
        cfg = self.cfg
        return (self.locked and self.descending and speed <= .075 and
                np.linalg.norm(self.relative_velocity) < .045 and
                np.linalg.norm(pose.xyz[:2] - self.center) <= cfg["max_radius_m"] and
                np.linalg.norm(self.target[:2] - pose.xyz[:2]) <= cfg["handoff_xy_m"] and
                -.10 <= pose.xyz[2] - cfg["pad_z_m"] - cfg["handoff_height_m"] <= .025)

    def handoff_valid(self, pose, speed):
        """Recheck the sustained low-hover gate at the instant of the land request."""
        return (self.low_since is not None and pose.stamp - self.low_since >= self.cfg["stable_s"]
                and self._in_handoff_zone(pose, speed))

    def _update_motion(self, pose, error):
        """Update damping and bounded integral trim once per distinct position sample."""
        prev = self.previous
        self.previous = pose
        if prev is None:
            return
        dt = pose.stamp - prev.stamp
        delta = prev.xyz - pose.xyz
        if dt < 0 or dt > .35 or np.linalg.norm(delta) > .12 + dt * 1.5:
            raise ValueError("Discontinuous local position after pad lock")
        if dt == 0:
            return
        alpha = 1. - np.exp(-dt / .20)
        self.relative_velocity += alpha * (delta[:2] / dt - self.relative_velocity)
        if np.linalg.norm(error) < .12:
            self.trim[self.trim * error < 0.] *= np.exp(-dt / .4)
            self.trim += self.cfg["ki_xy"] * dt * error
            limit = min(.055, .25 * self.cfg["max_xy_mps"])
            self.trim *= min(1., limit / max(np.linalg.norm(self.trim), 1e-8))
        else:
            self.trim.fill(0.)

    def command(self, pose, speed):
        cfg = self.cfg
        if not self.locked:
            raise ValueError("No fixed landing point")
        if np.linalg.norm(pose.xyz[:2] - self.center) > cfg["max_radius_m"]:
            raise ValueError("Aircraft outside landing area")
        # The measured plane validates the board geometry. The surveyed, fixed
        # plane controls the transfer height even if PnP has a systematic Z bias.
        dz = pose.xyz[2] - cfg["pad_z_m"] - cfg["handoff_height_m"]
        if dz < -.10:
            raise ValueError("Below landing handoff floor")
        error = self.target[:2] - pose.xyz[:2]
        distance = float(np.linalg.norm(error))
        self._update_motion(pose, error)
        v = cfg["kp_xy"] * error + self.trim + cfg["damping_xy"] * self.relative_velocity
        v *= min(1., cfg["max_xy_mps"] / max(np.linalg.norm(v), 1e-8))
        if distance > cfg["pause_m"]:
            self.descending = False
        if distance <= cfg["align_m"] and speed <= .10:
            if self.aligned_since is None:
                self.aligned_since = pose.stamp
            if pose.stamp - self.aligned_since >= cfg["stable_s"]:
                self.descending = True
        else:
            self.aligned_since = None
        vz = -min(cfg["descent_mps"], max(0., dz * .95)) if self.descending else 0.
        if self._in_handoff_zone(pose, speed):
            if self.low_since is None:
                self.low_since = pose.stamp
            if pose.stamp - self.low_since >= cfg["stable_s"]:
                return Guidance("HANDOFF", error_m=distance)
        else:
            self.low_since = None
        phase = "DESCEND" if self.descending else "ALIGN"
        return Guidance(phase, (float(v[0]), float(v[1]), float(vz)), distance)
