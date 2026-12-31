"""All rotations map local column vectors to their parent frame."""
from dataclasses import dataclass
import math

import numpy as np


def body_xy(pad, yaw_deg, offset_flu):
    """Map XY placing a fixed body point over a pad on level ground."""
    dx, dy = offset_flu[:2]
    theta = math.radians(yaw_deg)
    return (pad[0] - dx*math.cos(theta) + dy*math.sin(theta),
            pad[1] - dx*math.sin(theta) - dy*math.cos(theta))


def rpy_deg(angles):
    r, p, y = np.radians(angles)
    sr, sp, sy = np.sin((r, p, y))
    cr, cp, cy = np.cos((r, p, y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def optical_to_flu(correction_rpy_deg):
    nominal = np.array([[0., -1., 0.], [-1., 0., 0.], [0., 0., -1.]])
    return rpy_deg(correction_rpy_deg) @ nominal


def camera_rotation(camera):
    """Static base_link <- camera_link <- optical frame, as published by uav_cam."""
    if "mount_q" in camera:
        return quaternion_matrix(camera["mount_q"]) @ quaternion_matrix([-.5, .5, -.5, .5])
    return optical_to_flu(camera["correction_rpy_deg"])


def quaternion_matrix(xyzw):
    q = np.asarray(xyzw, dtype=float)
    norm = np.linalg.norm(q)
    if not 0.97 <= norm <= 1.03:
        raise ValueError("Invalid attitude")
    x, y, z, w = q / norm
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                     [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                     [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])


@dataclass(frozen=True)
class Pose:
    stamp: float
    xyz: np.ndarray
    q: np.ndarray

    @property
    def rotation(self):
        return quaternion_matrix(self.q)

    @property
    def yaw_deg(self):
        r = self.rotation
        return math.degrees(math.atan2(r[1, 0], r[0, 0]))

    @property
    def tilt_deg(self):
        return math.degrees(math.acos(float(np.clip(self.rotation[2, 2], -1., 1.))))

    @classmethod
    def from_msg(cls, msg):
        pos, att = msg.pose.position, msg.pose.orientation
        xyz = np.array([pos.x, pos.y, pos.z])
        q = np.array([att.x, att.y, att.z, att.w])
        stamp = msg.header.stamp.to_sec()
        if (msg.header.frame_id != "map" or not math.isfinite(stamp) or stamp <= 0 or
                not np.isfinite(xyz).all() or not 0.97 <= np.linalg.norm(q) <= 1.03):
            raise ValueError("Invalid map pose")
        return cls(stamp, xyz, q)


def wrap_deg(degrees):
    return (degrees + 180.) % 360. - 180.


def pose_jump(before, after, limits):
    return (np.linalg.norm(after.xyz - before.xyz) > limits["max_pose_step_m"] or
            abs(wrap_deg(after.yaw_deg - before.yaw_deg)) > limits["max_yaw_step_deg"])


def pose_at(history, stamp, max_skew=0.055):
    """Interpolate short pose intervals including the q/-q wrap at 180 degrees."""
    if not history:
        return None
    if not history[0].stamp <= stamp <= history[-1].stamp:
        return None
    for index in range(len(history)-1, -1, -1):
        a = history[index]
        if stamp == a.stamp:
            return a
        if a.stamp < stamp:
            b = history[index+1]
            if max(stamp - a.stamp, b.stamp - stamp) > max_skew:
                return None
            f = (stamp - a.stamp) / (b.stamp - a.stamp)
            q2 = b.q if a.q @ b.q >= 0 else -b.q
            q = (1 - f) * a.q + f * q2
            return Pose(stamp, a.xyz + f * (b.xyz - a.xyz), q / np.linalg.norm(q))
    return None


def target_in_map(sample, camera_xyz, camera_rotation, camera_point):
    return sample.xyz + sample.rotation @ (camera_xyz + camera_rotation @ camera_point)
