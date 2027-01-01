"""Load and validate configuration before creating any command publisher."""
from pathlib import Path

import cv2
import numpy as np

from precision_vision.model import Board, Camera, load_yaml, number
from precision_vision.profile import base_camera
from .geometry import camera_rotation


def fields(data, required, context):
    required = set(required.split())
    if not isinstance(data, dict):
        raise ValueError("Missing mapping: " + context)
    difference = set(data) ^ required
    if difference:
        raise ValueError("%s missing or unexpected fields: %s" % (context, sorted(difference)))


def integer(value, name, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError("Invalid integer %s: %r" % (name, value))
    return value


def vector(data, name, count, limit):
    if not isinstance(data, list) or len(data) != count:
        raise ValueError("Expected %d numbers for %s" % (count, name))
    return np.asarray([number(item, name, -limit, limit) for item in data])


def load_vehicle(path, environment, *, base_vehicle=None, peer=False, vision_enabled=True, drop_enabled=True):
    if environment == "physical":
        data = dict(environment=environment)
        if not peer and drop_enabled:
            if not base_vehicle:
                raise ValueError("Physical servo requires a base_vehicle directory")
            from uav_servo.configuration import load_servo_config
            data["servo"] = load_servo_config(base_vehicle)
        if not vision_enabled:
            return data
        board = load_yaml(path)
        fields(board, "board", str(path)+"（实机硬件请在 base_vehicle 中设置）")
        data.update(board)
    else:
        data = load_yaml(path)
        if environment != "sim" or data.get("environment") != "sim":
            raise ValueError("Vehicle environment does not match requested platform")
        if not drop_enabled:
            data.pop("servo", None)
        fields(data, "environment board camera simulation" + (" servo" if drop_enabled else ""),
               "simulated vehicle")
    Board(**data["board"])
    if environment == "sim":
        camera = data["camera"]
        fields(camera, "position_flu_m correction_rpy_deg frame_id calibration_file fps device", "camera")
        vector(camera["correction_rpy_deg"], "correction_rpy_deg", 3, 360)
        for key in ("frame_id", "device", "calibration_file"):
            if not isinstance(camera[key], str) or not camera[key].strip():
                raise ValueError("Invalid camera " + key)
        number(camera["fps"], "camera fps", 5, 120)
        calibration = (Path(path).resolve().parent / Path(camera["calibration_file"]).expanduser()).resolve()
        camera["calibration_file"] = str(calibration)
        if drop_enabled:
            from uav_servo.configuration import validate_servo
            validate_servo(data["servo"], simulated=True)
        model = Camera.from_yaml(calibration)
        raw = load_yaml(calibration)
        for name, count in [("rectification_matrix", 9), ("projection_matrix", 12)]:
            vector(raw[name]["data"], name, count, 1e7)
    elif peer:
        # The other computer independently resolves its own local base profile.
        return data
    else:
        if not base_vehicle:
            raise ValueError("Physical camera requires a base_vehicle directory")
        camera = data["camera"] = base_camera(base_vehicle)
    if camera:
        vector(camera["position_flu_m"], "camera position_flu_m", 3, 2)
        if camera_rotation(camera)[2, 2] > -0.65:
            raise ValueError("Camera does not look down")
    if environment == "sim":
        sim = data["simulation"]
        fields(sim, "pad_xy_m pad_yaw_deg", "simulation")
        vector(sim["pad_xy_m"], "pad_xy_m", 2, 1000)
        number(sim["pad_yaw_deg"], "pad_yaw_deg", -360, 360)
        if np.any(model.d):
            raise ValueError("Simulated pinhole camera requires zero distortion")
    return data


def load_precision(path, vehicle=None):
    """Dual routes and the ground release sequence live exclusively in dual_mission."""
    data = load_yaml(path)
    if "waypoints" in data:
        # Read previous field profiles without using their unrelated single-aircraft route.
        fields(data, "waypoints startup_timeout_s waypoint_timeout_s landing_timeout_s hold_s drop landing",
               "legacy precision")
        fields(data["drop"], "enabled target height_m height_reference tolerance_xy_m tolerance_z_m "
                             "max_speed_mps settle_s open_s", "legacy drop")
    else:
        fields(data, "drop landing", "precision")
        fields(data["drop"], "enabled", "drop")
    if type(data["drop"]["enabled"]) is not bool:
        raise ValueError("drop.enabled must be a YAML boolean")
    landing = data["landing"]
    # Old physical profiles used a velocity PI loop and held their existing heading.
    for old in ("loss_timeout_s", "kp_xy", "ki_xy", "damping_xy"):
        landing.pop(old, None)
    # Older profiles have one board plane. Only an omitted target height inherits it.
    defaults = dict(target_pad_z_m=landing.get("pad_z_m"),
                    coarse_timeout_s=12., coarse_speed_mps=.15, coarse_tolerance_m=.10,
                    sample_window_s=3., min_sample_span_s=.35, max_sample_gap_s=.35, max_scatter_m=.045,
                    max_pose_skew_s=.055, align_yaw=False, yaw_offset_deg=0.,
                    max_yaw_scatter_deg=5., max_yaw_rate_deg_s=15., yaw_tolerance_deg=5.,
                    max_pose_step_m=.10, max_yaw_step_deg=12., max_tilt_deg=10.,
                    acquire_max_speed_mps=.085, track_max_speed_mps=.12, stable_poses=5)
    for key, default in defaults.items():
        landing.setdefault(key, default)
    fields(landing, "pad_z_m handoff_height_m max_radius_m max_plane_error_m max_age_s "
                    "acquire_timeout_s tracking_timeout_s min_frames max_xy_mps descent_mps "
                    "align_m handoff_xy_m pause_m stable_s " + " ".join(defaults), "landing")
    if type(landing["align_yaw"]) is not bool:
        raise ValueError("align_yaw must be a YAML boolean")
    number(landing["yaw_offset_deg"], "yaw_offset_deg", -360., 360.)
    for name in ("max_yaw_scatter_deg", "yaw_tolerance_deg", "max_yaw_step_deg", "max_tilt_deg"):
        number(landing[name], name, .1, 45.)
    number(landing["max_yaw_rate_deg_s"], "max_yaw_rate_deg_s", .1, 90.)
    number(landing["max_pose_step_m"], "max_pose_step_m", .01, .5)
    for name in ("acquire_max_speed_mps", "track_max_speed_mps"):
        number(landing[name], name, .01, .5)
    integer(landing["stable_poses"], "stable_poses", 2, 100)
    number(landing["pad_z_m"], "pad_z_m")
    number(landing["target_pad_z_m"], "target_pad_z_m")
    for name in ("coarse_timeout_s", "acquire_timeout_s", "tracking_timeout_s", "stable_s"):
        number(landing[name], name, 0.05, 600)
    for name in ("handoff_height_m", "max_radius_m", "max_plane_error_m"):
        number(landing[name], name, 0.01, 10)
    number(landing["max_age_s"], "max_age_s", 0.03, 0.4)
    number(landing["max_xy_mps"], "max_xy_mps", 0.01, 0.8)
    number(landing["coarse_speed_mps"], "coarse_speed_mps", .01, .4)
    number(landing["coarse_tolerance_m"], "coarse_tolerance_m", .02, .25)
    number(landing["descent_mps"], "descent_mps", 0.01, 0.4)
    number(landing["align_m"], "align_m", 0.005, 0.25)
    number(landing["handoff_xy_m"], "handoff_xy_m", 0.005, landing["align_m"])
    number(landing["pause_m"], "pause_m", 0.005, 0.5)
    integer(landing["min_frames"], "min_frames", 3, 100)
    number(landing["sample_window_s"], "sample_window_s", .1, landing["acquire_timeout_s"])
    number(landing["max_sample_gap_s"], "max_sample_gap_s", .05, 3.)
    number(landing["min_sample_span_s"], "min_sample_span_s", .05, landing["sample_window_s"])
    number(landing["max_scatter_m"], "max_scatter_m", .002, min(.20, landing["max_radius_m"]))
    number(landing["max_pose_skew_s"], "max_pose_skew_s", .005, .1)
    if not landing["align_m"] < landing["pause_m"] < landing["max_radius_m"]:
        raise ValueError("Check alignment thresholds and radius")
    if vehicle is not None:
        check_clearance(vehicle, landing)
    return {"drop": {"enabled": data["drop"]["enabled"]}, "landing": landing}


def check_clearance(vehicle, landing):
    if ("camera" in vehicle and
            landing["handoff_height_m"] + vehicle["camera"]["position_flu_m"][2] <= 0.10):
        raise ValueError("Need clearance for the camera at handoff")


def approach_settings(landing, *, target):
    """Give each acquisition its own expected plane without changing the return profile."""
    return dict(landing, pad_z_m=landing["target_pad_z_m" if target else "pad_z_m"])


def check_view(vehicle, landing, height, center_flu=(0., 0.)):
    """Check the expected centre marker from the acquisition hover, before alignment."""
    camera = vehicle["camera"]
    model = camera.get("intrinsics") or Camera.from_yaml(camera["calibration_file"])
    radius = vehicle["board"]["marker_size_m"] / np.sqrt(2.) + landing["align_m"]
    angle = np.arange(32) * (2 * np.pi / 32.)
    circle = np.column_stack((radius * np.cos(angle), radius * np.sin(angle),
                              np.full(32, -height)))
    circle[:, :2] += center_flu[:2]
    points = (circle - camera["position_flu_m"]) @ camera_rotation(camera)
    if np.min(points[:, 2]) <= 0:
        raise ValueError("Pad is behind camera at acquisition")
    pixels = cv2.projectPoints(points, np.zeros(3), np.zeros(3), model.k, model.d)[0][:, 0]
    if (not np.isfinite(pixels).all() or np.any(pixels < 4)
            or np.any(pixels >= np.array([model.width, model.height]) - 4)):
        raise ValueError("Centre marker can leave FOV at acquisition. Check mounting and waypoint height.")


def servo_angles(servo, opened):
    angles = list(servo["idle_deg"])
    angles[servo["channel"]] = servo["open_deg" if opened else "closed_deg"]
    return angles
