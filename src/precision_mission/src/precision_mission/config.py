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


def load_vehicle(path, environment, *, base_vehicle=None, peer=False):
    data = load_yaml(path)
    if environment not in ("physical", "sim") or data.get("environment") != environment:
        raise ValueError("Vehicle environment does not match requested platform")
    if environment == "physical" and "camera" in data:
        raise ValueError("Remove legacy camera: from %s. Use team.yaml base_vehicle/camera instead." % path)
    fields(data, "environment board servo" + (" camera simulation" if environment == "sim" else ""),
           "vehicle")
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
        model = Camera.from_yaml(calibration)
        raw = load_yaml(calibration)
        for name, count in [("rectification_matrix", 9), ("projection_matrix", 12)]:
            vector(raw[name]["data"], name, count, 1e7)
    elif peer:
        # The other computer independently resolves its own local base profile.
        camera = None
    else:
        if not base_vehicle:
            raise ValueError("Physical camera requires a base_vehicle directory")
        camera = data["camera"] = base_camera(base_vehicle)
    if camera:
        vector(camera["position_flu_m"], "camera position_flu_m", 3, 2)
        if camera_rotation(camera)[2, 2] > -0.65:
            raise ValueError("Camera does not look down")
    servo = data["servo"]
    fields(servo, "position_flu_m channel idle_deg closed_deg open_deg ack_timeout_s port baud", "servo")
    vector(servo["position_flu_m"], "servo position_flu_m", 3, 2)
    idle = servo["idle_deg"]
    if not isinstance(idle, list) or len(idle) not in (3, 6):
        raise ValueError("The uav_servo firmware requires exactly 3 or 6 idle_deg angles")
    integer(servo["channel"], "channel", 0, len(idle) - 1)
    for angle in idle + [servo["open_deg"], servo["closed_deg"]]:
        integer(angle, "servo angle", 0, 180)
    if servo["closed_deg"] == servo["open_deg"]:
        raise ValueError("The open and closed positions must differ")
    number(servo["ack_timeout_s"], "ack_timeout_s", 0.1, 5)
    integer(servo["baud"], "baud", 1200, 2000000)
    if not isinstance(servo["port"], str) or not servo["port"].strip():
        raise ValueError("Invalid servo port")
    if environment == "sim":
        sim = data["simulation"]
        fields(sim, "pad_xy_m pad_yaw_deg", "simulation")
        vector(sim["pad_xy_m"], "pad_xy_m", 2, 1000)
        number(sim["pad_yaw_deg"], "pad_yaw_deg", -360, 360)
        if np.any(model.d):
            raise ValueError("Simulated pinhole camera requires zero distortion")
    elif servo["port"] == "simulated":
        raise ValueError("Do not use the simulated vehicle on real hardware")
    return data


def load_precision(path, vehicle):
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
    if data["drop"]["enabled"] is not True:
        raise ValueError("Dual ground delivery requires drop.enabled to be true")
    landing = data["landing"]
    # Legacy sites used a continuous tracking timeout. It has no meaning once the pad is fixed.
    landing.pop("loss_timeout_s", None)
    for key, default in (("sample_window_s", 3.), ("min_sample_span_s", .35),
                         ("max_scatter_m", .045), ("max_pose_skew_s", .055)):
        landing.setdefault(key, default)
    fields(landing, "pad_z_m handoff_height_m max_radius_m max_plane_error_m max_age_s "
                    "acquire_timeout_s sample_window_s min_sample_span_s max_scatter_m max_pose_skew_s "
                    "tracking_timeout_s min_frames kp_xy ki_xy damping_xy max_xy_mps descent_mps "
                    "align_m handoff_xy_m pause_m stable_s", "landing")
    number(landing["pad_z_m"], "pad_z_m")
    for name in ("acquire_timeout_s", "tracking_timeout_s", "stable_s"):
        number(landing[name], name, 0.05, 600)
    for name in ("handoff_height_m", "max_radius_m", "max_plane_error_m", "kp_xy"):
        number(landing[name], name, 0.01, 10)
    number(landing["max_age_s"], "max_age_s", 0.03, 0.4)
    number(landing["max_xy_mps"], "max_xy_mps", 0.01, 0.8)
    number(landing["descent_mps"], "descent_mps", 0.01, 0.4)
    number(landing["align_m"], "align_m", 0.005, 0.25)
    number(landing["handoff_xy_m"], "handoff_xy_m", 0.005, landing["align_m"])
    number(landing["damping_xy"], "damping_xy", 0., 1.)
    number(landing["ki_xy"], "ki_xy", 0., 1.)
    number(landing["pause_m"], "pause_m", 0.005, 0.5)
    integer(landing["min_frames"], "min_frames", 3, 100)
    number(landing["sample_window_s"], "sample_window_s", .1, landing["acquire_timeout_s"])
    number(landing["min_sample_span_s"], "min_sample_span_s", .05, landing["sample_window_s"])
    number(landing["max_scatter_m"], "max_scatter_m", .002, min(.20, landing["max_radius_m"]))
    number(landing["max_pose_skew_s"], "max_pose_skew_s", .005, .1)
    if not landing["align_m"] < landing["pause_m"] < landing["max_radius_m"]:
        raise ValueError("Check alignment thresholds and radius")
    if ("camera" in vehicle and
            landing["handoff_height_m"] + vehicle["camera"]["position_flu_m"][2] <= 0.10):
        raise ValueError("Need clearance for the camera at handoff")
    return {"drop": {"enabled": True}, "landing": landing}


def check_view(vehicle, landing, height):
    """Check the expected centre marker from the acquisition hover, before alignment."""
    camera = vehicle["camera"]
    model = camera.get("intrinsics") or Camera.from_yaml(camera["calibration_file"])
    radius = vehicle["board"]["marker_size_m"] / np.sqrt(2.) + landing["align_m"]
    angle = np.arange(32) * (2 * np.pi / 32.)
    circle = np.column_stack((radius * np.cos(angle), radius * np.sin(angle),
                              np.full(32, -height)))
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
