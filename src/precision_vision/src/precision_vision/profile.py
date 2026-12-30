"""Read the same vehicle and raw calibration files as uav_cam/camera.launch."""
import hashlib
from pathlib import Path
import re

from .model import Board, Camera, load_yaml, number


def _topic(value):
    # Both the physical publisher and vision node are launched in the root namespace.
    if not isinstance(value, str) or not re.fullmatch(r"/?[a-zA-Z][a-zA-Z0-9_]*(?:/[a-zA-Z0-9_]+)*", value):
        raise ValueError("Expected a root or relative camera topic: %r" % value)
    return "/" + value.lstrip("/")


def _camera_stream(vehicle, *, calibrated):
    """Raw frames and optional optical calibration. No body transform is used here."""
    from uav_cam.configuration import camera_file, capture_options, load_camera_config, read_intrinsics

    root = Path(vehicle).expanduser().resolve()
    path = root / "camera" / "camera.yaml"
    cfg = load_camera_config(path)
    capture = capture_options(cfg)
    number(cfg.get("fps", 30), "camera fps", 1, 240)
    for key in ("publish_tf", "publish_rectified"):
        if key in cfg and type(cfg[key]) is not bool:
            raise ValueError(key + " must be a YAML boolean")
    image = _topic(cfg.get("image_topic", "/usb_cam/image_raw"))
    info = _topic(cfg.get("info_topic", "/usb_cam/camera_info"))
    topics = [image, info]
    if cfg.get("publish_rectified", False):
        topics.append(_topic(cfg.get("rect_topic", "/usb_cam/image_rect")))
    if len(set(topics)) != len(topics):
        raise ValueError("Camera topics must be distinct")
    base = cfg.get("base_frame", "base_link")
    link = cfg.get("camera_link", "camera_link")
    frame = cfg.get("frame_id", "camera_optical_frame")
    if (base != "base_link" or not all(isinstance(s, str) and s.strip() for s in (link, frame))
            or len({base, link, frame}) != 3):
        raise ValueError("Need distinct base_link, camera link and optical frames")
    stream = dict(base_vehicle=str(root), settings=cfg, device=capture["device"],
                  image_topic=image, info_topic=info, frame_id=frame)
    if not calibrated:
        return stream
    calibration = camera_file(cfg, "calibration_file", "intrinsics.yaml")
    if not calibration:
        raise ValueError("Missing intrinsics for %s. Calibrate this vehicle with uav_base_ws." % path)
    intrinsic = read_intrinsics(calibration)
    model = Camera(intrinsic["width"], intrinsic["height"], intrinsic["K"],
                   intrinsic["D"], intrinsic["distortion_model"])
    if (model.width, model.height) != (capture["width"], capture["height"]):
        raise ValueError("Camera resolution differs from " + str(calibration))
    if (load_yaml(calibration).get("camera_name") == "simulated_camera" or
            calibration.resolve().name == "sim_camera.yaml" or capture["device"] == "simulated"):
        raise ValueError("Simulated camera in physical vehicle " + str(root))
    return dict(stream, calibration_file=str(calibration), intrinsics=model)


def inspection_profile(vehicle, board_file):
    """A bench test measures only pixels or a vector in the camera optical frame."""
    if not board_file:
        # Only the relative geometry of the supplied artwork is used in pixel mode.
        return Board(.07, .20, .70), _camera_stream(vehicle, calibrated=False)
    data = load_yaml(board_file)
    if set(data) != {"board"} or not isinstance(data["board"], dict):
        raise ValueError("请核对 %s，仅保留 board 配置" % board_file)
    try:
        board = Board(**data["board"])
    except (ValueError, TypeError) as exc:
        raise ValueError("请核对 %s 的码板尺寸和识别参数，%s" % (board_file, exc)) from exc
    return board, _camera_stream(vehicle, calibrated=True)


def base_camera(vehicle):
    """Full flight profile. A bench-only calibration must never pass the flight checks."""
    from uav_cam.configuration import camera_file, mount_pose

    stream = _camera_stream(vehicle, calibrated=True)
    cfg = stream["settings"]
    path = Path(cfg["config_file"])
    # publish_tf controls broadcasting. A measured, fixed installation is still
    # required when an external URDF broadcaster owns the same transform.
    mount = mount_pose(dict(cfg, publish_tf=True))
    if mount is None:
        raise ValueError("Missing calibrated mount_xyz_q in %s" % path.parent)
    files = [path, Path(stream["calibration_file"])]
    if cfg.get("mount_xyz_q") is None:
        files.append(camera_file(cfg, "extrinsics_file", "extrinsics.yaml"))
    digest = hashlib.sha256()
    for file in files:
        digest.update(hashlib.sha256(file.read_bytes()).digest())
    return dict(stream, position_flu_m=mount[:3], mount_q=mount[3:], digest=digest.hexdigest()[:20])
