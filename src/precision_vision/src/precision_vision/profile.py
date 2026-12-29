"""Read the same vehicle and raw calibration files as uav_cam/camera.launch."""
import hashlib
from pathlib import Path
import re

from .model import Camera, load_yaml, number


def _topic(value):
    # Both the physical publisher and vision node are launched in the root namespace.
    if not isinstance(value, str) or not re.fullmatch(r"/?[a-zA-Z][a-zA-Z0-9_]*(?:/[a-zA-Z0-9_]+)*", value):
        raise ValueError("Expected a root or relative camera topic: %r" % value)
    return "/" + value.lstrip("/")


def base_camera(vehicle):
    """Resolve paths using base's API. No fallback to package defaults or simulated data."""
    from uav_cam.configuration import (camera_file, capture_options, load_camera_config,
                                       mount_pose, read_intrinsics)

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
    # publish_tf controls broadcasting. A measured, fixed installation is still
    # required when an external URDF broadcaster owns the same transform.
    mount = mount_pose(dict(cfg, publish_tf=True))
    if mount is None:
        raise ValueError("Missing calibrated mount_xyz_q in %s" % path.parent)
    files = [path, calibration]
    if cfg.get("mount_xyz_q") is None:
        files.append(camera_file(cfg, "extrinsics_file", "extrinsics.yaml"))
    digest = hashlib.sha256()
    for file in files:
        digest.update(hashlib.sha256(file.read_bytes()).digest())
    return dict(base_vehicle=str(root), settings=cfg, device=capture["device"],
                image_topic=image, info_topic=info, frame_id=frame,
                position_flu_m=mount[:3], mount_q=mount[3:],
                calibration_file=str(calibration), intrinsics=model,
                digest=digest.hexdigest()[:20])
