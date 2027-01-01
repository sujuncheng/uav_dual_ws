"""Synthetic test fixture. No serial devices, PWM or camera drivers."""
from pathlib import Path
import subprocess
import sys

import rospkg
import yaml

from dual_mission.plan import NAMES
from dual_mission.site import create_site


# Independent fixture coordinates in the takeoff map, including the landing gear.
HOME_PAD_Z = -.18
TARGET_PAD_Z = -.43
TARGET_REST_Z = -.25


def save(file, data):
    file.write_text(yaml.safe_dump(data, sort_keys=False))


def read(file):
    return yaml.safe_load(file.read_text())


def bench_pads(name, route):
    """Independent ground truth. Both target offsets exceed the nominal rearm radius."""
    side = 1. if name == "uav1" else -1.
    x, y = route.target[:2]
    return (dict(pad_xy_m=[x+.24*side, y+.08], pad_yaw_deg=-25.*side, pad_z_m=TARGET_PAD_Z),
            dict(pad_xy_m=[.14*side, -.06], pad_yaw_deg=12., pad_z_m=HOME_PAD_Z))


def make_profile(folder, base=None):
    create_site(folder)
    team = read(folder/"team.yaml")
    if base is None:
        base = Path(rospkg.RosPack().get_path("uav_ctrl")).resolve().parents[1]
    for i, name in enumerate(NAMES, 1):
        team[name] = dict(base_vehicle=name+"/lio", ip="192.0.2.1%d" % i)
        directory = folder/name
        unit = read(directory/"vehicle.yaml")
        unit["board"].update(marker_size_m=.07, pitch_m=.2, outer_size_m=.7)
        save(directory/"vehicle.yaml", unit)
        lio = directory/"lio"
        subprocess.run([sys.executable, Path(base)/"scripts/vehicle.py", "init", lio,
                        "--model", "mid360s"], check=True)
        mapping = read(lio/"mapping.yaml")
        mapping["mapping"].update(extrinsic_R=[1, 0, 0, 0, 1, 0, 0, 0, 1], extrinsic_T=[0, 0, 0])
        mapping["common"]["time_offset_lidar_to_imu"] = 0.
        save(lio/"mapping.yaml", mapping)
        save(lio/"vehicle.yaml", dict(read(lio/"vehicle.yaml"), fcu_url="/dev/testFCU:921600"))
        save(lio/"mavros.yaml", dict(read(lio/"mavros.yaml"), target_system_id=20+i))
        servo = read(lio/"servo/servo.yaml")
        servo.update(position_flu_m=[.08, .02*(i-1), -.08], port="/dev/testServo",
                     channel=i-1, baud=57600*i, open_deg=(i-1)*12)
        save(lio/"servo/servo.yaml", servo)
        save(lio/"control.yaml", dict(read(lio/"control.yaml"), cruise_speed_xy=.55 + .04*i))
        camera = lio/"camera"
        camera.mkdir(parents=True, exist_ok=True)
        config = read(camera/"camera.yaml") if (camera/"camera.yaml").exists() else {}
        config.update(device_id=0 if i == 1 else "/dev/testCam", width=640, height=480,
                      fps=20, capture_fps=30, image_topic="/down%d/raw" % i,
                      info_topic="/down%d/info" % i, frame_id="down%d_optical" % i,
                      calibration_file="auto", extrinsics_file="auto", publish_tf=True)
        save(camera/"camera.yaml", config)
        save(camera/"extrinsics.yaml", {"mount_xyz_q": [.03*i, -.015, -.01, 0, .70710678, 0, .70710678]})
        save(camera/"intrinsics.yaml", dict(
            camera_name="isolated_bench_"+name, image_width=640, image_height=480,
            camera_matrix=dict(rows=3, cols=3, data=[425, 0, 320, 0, 425, 240, 0, 0, 1]),
            distortion_model="plumb_bob", distortion_coefficients=dict(rows=1, cols=5, data=[.01, 0, 0, 0, 0]),
            rectification_matrix=dict(rows=3, cols=3, data=[1, 0, 0, 0, 1, 0, 0, 0, 1]),
            projection_matrix=dict(rows=3, cols=4, data=[425, 0, 320, 0, 0, 425, 240, 0, 0, 0, 1, 0])))
    save(folder/"team.yaml", team)


if __name__ == "__main__":
    target = Path(sys.argv[1])
    if not (target.parent == Path("/tmp") and target.name == "dual_bench"
            and Path("/proc/self/uid_map").read_text().split()[2:] == ["1"]):
        raise SystemExit("Requires private physical interface test namespace")
    make_profile(target, sys.argv[2] if len(sys.argv) >= 3 else None)
    config = read(target/"mission.yaml")
    config["physical_verified"] = True
    if "--target-only" in sys.argv[3:]:
        config["return_after_delivery"] = False
    if "--no-vision" in sys.argv[3:]:
        config["vision_enabled"] = False
        for name in NAMES:
            (target/name/"lio/camera/intrinsics.yaml").unlink()
            (target/name/"vehicle.yaml").unlink()
    # Neither return height can be inferred from the departure point or peer.
    config["uav1"]["target"][2] = 1.15
    config["uav2"]["target"][2] = 1.45
    save(target/"mission.yaml", config)
    precision = read(target/"precision.yaml")
    precision["landing"].update(pad_z_m=HOME_PAD_Z, target_pad_z_m=TARGET_PAD_Z)
    save(target/"precision.yaml", precision)
