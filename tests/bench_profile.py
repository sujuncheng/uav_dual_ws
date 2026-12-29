"""Synthetic test fixture. No serial devices, PWM or camera drivers."""
from pathlib import Path
import subprocess
import sys

import yaml

from dual_mission.plan import NAMES
from dual_mission.site import create_site


def save(file, data):
    file.write_text(yaml.safe_dump(data, sort_keys=False))


def read(file):
    return yaml.safe_load(file.read_text())


def make_profile(folder, base=None):
    create_site(folder)
    team = read(folder/"team.yaml")
    for i, name in enumerate(NAMES, 1):
        team[name] = dict(base_vehicle=name+"/lio", ip="192.0.2.1%d" % i, fcu_url="/dev/testFCU:921600", target_system_id=i)
        directory = folder/name
        unit = read(directory/"vehicle.yaml")
        unit["board"].update(marker_size_m=.07, pitch_m=.2, outer_size_m=.7)
        unit["servo"].update(position_flu_m=[.08, .0, -.08], port="/dev/testServo", channel=i-1)
        save(directory/"vehicle.yaml", unit)
        lio = directory/"lio"
        if base:
            subprocess.run([sys.executable, Path(base)/"scripts/vehicle.py", "init", lio,
                            "--model", "mid360s"], check=True)
            mapping = read(lio/"mapping.yaml")
            mapping["mapping"].update(extrinsic_R=[1, 0, 0, 0, 1, 0, 0, 0, 1], extrinsic_T=[0, 0, 0])
            mapping["common"]["time_offset_lidar_to_imu"] = 0.
            save(lio/"mapping.yaml", mapping)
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
    make_profile(target, sys.argv[2] if len(sys.argv) == 3 else None)
    config = read(target/"team.yaml")
    config["physical_verified"] = True
    save(target/"team.yaml", config)
