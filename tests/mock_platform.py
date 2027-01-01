#!/usr/bin/env python3
"""Substitute the device boundary in a private mount and network namespace only."""
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

import yaml


def start_lio(app, profile, communication):
    params = yaml.safe_load((profile/"mavros.yaml").read_text())
    system = 20+int(app.name[-1])
    vehicle = yaml.safe_load((profile/"vehicle.yaml").read_text())
    if (params["target_system_id"] != system or vehicle["fcu_url"] != "/dev/testFCU:921600"
            or "tgt_system:="+str(system) not in communication):
        raise RuntimeError("Invalid MAVROS launch arguments")
    app.launch("lio", [sys.executable, "tests/mock_devices.py", app.name, "mavros"])


def main():
    ip = os.environ["ROS_IP"]
    name = {"192.0.2.11": "uav1", "192.0.2.12": "uav2"}[ip]
    folder = Path("/tmp/dual_bench")
    if (os.environ.get("ROS_MASTER_URI") != "http://"+ip+":11311"
            or {s[1] for s in socket.if_nameindex()} != {"lo", "dual"+name[-1]}
            or Path("/proc/self/uid_map").read_text().split()[2:] != ["1"] or not folder.is_dir()):
        raise SystemExit("Requires isolated test environment")
    run = Path("/proc/1/fd/7")
    args = ["--base-vehicle", str(folder/name/"lio"), str(folder/name/"vehicle.yaml"), str(folder/"precision.yaml")]
    vision = yaml.safe_load((folder/"mission.yaml").read_text())["vision_enabled"]
    if not vision:
        args.insert(0, "--servo-only")
    if sys.argv[1:] == ["--physical", "--check-only", *args]:
        return
    if sys.argv[1:] != ["--physical", *args]:
        raise SystemExit("Invalid peripheral profile")
    children = []
    try:
        for node in (("uav_cam_node", "precision_vision", "uav_servo_serial") if vision else ("uav_servo_serial",)):
            with (run/(name+"_"+node+".log")).open("a") as log:
                children.append(subprocess.Popen([sys.executable, "tests/mock_devices.py", name, node],
                                                 stdout=log, stderr=subprocess.STDOUT))
        while all(child.poll() is None for child in children):
            time.sleep(.1)
        raise SystemExit("Mock exited early")
    except KeyboardInterrupt:
        pass
    finally:
        for child in children:
            child.terminate()
        for child in children:
            child.wait(timeout=4)


if __name__ == "__main__":
    main()
