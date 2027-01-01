#!/usr/bin/env python3
"""Validate the installed camera and servo packages before opening any hardware."""
import argparse
import os
from pathlib import Path
from urllib.parse import urlsplit

import rosgraph
import rospkg

from precision_mission.config import check_clearance, load_precision, load_vehicle


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--physical", required=True, action="store_true")
    parser.add_argument("--check-only", action="store_true")
    parser.add_argument("--servo-only", action="store_true")
    parser.add_argument("--base-vehicle", type=Path, required=True)
    parser.add_argument("vehicle")
    parser.add_argument("precision")
    args = parser.parse_args()
    cfg = load_precision(args.precision)
    drop = cfg["drop"]["enabled"]
    if args.servo_only and not drop:
        return
    vehicle = load_vehicle(args.vehicle, "physical", base_vehicle=args.base_vehicle,
                           vision_enabled=not args.servo_only, drop_enabled=drop)
    check_clearance(vehicle, cfg["landing"])
    cam = vehicle.get("camera")
    packages = rospkg.RosPack()
    required = ["uav_servo", "rosserial_python"] if drop else []
    if cam:
        required.extend(["uav_cam", "precision_vision"])
    for package in required:
        try:
            packages.get_path(package)
        except rospkg.ResourceNotFound as exc:
            raise SystemExit("缺少实机依赖 %s，请检查底座 full 构建和 ros-noetic-rosserial-python" % package) from exc
    if args.check_only:
        return
    master = rosgraph.Master("/precision_peripheral_preflight")
    if (urlsplit(rosgraph.get_master_uri()).port == 11321 or
            (master.hasParam("/use_sim_time") and master.getParam("/use_sim_time") is not False)
            or master.getParam("/uav_ctrl_node/if_physical") is not True):
        raise SystemExit("Expected an existing physical platform")
    pubs = dict(master.getSystemState()[0])
    topics = ["/uav_servo/ack"] if drop else []
    if cam:
        topics.extend([cam["image_topic"], cam["info_topic"], "/precision/target"])
    for topic in topics:
        if pubs.get(topic):
            raise SystemExit("Already running: " + topic)
    settings = dict(vehicle_file=str(Path(args.vehicle).resolve()),
                    base_vehicle=str(args.base_vehicle.resolve()),
                    vision_enabled=str(not args.servo_only).lower(), drop_enabled=str(drop).lower())
    os.execvp("roslaunch", ["roslaunch", "--wait", "precision_bringup", "peripherals.launch"]
              + ["%s:=%s" % (k, v) for k, v in settings.items()])


if __name__ == "__main__":
    main()
