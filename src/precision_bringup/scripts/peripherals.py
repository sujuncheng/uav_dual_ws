#!/usr/bin/env python3
"""Validate the installed camera and servo packages before opening any hardware."""
import argparse
import os
from pathlib import Path
from urllib.parse import urlsplit

import rosgraph
import rospkg

from precision_mission.config import load_precision, load_vehicle
from precision_vision.model import Camera


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--physical", required=True, action="store_true")
    parser.add_argument("--check-only", action="store_true")
    parser.add_argument("vehicle")
    parser.add_argument("precision")
    args = parser.parse_args()
    vehicle = load_vehicle(args.vehicle, "physical")
    load_precision(args.precision, vehicle)
    cam, servo = vehicle["camera"], vehicle["servo"]
    model = Camera.from_yaml(cam["calibration_file"])
    packages = rospkg.RosPack()
    for package in ("uav_cam", "uav_servo", "rosserial_python", "precision_vision"):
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
    for topic in ("/usb_cam/image_raw", "/usb_cam/camera_info", "/precision/target", "/uav_servo/ack"):
        if pubs.get(topic):
            raise SystemExit("Already running: " + topic)
    settings = dict(vehicle_file=str(Path(args.vehicle).resolve()),
                    device=cam["device"], frame_id=cam["frame_id"],
                    calibration_file=cam["calibration_file"], fps=cam["fps"],
                    width=model.width, height=model.height,
                    port=servo["port"], baud=servo["baud"])
    os.execvp("roslaunch", ["roslaunch", "--wait", "precision_bringup", "peripherals.launch"]
              + ["%s:=%s" % (k, v) for k, v in settings.items()])


if __name__ == "__main__":
    main()
