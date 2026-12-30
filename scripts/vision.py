#!/usr/bin/env python3
"""Start one live detector without loading the flight, network pairing or servo configuration."""
import argparse
import os
from pathlib import Path
import shlex
import shutil
import subprocess
from urllib.parse import urlsplit

import yaml

from dual_mission.bootstrap import NAMES, local_addresses
from dual_mission.config_paths import physical_folder, vehicle_directory
from precision_vision.model import load_yaml
from precision_vision.profile import inspection_profile


def inputs(args):
    # A raw bench camera can be tested even before a field profile exists.
    if args.pixel_only and args.base_vehicle:
        return args.base_vehicle.expanduser().resolve(), None
    site = (args.folder or physical_folder()).expanduser().resolve()
    name = args.local
    team = load_yaml(site/"team.yaml") if not name or not args.base_vehicle else {}
    if not name:
        addresses = local_addresses()
        matches = [n for n in NAMES if isinstance(team.get(n), dict) and team[n].get("ip") in addresses]
        if len(matches) != 1:
            raise ValueError("无法按本机 IP 匹配唯一机号，请指定 --local uav1 或 --local uav2")
        name = matches[0]
    if args.base_vehicle:
        vehicle = args.base_vehicle.expanduser().resolve()
    else:
        if not isinstance(team.get(name), dict) or "base_vehicle" not in team[name]:
            raise ValueError("请填写 team.yaml 中 %s.base_vehicle" % name)
        vehicle = vehicle_directory(site, team, name)
    print("[vision]", name, site)
    return vehicle, None if args.pixel_only else site/name/"vehicle.yaml"


def check_graph(camera, vision_only):
    """Avoid ROS1 replacing a running camera, detector or mission on a shared master."""
    import rosgraph

    uri = urlsplit(rosgraph.get_master_uri())
    host = uri.hostname
    if host not in ("localhost", "127.0.0.1") and host not in local_addresses():
        raise ValueError("独立视觉测试仅连接本机，请检查 ROS_MASTER_URI")
    for key in ("ROS_NAMESPACE", "ROS_HOSTNAME", "ROS_IPV6"):
        os.environ.pop(key, None)
    os.environ["ROS_IP"] = "127.0.0.1" if host == "localhost" else host
    master = rosgraph.Master("/vision_test_check")
    if not master.is_online():
        if vision_only:
            raise ValueError("--vision-only 需要先启动相机并连接其 ROS Master")
        return  # roslaunch will start a local master.
    graph = master.getSystemState()
    pubs = dict(graph[0])
    nodes = {node for group in graph for _, owners in group for node in owners}
    conflicts = nodes & {"/precision_vision", "/precision_view", "/uav_ctrl_node",
                         "/uav1/pilot", "/uav2/pilot", "/leader"}
    if (conflicts or any(key in pubs for key in ("/precision/target", "/precision/camera_ready",
                                                "/precision/debug_image", "/precision/enable_vision",
                                                "/precision/phase", "/clock"))
            or (master.hasParam("/use_sim_time") and master.getParam("/use_sim_time"))):
        raise ValueError("当前 ROS Master 有任务、视觉节点或仿真时钟，拒绝重复启动")
    topics = (camera["image_topic"], camera["info_topic"])
    if vision_only:
        types = dict(master.getTopicTypes())
        if any(len(pubs.get(t, [])) != 1 or types.get(t) != kind
               for t, kind in zip(topics, ("sensor_msgs/Image", "sensor_msgs/CameraInfo"))):
            raise ValueError("--vision-only 需要原图和 CameraInfo 各有一个发布者，请核对相机话题及消息类型")
    elif "/uav_cam_node" in nodes or any(t in pubs for t in topics):
        raise ValueError("相机已运行，请用 --vision-only 复用现有图像")


def main():
    parser = argparse.ArgumentParser(prog="bash start_vision.sh", allow_abbrev=False,
                                     description="单机 ArUco 实时识别。默认启动底座相机和视觉，按 Ctrl+C 退出。")
    parser.add_argument("folder", nargs="?", type=Path, help="场地目录，默认 config/local/physical")
    parser.add_argument("--local", choices=NAMES, help="指定机号，省略时按 team.yaml 与本机 IP 自动选择")
    parser.add_argument("--base-vehicle", type=Path, help="临时指定底座机体目录，默认读取该机的 base_vehicle")
    parser.add_argument("--vision-only", action="store_true", help="只启动识别，复用本机已发布的原图和 CameraInfo")
    parser.add_argument("--pixel-only", action="store_true", help="仅用样图布局看像素偏差，不需要内参或实测尺寸")
    parser.add_argument("--view", action="store_true", help="打开 rqt_image_view 查看标注图")
    parser.add_argument("--check", action="store_true", help="离线校验并打印启动命令，不连接 ROS 或设备")
    args = parser.parse_args()
    try:
        vehicle, board = inputs(args)
        _, camera = inspection_profile(vehicle, board)
        command = ["roslaunch", "precision_bringup", "vision_test.launch", "base_vehicle:="+str(vehicle)]
        print("[vision] 机体", vehicle)
        if board:
            command.append("vehicle_file:="+str(board))
            print("[vision] 码板", board, "内参", camera["calibration_file"])
        else:
            print("[vision] 仅像素模式，采用样图布局，不输出米制距离")
        if args.vision_only:
            command.append("vision_only:=true")
        if args.view:
            command.append("view:=true")
        print("[vision] 输入", camera["image_topic"], camera["info_topic"], camera["frame_id"])
        print("[vision] 输出 /precision/target  /precision/debug_image")
        if args.check:
            print(shlex.join(command))
            return
        if args.view and not shutil.which("rqt_image_view"):
            raise ValueError("--view 需要 ros-noetic-rqt-image-view")
        if args.view and not os.environ.get("DISPLAY"):
            raise ValueError("--view 需要图形环境或 X11 转发，无界面时请去掉 --view")
        check_graph(camera, args.vision_only)
        os.execvp(command[0], command)
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError, subprocess.SubprocessError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
