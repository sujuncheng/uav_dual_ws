#!/usr/bin/env python3
"""两机使用同一入口。首次起飞由飞手确认，双机投放闭合后自动切换 OFFBOARD 并解锁返航。"""
import argparse
import fcntl
import os
from pathlib import Path
import sys

# rospy caches the namespace at import time. Only import ROS modules after configure().
from dual_mission.bootstrap import NAMES, configure, validation_vehicle
from dual_mission.config_paths import physical_folder


def parse():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    modes = parser.add_mutually_exclusive_group()
    for mode, help_text in (
            ("init", "创建新场地参数，不覆盖已有目录"),
            ("network", "只检查网卡与机号，显示 ROS 网络，不访问设备"),
            ("validate", "离线检查两机任务与外设参数"),
            ("status", "只读检查本机 ROS 与上一轮启动器的进程归属"),
            ("cleanup", "仅在确认落地锁桨后回收本机上轮遗留底座，不启动新任务"),
            ("prepare", "启动本机平台并与对机联检，通过后退出，不启动任务"),
            ("start", "启动本机平台与双机任务。首次手动，投放后是否返航由 mission.yaml 决定"),
            ("leader", "分步调试用，仅在 uav1 运行协调节点")):
        modes.add_argument("--"+mode, action="store_const", const=mode, dest="mode", help=help_text)
    for mode in ("controller", "peripherals", "check", "check-pair", "pilot"):
        modes.add_argument("--"+mode, choices=NAMES, metavar="UAV", help="分步调试，机号须匹配本机 IP")
    parser.add_argument("folder", nargs="?", type=Path,
                        help="场地目录，默认 config/local/physical，兼容旧 vehicles/field")
    parser.add_argument("run", nargs="?", help="仅 --pilot 和 --leader 需要的相同批次名")
    parser.add_argument("--local", choices=NAMES, help="仅供 --validate，离线只读取指定机号的底座档案")
    parser.add_argument("--session-file", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--expected-profile", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if (args.pilot is not None or args.mode == "leader") != (args.run is not None):
        parser.error("Only --pilot UAV and --leader require a run ID")
    if args.local and args.mode != "validate":
        parser.error("--local is only for offline --validate")
    if args.session_file and not args.check_pair:
        parser.error("Unexpected session file")
    if args.mode is None and not (args.controller or args.peripherals or args.check or args.check_pair or args.pilot):
        args.mode = "start"
    return args


def start_controller(site, name, master):
    import rospy
    from dual_mission.network import ensure_unused
    from dual_mission.preflight import check_idle, check_fcu

    ensure_unused(master, "/uav_ctrl_node")
    check_fcu(master, site, name)
    rospy.init_node("dual_controller_check", anonymous=True)
    check_idle(controller_only=True, ground_zs=(0., site.target_ground_z))
    rospy.signal_shutdown("Ground checks complete")
    os.execvp("bash", ["bash", "scripts/physical_controller.sh", str(site.control_file(name))])


def main():
    args = parse()
    if args.folder is None:
        args.folder = physical_folder()
    if args.mode != "init":
        print("[physical] 场地档案", args.folder.resolve())
        if not (args.folder/"team.yaml").is_file():
            raise ValueError("找不到 %s，请先运行 bash init_local_config.sh 或指定完整场地目录" %
                             (args.folder/"team.yaml"))
    if args.mode not in ("init", "validate"):
        requested = args.controller or args.peripherals or args.check or args.check_pair or args.pilot
        if args.mode == "leader":
            requested = "uav1"
        name = configure(args.folder, requested, pilot=bool(args.pilot), pair=bool(args.check_pair))
        if args.mode == "network":
            return 0
    from dual_mission.site import create_site, load_site
    from precision_mission.guard import touchdown_speeds
    if args.mode == "init":
        create_site(args.folder)
        print("已生成未验收的实机配置，请补齐两机参数、底座档案和相机标定。", args.folder)
        return 0
    if args.mode == "validate":
        name = args.local or validation_vehicle(args.folder)
    site = load_site(args.folder, name)
    for aircraft, route in site.routes.items():
        camera = route.vehicle.get("camera")
        if camera:
            print("[camera] %s %s  %s + %s  id=%s" % (aircraft, camera["calibration_file"],
                  camera["image_topic"], camera["info_topic"], camera["digest"]))
        if aircraft in site.connections:
            link = site.connections[aircraft]
            servo = route.vehicle.get("servo")
            device = "servo=%s channel=%d" % (servo["port"], servo["channel"]) if servo else "servo=off"
            print("[base] %s fcu=%s system=%d %s control=%s" %
                  (aircraft, link["fcu_url"], link["target_system_id"], device, site.control_file(aircraft)))
    print("[physical] profile=%s verified=%s" % (site.digest, site.cfg["physical_verified"]))
    returning = site.cfg["return_after_delivery"]
    if args.mode in ("validate", "start", "prepare") or args.pilot:
        print("[physical] vision_enabled=" + ("true  视觉识别降落" if site.cfg["vision_enabled"] else
                                               "false  使用配置坐标和板面高度，跳过相机及识别"))
        print("[physical] drop.enabled=" + ("true  启用舵机投放" if site.cfg["drop_enabled"] else
                                            "false  跳过舵机串口、初始化与投放"))
        print("[physical] return_after_delivery=" + ("true  目标点地面流程完成后自动解锁返航" if returning else
                                                       "false  在目标点结束，不再起飞"))
    if args.mode in ("validate", "start", "prepare"):
        arrival = site.cfg["waypoint_arrival"]
        print("[physical] Dual 三维距离和合速度 " + "  ".join(
            "%s %.3f m / %.3f m/s" % (kind, arrival[kind]["distance_m"], arrival[kind]["speed_mps"])
            for kind in ("takeoff", "transit", "transit_hold", "approach")))
        for aircraft, control in site.controls.items():
            print("[base] %s 到点配置 " % aircraft + " ".join(
                "%s=%s" % (key, control.get(key, "默认"))
                for key in ("threshold_distance", "settle_speed", "yaw_threshold_deg", "hold_time")))
            print("[base] %s OFFBOARD 末段缓降 %.2f m/s，近地竖向停稳后下降指令 %.2f m/s，"
                  "确认落地后普通锁桨" % (aircraft, *touchdown_speeds(control)))
        print("[physical] 板面 map Z 起点 %.3f m，target %.3f m，投放点落稳时预计机体 map Z %.3f m" %
              (site.landing["pad_z_m"], site.landing["target_pad_z_m"], site.target_ground_z))
    if args.expected_profile and (name is None or args.expected_profile != site.fingerprint(name)):
        raise RuntimeError("启动期间配置发生变化，请重新检查两机参数")
    if args.mode == "validate":
        limits = site.cfg["manual_takeoff"]
        print("[physical] MANUAL_OUT 生效上限  XY %.2f m  map Z %.2f m  合速度 %.2f m/s" %
              (limits["max_xy_m"], limits["max_z_m"], limits["max_speed_mps"]))
        if name:
            print("[physical] 仅核对本机底座。对机围栏和末段间距将在两机联检时核对。")
        print("离线任务配置检查通过。未连接 ROS，未核实设备或授权飞行。")
        return 0
    if args.mode in ("status", "cleanup"):
        from dual_mission.recovery import recover
        return recover(site, name, inspect_only=args.mode == "status")
    if returning and (args.mode == "start" or args.pilot):
        trigger = "投放" if site.cfg["drop_enabled"] else "两机落地锁桨"
        print("[physical] 首次起飞由飞手确认。目标点地面流程完成并通过双机检查后会自动解锁返航，"
              "请保持目标区无人。返航首点高度 %.2f m，%s后最短等待 %.2f s。" %
              (site.routes[name].target[2], trigger, site.cfg["relaunch_delay_s"]), flush=True)
    if args.mode in ("start", "prepare"):
        from dual_mission.deployment import deploy
        return deploy(site, name, prepare=args.mode == "prepare")
    return component(args, site, name)


def component(args, site, name):
    import rospy
    from dual_mission.coordinator import coordinate
    from dual_mission.manual import fly_physical
    from dual_mission.msg import Step
    from dual_mission.network import check_pair, ensure_unused, local_master, share_publisher
    from dual_mission.preflight import check_idle, check_platform

    if args.pilot or args.mode == "leader":
        run_id = site.authorize(args.run)
    if args.session_file:
        site.require_verified()
    master = local_master(site, name)
    if args.controller:
        start_controller(site, name, master)
    if args.peripherals:
        if not (site.cfg["vision_enabled"] or site.cfg["drop_enabled"]):
            print("[physical] 视觉和投放均已关闭，无需启动外设。")
            return 0
        check_platform(site, name, peripherals=False)
        rospy.init_node("dual_peripheral_check", anonymous=True)
        check_idle(controller_only=True)
        rospy.signal_shutdown("Peripheral ground checks complete")
        os.execvp("rosrun", ["rosrun", "precision_bringup", "peripherals.py", "--physical",
                             *site.peripheral_args(name)])
    if args.check:
        rospy.init_node("dual_readonly_check", anonymous=True)
        check_platform(site, name)
        check_idle(vision_enabled=site.cfg["vision_enabled"])
        print("[physical] %s 本机只读检查通过，未发送控制指令。" % name)
        return 0
    role = "leader" if args.mode == "leader" or args.check_pair == "uav1" else name
    caller = "/leader" if role == "leader" else "/"+name+"/pilot"
    folder = Path("logs")/("physical_"+role)
    folder.mkdir(exist_ok=True)
    with (folder/"active.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        ensure_unused(master, caller)
        if args.check_pair == "uav1":
            ensure_unused(master, "/uav1/pilot")
        check_platform(site, name)
        rospy.init_node(caller.split("/")[-1], argv=[sys.argv[0]])
        if rospy.get_name() != caller:
            raise RuntimeError("Unexpected pilot/leader namespace")
        check_idle(vision_enabled=site.cfg["vision_enabled"])
        if args.check_pair:
            timeout = site.cfg["startup_timeout_s"] if args.expected_profile else 45.
            token = check_pair(site, timeout, negotiate=bool(args.session_file))
            check_idle(vision_enabled=site.cfg["vision_enabled"])
            if args.session_file:
                site.authorize(token)
                with args.session_file.open("x") as fp:
                    fp.write(token)
            return 0
        run = folder/run_id
        run.mkdir(exist_ok=False)
        print("[physical]", role, run)
        if args.pilot:
            return fly_physical(name, run, site)
        pub = rospy.Publisher("/dual/step", Step, queue_size=1, tcp_nodelay=True)
        with share_publisher(site, pub):
            return coordinate(run, site.cfg, site.routes, pub, landing_radius=site.landing["max_radius_m"])


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (Exception, KeyboardInterrupt) as exc:
        print("[physical] 停止。", str(exc) or repr(exc), file=sys.stderr)
        sys.exit(1)
