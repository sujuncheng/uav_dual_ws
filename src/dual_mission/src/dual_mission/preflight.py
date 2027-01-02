"""Physical graph identity and a read-only field check. No control publishers."""
import math
from pathlib import Path
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, State, SysStatus
import rospy
from std_msgs.msg import Bool, String

from precision_mission.guard import check_reference_input, verify_graph
from .network import local_master
from .site import check_controller


def check_fcu(master, site, name):
    unit = site.connections[name]
    if (master.getParam("/mavros/fcu_url") != unit["fcu_url"] or
            master.getParam("/mavros/target_system_id") != unit["target_system_id"]):
        raise RuntimeError("FCU link or system ID mismatch on "+name)


def check_platform(site, name, peripherals=True, owner=None):
    master = local_master(site, name)
    pubs, subs, services = [dict(part) for part in master.getSystemState()]
    check_fcu(master, site, name)
    params = master.getParam("/uav_ctrl_node")
    check_controller(params)
    check_reference_input(subs)
    if (params.get("sim_auto_start") is not False or
            any(params.get(k) != v for k, v in site.controls[name].items())):
        raise RuntimeError("Running uav_ctrl settings differ from approved control.yaml")
    sources = {
        "/uav_ctrl_node": ("uav_ctrl/state", "uav_ctrl/ready", "uav_ctrl/localization_status",
                           "mavros/setpoint_raw/local"),
        "/mavros": ("mavros/state", "mavros/extended_state", "mavros/sys_status", "mavros/local_position/pose",
                    "mavros/local_position/velocity_local"),
    }
    if peripherals:
        vehicle = site.routes[name].vehicle
        topics = ()
        drop = site.cfg["drop_enabled"]
        if drop:
            sources["/uav_servo_serial"] = ("uav_servo/ack",)
        if site.cfg["vision_enabled"]:
            cam = vehicle["camera"]
            topics = (cam["image_topic"], cam["info_topic"])
            sources["/precision_vision"] = ("precision/target", "precision/camera_ready")
            sources["/uav_cam_node"] = tuple(t.lstrip("/") for t in topics)
            if (Path(master.getParam("/precision_vision/vehicle_file")).resolve() != site.folder/name/"vehicle.yaml"
                    or master.getParam("/precision_vision/base_vehicle") != cam["base_vehicle"]
                    or master.getParam("/precision_vision/camera_digest") != cam["digest"]
                    or master.getParam("/uav_cam_node") != cam["settings"]):
                raise RuntimeError("Camera profile mismatch on "+name)
        verify_graph("physical", site.master(name), False, params, pubs, owner, drop, topics)
        if drop:
            if subs.get("/uav_servo/command") != ["/uav_servo_serial"]:
                raise RuntimeError("Expected only the local serial servo bridge")
            if master.getParam("/uav_servo_serial") != vehicle["servo"]:
                raise RuntimeError("Servo profile mismatch on "+name)
    for node, topics in sources.items():
        for topic in topics:
            if pubs.get("/"+topic) != [node]:
                raise RuntimeError("Wrong physical publisher on /"+topic)
    if pubs.get("/uav_ctrl/cmd_vel"):
        raise RuntimeError("Unexpected velocity publisher")
    for topic in ("uav_ctrl/cmd_pose", "uav_ctrl/cmd_pose_ref", "uav_ctrl/cmd_touchdown", "uav_ctrl/goal_heartbeat",
                  "precision/enable_vision", "uav_servo/command"):
        active = topic != "uav_servo/command" or site.cfg["drop_enabled"]
        if pubs.get("/"+topic, []) != ([owner] if owner and active else []):
            raise RuntimeError("Unexpected command ownership on /"+topic)
    for service in ("/mavros/set_mode", "/mavros/cmd/arming", "/mavros/cmd/land"):
        if services.get(service) != ["/mavros"]:
            raise RuntimeError("Expected local MAVROS service "+service)
    for service in ("land", "hover", "resume"):
        if services.get("/uav_ctrl/"+service) != ["/uav_ctrl_node"]:
            raise RuntimeError("Missing base controller service "+service)
    return master.lookupNode("/uav_ctrl_node")


def _idle_failure(sample, wall):
    """Distinguish missing evidence from a fresh state that forbids shutdown."""
    if sample is None:
        return "no message"
    expires, valid, msg, stamp_age = sample
    if wall > expires:
        return "no recent update"
    if stamp_age is not None:
        return f"invalid stamp age={stamp_age:.3f}s"
    if valid:
        return None
    if isinstance(msg, State):
        return f"connected={msg.connected} armed={msg.armed} mode={msg.mode}"
    if isinstance(msg, ExtendedState):
        return f"landed_state={msg.landed_state} expected ON_GROUND(1)"
    if isinstance(msg, PoseStamped):
        p = msg.pose.position
        return f"frame={msg.header.frame_id} xyz=({p.x:.4f},{p.y:.4f},{p.z:.4f})m"
    if isinstance(msg, TwistStamped):
        v = msg.twist.linear
        return f"velocity=({v.x:.4f},{v.y:.4f},{v.z:.4f})m/s"
    return f"value={msg.data}"


def idle_channels(controller_only, *, ground_zs=(0.,), vision_enabled=True):
    channels = {
        "/mavros/state": (State, 2.5, lambda m: m.connected and not m.armed),
        "/mavros/extended_state": (ExtendedState, 1.3,
                                   lambda m: m.landed_state == ExtendedState.LANDED_STATE_ON_GROUND),
        "/mavros/local_position/pose": (PoseStamped, .35, lambda m: m.header.frame_id == "map"
                                        and math.hypot(m.pose.position.x, m.pose.position.y) <= .18
                                        and abs(m.pose.position.z) <= .30),
        "/mavros/local_position/velocity_local": (TwistStamped, .35,
                                                  lambda m: sum(v*v for v in (m.twist.linear.x,
                                                                               m.twist.linear.y,
                                                                               m.twist.linear.z)) <= .15**2),
        "/uav_ctrl/state": (String, .5, lambda m: m.data == "WAIT_OFFBOARD"),
        "/uav_ctrl/localization_status": (String, .5, lambda m: m.data == "OK"),
    }
    if controller_only:
        # A handover has one known platform. Shutdown may follow a stop on either one.
        channels = {topic: spec for topic, spec in channels.items() if topic.startswith("/mavros/")}
        channels["/mavros/local_position/pose"] = (
            PoseStamped, .35, lambda m: m.header.frame_id == "map"
            and any(abs(m.pose.position.z-z) <= .30 for z in ground_zs))
    else:
        if vision_enabled:
            channels["/precision/camera_ready"] = (Bool, .5, lambda m: m.data)
        # Check the stream needed for automatic return. PX4's mode-specific
        # PREARM_CHECK is evaluated only after the new OFFBOARD confirmation.
        channels["/mavros/sys_status"] = (SysStatus, 1.3, lambda _: True)
    return channels


def check_idle(timeout=10., controller_only=False, *, ground_zs=(0.,), vision_enabled=True):
    channels = idle_channels(controller_only, ground_zs=ground_zs, vision_enabled=vision_enabled)
    seen = {}

    def observe(msg, topic):
        _, age, valid = channels[topic]
        bad_stamp = None
        if hasattr(msg, "header"):
            stamp = msg.header.stamp.to_sec()
            delta = rospy.get_time()-stamp
            if not (stamp > 0. and -.08 <= delta <= age):
                bad_stamp = delta
        seen[topic] = (time.monotonic()+age, bad_stamp is None and valid(msg), msg, bad_stamp)

    subscriptions = [rospy.Subscriber(topic, v[0], observe, callback_args=topic, queue_size=1)
                     for topic, v in channels.items()]
    try:
        deadline = time.monotonic()+timeout
        while True:
            wall = time.monotonic()
            problems = []
            for topic in channels:
                problem = _idle_failure(seen.get(topic), wall)
                if problem:
                    problems.append(f"{topic} [{problem}]")
            if rospy.is_shutdown() or time.monotonic() >= deadline:
                reason = ", ".join(problems) or "shutdown or timeout"
                raise RuntimeError("Ground readiness not confirmed: "+reason)
            if not problems:
                return
            time.sleep(.05)
    finally:
        for sub in subscriptions:
            sub.unregister()
