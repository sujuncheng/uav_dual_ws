"""Physical graph identity and a read-only field check. No control publishers."""
import math
from pathlib import Path
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, State
import rospy
from std_msgs.msg import Bool, String

from precision_mission.guard import check_reference_input, verify_graph
from .network import local_master
from .site import check_controller


def check_fcu(master, site, name):
    unit = site.team[name]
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
        "/mavros": ("mavros/state", "mavros/extended_state", "mavros/local_position/pose",
                    "mavros/local_position/velocity_local"),
    }
    if peripherals:
        vehicle = site.routes[name].vehicle
        cam, servo = vehicle["camera"], vehicle["servo"]
        topics = (cam["image_topic"], cam["info_topic"])
        sources.update({
            "/precision_vision": ("precision/target", "precision/camera_ready"),
            "/uav_cam_node": tuple(t.lstrip("/") for t in topics),
            "/uav_servo_serial": ("uav_servo/ack",),
        })
        verify_graph("physical", site.master(name), False, params, pubs, owner, True, topics)
        if subs.get("/uav_servo/command") != ["/uav_servo_serial"]:
            raise RuntimeError("Expected only the local serial servo bridge")
        if (Path(master.getParam("/precision_vision/vehicle_file")).resolve() != site.folder/name/"vehicle.yaml"
                or master.getParam("/precision_vision/base_vehicle") != cam["base_vehicle"]
                or master.getParam("/precision_vision/camera_digest") != cam["digest"]
                or master.getParam("/uav_cam_node") != cam["settings"]
                or master.getParam("/uav_servo_serial/port") != servo["port"]
                or master.getParam("/uav_servo_serial/baud") != servo["baud"]):
            raise RuntimeError("Camera or servo profile mismatch on "+name)
    for node, topics in sources.items():
        for topic in topics:
            if pubs.get("/"+topic) != [node]:
                raise RuntimeError("Wrong physical publisher on /"+topic)
    if pubs.get("/uav_ctrl/cmd_vel"):
        raise RuntimeError("Unexpected velocity publisher")
    for topic in ("uav_ctrl/cmd_pose", "uav_ctrl/cmd_pose_ref", "uav_ctrl/goal_heartbeat",
                  "precision/enable_vision", "uav_servo/command"):
        if pubs.get("/"+topic, []) != ([owner] if owner else []):
            raise RuntimeError("Unexpected command ownership on /"+topic)
    for service in ("land", "hover", "resume"):
        if services.get("/uav_ctrl/"+service) != ["/uav_ctrl_node"]:
            raise RuntimeError("Missing base controller service "+service)
    return master.lookupNode("/uav_ctrl_node")


def check_idle(timeout=10., controller_only=False):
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
        "/precision/camera_ready": (Bool, .5, lambda m: m.data),
    }
    if controller_only:
        # Before starting a fresh controller either at the origin or at the delivery location.
        channels = {topic: spec for topic, spec in channels.items() if topic.startswith("/mavros/")}
        channels["/mavros/local_position/pose"] = (
            PoseStamped, .35, lambda m: m.header.frame_id == "map" and abs(m.pose.position.z) <= .30)
    seen = {}

    def observe(msg, topic):
        _, age, valid = channels[topic]
        fresh = not hasattr(msg, "header") or (msg.header.stamp.to_sec() > 0.
                                                and -.08 <= rospy.get_time()-msg.header.stamp.to_sec() <= age)
        seen[topic] = time.monotonic()+age if fresh and valid(msg) else 0.

    subscriptions = [rospy.Subscriber(topic, v[0], observe, callback_args=topic, queue_size=1)
                     for topic, v in channels.items()]
    try:
        deadline = time.monotonic()+timeout
        while True:
            missing = [topic for topic in channels if seen.get(topic, 0.) < time.monotonic()]
            if rospy.is_shutdown() or time.monotonic() >= deadline:
                raise RuntimeError("Missing fresh grounded readiness: "+str(missing))
            if not missing:
                return
            time.sleep(.05)
    finally:
        for sub in subscriptions:
            sub.unregister()
