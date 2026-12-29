"""ROS test doubles in a private network. No device access or arming/service clients."""
import math
import os
from pathlib import Path
import runpy
import socket
import sys
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, PositionTarget, State
from mavros_msgs.srv import CommandTOL, CommandTOLResponse
from nav_msgs.msg import Odometry
import rospy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32, Int32MultiArray, String

from dual_mission.site import load_site
from precision_mission.geometry import Pose
from uav_cam.configuration import read_intrinsics

ROOT = Path("/tmp/dual_bench")


def publisher(topic, kind):
    return rospy.Publisher("/"+topic, kind, queue_size=1)


def fcu(name):
    rospy.set_param("~fcu_url", "/dev/testFCU:921600")
    rospy.set_param("~target_system_id", 20+int(name[-1]))
    state = State(connected=True, armed=False, mode="POSCTL")
    ground = ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND)
    pose, speed = PoseStamped(), TwistStamped()
    pose.header.frame_id = speed.header.frame_id = "map"
    pose.pose.orientation.w = 1.
    p = pose.pose.position
    source, bridge = Odometry(), Odometry()
    source.header.frame_id, source.child_frame_id = "camera_init", "body"
    bridge.header.frame_id, bridge.child_frame_id = "odom", "base_link"
    source.pose.pose = bridge.pose.pose = pose.pose
    channels = [(publisher(topic, type(msg)), msg) for topic, msg in
                (("mavros/state", state), ("mavros/extended_state", ground),
                 ("mavros/local_position/pose", pose), ("mavros/local_position/velocity_local", speed),
                 ("Odometry", source), ("mavros/odometry/out", bridge))]
    target, arm_time = None, None
    free_yaw_observed = False

    def command(msg):
        nonlocal target, free_yaw_observed
        if msg.type_mask & PositionTarget.IGNORE_YAW:
            if (msg.type_mask & (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ)
                    or msg.velocity.x or msg.velocity.y or msg.velocity.z or msg.yaw_rate):
                print("invalid free-yaw output", flush=True)
            if not free_yaw_observed:
                free_yaw_observed = True
                print("free yaw at", msg.position.z, flush=True)
        target = msg

    def phase(msg):
        nonlocal arm_time
        print("phase", msg.data, flush=True)
        if msg.data in ("MANUAL_OUT", "MANUAL_BACK"):
            # Only change the synthetic state. There are no arming or set_mode services in this graph.
            arm_time = time.monotonic() + (.35 if name == "uav1" else 1.05)
        if msg.data == "REPLACE_CONTROLLER":
            (ROOT/name/"replace").touch()

    def land(_request):
        q = pose.pose.orientation
        print("land request", p.x, p.y, p.z, math.degrees(2*math.atan2(q.z, q.w)), flush=True)
        state.mode = "AUTO.LAND"
        return CommandTOLResponse(success=True, result=0)

    rospy.Service("/mavros/cmd/land", CommandTOL, land)
    rospy.Subscriber("/mavros/setpoint_raw/local", PositionTarget, command)
    rospy.Subscriber("/precision/phase", String, phase)
    rate = rospy.Rate(40)
    while not rospy.is_shutdown():
        if arm_time is not None and time.monotonic() >= arm_time:
            arm_time = None
            state.mode, state.armed = "OFFBOARD", True
            print("mock operator ready", time.time(), flush=True)
        if state.mode == "AUTO.LAND":
            p.z = max(0., p.z-.0125)
            if not p.z:
                state.armed, state.mode = False, "POSCTL"
        elif state.armed and target:
            if target.type_mask & PositionTarget.IGNORE_PX:
                p.x += target.velocity.x/40
                p.y += target.velocity.y/40
                p.z += target.velocity.z/40
            else:
                p.x, p.y, p.z = target.position.x, target.position.y, target.position.z
                if not target.type_mask & PositionTarget.IGNORE_YAW:
                    pose.pose.orientation.z = math.sin(target.yaw/2.)
                    pose.pose.orientation.w = math.cos(target.yaw/2.)
        ground.landed_state = 1 if p.z < .01 else 2
        stamp = rospy.Time.now()
        for pub, msg in channels:
            msg.header.stamp = stamp
            pub.publish(msg)
        rate.sleep()


def camera(name):
    """Publish actual raw/CameraInfo pairs on non-default topics in the sealed bench."""
    from projection_fixture import Projector
    site = load_site(ROOT, name)
    vehicle = site.routes[name].vehicle
    cam = vehicle["camera"]
    for key, value in cam["settings"].items():
        rospy.set_param("~"+key, value)
    raw = rospy.Publisher(cam["image_topic"], Image, queue_size=1)
    info = rospy.Publisher(cam["info_topic"], CameraInfo, queue_size=1)
    ci = CameraInfo(**read_intrinsics(cam["calibration_file"]))
    ci.header.frame_id = cam["frame_id"]
    vehicle["simulation"] = dict(pad_xy_m=[.14 if name == "uav1" else -.14, -.06], pad_yaw_deg=12.)
    camera = Projector(vehicle, {"landing": site.landing}, "src/precision_vision/data/aruco.png")
    count, sampling = 0, False

    def phase(msg):
        nonlocal sampling
        sampling = msg.data == "ACQUIRE"

    def send(pose):
        nonlocal count
        count += 1
        if count % 2:
            return
        # Every other image is blank even during acquisition. All post-lock
        # frames are blank. The camera clock sits between adjacent 40 Hz poses.
        data = camera.render(Pose.from_msg(pose)) if sampling and count % 4 == 0 else camera.blank
        ci.header.stamp = pose.header.stamp + rospy.Duration.from_sec(.010)
        info.publish(ci)
        raw.publish(Image(header=ci.header, width=ci.width, height=ci.height,
                          encoding="mono8", step=ci.width, data=data.tobytes()))

    rospy.Subscriber("/precision/phase", String, phase)
    rospy.Subscriber("/mavros/local_position/pose", PoseStamped, send, queue_size=2)
    rospy.spin()


def vision(name):
    # Exercise the production detector, configuration and time synchronizer.
    rospy.set_param("~vehicle_file", str(ROOT/name/"vehicle.yaml"))
    rospy.set_param("~base_vehicle", str(ROOT/name/"lio"))
    module = runpy.run_path("src/precision_vision/scripts/vision_node.py")
    module["cv2"].setNumThreads(1)
    module["Vision"]().run()


def servo(name):
    from uav_servo.configuration import load_servo_config
    for key, value in load_servo_config(ROOT/name/"lio").items():
        rospy.set_param("~"+key, value)
    ack = publisher("uav_servo/ack", Int32)
    angles = []

    def receive(msg):
        angles.append(tuple(msg.data[1:]))
        print("servo", angles[-1], flush=True)
        ack.publish(msg.data[0])

    rospy.Subscriber("/uav_servo/command", Int32MultiArray, receive)
    rospy.spin()


if __name__ == "__main__":
    vehicle, node = sys.argv[1:3]
    ip = {"uav1": "192.0.2.11", "uav2": "192.0.2.12"}[vehicle]
    if (os.environ.get("ROS_MASTER_URI") != "http://"+ip+":11311" or os.environ.get("ROS_IP") != ip
            or {item[1] for item in socket.if_nameindex()} != {"lo", "dual"+vehicle[-1]}
            or Path("/proc/self/uid_map").read_text().split()[2:] != ["1"] or not ROOT.is_dir()):
        raise SystemExit("Only run inside tests/run_physical_mock.sh")
    rospy.init_node(node)
    {"mavros": fcu, "precision_vision": vision, "uav_cam_node": camera,
     "uav_servo_serial": servo}[node](vehicle)
