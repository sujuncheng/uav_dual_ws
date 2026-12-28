"""ROS test doubles in a private network. No device access or arming/service clients."""
import math
import os
from pathlib import Path
import socket
import sys
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, PositionTarget, State
from mavros_msgs.srv import CommandTOL, CommandTOLResponse
from nav_msgs.msg import Odometry
import rospy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Int32, Int32MultiArray, String

from precision_vision.msg import LandingTarget

ROOT = Path("/tmp/dual_bench")


def publisher(topic, kind):
    return rospy.Publisher("/"+topic, kind, queue_size=1)


def fcu(name):
    rospy.set_param("~fcu_url", "/dev/testFCU:921600")
    rospy.set_param("~target_system_id", int(name[-1]))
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

    def command(msg):
        nonlocal target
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
                pose.pose.orientation.z = math.sin(target.yaw/2.)
                pose.pose.orientation.w = math.cos(target.yaw/2.)
        ground.landed_state = 1 if p.z < .01 else 2
        stamp = rospy.Time.now()
        for pub, msg in channels:
            msg.header.stamp = stamp
            pub.publish(msg)
        rate.sleep()


def camera(name):
    rospy.set_param("~device_id", "/dev/testCam")
    rospy.set_param("~frame_id", "camera_optical_frame")
    rospy.set_param("~calibration_file", str(ROOT/name/"camera.yaml"))
    raw = publisher("usb_cam/image_raw", Image)
    info = publisher("usb_cam/camera_info", CameraInfo)
    rospy.spin()
    raw.unregister()
    info.unregister()


def vision(name):
    rospy.set_param("~vehicle_file", str(ROOT/name/"vehicle.yaml"))
    ready = publisher("precision/camera_ready", Bool)
    target = publisher("precision/target", LandingTarget)
    enabled = False

    def enable(msg):
        nonlocal enabled
        enabled = msg.data

    def send(pose):
        ready.publish(True)
        if enabled:
            msg = LandingTarget(detected=True, metric_valid=True, ids=[2], reason="ok")
            msg.header.stamp, msg.header.frame_id = pose.header.stamp, "camera_optical_frame"
            p = pose.pose.position
            msg.center_camera.x, msg.center_camera.y, msg.center_camera.z = p.y, p.x, p.z-.01
            target.publish(msg)

    rospy.Subscriber("/precision/enable_vision", Bool, enable)
    rospy.Subscriber("/mavros/local_position/pose", PoseStamped, send)
    rospy.spin()


def servo(name):
    rospy.set_param("~port", "/dev/testServo")
    rospy.set_param("~baud", 57600)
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
