"""ROS test doubles in a private network. No device access or arming/service clients."""
import math
import os
from pathlib import Path
import runpy
import socket
import sys
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, PositionTarget, State, SysStatus
from mavros_msgs.srv import (CommandBool, CommandBoolResponse, CommandTOL, CommandTOLResponse,
                             SetMode, SetModeResponse)
from nav_msgs.msg import Odometry
import rospy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32, Int32MultiArray, String

from dual_mission.msg import Progress
from dual_mission.site import load_site
from precision_mission.geometry import Pose
from uav_cam.configuration import read_intrinsics

ROOT = Path("/tmp/dual_bench")


def publisher(topic, kind):
    return rospy.Publisher("/"+topic, kind, queue_size=1)


def fcu(name):
    from bench_profile import TARGET_REST_Z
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
    rest_z = 0.
    free_yaw_observed = False
    health_pub = publisher("mavros/sys_status", SysStatus)
    battery, prearm = 1 << 25, 1 << 28
    health = SysStatus(sensors_present=battery, sensors_enabled=battery, sensors_health=battery | prearm)
    health_time, awaiting_armed, rise_started = 0., None, None
    handover_fault = (ROOT/"handover-fault").exists()
    reject_arm = (ROOT/"arm-reject").exists() and name == "uav2"
    ground_withdrawn = False
    drift_stages = ("OUT_2", "BACK_2") if name == "uav1" else ()
    drifting = False

    def progress(msg):
        nonlocal ground_withdrawn
        if msg.stage in drift_stages and msg.ready and msg.pose_valid:
            print("transit", msg.stage, msg.local_position.y, flush=True)
        if handover_fault and name == "uav2" and msg.stage == "OFFBOARD_BACK" and msg.ready:
            ground_withdrawn = True

    if drift_stages or handover_fault:
        rospy.Subscriber("/"+name+"/progress", Progress, progress)

    def command(msg):
        nonlocal target, free_yaw_observed
        if msg.type_mask & PositionTarget.IGNORE_PZ:
            if not (msg.type_mask & PositionTarget.IGNORE_YAW and
                    not (msg.type_mask & (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY |
                                          PositionTarget.IGNORE_VZ | PositionTarget.IGNORE_YAW_RATE))
                    and not msg.velocity.x and not msg.velocity.y and not msg.yaw_rate
                    and -.40 <= msg.velocity.z < 0.):
                print("invalid touchdown output", flush=True)
            if target is None or not (target.type_mask & PositionTarget.IGNORE_PZ):
                q = pose.pose.orientation
                print("offboard descent", p.x, p.y, p.z, math.degrees(2*math.atan2(q.z, q.w)), flush=True)
        elif msg.type_mask & PositionTarget.IGNORE_YAW:
            if (msg.type_mask & (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ)
                    or msg.velocity.x or msg.velocity.y or msg.velocity.z or msg.yaw_rate):
                print("invalid free-yaw output", flush=True)
            if not free_yaw_observed:
                free_yaw_observed = True
                print("free yaw at", msg.position.z, flush=True)
        target = msg

    def phase(msg):
        nonlocal arm_time, free_yaw_observed, rest_z, drifting
        drifting = msg.data in drift_stages
        print("phase", msg.data, flush=True)
        if msg.data in ("ACQUIRE_TARGET", "ACQUIRE"):
            free_yaw_observed = False
            rest_z = TARGET_REST_Z if msg.data == "ACQUIRE_TARGET" else 0.
        if msg.data == "MANUAL_OUT":
            # Only the first launch has a mock pilot. The second requires real ROS service calls.
            arm_time = time.monotonic() + (.35 if name == "uav1" else 1.05)
        if msg.data == "REPLACE_CONTROLLER":
            (ROOT/name/"replace").touch()

    def switch_mode(request):
        print("mode request", request.custom_mode, time.time(), flush=True)
        if not (ROOT/name/"replace").exists() or state.armed or request.custom_mode != "OFFBOARD":
            return SetModeResponse(mode_sent=False)
        state.mode = "OFFBOARD"
        if handover_fault and name == "uav1":
            health.sensors_health = battery  # Hold the peer while uav2 loses ground confirmation.
        return SetModeResponse(mode_sent=True)

    def arm(request):
        nonlocal awaiting_armed
        if not request.value:
            print("lock request", p.z, flush=True)
            if (not state.armed or state.mode != "OFFBOARD" or ground.landed_state != 1
                    or p.z != rest_z or speed.twist.linear.z != 0.):
                print("invalid lock request", flush=True)
                return CommandBoolResponse(success=False, result=2)
            state.armed, state.mode = False, "POSCTL"
            print("touchdown z", p.z, flush=True)
            return CommandBoolResponse(success=True, result=0)
        print("arm request", request.value, time.time(), flush=True)
        if reject_arm:
            time.sleep(.18)  # The other FCU has already confirmed by the time this one rejects.
        if (reject_arm or not request.value or awaiting_armed or state.armed or state.mode != "OFFBOARD"
                or not (ROOT/name/"replace").exists() or ground.landed_state != 1):
            return CommandBoolResponse(success=False, result=2)
        # A positive service response precedes actual FCU state and controller readiness.
        awaiting_armed = time.monotonic() + (.22 if name == "uav2" else .04)
        return CommandBoolResponse(success=True, result=0)

    def land(_request):
        q = pose.pose.orientation
        print("land request", p.x, p.y, p.z, math.degrees(2*math.atan2(q.z, q.w)), flush=True)
        state.mode = "AUTO.LAND"
        return CommandTOLResponse(success=True, result=0)

    rospy.Service("/mavros/cmd/land", CommandTOL, land)
    rospy.Service("/mavros/set_mode", SetMode, switch_mode)
    rospy.Service("/mavros/cmd/arming", CommandBool, arm)
    rospy.Subscriber("/uav_ctrl/cmd_pose", PoseStamped,
                     lambda m: print("goal", m.pose.position.x, m.pose.position.y,
                                     m.pose.position.z, time.time(), flush=True))
    rospy.Subscriber("/mavros/setpoint_raw/local", PositionTarget, command)
    rospy.Subscriber("/precision/phase", String, phase)
    rate = rospy.Rate(40)
    while not rospy.is_shutdown():
        if arm_time is not None and time.monotonic() >= arm_time:
            arm_time = None
            state.mode, state.armed = "OFFBOARD", True
            print("mock operator ready", time.time(), flush=True)
        if awaiting_armed and time.monotonic() >= awaiting_armed:
            awaiting_armed, state.armed = None, True
            rise_started = time.monotonic()
            print("arm confirmed", time.time(), flush=True)
        speed.twist.linear.y = speed.twist.linear.z = 0.
        if state.mode == "AUTO.LAND":
            p.z = max(rest_z, p.z-.0125)
            if p.z == rest_z:
                print("touchdown z", p.z, flush=True)
                state.armed, state.mode = False, "POSCTL"
        elif state.armed and target:
            if target.type_mask & PositionTarget.IGNORE_PX:
                p.x += target.velocity.x/40
                p.y += target.velocity.y/40
                p.z += target.velocity.z/40
            elif target.type_mask & PositionTarget.IGNORE_PZ:
                p.x, p.y = target.position.x, target.position.y
                old_z = p.z
                p.z = max(rest_z, old_z+target.velocity.z/40)
                speed.twist.linear.z = (p.z-old_z)*40
            else:
                p.x, p.y, p.z = target.position.x, target.position.y, target.position.z
                if drifting:
                    # A lateral tracking error outside the old 9 cm limit, crossing
                    # the new 15 cm entry band without exceeding the Base speed limit.
                    angle = 4.5*time.monotonic()
                    p.y += .15 + .024*math.sin(angle)
                    speed.twist.linear.y = .108*math.cos(angle)
                if not target.type_mask & PositionTarget.IGNORE_YAW:
                    pose.pose.orientation.z = math.sin(target.yaw/2.)
                    pose.pose.orientation.w = math.cos(target.yaw/2.)
        if rise_started is not None and time.monotonic()-rise_started < .32:
            # Reproduce the field handover: air and >0.15 m/s before both HOVER reports.
            p.z = rest_z + .03 + .22*(time.monotonic()-rise_started)
            speed.twist.linear.z = .22
        on_floor = p.z < rest_z+.01
        if state.armed and target and target.type_mask & PositionTarget.IGNORE_PZ:
            # Model PX4 versions requiring commanded descent even after the gear has stopped.
            on_floor = p.z == rest_z and target.velocity.z < -.275
        ground.landed_state = 1 if on_floor and not ground_withdrawn else 2
        stamp = rospy.Time.now()
        if time.monotonic() >= health_time:
            health.header.stamp = stamp
            health_pub.publish(health)
            health_time = time.monotonic()+1.
        for pub, msg in channels:
            msg.header.stamp = stamp
            pub.publish(msg)
        rate.sleep()


def camera(name):
    """Publish actual raw/CameraInfo pairs on non-default topics in the sealed bench."""
    from bench_profile import bench_pads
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
    cameras = [Projector(dict(vehicle, simulation=pad), {"landing": pad},
                         "src/precision_vision/data/aruco.png")
               for pad in bench_pads(name, site.routes[name])]
    count, sampling = 0, False

    def phase(msg):
        nonlocal sampling
        sampling = msg.data in ("COARSE", "FINE_SAMPLE")

    def send(pose):
        nonlocal count
        count += 1
        if count % 2:
            return
        # Every other image is blank even during acquisition. All post-lock
        # frames are blank. The camera clock sits between adjacent 40 Hz poses.
        sample = Pose.from_msg(pose)
        camera = min(cameras, key=lambda c: math.dist(c.world.mean(axis=0), sample.xyz))
        data = camera.render(sample) if sampling and count % 4 == 0 else camera.blank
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
