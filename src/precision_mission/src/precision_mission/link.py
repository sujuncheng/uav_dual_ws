"""Nonblocking ROS callbacks, fresh telemetry and the uav_ctrl owner protocol."""
from collections import deque
import math
import secrets
import threading
import time

import rosgraph
import rospy
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from mavros_msgs.msg import State
from std_msgs.msg import Bool, Int32, Int32MultiArray, String, Time
from std_srvs.srv import Trigger

from precision_vision.msg import LandingTarget
from .config import servo_angles
from .geometry import Pose, pose_jump
from .guard import check_reference_input, verify_graph


class StopMission(RuntimeError):
    pass


def now():
    return rospy.Time.now().to_sec()


def rpc(name, timeout=1.5, allowed=None, *, maintain=None, pending=None, on_dispatch=None):
    """Bound lookup and dispatch together. Only lookup may run alongside control updates."""
    service = "/uav_ctrl/" + name
    end = time.monotonic() + timeout
    cancelled = threading.Event()

    def check_time():
        if cancelled.is_set() or rospy.is_shutdown() or time.monotonic() >= end:
            raise StopMission("%s timed out or interrupted, check controller" % service)

    def run(action, tick):
        done = threading.Event()
        result, errors = [], []

        def worker():
            try:
                check_time()
                result.append(action())
            except Exception as exc:
                errors.append(exc)
            finally:
                done.set()

        threading.Thread(target=worker, daemon=True).start()
        try:
            while not done.wait(.025):
                check_time()
                if tick:
                    tick()
            check_time()
        except BaseException:
            cancelled.set()
            raise
        if errors:
            raise StopMission("%s: %s" % (service, errors[0])) from errors[0]
        return result[0]

    # A delayed lookup can never dispatch by itself, even after the caller aborts.
    run(lambda: rospy.wait_for_service(service, timeout=timeout), maintain)
    proxy = rospy.ServiceProxy(service, Trigger)
    if maintain:
        while True:
            check_time()
            if maintain():
                break
            time.sleep(.025)

    def send():
        if allowed is not None and not allowed():
            raise StopMission("Authorization withdrawn before " + service)
        check_time()
        if on_dispatch:
            on_dispatch()
        return proxy()

    # Never send another reference or retry a request of uncertain outcome.
    reply = run(send, pending)
    if not reply.success:
        raise StopMission("%s rejected: %s" % (service, reply.message))


class Link:
    def __init__(self, env, servo, *, vision_enabled=True):
        self.env = env
        self.vision_enabled = vision_enabled
        self.servo = servo
        self.data = {}
        self.poses = deque(maxlen=160)
        self.targets = deque(maxlen=64)
        self._pose_lock = threading.Lock()
        self.goal = None
        self.previous = rospy.Time()
        self.last_beat = 0.
        self.phase_name = None
        self.servo_id = 0
        self.awaiting_id = None
        self.ack = threading.Event()
        self.inputs = []
        controller = self.verify()
        self.fence = controller["geofence"]
        self.ref_ttl = min(.30, controller["pose_timeout"])
        self.max_lead = controller["max_carrot_dist"]
        self.approach_limits = self.approach_error = self.last_reference = None
        self.ref_owned = False
        for name, kind in (("ready", Bool), ("state", String), ("arrived", Bool),
                           ("accepted_stamp", Time), ("reached_stamp", Time),
                           ("cancelled_stamp", Time), ("rejected_stamp", Time)):
            self.subscribe("/uav_ctrl/" + name, kind, lambda m, key=name: self.save(key, m.data))
        self.subscribe("/mavros/local_position/pose", PoseStamped, self._pose)
        self.subscribe("/mavros/local_position/velocity_local", TwistStamped, self._speed)
        self.subscribe("/mavros/state", State, lambda msg: self.save("fcu", msg))
        if self.vision_enabled:
            self.subscribe("/precision/camera_ready", Bool, lambda msg: self.save("camera", msg.data))
            self.subscribe("/precision/target", LandingTarget, self._target)
        self.pose_pub = rospy.Publisher("/uav_ctrl/cmd_pose", PoseStamped, queue_size=1)
        self.heartbeat = rospy.Publisher("/uav_ctrl/goal_heartbeat", Time, queue_size=1)
        self.references = rospy.Publisher("/uav_ctrl/cmd_pose_ref", PoseStamped, queue_size=1)
        self.touchdowns = rospy.Publisher("/uav_ctrl/cmd_touchdown", PoseStamped, queue_size=1)
        self.enable = rospy.Publisher("/precision/enable_vision", Bool, queue_size=1, latch=True)
        self.phase_pub = rospy.Publisher("/precision/phase", String, queue_size=5, latch=True)
        self.pad_pub = rospy.Publisher("/precision/pad_map", PointStamped, queue_size=1, latch=True)
        self.enable.publish(False)
        if servo:
            self.servo_pub = rospy.Publisher("/uav_servo/command", Int32MultiArray, queue_size=1)
            self.ack_sub = self.subscribe("/uav_servo/ack", Int32, self._ack)

    def verify(self):
        pubs, subs, _ = rosgraph.Master(rospy.get_name()).getSystemState()
        check_reference_input(dict(subs))
        config = rospy.get_param("/uav_ctrl_node")
        verify_graph(self.env, rosgraph.get_master_uri(), rospy.get_param("/use_sim_time", False),
                     config, dict(pubs), rospy.get_name(), bool(self.servo))
        return config

    def subscribe(self, topic, kind, callback):
        sub = rospy.Subscriber(topic, kind, callback, queue_size=5, tcp_nodelay=True)
        self.inputs.append(sub)
        return sub

    def save(self, key, value):
        if key == "state":
            with self._pose_lock:
                if self.last_reference is not None:
                    if value == "POSE_REF" and not self.approach_error:
                        self.ref_owned = True
                    elif self.ref_owned:
                        # Do not miss a brief watchdog fallback between two mission ticks.
                        self.ref_owned = False
                        self.approach_error = "Lost POSE_REF: " + value
                self.data[key] = (time.monotonic(), value)
            return
        self.data[key] = (time.monotonic(), value)

    def get(self, key, age=0.5):
        when, value = self.data.get(key, (-float("inf"), None))
        return value if time.monotonic() - when <= age else None

    @property
    def state(self):
        return self.get("state")

    def phase(self, value):
        if self.phase_name != value:
            self.phase_name = value
            self.phase_pub.publish(value)
            rospy.loginfo("[precision] %s", value)

    def _pose(self, msg):
        try:
            pose = Pose.from_msg(msg)
        except ValueError:
            return
        with self._pose_lock:
            if (not self.poses or pose.stamp > self.poses[-1].stamp) and -0.08 <= now()-pose.stamp <= 0.35:
                if self.approach_limits and self.poses:
                    previous = self.poses[-1]
                    if pose.stamp-previous.stamp > .35 or pose_jump(previous, pose, self.approach_limits):
                        self.approach_error = "Discontinuous local pose during pad approach"
                self.poses.append(pose)
                self.save("pose", pose)

    def _target(self, msg):
        with self._pose_lock:
            self.targets.append((time.monotonic(), msg))

    def observations(self, after, max_age):
        """Hold a recent image until the FCU has supplied the other interpolation endpoint."""
        batch = []
        with self._pose_lock:
            wall, ros = time.monotonic(), now()
            while self.targets and self.poses:
                received, msg = self.targets[0]
                stamp = msg.header.stamp.to_sec()
                if (stamp <= after or wall - received > max_age
                        or not -.03 <= ros - stamp <= max_age):
                    self.targets.popleft()
                    continue
                if stamp > self.poses[-1].stamp:
                    break
                batch.append(self.targets.popleft()[1])
            return batch, list(self.poses) if batch else []

    def _speed(self, msg):
        v = msg.twist.linear
        speed = math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z)
        stamp = msg.header.stamp.to_sec()
        previous = self.get("speed")
        if (math.isfinite(speed) and stamp > 0 and -0.08 <= now()-stamp <= 0.35
                and (not previous or stamp > previous[0])):
            self.save("speed", (stamp, speed))

    def telemetry(self):
        p, v = self.get("pose", 0.35), self.get("speed", 0.35)
        t = now()
        if p is None or v is None or not (-0.08 <= t-p.stamp <= 0.35 and -0.08 <= t-v[0] <= 0.35):
            raise StopMission("Stale pose or velocity")
        return p, v[1]

    def connected(self, *, require_camera=True):
        pubs = [self.pose_pub, self.references, self.touchdowns, self.heartbeat]
        if self.vision_enabled:
            pubs.append(self.enable)
        else:
            require_camera = False
        if self.servo:
            pubs.append(self.servo_pub)
        return ((not require_camera or self.get("camera") is True)
                and all(p.get_num_connections() for p in pubs)
                and all(s.get_num_connections() for s in self.inputs))

    def fcu_state(self):
        fcu = self.get("fcu", 2.5)
        if (not fcu or not fcu.connected or not fcu.header.stamp or
                not -.08 <= now()-fcu.header.stamp.to_sec() <= 2.5):
            raise StopMission("Stale or disconnected flight controller")
        return fcu

    def flight_guard(self):
        """Keep authority and navigation checks active even during a deliberate PAUSED state."""
        if self.approach_limits is not None:
            self.check_approach()
        fcu = self.fcu_state()
        if rospy.is_shutdown() or not fcu.armed or fcu.mode != "OFFBOARD":
            raise StopMission("Missing armed OFFBOARD authority")
        return self.telemetry()

    def check(self, allowed):
        nav = self.flight_guard()
        if self.state not in allowed or self.get("ready") is not True:
            raise StopMission("Controller unavailable or interrupted (%s)" % self.state)
        if self.goal is not None:
            if self.goal in (self.get("rejected_stamp"), self.get("cancelled_stamp")):
                raise StopMission("Active goal rejected or cancelled")
            t = time.monotonic()
            if t - self.last_beat >= 0.07:
                self.heartbeat.publish(Time(data=self.goal))
                self.last_beat = t
        return nav

    def owns_pose(self):
        return (self.state == "POSE_CTRL" and self.goal is not None
                and self.goal == self.get("accepted_stamp"))

    def stable(self):
        return (self.owns_pose() and self.goal == self.get("reached_stamp")
                and self.get("arrived") is True)

    def send_goal(self, waypoint):
        stamp = rospy.Time.now()
        if stamp <= self.previous:
            raise StopMission("Non-advancing goal clock")
        self.goal = self.previous = stamp
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = stamp, "map"
        pos = msg.pose.position
        pos.x, pos.y, pos.z, yaw = waypoint
        half = math.radians(yaw) / 2.
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(half), math.cos(half)
        self.pose_pub.publish(msg)
        rospy.loginfo("map goal %.3f %.3f %.3f yaw %.1f", *waypoint)

    def confirmed_since(self, state, ready, since):
        return (self.state == state and self.get("ready") is ready and
                min(self.data["state"][0], self.data["ready"][0]) >= since)

    def begin_approach(self, limits):
        with self._pose_lock:
            self.check_approach()
            self.approach_limits = limits

    def end_approach(self):
        # The mission now monitors the POSE_REF -> TOUCHDOWN -> LANDED transition.
        with self._pose_lock:
            self.approach_limits = self.last_reference = self.approach_error = None
            self.ref_owned = False

    def check_approach(self):
        if self.approach_error:
            raise StopMission(self.approach_error)
        if self.last_reference is not None:
            stamp, wall = self.last_reference
            if not (0. <= now()-stamp < self.ref_ttl and time.monotonic()-wall < self.ref_ttl):
                self.approach_error = "Position reference stream interrupted"
                raise StopMission(self.approach_error)

    def navigation_fresh(self):
        pose, speed = self.get("pose", .25), self.get("speed", .25)
        t = now()
        return (pose is not None and speed is not None and
                -.08 <= t-pose.stamp <= .25 and -.08 <= t-speed[0] <= .25)

    def _publish_reference(self, msg):
        self.references.publish(msg)

    def check_position(self, xyz):
        if not all(math.isfinite(v) and self.fence[axis+"_min"] <= v <= self.fence[axis+"_max"]
                   for axis, v in zip("xyz", xyz)):
            raise StopMission("Position reference outside geofence")

    def send_reference(self, reference, pose):
        x, y, z, yaw = reference
        self.check_position((x, y, z))
        if (math.dist(pose.xyz, (x, y, z)) > self.max_lead or
                (yaw is not None and not math.isfinite(yaw))):
            raise StopMission("Position reference out of bounds")
        msg = PoseStamped()
        msg.header.frame_id = "map"
        pos = msg.pose.position
        pos.x, pos.y, pos.z = x, y, z
        if yaw is not None:
            half = math.radians(yaw) / 2.
            msg.pose.orientation.z, msg.pose.orientation.w = math.sin(half), math.cos(half)
        # All four quaternion components stay zero when releasing heading.
        with self._pose_lock:
            self.check_approach()
            if (self.approach_limits is None or self.goal is not None or
                    self.state != ("POSE_REF" if self.ref_owned else "HOVER") or
                    self.get("ready") is not True or not self.references.get_num_connections()):
                raise StopMission("Position reference channel unavailable")
            stamp = rospy.Time.now()
            if stamp < self.previous:
                raise StopMission("Position reference clock went backwards")
            if stamp == self.previous:
                return
            self.previous = msg.header.stamp = stamp
            self.last_reference = (stamp.to_sec(), time.monotonic())
            self._publish_reference(msg)

    def send_touchdown(self, goal):
        """Lease the terminal descent at a fixed map XY and surveyed resting airframe Z."""
        self.check_position(goal)
        if not self.touchdowns.get_num_connections():
            raise StopMission("OFFBOARD touchdown channel unavailable")
        stamp = rospy.Time.now()
        if stamp < self.previous:
            raise StopMission("Touchdown clock went backwards")
        if stamp == self.previous:
            return
        msg = PoseStamped()
        self.previous = msg.header.stamp = stamp
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = goal
        # Zero quaternion keeps the existing zero yaw-rate convention.
        self.touchdowns.publish(msg)

    def _ack(self, msg):
        if msg.data == self.awaiting_id:
            self.ack.set()

    def write_servo(self, opened, check, pending_check=None):
        if not self.servo:
            raise StopMission("Servo commands disabled for this mission")
        if not self.servo_pub.get_num_connections() or not self.ack_sub.get_num_connections():
            raise StopMission("Servo bridge unavailable")
        angles = servo_angles(self.servo, opened)
        new_id = secrets.randbelow(2147483647) + 1
        if new_id == self.servo_id:
            new_id = new_id % 2147483647 + 1
        self.servo_id = new_id
        self.ack.clear()
        self.awaiting_id = new_id
        try:
            check()
            self.servo_pub.publish(Int32MultiArray(data=[new_id] + angles))
            end = time.monotonic() + self.servo["ack_timeout_s"]
            while not self.ack.wait(0.02):
                (pending_check or check)()
                if time.monotonic() >= end:
                    raise StopMission("Servo ACK missing, outcome unknown. Will not resend.")
            if time.monotonic() > end:
                raise StopMission("Late servo ACK, outcome unknown")
        finally:
            self.awaiting_id = None
        rospy.loginfo("Servo write acknowledged id=%d angles=%s", new_id, angles)

    def publish_pad(self, stamp, xyz):
        msg = PointStamped()
        msg.header.stamp, msg.header.frame_id = stamp, "map"
        msg.point.x, msg.point.y, msg.point.z = map(float, xyz)
        self.pad_pub.publish(msg)
