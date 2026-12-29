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
from .geometry import Pose
from .guard import verify_graph


class StopMission(RuntimeError):
    pass


def now():
    return rospy.Time.now().to_sec()


def rpc(name, timeout=1.5, allowed=None):
    """Bound both lookup and response. Never retry a request of unknown outcome."""
    service = "/uav_ctrl/" + name
    end = time.monotonic() + timeout
    result = []
    done = threading.Event()

    def request():
        try:
            rospy.wait_for_service(service, timeout=timeout)
            if (time.monotonic() < end and not rospy.is_shutdown()
                    and (allowed is None or allowed())):
                result.append(rospy.ServiceProxy(service, Trigger)())
        except (rospy.ROSException, rospy.ServiceException, OSError) as exc:
            rospy.logerr("%s failed: %s", service, exc)
        finally:
            done.set()

    threading.Thread(target=request, daemon=True).start()
    if not done.wait(max(0., end - time.monotonic())) or not result or not result[0].success:
        raise StopMission("%s rejected or unconfirmed, check controller" % service)


class Link:
    def __init__(self, env, servo):
        self.env = env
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
        self.fence = self.verify()
        for name, kind in (("ready", Bool), ("state", String), ("arrived", Bool),
                           ("accepted_stamp", Time), ("reached_stamp", Time),
                           ("cancelled_stamp", Time), ("rejected_stamp", Time)):
            self.subscribe("/uav_ctrl/" + name, kind, lambda m, key=name: self.save(key, m.data))
        self.subscribe("/mavros/local_position/pose", PoseStamped, self._pose)
        self.subscribe("/mavros/local_position/velocity_local", TwistStamped, self._speed)
        self.subscribe("/mavros/state", State, lambda msg: self.save("fcu", msg))
        self.subscribe("/precision/camera_ready", Bool, lambda msg: self.save("camera", msg.data))
        self.subscribe("/precision/target", LandingTarget, self._target)
        self.pose_pub = rospy.Publisher("/uav_ctrl/cmd_pose", PoseStamped, queue_size=1)
        self.heartbeat = rospy.Publisher("/uav_ctrl/goal_heartbeat", Time, queue_size=1)
        self.velocity = rospy.Publisher("/uav_ctrl/cmd_vel", TwistStamped, queue_size=1)
        self.enable = rospy.Publisher("/precision/enable_vision", Bool, queue_size=1, latch=True)
        self.phase_pub = rospy.Publisher("/precision/phase", String, queue_size=5, latch=True)
        self.pad_pub = rospy.Publisher("/precision/pad_map", PointStamped, queue_size=1, latch=True)
        self.enable.publish(False)
        if servo:
            self.servo_pub = rospy.Publisher("/uav_servo/command", Int32MultiArray, queue_size=1)
            self.ack_sub = self.subscribe("/uav_servo/ack", Int32, self._ack)

    def verify(self):
        pubs = dict(rosgraph.Master(rospy.get_name()).getSystemState()[0])
        config = rospy.get_param("/uav_ctrl_node")
        verify_graph(self.env, rosgraph.get_master_uri(), rospy.get_param("/use_sim_time", False),
                     config, pubs, rospy.get_name(), bool(self.servo))
        return config["geofence"]

    def subscribe(self, topic, kind, callback):
        sub = rospy.Subscriber(topic, kind, callback, queue_size=5, tcp_nodelay=True)
        self.inputs.append(sub)
        return sub

    def save(self, key, value):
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

    def connected(self):
        pubs = [self.pose_pub, self.velocity, self.heartbeat, self.enable]
        if self.servo:
            pubs.append(self.servo_pub)
        return (self.get("camera") is True and all(p.get_num_connections() for p in pubs)
                and all(s.get_num_connections() for s in self.inputs))

    def check(self, allowed):
        fcu = self.get("fcu", 2.5)
        if (rospy.is_shutdown() or self.state not in allowed or self.get("ready") is not True
                or not fcu or not fcu.connected or not fcu.armed or fcu.mode != "OFFBOARD"):
            raise StopMission("Controller unavailable or interrupted (%s)" % self.state)
        if self.goal is not None:
            if self.goal in (self.get("rejected_stamp"), self.get("cancelled_stamp")):
                raise StopMission("Active goal rejected or cancelled")
            t = time.monotonic()
            if t - self.last_beat >= 0.07:
                self.heartbeat.publish(Time(data=self.goal))
                self.last_beat = t
        return self.telemetry()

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

    def set_velocity(self, velocity):
        msg = TwistStamped()
        stamp = rospy.Time.now()
        if stamp <= self.previous:
            return
        self.previous = msg.header.stamp = stamp
        msg.header.frame_id = "map"
        v = msg.twist.linear
        v.x, v.y, v.z = velocity
        self.velocity.publish(msg)

    def _ack(self, msg):
        if msg.data == self.awaiting_id:
            self.ack.set()

    def write_servo(self, opened, check, pending_check=None):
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
