#!/usr/bin/env python3
"""Simulated servos and passive independent measurements. No setpoints or board coordinates."""
import csv
import json
import math
import threading

import cv2
from cv_bridge import CvBridge
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, PositionTarget, State
import message_filters
import rospy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Int32, Int32MultiArray, String, Time
from precision_mission.config import servo_angles
from precision_vision.msg import LandingTarget

from dual_mission.plan import NAMES
from dual_mission.sitl import session


def xyz(p):
    return [p.x, p.y, p.z]


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1.-2*(q.y*q.y+q.z*q.z))


class Recorder:
    def __init__(self):
        self.run, cfg, self.routes, _, _ = session()
        self.fault = rospy.get_param("~fault")
        self.lock = threading.RLock()
        self.event_file = (self.run/"observed.jsonl").open("w", buffering=1)
        self.trace_file = (self.run/"trajectory.csv").open("w", newline="", buffering=1)
        self.trace = csv.writer(self.trace_file)
        self.trace.writerow(["t", "x1", "y1", "z1", "x2", "y2", "z2", "phase1", "phase2"])
        self.last = 0.
        self.truth, self.state = {}, {n: {} for n in NAMES}
        self.seen_ids = {n: set() for n in NAMES}
        self.bridge = CvBridge()
        self.saved = set()
        self.pad_name = {n: n+"_target" for n in NAMES}
        self.subs = [rospy.Subscriber("/gazebo/model_states", ModelStates, self.models, queue_size=1)]
        self.acks = {}
        for n in NAMES:
            ns = "/"+n+"/"
            if cfg["drop_enabled"]:
                self.acks[n] = rospy.Publisher(ns+"uav_servo/ack", Int32, queue_size=3)
            for topic, kind, key in (("mavros/state", State, "fcu"), ("mavros/extended_state", ExtendedState, "ground"),
                                     ("arm_sent_at", Time, "arm_request"), ("uav_ctrl/state", String, "controller"), ("precision/phase", String, "phase"),
                                     ("precision/enable_vision", Bool, "vision"), ("uav_ctrl/cmd_pose", PoseStamped, "goal"),
                                     ("uav_ctrl/reached_stamp", Time, "reached"), ("uav_ctrl/cmd_vel", TwistStamped, "velocity"),
                                     ("uav_ctrl/cmd_pose_ref", PoseStamped, "reference"),
                                     ("uav_ctrl/cmd_touchdown", PoseStamped, "touchdown"),
                                     ("mavros/setpoint_raw/local", PositionTarget, "setpoint"),
                                     ("precision/pad_map", PointStamped, "pad"),
                                     ("uav_servo/command", Int32MultiArray, "servo")):
                if key == "servo" and not cfg["drop_enabled"]:
                    continue
                self.subs.append(rospy.Subscriber(ns+topic, kind, self.callback, callback_args=(n, key),
                                                  queue_size=10, tcp_nodelay=True))
            if not cfg["vision_enabled"]:
                continue
            inputs = [message_filters.Subscriber(ns+topic, kind, queue_size=2, buff_size=2**24)
                      for topic, kind in (("camera/rgb/image_raw", Image), ("camera/rgb/camera_info", CameraInfo),
                                          ("precision/debug_image", Image), ("precision/target", LandingTarget))]
            sync = message_filters.TimeSynchronizer(inputs, 8)
            sync.registerCallback(self.capture, n)
            self.subs.append(sync)

    def log(self, n, key, **data):
        with self.lock:
            rec = dict(t=rospy.get_time(), name=n, event=key, truth=self.truth.get(n), **data)
            self.event_file.write(json.dumps(rec, allow_nan=False)+"\n")

    def models(self, msg):
        t = rospy.get_time()
        if t-self.last < .04 or not all(n in msg.name for n in NAMES):
            return
        self.last = t
        poses = [msg.pose[msg.name.index(n)] for n in NAMES]
        with self.lock:
            self.truth = {n: xyz(p.position)+[yaw(p.orientation)] for n, p in zip(NAMES, poses)}
            self.trace.writerow([t]+[v for p in poses for v in xyz(p.position)]+
                                [self.state[n].get("phase", "") for n in NAMES])

    def callback(self, msg, args):
        n, key = args
        with self.lock:
            state = self.state[n]
            if key == "phase" and msg.data == "ACQUIRE":
                self.pad_name[n] = n  # Preserve the original home capture filenames.
            if key == "servo":
                self.servo(n, msg)
                return
            if key == "goal":
                self.log(n, key, id=msg.header.stamp.to_nsec(), xyz=xyz(msg.pose.position),
                         yaw=yaw(msg.pose.orientation), source=msg._connection_header["callerid"])
                return
            if key == "setpoint":
                if msg.type_mask & PositionTarget.IGNORE_PZ:
                    self.log(n, key, stamp=msg.header.stamp.to_nsec(), mask=msg.type_mask,
                             frame=msg.coordinate_frame, xyz=xyz(msg.position), v=xyz(msg.velocity),
                             yaw_rate=msg.yaw_rate, source=msg._connection_header["callerid"])
                return
            if key in ("reference", "touchdown"):
                q = msg.pose.orientation
                free = q.x == q.y == q.z == q.w == 0.
                self.log(n, key, stamp=msg.header.stamp.to_nsec(), frame=msg.header.frame_id,
                         xyz=xyz(msg.pose.position), yaw=None if free else yaw(q),
                         valid_q=free or (q.x == q.y == 0. and abs(q.z*q.z+q.w*q.w-1.) < 1e-6),
                         source=msg._connection_header["callerid"])
                return
            if key == "pad":
                self.log(n, key, xyz=xyz(msg.point), stamp=msg.header.stamp.to_nsec(),
                         frame=msg.header.frame_id, source=msg._connection_header["callerid"])
                return
            if key == "velocity":
                self.log(n, key, xyz=xyz(msg.twist.linear))
                return
            if key == "fcu":
                value = [msg.connected, msg.armed, msg.mode]
            elif key == "ground":
                value = msg.landed_state
            elif key in ("reached", "arm_request"):
                value = msg.data.to_nsec()
                if not value:
                    return
            else:
                value = msg.data
            if value != state.get(key):
                state[key] = value
                self.log(n, key, value=value)

    def servo(self, n, msg):
        cmd = list(msg.data)
        servo = self.routes[n].vehicle["servo"]
        opened = cmd[1:] == servo_angles(servo, True)
        if (not cmd or cmd[0] <= 0 or cmd[0] in self.seen_ids[n] or
                (not opened and cmd[1:] != servo_angles(servo, False))):
            self.log(n, "bad_command", command=cmd)
            return
        self.seen_ids[n].add(cmd[0])
        ack = not (self.fault == "no_ack" and n == "uav2" and opened)
        self.log(n, "servo", command=cmd, opened=opened, ack=ack, state=dict(self.state[n]),
                 source=msg._connection_header["callerid"])
        if ack:
            self.acks[n].publish(Int32(cmd[0]))

    def capture(self, raw, info, debug, obs, n):
        if not obs.metric_valid or not obs.detected:
            key = self.pad_name[n]+"_invalid"
            if key not in self.saved:
                self.saved.add(key)
                self.log(n, "invalid_frame", reason=obs.reason, stamp=obs.header.stamp.to_nsec())
                cv2.imwrite(str(self.run/(key+"_raw.png")), self.bridge.imgmsg_to_cv2(raw, "bgr8"))
            return
        if (len(obs.corners_px) != 8*len(obs.ids) or raw._connection_header["callerid"] != "/gazebo" or info._connection_header["callerid"] != "/gazebo" or
                any(m.header.frame_id != n+"/camera_optical_frame" for m in (raw, info, debug, obs))):
            self.log(n, "bad_image")
            return
        self.log(n, "image", stamp=obs.header.stamp.to_nsec(), ids=list(obs.ids), offset=[obs.du, obs.dv],
                 center=xyz(obs.center_camera), reprojection=obs.reprojection_px)
        prefix = self.pad_name[n]+"_acquired"
        if prefix in self.saved:
            return
        self.saved.add(prefix)
        for key, msg in (("raw", raw), ("debug", debug)):
            cv2.imwrite(str(self.run/(prefix+"_"+key+".png")), self.bridge.imgmsg_to_cv2(msg, "bgr8"))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    rospy.init_node("recorder")
    recorder = Recorder()
    rospy.spin()
