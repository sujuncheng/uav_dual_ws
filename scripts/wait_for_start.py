#!/usr/bin/env python3
"""Single-use, two-vehicle start service. No controller, actuator or mission publishers."""
import os
import sys
import threading
import time

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState, State
import rospy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger, TriggerResponse

from dual_mission.plan import NAMES
from dual_mission.sitl import session


class StartGate:
    # Wall time continues when the simulator is paused. Pose must keep advancing.
    limits = {"state": 2.5, "ground": 2.5, "camera": 1., "pose": .5}

    def __init__(self, vision_enabled=True):
        if not vision_enabled:
            self.limits = {k: v for k, v in self.limits.items() if k != "camera"}
        self.lock = threading.Lock()
        self.requested = threading.Event()
        self.samples = {}
        self.last_stamp = {}

    def update(self, msg, key):
        name, kind = key
        with self.lock:
            if kind == "state":
                good = msg.connected and not msg.armed
            elif kind == "ground":
                good = msg.landed_state == ExtendedState.LANDED_STATE_ON_GROUND
            elif kind == "camera":
                good = msg.data
            else:
                stamp = msg.header.stamp.to_sec()
                if stamp <= self.last_stamp.get(name, 0.):
                    return
                self.last_stamp[name] = stamp
                good = msg.header.frame_id == "map" and -.08 <= rospy.get_time()-stamp <= .4
            self.samples[key] = time.monotonic() if good else float("-inf")

    def missing(self):
        now = time.monotonic()
        return [name+"/"+kind for name in NAMES for kind, limit in self.limits.items()
                if now-self.samples.get((name, kind), float("-inf")) > limit]

    def start(self, _request):
        with self.lock:
            if self.requested.is_set():
                return TriggerResponse(False, "Start already accepted for this run")
            missing = self.missing()
            if rospy.is_shutdown() or missing:
                return TriggerResponse(False, "Both aircraft must be live, grounded and disarmed: "
                                       + ", ".join(missing))
            self.requested.set()
            return TriggerResponse(True, "Dual SITL mission start accepted")


def main(launch):
    rospy.init_node("dual_sim_start")
    run, cfg, *_ = session()  # same isolated namespace and FCU checks as the pilots
    if (run/"sim_auto_start").read_text().strip() != "false":
        raise RuntimeError("Manual start not configured for this session")
    gate = StartGate(cfg["vision_enabled"])
    sources = (("state", "mavros/state", State), ("ground", "mavros/extended_state", ExtendedState),
               ("pose", "mavros/local_position/pose", PoseStamped), ("camera", "precision/camera_ready", Bool))
    subs = [rospy.Subscriber("/"+name+"/"+topic, kind, gate.update, callback_args=(name, key), queue_size=1)
            for name in NAMES for key, topic, kind in sources if key in gate.limits]
    deadline = time.monotonic()+45.
    while gate.missing():
        os.kill(launch, 0)
        if rospy.is_shutdown() or time.monotonic() > deadline:
            raise RuntimeError("Missing dual SITL readiness: " + str(gate.missing()))
        time.sleep(.1)
    service = rospy.Service("/dual_sim/start", Trigger, gate.start)
    print("[SITL] 等待启动，uav1、uav2 均已落地锁桨。另开终端执行")
    print("  bash start_sim.sh --start    # rosservice call /dual_sim/start")
    while not gate.requested.wait(.2):
        os.kill(launch, 0)
        if rospy.is_shutdown():
            return 1
    service.shutdown()
    for sub in subs:
        sub.unregister()
    os.kill(launch, 0)
    if rospy.is_shutdown():
        return 1
    print("[SITL] 已收到启动信号，复核双机状态后启动任务")
    return 0


if __name__ == "__main__":
    sys.exit(main(int(sys.argv[1])))
