"""A pilot can only enter the next known step with a fresh order and local readiness."""
import time

import rospy
from precision_mission.link import StopMission, now
from .msg import Progress, Step
from .plan import stages


def order_window(msg, local_time, remote):
    """Earliest/latest possible time since execution, and an upper bound on message age."""
    if remote:
        # The order was sent after the echoed progress. Pair each subtraction
        # within one clock. Never infer an absolute offset or a symmetric link.
        age = local_time-msg.uav2_stamp.to_sec()
        earliest = (msg.header.stamp-msg.execute_at).to_sec()
        return earliest, earliest+age, age
    delta = local_time-msg.execute_at.to_sec()
    return delta, delta, local_time-msg.header.stamp.to_sec()


class Channel:
    remote = False

    def __init__(self, name, run_id, route, cfg, fault):
        self.name = name
        self.run_id = run_id
        self.steps = stages(route, return_after_delivery=cfg["return_after_delivery"],
                            drop_enabled=cfg.get("drop_enabled", True))
        self.remote = name == "uav2" and route.vehicle["environment"] == "physical"
        self.delivery = route.outbound[-1][:2] if route.vehicle["environment"] == "physical" else ()
        self.step = 0
        self.timeout = cfg["heartbeat_timeout_s"]
        self.inbox = None
        self.link = None
        self.waiting = False
        self.fault = fault
        self.last_sent = 0.
        self.scheduled = None
        self.reports = rospy.Publisher("/"+name+"/progress", Progress, queue_size=3, tcp_nodelay=True)
        self.command = rospy.Subscriber("/dual/step", Step, self.receive, queue_size=1, tcp_nodelay=True)

    @property
    def stage(self):
        return self.steps[self.step]

    def receive(self, msg):
        if msg.run_id == self.run_id and msg._connection_header.get("callerid") == "/leader":
            if self.inbox is None or msg.header.stamp > self.inbox[1].header.stamp:
                self.inbox = (time.monotonic(), msg)

    def start(self, timeout=45.):
        deadline = time.monotonic()+timeout
        while self.inbox is None:
            if time.monotonic() >= deadline or rospy.is_shutdown():
                raise StopMission("Leader missing at startup")
            time.sleep(.02)
        self.guard()

    def publish(self, ready=False, error=""):
        if self.name == "uav2" and not error:
            if self.fault == "link_loss" and self.stage == "OUT_2":
                return
            if self.fault == "no_sync" and self.stage == "SYNC_BACK":
                return
        io = self.link
        report = Progress(run_id=self.run_id, vehicle=self.name, step=self.step,
                          stage=self.stage, ready=ready, error=error)
        if self.remote and self.inbox is not None:
            report.leader_stamp = self.inbox[1].header.stamp
        if self.stage == "PREPARE":
            report.delivery_xy_m = self.delivery
        elif self.stage == "ACQUIRE_TARGET" and ready:
            report.delivery_xy_m = io.delivery_fix.departure[:2]
        if self.stage.startswith("SYNC_"):
            report.arm_at = self.scheduled
        report.header.stamp = rospy.Time.now()
        report.header.frame_id = self.name+"/map"
        if io:
            report.phase = io.phase_name or self.stage
            if io.goal:
                report.goal_stamp = io.goal
            pose = io.get("pose", .35)
            if pose is not None and -.08 <= now()-pose.stamp <= .35:
                report.pose_valid = True
                report.local_position.x, report.local_position.y, report.local_position.z = pose.xyz
        self.reports.publish(report)
        self.last_sent = time.monotonic()

    def guard(self):
        if rospy.is_shutdown():
            raise StopMission("ROS shutdown")
        received, msg = self.inbox
        stamp = msg.uav2_stamp if self.remote else msg.header.stamp
        first_contact = self.remote and self.step == msg.step == 0 and not stamp
        if (time.monotonic()-received > self.timeout or
                (not first_contact and not -.05 <= now()-stamp.to_sec() <= self.timeout)):
            raise StopMission("Leader heartbeat expired")
        if msg.abort_reason:
            raise StopMission("Leader aborted: " + msg.abort_reason)
        if (msg.step not in (self.step, self.step+1) or msg.step >= len(self.steps) or
                msg.stage != self.steps[msg.step] or (msg.step > self.step and not self.waiting)):
            raise StopMission("Unexpected stage transition to "+msg.stage)
        if msg.stage.startswith("ARM_") and msg.execute_at != self.scheduled:
            raise StopMission("Unconfirmed or changed arming time")
        if not self.waiting and time.monotonic()-self.last_sent >= .025:
            self.publish()
        return msg

    def wait(self, expected, condition):
        if self.stage != expected:
            raise StopMission("Expected %s, got %s" % (expected, self.stage))
        self.waiting = True
        previously_ready = False
        try:
            while True:
                msg = self.guard()
                ready = bool(condition())
                self.publish(ready)
                if msg.step > self.step:
                    if not ready or not previously_ready:
                        raise StopMission("Readiness withdrawn at "+self.stage)
                    earliest, latest, age = order_window(msg, now(), self.remote)
                    if msg.stage.startswith("SYNC_"):
                        if latest > -.10:
                            raise StopMission("Late arming proposal")
                        self.scheduled = msg.execute_at
                    if earliest >= 0 or msg.stage.startswith("SYNC_"):
                        if msg.stage.startswith("ARM_") and (latest > .10 or age > .10):
                            raise StopMission("Missed synchronized arming time")
                        self.step = msg.step
                        self.publish()
                        return
                previously_ready = ready
                time.sleep(.008 if msg.step > self.step else .025)
        finally:
            self.waiting = False
