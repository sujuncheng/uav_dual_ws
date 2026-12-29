"""A pilot can only enter the next known step with a fresh order and local readiness."""
import time

import rospy
from precision_mission.link import StopMission, now
from .msg import Progress, Step
from .plan import stages


class Channel:
    def __init__(self, name, run_id, route, cfg, fault):
        self.name = name
        self.run_id = run_id
        self.steps = stages(route)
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
            if self.inbox is None or msg.header.stamp >= self.inbox[1].header.stamp:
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
        if self.stage == "PREPARE":
            report.delivery_xy_m = self.delivery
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
        if (time.monotonic()-received > self.timeout or
                not -.05 <= now()-msg.header.stamp.to_sec() <= self.timeout):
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
                    delta = now()-msg.execute_at.to_sec()
                    if msg.stage.startswith("SYNC_"):
                        if delta > -.10:
                            raise StopMission("Late arming proposal")
                        self.scheduled = msg.execute_at
                    if delta >= 0 or msg.stage.startswith("SYNC_"):
                        if msg.stage.startswith("ARM_") and (delta > .10 or
                                now()-msg.header.stamp.to_sec() > .10):
                            raise StopMission("Missed synchronized arming time")
                        self.step = msg.step
                        self.publish()
                        return
                previously_ready = ready
                time.sleep(.008 if msg.step > self.step else .025)
        finally:
            self.waiting = False
