"""One flight, one command source. No direct MAVROS setpoints or arming calls."""
import time

import rospy

from .guidance import LandingGuide
from .link import StopMission, now, rpc


PERIOD = 0.04


def wait_tick(deadline, error):
    if rospy.is_shutdown() or time.monotonic() >= deadline:
        raise StopMission(error)
    time.sleep(PERIOD)


class PrecisionFlight:
    def __init__(self, link, vehicle, route):
        self.link = link
        self.vehicle = vehicle
        self.route = route
        self.landing = route["landing"]
        self.in_velocity = False
        self.requested_land = False

    def go(self, waypoint, phase):
        io = self.link
        first = io.goal is None
        io.check(("HOVER",) if first else ("POSE_CTRL",))
        if not first and not io.stable():
            raise StopMission("Previous goal no longer stable")
        io.phase(phase)
        io.send_goal(waypoint)
        sent = time.monotonic()
        deadline = sent + self.route["waypoint_timeout_s"]
        accepted = False
        while True:
            io.check(("HOVER", "POSE_CTRL") if first and not accepted else ("POSE_CTRL",))
            if io.owns_pose():
                accepted = True
            elif accepted or time.monotonic() - sent > 2.0:
                raise StopMission("Goal acceptance missing or expired")
            if io.stable():
                return
            wait_tick(deadline, "Goal timed out in " + phase)

    def observe(self, guide, start_stamp):
        io = self.link
        observation = io.get("target", self.landing["max_age_s"])
        if observation is None:
            return
        stamp = observation.header.stamp.to_sec()
        if stamp <= max(guide.stamp, start_stamp):
            return
        p = observation.center_camera
        point = (p.x, p.y, p.z) if observation.detected and observation.metric_valid else None
        auxiliary = len(observation.ids) == 1 and observation.ids[0] in (1, 3, 4, 5)
        if guide.observe(stamp, observation.header.frame_id, point, io.history(), now(),
                         time.monotonic(), auxiliary):
            io.publish_pad(observation.header.stamp, guide.target)
        else:
            rospy.logwarn_throttle(1., "Rejected pad observation: %s (%s)",
                                   guide.reason, observation.reason)

    def acquire(self, waypoint):
        io = self.link
        guide = LandingGuide(self.landing, self.vehicle["camera"], waypoint)
        start_stamp = now()
        io.phase("ACQUIRE")
        io.enable.publish(True)
        end = time.monotonic() + self.landing["acquire_timeout_s"]
        while True:
            io.check(("POSE_CTRL",))
            if not io.owns_pose():
                raise StopMission("Lost final waypoint ownership")
            self.observe(guide, start_stamp)
            if io.stable() and not guide.auxiliary and guide.locked(now(), time.monotonic()):
                return guide
            wait_tick(end, "No stable landing pad: " + guide.reason)

    def switch_to_velocity(self):
        io = self.link
        io.check(("POSE_CTRL",))
        if not io.stable():
            raise StopMission("Cannot transfer an unstable position goal")
        # Only resume the pause we just successfully requested, never a pre-existing pause.
        rpc("hover")
        io.goal = None
        end = time.monotonic() + 1.
        while io.state != "PAUSED":
            if io.state != "POSE_CTRL":
                raise StopMission("Unexpected state during mode switch")
            wait_tick(end, "Missing PAUSED response")
        io.telemetry()
        rpc("resume")
        end = time.monotonic() + 1.
        while io.state != "HOVER" or not io.get("ready"):
            if io.state not in ("PAUSED", "HOVER"):
                raise StopMission("Control lost during mode switch")
            wait_tick(end, "Missing HOVER response")

    def track(self, guide):
        io = self.link
        self.switch_to_velocity()
        start = time.monotonic()
        deadline = start + self.landing["tracking_timeout_s"]
        # Re-acquire after handover, never descend on pre-pause frames.
        guide.clear("handover")
        start_stamp = now()
        missing_since = start
        confirmed = False
        while True:
            pose, speed = io.check(("VEL_CTRL",) if self.in_velocity else ("HOVER", "VEL_CTRL"))
            wall = time.monotonic()
            if io.state == "VEL_CTRL":
                self.in_velocity = True
            elif wall - start > 1.:
                raise StopMission("Velocity control not accepted")
            self.observe(guide, start_stamp)
            command = guide.command(pose, speed, now(), wall)
            if command.phase == "HOLD_LOST":
                io.phase("HOLD_LOST" if confirmed else "VERIFY_PAD")
                if wall - missing_since >= self.landing["loss_timeout_s"]:
                    raise StopMission("Tracking lost, hold for pilot")
            else:
                confirmed = True
                io.phase(command.phase)
                missing_since = wall
                rospy.loginfo_throttle(1., "Pad error %.3f m, FCU map Z %.3f m",
                                       command.error_m, pose.xyz[2])
            io.set_velocity(command.velocity)
            if command.phase == "HANDOFF" and self.in_velocity:
                return
            wait_tick(deadline, "Tracking timeout")

    def abort(self):
        io = self.link
        if rospy.is_shutdown():
            return
        io.enable.publish(False)
        io.phase("ABORT")
        # No commands after takeover or an uncertain landing request.
        owned = io.owns_pose() or (self.in_velocity and io.state == "VEL_CTRL")
        if not self.requested_land and owned and io.get("ready"):
            try:
                rpc("hover")
            except StopMission as exc:
                rospy.logerr("Could not confirm pause: %s", exc)
