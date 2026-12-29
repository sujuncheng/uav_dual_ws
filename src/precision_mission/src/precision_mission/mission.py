"""One flight, one command source. No direct MAVROS setpoints or arming calls."""
import time

import numpy as np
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

    def acquire(self, waypoint):
        io = self.link
        guide = LandingGuide(self.landing, self.vehicle["camera"], waypoint)
        start_stamp = now()
        io.phase("ACQUIRE")
        io.enable.publish(True)
        end = time.monotonic() + self.landing["acquire_timeout_s"]
        try:
            while True:
                pose, speed = io.check(("POSE_CTRL",))
                if not io.owns_pose():
                    raise StopMission("Lost final waypoint ownership")
                if not (io.stable() and speed <= .10 and np.linalg.norm(pose.xyz-waypoint[:3]) <= .09):
                    start_stamp = now()
                    guide.reason = "unstable_hover"
                else:
                    frames, history = io.observations(start_stamp, self.landing["max_age_s"])
                    for obs in frames:
                        ids = set(obs.ids)
                        valid = (obs.detected and obs.metric_valid and obs.reason == "ok" and
                                 ids.issubset({1, 2, 3, 4, 5, 524}) and
                                 (2 in ids or 524 in ids or len(ids) >= 2))
                        p = obs.center_camera
                        point = (p.x, p.y, p.z) if valid else None
                        guide.observe(obs.header.stamp.to_sec(), obs.header.frame_id, point, history, now())
                        if guide.locked:
                            io.publish_pad(obs.header.stamp, guide.target)
                            rospy.loginfo("Fixed pad map XYZ=(%.3f, %.3f, %.3f), %d/%d inliers, "
                                          "span %.3f s, max radius %.3f m", *guide.target,
                                          guide.count, len(guide.samples), guide.span, guide.scatter)
                            io.phase("PAD_LOCKED")
                            return guide
                rospy.loginfo_throttle(1., "Pad acquisition: %s (%d inliers)", guide.reason, guide.count)
                wait_tick(end, "No stable landing pad: " + guide.reason)
        finally:
            # Keep raw video and diagnostics running. No new detections are needed
            # while waiting for the peer, changing modes or flying the approach.
            io.enable.publish(False)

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
        while True:
            pose, speed = io.check(("VEL_CTRL",) if self.in_velocity else ("HOVER", "VEL_CTRL"))
            wall = time.monotonic()
            if io.state == "VEL_CTRL":
                self.in_velocity = True
            elif wall - start > 1.:
                raise StopMission("Velocity control not accepted")
            command = guide.command(pose, speed)
            io.phase(command.phase)
            rospy.loginfo_throttle(1., "Fixed pad XY error %.3f m, FCU map Z %.3f m",
                                   command.error_m, pose.xyz[2])
            io.set_velocity(command.velocity)
            if command.phase == "HANDOFF" and self.in_velocity:
                return
            wait_tick(deadline, "Fixed pad approach timeout")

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
