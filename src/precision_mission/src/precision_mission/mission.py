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
        self.approach_deadline = None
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
        guide = LandingGuide(self.landing, self.vehicle, waypoint, max_lead=io.max_lead)
        io.begin_approach(self.landing)
        start_stamp = now()
        io.phase("ACQUIRE")
        io.enable.publish(True)
        end = time.monotonic() + self.landing["acquire_timeout_s"]
        try:
            while True:
                pose, speed = io.check(("POSE_CTRL",))
                if not io.owns_pose():
                    raise StopMission("Lost final waypoint ownership")
                if not (io.stable() and speed <= self.landing["acquire_max_speed_mps"]
                        and pose.tilt_deg <= self.landing["max_tilt_deg"] and io.navigation_fresh()
                        and np.linalg.norm(pose.xyz-waypoint[:3]) <= .09):
                    start_stamp = now()
                    guide.reset_hover()
                else:
                    frames, history = io.observations(start_stamp, self.landing["max_age_s"])
                    for obs in frames:
                        if not (obs.detected and obs.metric_valid and obs.reason == "ok" and
                                0 <= obs.reprojection_px <= guide.board.max_reprojection_px):
                            guide.reason = obs.reason or "invalid_observation"
                            continue
                        guide.observe(obs.header.stamp.to_sec(), obs.header.frame_id,
                                      obs.ids, obs.corners_px, history, now())
                        if guide.locked:
                            io.check_approach()
                            io.check_position((*guide.target[:2], guide.target[2]+self.landing["handoff_height_m"]))
                            self.approach_deadline = time.monotonic() + self.landing["tracking_timeout_s"]
                            io.publish_pad(obs.header.stamp, guide.target)
                            rospy.loginfo("Fixed pad map XYZ=(%.3f, %.3f, %.3f), yaw %.2f deg, "
                                          "%d/%d inliers, span %.3f s, max radius %.3f m",
                                          *guide.target, guide.yaw_deg, guide.count,
                                          len(guide.samples), guide.span, guide.scatter)
                            io.phase("PAD_LOCKED")
                            return guide
                rospy.loginfo_throttle(1., "Pad acquisition: %s (%d inliers)", guide.reason, guide.count)
                wait_tick(end, "No stable landing pad: " + guide.reason)
        finally:
            # Keep raw video and diagnostics running. No new detections are needed
            # while waiting for the peer, changing modes or flying the approach.
            io.enable.publish(False)

    def check_deadline(self):
        if time.monotonic() >= self.approach_deadline:
            raise StopMission("Fixed pad approach timeout")

    def switch_to_reference(self):
        io = self.link

        def can_pause():
            self.check_deadline()
            io.check(("POSE_CTRL",))
            return io.stable() and io.navigation_fresh()

        def can_resume():
            self.check_deadline()
            io.flight_guard()
            return io.confirmed_since("PAUSED", False, pause_at) and io.navigation_fresh()

        # Request a new pause on our own goal. Never resume a pre-existing pause.
        if not can_pause():
            raise StopMission("Cannot transfer an unstable position goal")
        pause_at = time.monotonic()
        rpc("hover", allowed=can_pause)
        io.goal = None
        end = time.monotonic() + 1.
        while not can_resume():
            if io.state not in ("POSE_CTRL", "PAUSED"):
                raise StopMission("Unexpected state during mode switch")
            wait_tick(end, "Missing PAUSED response")
        resume_at = time.monotonic()
        rpc("resume", allowed=can_resume)
        end = time.monotonic() + 1.
        while not io.confirmed_since("HOVER", True, resume_at):
            io.flight_guard()
            if io.state not in ("PAUSED", "HOVER"):
                raise StopMission("Control lost during mode switch")
            wait_tick(end, "Missing HOVER response")

    def track(self, guide):
        io = self.link
        self.switch_to_reference()
        start = time.monotonic()
        io.check(("HOVER",))
        while True:
            self.check_deadline()
            pose, speed = io.check(("POSE_REF",) if io.ref_owned else ("HOVER", "POSE_REF"))
            if not io.ref_owned:
                if not io.navigation_fresh():
                    raise StopMission("Stale navigation before POSE_REF acceptance")
                if time.monotonic() - start > .75:
                    raise StopMission("POSE_REF control not accepted")
                # Hold the first measured XYZ, but advance the pose clock while awaiting acceptance.
                io.send_reference(guide.start_reference(pose), pose)
            else:
                command = guide.command(pose, speed, fresh=io.navigation_fresh())
                io.phase(command.phase)
                io.send_reference(command.reference, pose)
                rospy.loginfo_throttle(1., "Fixed pad XY error %.3f m, height %.3f m, yaw error %.1f deg",
                                       command.error_m, command.height_m, command.yaw_error_deg)
                if command.phase == "HANDOFF":
                    return
            wait_tick(self.approach_deadline, "Fixed pad approach timeout")

    def abort(self):
        io = self.link
        if rospy.is_shutdown():
            return
        io.enable.publish(False)
        io.phase("ABORT")
        # No commands after takeover or an uncertain landing request.
        owned = io.owns_pose() or (io.ref_owned and io.state == "POSE_REF")
        if not self.requested_land and owned and io.get("ready"):
            try:
                rpc("hover", allowed=lambda: io.owns_pose() or (io.ref_owned and io.state == "POSE_REF"))
            except StopMission as exc:
                rospy.logerr("Could not confirm pause: %s", exc)
