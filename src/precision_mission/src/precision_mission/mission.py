"""One flight, one command source. No direct MAVROS setpoints or arming calls."""
import math
import time

import rospy

from .acquisition import PadAcquisition
from .config import approach_settings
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

    def go(self, waypoint, phase, *, previous_ready=None):
        io = self.link
        first = io.goal is None
        deadline = time.monotonic() + self.route["waypoint_timeout_s"]
        io.check(("HOVER",) if first else ("POSE_CTRL",))
        ready_to_leave = previous_ready or io.stable
        while not first and not ready_to_leave():
            # A new state tick can withdraw arrived just after the joint release.
            # Keep the previous goal alive and never replace a lost/cancelled goal.
            if not io.owns_pose():
                raise StopMission("Previous goal ownership lost")
            wait_tick(deadline, "Previous goal did not settle before " + phase)
            io.check(("POSE_CTRL",))
        io.phase(phase)
        io.send_goal(waypoint)
        sent = time.monotonic()
        next_report = sent + 2.
        accepted = False
        while True:
            nav = io.check(("HOVER", "POSE_CTRL") if first and not accepted else ("POSE_CTRL",))
            if io.owns_pose():
                accepted = True
            elif accepted or time.monotonic() - sent > 2.0:
                raise StopMission("Goal acceptance missing or expired")
            if io.stable():
                return
            instant = time.monotonic()
            if instant >= next_report:
                pose, speed = nav
                rospy.loginfo("[waypoint] %s base_stable=False distance=%.3f m speed=%.3f m/s",
                              phase, math.dist(pose.xyz, waypoint[:3]), speed)
                next_report = instant + 2.
            wait_tick(deadline, "Goal timed out in " + phase)

    def begin_hold(self, guide):
        """Transfer the final goal once. Start streaming the measured hover before moving."""
        io = self.link
        while True:
            io.check(("POSE_CTRL",))
            if not io.owns_pose():
                raise StopMission("Lost final waypoint ownership")
            if io.stable() and io.navigation_fresh():
                break
            wait_tick(self.approach_deadline, "Unstable final goal before landing approach")
        self.switch_to_reference()
        end = min(self.approach_deadline, time.monotonic() + .75)
        pose, _ = io.check(("HOVER",))
        hold = PadAcquisition(guide, pose, now())
        while not io.ref_owned:
            if not io.navigation_fresh():
                raise StopMission("Stale navigation before POSE_REF acceptance")
            hold.check_pose(pose)
            io.send_reference(hold.reference, pose)
            wait_tick(end, "POSE_REF control not accepted")
            pose, _ = io.check(("HOVER", "POSE_REF"))
        return hold

    def acquire(self, waypoint, *, phase="ACQUIRE", offset_flu=(0., 0.)):
        io = self.link
        cfg = approach_settings(self.landing, target=phase == "ACQUIRE_TARGET")
        vision = self.route.get("vision_enabled", True)
        guide = LandingGuide(cfg, self.vehicle, waypoint, max_lead=io.max_lead, offset_flu=offset_flu,
                             vision_enabled=vision)
        io.begin_approach(cfg)
        io.phase(phase)
        if not vision:
            self.approach_deadline = time.monotonic() + cfg["tracking_timeout_s"]
            hold = self.begin_hold(guide)
            pose, _ = io.check(("POSE_REF",))
            self.lock_reference(guide, pose, hold.reference, rospy.Time.from_sec(pose.stamp))
            rospy.loginfo("Configured pad %s XYZ=(%.3f, %.3f, %.3f), heading %.2f deg, vision disabled",
                          phase, *guide.target, guide.yaw_goal)
            return guide
        rospy.loginfo("Pad %s expected map Z=%.3f m, tolerance=%.3f m",
                      phase, cfg["pad_z_m"], cfg["max_plane_error_m"])
        self.approach_deadline = time.monotonic() + cfg["coarse_timeout_s"]
        hold = self.begin_hold(guide)
        io.phase(hold.phase)
        io.enable.publish(True)
        hold.after = now()
        self.approach_deadline = time.monotonic() + cfg["coarse_timeout_s"]
        sampling_started = False
        try:
            while True:
                if time.monotonic() >= self.approach_deadline:
                    raise StopMission("No stable landing pad in %s: %s" % (hold.phase, hold.reason))
                pose, speed = io.check(("POSE_REF",))
                frames, history = io.observations(hold.after, cfg["max_age_s"])
                hold.update(pose, speed, io.navigation_fresh(), frames[-1] if frames else None,
                            history, now())
                io.send_reference(hold.reference, pose)
                if hold.phase != io.phase_name:
                    rospy.loginfo("Pad transition %s: %s, hold XY=(%.3f, %.3f)",
                                  hold.phase, hold.reason, *hold.reference[:2])
                    io.phase(hold.phase)
                if hold.phase == "FINE_SAMPLE" and not sampling_started:
                    self.approach_deadline = time.monotonic() + cfg["acquire_timeout_s"]
                    sampling_started = True
                if guide.locked:
                    self.lock_reference(guide, pose, hold.reference, frames[-1].header.stamp)
                    rospy.loginfo("Fixed pad map XYZ=(%.3f, %.3f, %.3f), yaw %.2f deg, "
                                  "%d/%d inliers, span %.3f s, max radius %.3f m",
                                  *guide.target, guide.yaw_deg, guide.count,
                                  len(guide.samples), guide.span, guide.scatter)
                    return guide
                if hold.reason.startswith("outside_pad_area"):
                    rospy.logwarn_throttle(2., "Rejected map pad: %s", hold.reason)
                else:
                    rospy.loginfo_throttle(1., "Pad %s: %s (%d inliers)", hold.phase, hold.reason, guide.count)
                wait_tick(self.approach_deadline, "No stable landing pad in %s: %s" % (hold.phase, hold.reason))
        finally:
            io.enable.publish(False)

    def lock_reference(self, guide, pose, reference, stamp):
        io = self.link
        io.check_approach()
        guide.start_reference(pose, reference)
        io.check_position((*guide.aim_xy, guide.target[2]+guide.cfg["handoff_height_m"]))
        self.approach_deadline = time.monotonic() + guide.cfg["tracking_timeout_s"]
        io.publish_pad(stamp, guide.target)
        io.phase("PAD_LOCKED")

    def hold_for_peer(self, guide):
        """Keep the corrected reference alive throughout the ACQUIRE barrier."""
        self.check_deadline()
        io = self.link
        pose, speed = io.check(("POSE_REF",))
        if not io.ref_owned:
            raise StopMission("Lost POSE_REF while waiting for peer")
        ready = guide.hold_ready(pose, speed, io.navigation_fresh())
        io.send_reference(guide.reference, pose)
        return ready

    def check_deadline(self):
        if time.monotonic() >= self.approach_deadline:
            raise StopMission("Fixed pad approach timeout")

    def switch_to_reference(self):
        io = self.link

        def can_pause():
            self.check_deadline()
            io.check(("POSE_CTRL",))
            if not io.owns_pose():
                raise StopMission("Lost final goal before position handover")
            return io.stable() and io.navigation_fresh()

        def can_resume():
            self.check_deadline()
            io.flight_guard()
            return io.confirmed_since("PAUSED", False, pause_at) and io.navigation_fresh()

        # Request a new pause on our own goal. Never resume a pre-existing pause.
        while not can_pause():
            wait_tick(self.approach_deadline, "Cannot transfer an unstable position goal")
        pause_at = time.monotonic()
        rpc("hover", allowed=can_pause, maintain=can_pause)
        io.goal = None
        end = time.monotonic() + 1.
        while not can_resume():
            if io.state not in ("POSE_CTRL", "PAUSED"):
                raise StopMission("Unexpected state during mode switch")
            wait_tick(end, "Missing PAUSED response")
        resume_at = time.monotonic()
        rpc("resume", allowed=can_resume, maintain=can_resume)
        end = time.monotonic() + 1.
        while not io.confirmed_since("HOVER", True, resume_at):
            io.flight_guard()
            if io.state not in ("PAUSED", "HOVER"):
                raise StopMission("Control lost during mode switch")
            wait_tick(end, "Missing HOVER response")

    def tracking_step(self, guide):
        self.check_deadline()
        io = self.link
        pose, speed = io.check(("POSE_REF",))
        if not io.ref_owned:
            raise StopMission("Lost POSE_REF during pad tracking")
        command = guide.command(pose, speed, fresh=io.navigation_fresh())
        io.phase(command.phase)
        io.send_reference(command.reference, pose)
        rospy.loginfo_throttle(1., "Fixed pad XY error %.3f m, height %.3f m, yaw error %.1f deg",
                               command.error_m, command.height_m, command.yaw_error_deg)
        return command.phase == "HANDOFF"

    def track(self, guide):
        while not self.tracking_step(guide):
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
