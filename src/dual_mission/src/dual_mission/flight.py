"""Waypoint, confirmed delivery and visual return shared across platforms."""
import time

import numpy as np
import rospy
from precision_mission.link import StopMission, now, rpc
from precision_mission.mission import PrecisionFlight
from .aircraft import samples_after_lock


class RoundTrip(PrecisionFlight):
    def __init__(self, io, landing):
        self.sync, self.plan = io.sync, io.route
        super().__init__(io, io.route.vehicle, dict(io.cfg, landing=landing))
        self.drop_attempted = False
        self.delivery_complete = False
        self.pad = None
        self.landed = False
        self.land_time = 0.
        self.locked_at = None
        self.transit = self.transit_ready = False

    def launch(self, returning):
        raise NotImplementedError

    def at_waypoint(self):
        io = self.link
        pose, speed = io.check(("POSE_CTRL",))
        if not io.owns_pose():
            raise StopMission("Goal ownership lost at barrier")
        # Enter at the original precision. Only an already settled physical
        # transit point has a wider exit band while the peer catches up.
        error = np.linalg.norm(pose.xyz - np.asarray(self.destination[:3]))
        within = (error <= .12 and speed <= .12) if self.transit_ready else (error <= .09 and speed <= .10)
        ready = io.stable() and within
        self.transit_ready = self.transit and ready
        return ready

    def waypoints(self, returning):
        route = self.plan.inbound if returning else self.plan.outbound
        for i, point in enumerate(route):
            label = ("BACK_%d" % (len(route)-i)) if returning else "OUT_%d" % (i+1)
            self.go(point, label, previous_ready=self.at_waypoint)
            self.destination, self.destination_stage = point, label
            self.transit = self.vehicle["environment"] == "physical" and 0 < i < len(route)-1
            self.transit_ready = False
            self.sync.wait(label, self.at_waypoint)

    def land_request(self, guide=None):
        io = self.link

        def maintain():
            # A slow ROS lookup must not starve either the goal heartbeat or POSE_REF.
            return self.at_waypoint() if guide is None else self.tracking_step(guide)

        def valid():
            self.sync.guard()
            if guide is None:
                if not self.at_waypoint():
                    return False
            else:
                self.check_deadline()
                pose, speed = io.check(("POSE_REF",))
                if not (io.ref_owned and io.navigation_fresh() and io.last_reference and
                        time.monotonic()-io.last_reference[1] < .12 and guide.handoff_valid(pose, speed)):
                    return False
            return True

        def dispatched():
            self.land_time = now()
            self.locked_at = None
            self.requested_land = True

        rpc("land", allowed=valid, maintain=maintain, pending=self.sync.guard, on_dispatch=dispatched)
        if guide is not None:
            io.end_approach()
        io.goal = None
        io.enable.publish(False)
        io.phase("LAND_TARGET" if guide is None else "LAND_HOME")

    def touchdown(self, target):
        io = self.link
        io.ctrl.check()
        pose, speed = io.telemetry()
        fcu = io.fcu_state()
        expired = now()-self.land_time > self.route["landing_timeout_s"]
        if expired and not self.landed:
            _, detail = io.landing_report()
            raise StopMission("Missing landing confirmation: ctrl=%s armed=%s %s lock=%s "
                              "z=%.4fm speed=%.4fm/s" %
                              (io.state, fcu.armed, detail, self.locked_at, pose.xyz[2], speed))
        if io.state != "LANDED":
            if self.locked_at is not None or io.state not in ("POSE_CTRL" if target else "POSE_REF", "LANDING"):
                raise StopMission("Unconfirmed touchdown: " + str(io.state))
            return False

        ext = io.get("extended", 1.3)
        if self.locked_at is None:
            if (fcu.armed or not io.on_ground() or fcu.header.stamp.to_sec() <= self.land_time or
                    ext is None or ext.header.stamp.to_sec() <= self.land_time):
                return False
            # State and ExtendedState can arrive out of phase. Do not move the
            # lower bound on every heartbeat while waiting for the other streams.
            self.locked_at = fcu.header.stamp.to_sec()
            io.monitor_ground = True
        if io.ground_fault:
            raise StopMission(io.ground_fault)
        if fcu.armed or not io.on_ground() or fcu.header.stamp.to_sec() < self.locked_at:
            raise StopMission("Ground or disarm confirmation withdrawn during touchdown")
        if ext is None or not samples_after_lock(pose, ext, self.locked_at):
            if self.landed:
                raise StopMission("Lost post-disarm samples")
            return False
        problem = io.rest_error(pose, speed, target, home_xy=None if target else self.pad)
        if problem:
            if self.landed:
                raise StopMission(problem)
            # Impact can leave a transient speed estimate. Stay unready, with
            # the original timeout, until all delivery/landing limits hold.
            rospy.logwarn_throttle(1., "Waiting for touchdown to settle: %s", problem)
            return False
        self.landed = True
        io.phase("TARGET_LOCKED" if target else "HOME_LOCKED")
        return True

    def deliver(self):
        io = self.link
        self.land_request()
        self.sync.wait("LAND_TARGET", lambda: self.touchdown(True))

        def safe():
            if not self.landed:
                raise StopMission("No authorized landing")
            return io.ground_check(True, "LANDED")

        if self.drop_attempted:
            raise StopMission("Refusing repeated release")
        self.drop_attempted = True
        io.phase("RELEASE")
        io.write_servo(True, safe)
        self.sync.wait("RELEASE", safe)
        io.phase("CLOSE")
        io.write_servo(False, safe)
        self.sync.wait("CLOSE", safe)
        self.delivery_complete = True

    def home(self):
        io = self.link
        guide = self.acquire(self.plan.inbound[-1])

        # Both vehicles hold their own corrected XY until the joint release.
        self.sync.wait("ACQUIRE", lambda: self.hold_for_peer(guide))
        self.track(guide)
        self.pad = guide.target.copy()
        self.land_request(guide)
        self.sync.wait("VISUAL_LAND", lambda: self.touchdown(False))
        io.phase("COMPLETE")
        end = time.monotonic()+.7
        while time.monotonic() < end and not rospy.is_shutdown():
            self.sync.publish(True)
            time.sleep(.025)

    def run(self):
        self.launch(False)
        self.waypoints(False)
        self.deliver()
        self.launch(True)
        self.waypoints(True)
        self.home()
