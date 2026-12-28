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
        self.pad = None
        self.landed = False
        self.land_time = 0.

    def launch(self, returning):
        raise NotImplementedError

    def at_waypoint(self):
        io = self.link
        pose, speed = io.check(("POSE_CTRL",))
        if not io.owns_pose():
            raise StopMission("Goal ownership lost at barrier")
        tight = np.linalg.norm(pose.xyz - np.array(self.destination[:3])) <= .09 and speed <= .10
        return io.stable() and tight

    def waypoints(self, returning):
        route = self.plan.inbound if returning else self.plan.outbound
        for i, point in enumerate(route):
            label = ("BACK_%d" % (len(route)-i)) if returning else "OUT_%d" % (i+1)
            self.destination = point
            self.go(point, label)
            self.sync.wait(label, self.at_waypoint)

    def land_request(self, guide=None):
        io = self.link
        self.land_time = now()
        started = time.monotonic()

        def valid():
            self.sync.guard()
            if guide is None:
                return self.at_waypoint()
            age = self.landing["max_age_s"]
            frame = io.get("target", age)
            return (time.monotonic()-started < min(age, .12) and
                    io.state == "VEL_CTRL" and io.get("ready") is True and
                    guide.locked(now(), time.monotonic()) and not guide.auxiliary and
                    frame is not None and frame.metric_valid and frame.detected and
                    frame.reason == "ok" and frame.header.frame_id == guide.frame and
                    -.03 <= now()-frame.header.stamp.to_sec() <= age)

        if not valid():
            raise StopMission("Lost approach before landing")
        self.requested_land = True
        rpc("land", allowed=valid)
        io.goal = None
        io.enable.publish(False)
        io.phase("LAND_TARGET" if guide is None else "LAND_HOME")

    def touchdown(self, target):
        io = self.link
        io.ctrl.check()
        pose, speed = io.telemetry()
        fcu = io.fcu_state()
        if now()-self.land_time > self.route["landing_timeout_s"] and not self.landed:
            raise StopMission("Missing landing confirmation")
        if io.state != "LANDED":
            if self.landed or io.state not in ("POSE_CTRL" if target else "VEL_CTRL", "LANDING"):
                raise StopMission("Unconfirmed touchdown: " + str(io.state))
            return False
        ext = io.get("extended", 1.3)
        if not self.landed and (fcu.armed or not io.on_ground() or
                                fcu.header.stamp.to_sec() <= self.land_time or
                                ext is None or ext.header.stamp.to_sec() <= self.land_time):
            return False
        if not self.landed and not samples_after_lock(pose, ext, fcu):
            return False
        if target:
            io.ground_check(True, "LANDED")
        elif (fcu.armed or not io.on_ground() or speed > .15 or abs(pose.xyz[2]) > .30 or
              np.linalg.norm(pose.xyz[:2]-self.pad[:2]) > .15):
            raise StopMission("Home touchdown not verified")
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

    def home(self):
        io = self.link
        guide = self.acquire(self.plan.inbound[-1])

        def locked():
            self.observe(guide, 0.)
            return self.at_waypoint() and not guide.auxiliary and guide.locked(now(), time.monotonic())

        self.sync.wait("ACQUIRE", locked)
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
