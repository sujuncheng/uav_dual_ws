"""A confirmed ground delivery and optional return, shared across platforms."""
import math
import time

import rospy
from precision_mission.link import StopMission, now, rpc
from precision_mission.mission import PrecisionFlight
from .aircraft import DeliveryFix, samples_after_lock
from .plan import target_ground_z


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
        self.transit_ready = False
        self.next_arrival_report = 0.

    def launch(self, returning):
        raise NotImplementedError

    def at_waypoint(self):
        io = self.link
        pose, speed = io.check(("POSE_CTRL",))
        if not io.owns_pose():
            raise StopMission("Goal ownership lost at barrier")
        # Only a settled transit waypoint can use the wider limits while waiting.
        kind = "transit_hold" if self.transit_ready else self.waypoint_kind
        limits = self.route["waypoint_arrival"][kind]
        error = math.dist(pose.xyz, self.destination[:3])
        stable = io.stable()
        ready = stable and error <= limits["distance_m"] and speed <= limits["speed_mps"]
        self.transit_ready = self.waypoint_kind == "transit" and ready
        instant = time.monotonic()
        if not ready and instant >= self.next_arrival_report:
            rospy.loginfo("[waypoint] %s %s base_stable=%s distance=%.3f/%.3f m speed=%.3f/%.3f m/s",
                          self.destination_stage, kind, stable, error, limits["distance_m"],
                          speed, limits["speed_mps"])
            self.next_arrival_report = instant + 2.
        return ready

    def waypoints(self, returning):
        route = self.plan.outbound
        if returning:
            if self.link.delivery_fix is None:
                raise StopMission("Missing return departure")
            route = (self.link.delivery_fix.departure, *self.plan.inbound[1:])
        for i, point in enumerate(route):
            label = ("BACK_%d" % (len(route)-i)) if returning else "OUT_%d" % (i+1)
            # go() still rechecks the previous waypoint with its own limits.
            self.go(point, label, previous_ready=self.at_waypoint)
            self.destination, self.destination_stage = point, label
            self.waypoint_kind = "takeoff" if i == 0 else "approach" if i == len(route)-1 else "transit"
            self.transit_ready = False
            self.next_arrival_report = 0.
            self.sync.wait(label, self.at_waypoint)

    def land_request(self, guide, *, target=False):
        io = self.link

        def valid():
            self.sync.guard()
            self.check_deadline()
            pose, speed = io.check(("POSE_REF",))
            return (io.ref_owned and io.navigation_fresh() and io.last_reference and
                    time.monotonic()-io.last_reference[1] < .12 and guide.handoff_valid(pose, speed))

        def dispatched():
            self.land_time = now()
            self.locked_at = None
            self.requested_land = True

        # A slow ROS lookup must not starve the final POSE_REF stream.
        rpc("land", allowed=valid, maintain=lambda: self.tracking_step(guide),
            pending=self.sync.guard, on_dispatch=dispatched)
        io.end_approach()
        io.goal = None
        io.enable.publish(False)
        io.phase("LAND_TARGET" if target else "LAND_HOME")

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
            if self.locked_at is not None or io.state not in ("POSE_REF", "LANDING"):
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

    def visual_land(self, *, target):
        io = self.link
        stage = "ACQUIRE_TARGET" if target else "ACQUIRE"
        point = self.plan.target if target else self.plan.inbound[-1]
        compensate = target and self.route.get("drop_enabled", True) and self.route.get("vision_enabled", True)
        offset = io.servo["position_flu_m"] if compensate else (0., 0.)
        guide = self.acquire(point, phase=stage, offset_flu=offset)
        if target:
            # Retain the route's cruise height and heading, but ascend over the corrected XY.
            departure = (*guide.aim_xy, *point[2:])
            io.check_position(departure[:3])
            # The expected resting height comes from the surveyed step, independent of visual depth.
            io.delivery_fix = DeliveryFix(tuple(guide.target[:2]), departure, target_ground_z(self.landing))
            rospy.loginfo("Delivery pad XY=(%.3f, %.3f), airframe XY=(%.3f, %.3f), yaw %.2f deg",
                          *io.delivery_fix.pad_xy, *guide.aim_xy, guide.yaw_goal)
        else:
            self.pad = guide.target.copy()

        # Keep this acquisition's hold alive until both pilots have a fresh lock.
        self.sync.wait(stage, lambda: self.hold_for_peer(guide))
        self.track(guide)
        self.land_request(guide, target=target)
        self.sync.wait("LAND_TARGET" if target else "VISUAL_LAND", lambda: self.touchdown(target))

    def deliver(self):
        io = self.link
        self.visual_land(target=True)

        def safe():
            if not self.landed:
                raise StopMission("No authorized landing")
            return io.ground_check(True, "LANDED")

        if not self.route.get("drop_enabled", True):
            if not safe():
                raise StopMission("Target landing not confirmed")
            self.delivery_complete = True
            return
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

    def complete(self):
        if self.sync.stage != "COMPLETE":
            raise StopMission("Unexpected final stage " + self.sync.stage)
        self.link.phase("COMPLETE")
        end = time.monotonic()+.7
        while time.monotonic() < end and not rospy.is_shutdown():
            self.sync.publish(True)
            time.sleep(.025)

    def run(self):
        self.launch(False)
        self.waypoints(False)
        self.deliver()
        if self.route["return_after_delivery"]:
            self.launch(True)
            self.waypoints(True)
            self.visual_land(target=False)
        self.complete()
