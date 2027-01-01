"""The leader only authorizes a transition while both live reports agree."""
import math

from .plan import NAMES, check_delivery, distance, stages


class Abort(RuntimeError):
    pass


class Barrier:
    def __init__(self, cfg, routes, run_id, now, wall, *, landing_radius=None):
        self.cfg, self.routes, self.run_id = cfg, routes, run_id
        self.landing_radius = landing_radius
        self.drop_enabled = cfg.get("drop_enabled", True)
        self.steps = stages(routes[NAMES[0]], return_after_delivery=cfg["return_after_delivery"],
                            drop_enabled=self.drop_enabled)
        self.physical = "MANUAL_OUT" in self.steps
        self.step = 0
        self.reports = {}
        self.last_goals = {}
        self.current_goals = {}
        self.uav2_stamp = None
        self.together = self.released = None
        self.start_wall = self.last_clock_wall = wall
        self.start = self.clock = self.execute_at = now

    @property
    def stage(self):
        return self.steps[self.step]

    def accept(self, name, report, now, wall):
        if name not in NAMES or report.run_id != self.run_id or report.vehicle != name:
            return False
        remote = self.physical and name == "uav2"
        # A remote pilot echoes our own clock. Its original header and goal
        # stay in the pilot's clock, including when it is a few seconds ahead.
        stamp = (report.leader_stamp if remote else report.header.stamp).to_sec()
        if not (report.header.stamp and 0 < stamp and -.05 <= now-stamp <= self.cfg["heartbeat_timeout_s"]):
            return False
        if remote:
            # During the scheduled SYNC -> ARM transition pilots keep reporting
            # SYNC until execution. Echo those packets without reusing readiness.
            if self.uav2_stamp is not None and report.header.stamp <= self.uav2_stamp:
                return False
            self.uav2_stamp = report.header.stamp
        if report.step < self.step:
            # A pilot may veto a transition before consuming the new order.
            # Propagate that fresh error immediately, but never reuse old readiness.
            if report.step == self.step-1 and report.stage == self.steps[report.step] and report.error:
                raise Abort("%s %s: %s" % (name, report.stage, report.error))
            return False
        if report.step != self.step or report.stage != self.stage:
            raise Abort("Unexpected %s step or stage" % name)
        old = self.reports.get(name)
        if old and report.header.stamp <= old[2].header.stamp:
            return False
        if report.error:
            raise Abort("%s %s: %s" % (name, self.stage, report.error))
        if self.stage.startswith("SYNC_") and report.ready:
            if abs(report.arm_at.to_sec()-self.execute_at) > 1.e-7:
                raise Abort(name+" acknowledged a different arming time")
        if self.stage.startswith(("OUT_", "BACK_")) and report.ready:
            goal = report.goal_stamp.to_sec()
            if not goal or goal <= self.last_goals.get(name, 0.) or goal > report.header.stamp.to_sec()+.05:
                raise Abort("Arrival without a fresh goal stamp")
            if self.current_goals.setdefault(name, goal) != goal:
                raise Abort("Changed goal while at a waypoint barrier")
        if not report.ready:
            self.together = None
        self.reports[name] = (stamp, wall, report)
        return True

    def _deadline(self):
        cfg = self.cfg
        if self.stage in ("PREPARE", "RESTART", "OFFBOARD_OUT", "OFFBOARD_BACK", "MANUAL_OUT"):
            delay_stage = "RESTART" if self.physical else "OFFBOARD_BACK"
            return cfg["startup_timeout_s"] + (cfg["relaunch_delay_s"] if self.stage == delay_stage else 0.)
        if self.stage in ("ACQUIRE_TARGET", "LAND_TARGET", "ACQUIRE", "VISUAL_LAND"):
            delay = cfg["post_disarm_delay_s"] if self.stage == "LAND_TARGET" else 0.
            return cfg["landing_timeout_s"] + 60 + delay
        if self.stage in ("RELEASE", "CLOSE"):
            return 8 + cfg["open_s"]
        if self.stage.startswith(("SYNC_", "ARM_", "COMPLETE")):
            return 8
        return cfg["waypoint_timeout_s"] + cfg["hold_s"]

    def _hold_time(self):
        if self.stage.startswith(("OUT_", "BACK_")):
            return self.cfg["hold_s"]
        if self.stage == "LAND_TARGET" and self.drop_enabled:
            return self.cfg["post_disarm_delay_s"]
        if self.stage == "RELEASE":
            return self.cfg["open_s"]
        if self.stage.startswith("SYNC_"):
            return .10
        return .16

    def update(self, now, wall):
        if now < self.clock or wall-self.last_clock_wall > 2.:
            raise Abort("Lost or reversed ROS clock")
        if now > self.clock:
            self.last_clock_wall = wall
            self.clock = now
        if now-self.start > self._deadline() or wall-self.start_wall > 3*self._deadline()+5:
            raise Abort(self.stage + " timed out")
        limit = self.cfg["heartbeat_timeout_s"]
        syncing = self.stage.startswith("SYNC_")
        if syncing and now > self.execute_at-.10:
            raise Abort("Missing joint arming confirmation in "+self.stage)
        fresh = True
        positions = []
        for name in NAMES:
            if name not in self.reports:
                if self.step and wall-self.start_wall > limit:
                    raise Abort(name + " did not enter " + self.stage)
                fresh = False
                continue
            stamp, received, report = self.reports[name]
            age = max(now-stamp, wall-received)
            if age > limit:
                raise Abort(name + " heartbeat expired in " + self.stage)
            if report.pose_valid:
                p = report.local_position
                if not all(math.isfinite(x) for x in (p.x, p.y, p.z)):
                    raise Abort("Invalid local pose")
                positions.append(self.routes[name].field((p.x, p.y)))
            else:
                if self.stage != "PREPARE":
                    raise Abort(name + " lost localization")
                fresh = False
            fresh = fresh and report.ready and age <= (.10 if syncing else .20)
        if len(positions) == 2 and distance(*positions) < self.cfg["min_separation_m"]:
            raise Abort("Aircraft below minimum horizontal separation")
        if not fresh:
            self.together = None
            return False
        # Manual split launches also pass this gate, even without --check-pair.
        # Recheck both return legs with the actual compensated fixes before either descent.
        visual = self.stage == "ACQUIRE_TARGET"
        if (self.stage == "PREPARE" and self.physical) or visual:
            endpoints = {n: self.reports[n][2].delivery_xy_m for n in NAMES}
            radius = self.landing_radius if visual else None
            if not self.cfg.get("vision_enabled", True):
                radius = 0.  # Both phases must report exactly the configured target XY.
            if visual and radius is None:
                raise Abort("Missing target landing radius")
            try:
                check_delivery(self.routes, endpoints, self.cfg["min_separation_m"], visual_radius=radius)
            except ValueError as exc:
                raise Abort(str(exc)) from exc
        if self.together is None:
            self.together = now
            # With no actuator, start the return delay at joint grounded/disarmed readiness.
            if self.stage == ("RELEASE" if self.drop_enabled else "LAND_TARGET"):
                self.released = now
        if now-self.together < self._hold_time():
            return False
        # Keep physical aircraft disarmed in RESTART during any remaining
        # delivery delay. Do not leave them waiting in OFFBOARD for minutes.
        if self.physical and self.stage == "RESTART":
            if self.released is None:
                raise Abort("Return without joint ground confirmation")
            if now < self.released+self.cfg["relaunch_delay_s"]:
                return False
        # Propose the time in advance, so a normal handshake fits inside the configured delay.
        if self.stage == "OFFBOARD_BACK" and now+.50 < self.released+self.cfg["relaunch_delay_s"]:
            return False
        if syncing and now < self.execute_at-.17:
            return False
        if self.stage == "COMPLETE":
            return True
        self.step += 1
        self.start_wall = wall
        self.start = now
        if self.stage.startswith("SYNC_"):
            self.execute_at = now+.45
            if self.stage == "SYNC_BACK":
                self.execute_at = max(self.execute_at, self.released+self.cfg["relaunch_delay_s"])
        elif not syncing:
            self.execute_at = now
        # SYNC -> ARM keeps precisely the time acknowledged by both vehicles.
        self.together = None
        self.last_goals.update(self.current_goals)
        self.current_goals.clear()
        self.reports.clear()
        return False
