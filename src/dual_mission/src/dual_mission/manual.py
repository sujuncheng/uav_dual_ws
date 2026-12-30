"""Physical operations. Only the initial launch is pilot-initiated."""
from contextlib import nullcontext
import time

from mavros_msgs.msg import ExtendedState, SysStatus
import rospy
from std_msgs.msg import String

from precision_mission.link import StopMission, now
from .aircraft import GroundLink
from .channel import Channel
from .flight import RoundTrip
from .network import share_publisher
from .plan import distance
from .preflight import check_platform
from .relaunch import ReturnLaunch


class ExternalController:
    """Read-only handle. The operator owns the controller across interruptions."""
    def __init__(self, io):
        self.io = io

    def check(self):
        if self.io.get("localization") != "OK" or not self.io.state:
            raise StopMission("Missing controller status or degraded LIO localization")


class PhysicalAircraft(GroundLink):
    def __init__(self, sync, site):
        route = site.routes[sync.name]
        if site.cfg["physical_verified"] is not True or route.vehicle["environment"] != "physical":
            raise StopMission("Physical profile has not been approved")
        self.site = site
        self.return_arm_attempted = False
        super().__init__(sync, ExternalController(self), route, site.cfg)
        self.subscribe("/uav_ctrl/localization_status", String, lambda m: self.save("localization", m.data))
        self.subscribe("/mavros/sys_status", SysStatus, lambda m: self.save("system_status", m))

    def verify(self):
        # Link verifies before creating its command publishers.
        self.controller_uri = check_platform(self.site, self.sync.name)
        return self.site.controls[self.sync.name]

    def verify_ownership(self):
        return check_platform(self.site, self.sync.name, owner=rospy.get_name())

    def write_servo(self, opened, check, pending_check=None):
        self.ctrl.check()
        allowed = ("RELEASE",) if opened else ("PREPARE", "CLOSE")
        if self.sync.stage not in allowed:
            raise StopMission("Invalid physical servo stage")
        if self.verify_ownership() != self.controller_uri:
            raise StopMission("Controller changed before servo write")
        super().write_servo(opened, check, pending_check)

    def manual_ready(self):
        self.ctrl.check()
        if not self.connected():
            raise StopMission("Peripheral or controller unavailable at manual handover")
        fcu = self.fcu_state()
        state = self.state
        if state not in ("WAIT_OFFBOARD", "HOVER"):
            raise StopMission("Controller left the manual handover state: %s" % state)
        if self.seen_arm and not fcu.armed:
            raise StopMission("Manual arm withdrawn")
        self.seen_arm = self.seen_arm or fcu.armed
        pose, speed = self.telemetry()
        start = (0., 0.)
        x, y, z = pose.xyz
        dxy = distance(start, pose.xyz)
        ground_error = self.ground_error()
        failures = [ground_error] if ground_error else []
        if abs(z) > .30:
            failures.append("|z|>0.30m")
        if speed > .15:
            failures.append("speed>0.15m/s")
        if dxy > .18:
            failures.append("dxy>0.18m")
        if failures:
            raise StopMission(
                f"Ground handover rejected ({', '.join(failures)}) "
                f"map_xyz=({x:.4f},{y:.4f},{z:.4f})m ref_xy=({start[0]:.4f},{start[1]:.4f})m "
                f"dxy={dxy:.4f}m speed={speed:.4f}m/s "
                f"armed={fcu.armed} mode={fcu.mode} ctrl={state}")
        return fcu.armed and fcu.mode == "OFFBOARD" and self.state == "HOVER" and self.get("ready") is True


class PhysicalPilot(RoundTrip):
    def at_waypoint(self):
        if not super().at_waypoint():
            return False
        # An altitude estimate alone cannot release the first horizontal return leg.
        if self.sync.stage == "BACK_%d" % len(self.plan.inbound):
            ext = self.link.get("extended", 1.3)
            return (ext is not None and -.08 <= now()-ext.header.stamp.to_sec() <= 1.3 and
                    ext.landed_state == ExtendedState.LANDED_STATE_IN_AIR)
        return True

    def launch(self, returning):
        io = self.link
        if returning:
            if self.sync.stage != "RESTART" or not (self.landed and self.drop_attempted and self.delivery_complete):
                raise StopMission("Return without a completed ground delivery")
            io.ground_check(True, "LANDED")
            io.phase("REPLACE_CONTROLLER")
            rospy.logwarn("两机投放及闭合回执齐全。正在更换控制器，检查通过后自动解锁返航。请勿靠近或手动解锁。")
            io.goal = None
            self.requested_land = self.landed = False
        else:
            io.phase("PREPARE_OUT")

        # RESTART may temporarily have no uav_ctrl. FCU, pose and ground evidence must stay live.
        end = time.monotonic()+io.cfg["startup_timeout_s"]
        while True:
            self.sync.guard()
            if returning:
                io.ground_check(True)
            if io.state in ("LINK_LOST", "LAND_FAILED", "RELEASED", "DISARMED", "HOVER", "POSE_CTRL", "POSE_REF", "VEL_CTRL"):
                raise StopMission("Unexpected controller state before launch authorization")
            if io.state == "WAIT_OFFBOARD" and io.connected() and io.get("localization") == "OK" and io.on_ground():
                io.ground_check(returning, "WAIT_OFFBOARD")
                uri = io.verify_ownership()
                if (returning and uri == io.controller_uri) or (not returning and uri != io.controller_uri):
                    raise StopMission("Wrong controller session for this leg")
                io.controller_uri = uri
                break
            if time.monotonic() >= end:
                raise StopMission("Timed out waiting for a healthy physical controller")
            time.sleep(.025)

        if not returning:
            io.phase("INIT_CLOSED")
            io.write_servo(False, lambda: io.ground_check(False, "WAIT_OFFBOARD"))

        def prepared():
            io.ctrl.check()
            return io.ground_check(returning, "WAIT_OFFBOARD") and io.connected()

        self.sync.wait("RESTART" if returning else "PREPARE", prepared)
        if not prepared():
            raise StopMission("Preflight readiness withdrawn")
        if io.ground_fault:
            raise StopMission(io.ground_fault)
        if returning:
            ReturnLaunch(self).run()
            return

        io.monitor_ground = False
        io.seen_arm = False
        io.phase("MANUAL_OUT")
        rospy.logwarn("[%s] MANUAL_OUT 等待两位飞手分别确认首次解锁与 OFFBOARD。"
                      "两机须保持地面静止。投放后将自动解锁返航，无需二次操作。", self.sync.name)
        self.sync.wait("MANUAL_OUT", io.manual_ready)


def fly_physical(name, run, site):
    sync = Channel(name, run.name, site.routes[name], site.cfg, "none")
    bridge = share_publisher(site, sync.reports) if name == "uav2" else nullcontext()
    mission = None
    with bridge:
        try:
            rospy.loginfo("[%s] 等待本轮协调节点 %s", name, run.name)
            sync.start(site.cfg["startup_timeout_s"])
            mission = PhysicalPilot(PhysicalAircraft(sync, site), site.landing)
            mission.run()
        except Exception as exc:
            if not rospy.is_shutdown():
                message = str(exc) or repr(exc)
                sync.publish(error=message)
                if mission:
                    mission.abort()
                rospy.logerr("[%s] %s 双机任务中止，不会自动恢复。请飞手立即核实两机状态并接管，"
                             "切勿等待自动返航或降落。原因 %s", name, sync.stage, message)
                for _ in range(10):
                    sync.publish(error=message)
                    time.sleep(.04)
                # Visible pilots write to the terminal. Keep evidence even when SSH closes.
                try:
                    (run/"abort.txt").write_text(f"{name} {sync.stage} {message}\n", encoding="utf-8")
                except OSError as err:
                    rospy.logwarn("Could not save pilot abort log: %s", err)
            raise
    return 0
