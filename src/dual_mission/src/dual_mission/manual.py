"""Physical operations. Only the initial launch is pilot-initiated."""
from contextlib import nullcontext
import time

from mavros_msgs.msg import ExtendedState, SysStatus
import rospy
from std_msgs.msg import String

from precision_mission.link import StopMission, now
from .aircraft import GroundLink, TAKEOFF_STATES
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

    def begin_manual(self):
        """Called once after the joint, disarmed PREPARE check and before notifying pilots."""
        self.monitor_ground = False
        self.seen_arm = self.seen_offboard = False
        self.manual_since = time.monotonic()
        self.pending_air_since = None
        self.reported_air = False
        self.camera_wait_since = None

    def manual_ready(self):
        self.ctrl.check()
        fcu = self.fcu_state()
        state = self.state
        if state not in ("WAIT_OFFBOARD", "HOVER"):
            raise StopMission("Controller left the manual handover state: %s" % state)
        if self.seen_arm and not fcu.armed:
            raise StopMission("Manual arm withdrawn")
        self.seen_arm = self.seen_arm or fcu.armed
        controlled = fcu.armed and fcu.mode == "OFFBOARD"
        if self.seen_offboard and not controlled:
            raise StopMission("Manual OFFBOARD authority withdrawn")
        self.seen_offboard = self.seen_offboard or controlled

        pose, speed = self.telemetry()
        x, y, z = pose.xyz
        dxy = distance((0., 0.), pose.xyz)
        limits = self.cfg["manual_takeoff"]
        xy_max, z_max, speed_max = (limits[k] for k in ("max_xy_m", "max_z_m", "max_speed_mps"))
        landed, detail = self.landing_report()
        failures = []
        if landed not in TAKEOFF_STATES:
            failures.append("invalid takeoff state")
        if z < -.30 or z > z_max:
            failures.append(f"z outside [-0.30,{z_max:.2f}]m")
        if speed > speed_max:
            failures.append(f"speed>{speed_max:.2f}m/s")
        if dxy > xy_max:
            failures.append(f"dxy>{xy_max:.2f}m")

        # ExtendedState can precede the new armed/OFFBOARD heartbeat. Wait at
        # most one report interval for convergence, without authorizing motion.
        airborne = landed in (ExtendedState.LANDED_STATE_TAKEOFF, ExtendedState.LANDED_STATE_IN_AIR)
        if airborne and not controlled:
            if self.pending_air_since is None:
                self.pending_air_since = time.monotonic()
                rospy.logwarn("[%s] %s，等待飞控确认解锁与 OFFBOARD，暂不放行", self.sync.name, detail)
            if time.monotonic() - self.pending_air_since >= 1.3:
                failures.append("airborne without armed OFFBOARD confirmation")
        else:
            self.pending_air_since = None

        if failures:
            raise StopMission(
                f"Manual takeoff handover rejected ({', '.join(failures)}) {detail} "
                f"map_xyz=({x:.4f},{y:.4f},{z:.4f})m ref_xy=(0.0000,0.0000)m "
                f"dxy={dxy:.4f}m speed={speed:.4f}m/s "
                f"armed={fcu.armed} mode={fcu.mode} ctrl={state}")
        if not self.connected():
            # One invalid CameraInfo/image pair withdraws camera_ready. Allow a
            # short recovery only while disarmed and still on the ground.
            if fcu.armed or airborne or not self.connected(require_camera=False):
                raise StopMission("Peripheral or controller unavailable at manual handover")
            if self.camera_wait_since is None:
                self.camera_wait_since = time.monotonic()
                rospy.logwarn("[%s] 相机暂未就绪，保持锁桨，等待有效图像和内参", self.sync.name)
            if time.monotonic()-self.camera_wait_since >= 1.3:
                raise StopMission("Camera readiness lost before manual takeoff")
            return False
        self.camera_wait_since = None
        if not controlled or not self.confirmed_since("HOVER", True, self.manual_since):
            return False
        if airborne and not self.reported_air:
            self.reported_air = True
            rospy.loginfo("[%s] MANUAL_OUT 起飞过渡 %s z=%.3f m dxy=%.3f m speed=%.3f m/s，等待双机放行",
                          self.sync.name, detail, z, dxy, speed)
        return True


class PhysicalPilot(RoundTrip):
    def at_waypoint(self):
        if not super().at_waypoint():
            return False
        # A local height estimate alone cannot release either first horizontal leg.
        if self.destination_stage in ("OUT_1", "BACK_%d" % len(self.plan.inbound)):
            ext = self.link.get("extended", 1.3)
            return (ext is not None and -.08 <= now()-ext.header.stamp.to_sec() <= 1.3 and
                    ext.landed_state == ExtendedState.LANDED_STATE_IN_AIR)
        return True

    def launch(self, returning):
        io = self.link
        if returning:
            if self.sync.stage != "RESTART" or not (self.landed and self.delivery_complete):
                raise StopMission("Return without completed target ground phase")
            io.ground_check(True, "LANDED")
            io.phase("REPLACE_CONTROLLER")
            rospy.logwarn("目标点地面流程已完成。正在更换控制器，检查通过后自动解锁返航。请勿靠近或手动解锁。")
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

        if not returning and io.cfg.get("drop_enabled", True):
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

        io.begin_manual()
        io.phase("MANUAL_OUT")
        limits = io.cfg["manual_takeoff"]
        rospy.logwarn("[%s] MANUAL_OUT 两位飞手分别确认首次解锁与 OFFBOARD，请勿手动拉升或横移。"
                      "双机 HOVER 后先飞垂直首点。交接上限 XY %.2f m，Z %.2f m，速度 %.2f m/s。"
                      "%s", self.sync.name, limits["max_xy_m"], limits["max_z_m"], limits["max_speed_mps"],
                      "目标点地面流程完成后将自动解锁返航，无需二次操作。" if io.cfg["return_after_delivery"] else
                      "目标点地面流程完成后结束，不再起飞。")
        self.sync.wait("MANUAL_OUT", io.manual_ready)


def report_abort(sync, run, mission, message):
    """Keep the original cause even if ROS or the pause service is already unavailable."""
    if not rospy.is_shutdown():
        try:
            sync.publish(error=message)
        except Exception as exc:
            rospy.logwarn("Could not notify leader of abort: %s", exc)
        rospy.logerr("[%s] %s 双机任务中止，不会自动恢复。请飞手立即核实两机状态并接管，"
                     "切勿等待自动返航或降落。原因 %s", sync.name, sync.stage, message)
        if mission:
            try:
                mission.abort()
            except Exception as exc:
                rospy.logwarn("Could not confirm local pause: %s", exc)
    try:
        (run/"abort.txt").write_text(f"{sync.name} {sync.stage} {message}\n", encoding="utf-8")
    except OSError as exc:
        rospy.logwarn("Could not save pilot abort log: %s", exc)
    for _ in range(10):
        if rospy.is_shutdown():
            break
        try:
            sync.publish(error=message)
        except Exception as exc:
            rospy.logwarn("Could not repeat abort notification: %s", exc)
            break
        time.sleep(.04)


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
            report_abort(sync, run, mission, str(exc) or repr(exc))
            raise
    return 0
