"""Physical flights use pilot-initiated OFFBOARD and arming on each leg."""
from contextlib import nullcontext
import time

import rospy
from std_msgs.msg import String

from precision_mission.link import StopMission
from .aircraft import GroundLink
from .channel import Channel
from .flight import RoundTrip
from .network import share_publisher
from .plan import distance
from .preflight import check_platform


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
        if site.team["physical_verified"] is not True or route.vehicle["environment"] != "physical":
            raise StopMission("Physical profile has not been approved")
        self.site = site
        super().__init__(sync, ExternalController(self), route, site.cfg)
        self.subscribe("/uav_ctrl/localization_status", String, lambda m: self.save("localization", m.data))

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

    def manual_ready(self, returning):
        self.ctrl.check()
        if not self.connected():
            raise StopMission("Peripheral or controller unavailable at manual handover")
        fcu = self.fcu_state()
        if self.state not in ("WAIT_OFFBOARD", "HOVER"):
            raise StopMission("Controller left the manual handover state")
        if self.seen_arm and not fcu.armed:
            raise StopMission("Manual arm withdrawn")
        self.seen_arm = self.seen_arm or fcu.armed
        pose, speed = self.telemetry()
        start = self.route.inbound[0] if returning else (0., 0.)
        if (not self.on_ground() or abs(pose.xyz[2]) > .30 or speed > .15 or
                distance(start, pose.xyz) > .18):
            raise StopMission("Aircraft moved before both pilots were ready")
        return fcu.armed and fcu.mode == "OFFBOARD" and self.state == "HOVER" and self.get("ready") is True


class ManualPilot(RoundTrip):
    def launch(self, returning):
        io = self.link
        if returning:
            if not (self.landed and self.drop_attempted):
                raise StopMission("Return without a completed ground delivery")
            io.ground_check(True, "LANDED")
            io.phase("REPLACE_CONTROLLER")
            rospy.logwarn("两机投放已闭合。保持锁桨和定位。等待更换本机控制器，看到 MANUAL_BACK 后再确认返航。")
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
                raise StopMission("Unexpected controller state before manual authorization")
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
        io.monitor_ground = False
        io.seen_arm = False
        stage = "MANUAL_BACK" if returning else "MANUAL_OUT"
        io.phase(stage)
        rospy.logwarn("[%s] %s 双方就绪。由两位飞手分别确认解锁与 OFFBOARD，双机 HOVER 后才发航点。",
                      self.sync.name, stage)
        self.sync.wait(stage, lambda: io.manual_ready(returning))


def fly_physical(name, run, site):
    sync = Channel(name, run.name, site.routes[name], site.cfg, "none")
    bridge = share_publisher(site, sync.reports) if name == "uav2" else nullcontext()
    mission = None
    with bridge:
        try:
            rospy.loginfo("[%s] 等待本轮协调节点 %s", name, run.name)
            sync.start(site.cfg["startup_timeout_s"])
            mission = ManualPilot(PhysicalAircraft(sync, site), site.landing)
            mission.run()
        except Exception as exc:
            if not rospy.is_shutdown():
                message = str(exc) or repr(exc)
                sync.publish(error=message)
                if mission:
                    mission.abort()
                for _ in range(10):
                    sync.publish(error=message)
                    time.sleep(.04)
            raise
    return 0
