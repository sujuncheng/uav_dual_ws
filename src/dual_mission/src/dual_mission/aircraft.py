"""One controller per flight, one owning ROS pilot on each aircraft."""
from dataclasses import dataclass
import signal
import subprocess
import threading
import time

from mavros_msgs.msg import ExtendedState, SysStatus
from mavros_msgs.srv import CommandBool, SetMode
import rosgraph
import roslib.packages
import rospy
from std_msgs.msg import Time
from precision_mission.guard import check_reference_input, check_reference_limits
from precision_mission.link import Link, StopMission, now
from precision_vision.model import load_yaml

from .plan import distance
from .sitl import remaps


# MAVLink SYS_STATUS. PX4 reports PREARM_CHECK in sensors_health only.
BATTERY = 1 << 25
PREARM_CHECK = 1 << 28
TAKEOFF_STATES = (ExtendedState.LANDED_STATE_ON_GROUND,
                  ExtendedState.LANDED_STATE_TAKEOFF, ExtendedState.LANDED_STATE_IN_AIR)


def samples_after_lock(pose, extended, locked_at):
    """The first disarmed heartbeat is a fixed lower bound, in ROS seconds."""
    return min(pose.stamp, extended.header.stamp.to_sec()) >= locked_at


class Controller:
    """The base controller's LANDED is terminal. Keep PX4 and its local frame alive."""
    def __init__(self, name, run, config):
        self.name, self.run, self.process = name, run, None
        self.params = load_yaml(config)
        self.params.update(if_physical=False, use_ext_odom=False, sim_auto_start=False,
                           if_modify_vel_param=False, goal_heartbeat_timeout=1.)
        self.binary, = roslib.packages.find_node("uav_ctrl", "uav_ctrl_node")
        self.prefix = "/"+name+"/uav_ctrl_node"

    def start(self, leg):
        if self.process is not None:
            raise StopMission("Controller already running")
        rospy.set_param(self.prefix, self.params)
        with (self.run/(self.name+"_"+leg+".log")).open("w") as log:
            self.process = subprocess.Popen(
                [self.binary, "__name:=uav_ctrl_node", "__ns:=/"+self.name] + remaps(self.name),
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def check(self):
        if self.process is None or self.process.poll() is not None:
            raise StopMission("Base controller exited")

    def stop(self, guard=None):
        proc = self.process
        if proc is None:
            return
        try:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            end = time.monotonic()+4.
            while proc.poll() is None:
                if guard:
                    guard()
                if time.monotonic() > end:
                    raise StopMission("Controller shutdown timeout")
                time.sleep(.025)
            if guard and proc.returncode != 0:
                raise StopMission("Unexpected controller exit %s" % proc.returncode)
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(2.)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            self.process = None


def call_once(service, kind, args, guard, before_send=None):
    """Bounded service call. Never retry an arming request of uncertain outcome."""
    rospy.wait_for_service(service, timeout=1.)
    proxy = rospy.ServiceProxy(service, kind)
    result, errors = [], []
    finished, cancelled = threading.Event(), threading.Event()

    def invoke():
        try:
            if before_send:
                before_send()
            if cancelled.is_set() or time.monotonic() >= end or rospy.is_shutdown():
                raise StopMission("Request cancelled before dispatch")
            result.append(proxy(*args))
        except Exception as exc:
            errors.append(exc)
        finally:
            finished.set()

    guard()
    end = time.monotonic()+2.
    threading.Thread(target=invoke, daemon=True).start()
    try:
        while not finished.wait(.025):
            guard()
            if time.monotonic() > end:
                raise StopMission("Unconfirmed service: " + service)
    finally:
        cancelled.set()
    if errors:
        raise StopMission("%s: %s" % (service, errors[0])) from errors[0]
    if not result:
        raise StopMission("No response: " + service)
    return result[0]


@dataclass(frozen=True)
class DeliveryFix:
    """Local board centre for release, and airframe waypoint for the return ascent."""
    pad_xy: tuple
    departure: tuple
    ground_z_m: float = 0.


class GroundLink(Link):
    def __init__(self, sync, ctrl, route, cfg):
        self.sync, self.ctrl, self.route, self.cfg = sync, ctrl, route, cfg
        self.monitor_ground = False
        self.ground_fault = None
        self.delivery_fix = None
        super().__init__(route.vehicle["environment"], route.vehicle.get("servo"),
                         vision_enabled=cfg["vision_enabled"])
        self.subscribe("/mavros/extended_state", ExtendedState, self._extended)
        self.sync.link = self

    def save(self, key, value):
        if self.monitor_ground:
            if key == "fcu" and (value.armed or not value.connected):
                self.ground_fault = (f"Unexpected rearm or link loss on ground: connected={value.connected} "
                                     f"armed={value.armed} mode={value.mode}")
            if key == "extended" and value.landed_state != ExtendedState.LANDED_STATE_ON_GROUND:
                self.ground_fault = f"Ground status withdrawn: landed_state={value.landed_state}"
        super().save(key, value)

    def _extended(self, msg):
        stamp = msg.header.stamp.to_sec()
        prev = self.get("extended", 2.)
        if (stamp > 0 and -.08 <= now()-stamp <= 1. and
                (prev is None or stamp > prev.header.stamp.to_sec())):
            self.save("extended", msg)

    def flight_guard(self):
        self.sync.guard()
        self.ctrl.check()
        if self.approach_limits is not None:
            ext = self.get("extended", 1.3)
            if (ext is None or not -.08 <= now()-ext.header.stamp.to_sec() <= 1.3 or
                    ext.landed_state != ExtendedState.LANDED_STATE_IN_AIR):
                raise StopMission("Missing airborne confirmation during pad approach")
        return super().flight_guard()

    def landing_report(self):
        """Read one extended-state sample and validate both receipt and FCU time."""
        msg = self.get("extended", 1.3)
        if msg is None:
            return None, "extended_state missing or no update within 1.30s"
        age = now()-msg.header.stamp.to_sec()
        if not -.08 <= age <= 1.3:
            return None, f"extended_state stamp age={age:.3f}s outside [-0.08,1.30]s"
        return msg.landed_state, f"landed_state={msg.landed_state} age={age:.3f}s"

    def on_ground(self):
        state, _ = self.landing_report()
        return state == ExtendedState.LANDED_STATE_ON_GROUND

    def rest_error(self, pose, speed, target, *, departure_xy=None, home_xy=None):
        """Check geometry independently of the disarm and controller interlocks."""
        if target and self.delivery_fix is None:
            return "Missing delivery fix"
        expected_z = self.delivery_fix.ground_z_m if target else 0.
        if abs(pose.xyz[2] - expected_z) > .30 or speed > .15:
            return "Unexpected motion or height on ground: z=%.4fm expected_z=%.4fm speed=%.4fm/s" % (
                pose.xyz[2], expected_z, speed)
        if departure_xy is not None:
            dxy = distance(pose.xyz, departure_xy)
            if dxy > .18:
                return "Return airframe outside departure radius: dxy=%.4fm" % dxy
        if target:
            outlet = self.cfg.get("drop_enabled", True) and self.cfg.get("vision_enabled", True)
            position = pose.xyz + pose.rotation @ self.servo["position_flu_m"] if outlet else pose.xyz
            dxy = distance(position, self.delivery_fix.pad_xy)
            if dxy > self.cfg["ground_xy_m"]:
                return "%s outside ground delivery radius: dxy=%.4fm limit=%.4fm" % (
                    "Outlet" if outlet else "Airframe", dxy, self.cfg["ground_xy_m"])
        elif home_xy is not None:
            dxy = distance(pose.xyz, home_xy)
            if dxy > .15:
                return "Home touchdown outside pad: dxy=%.4fm" % dxy
        elif distance(pose.xyz, (0, 0)) > .18:
            return "Unexpected takeoff origin"
        return None

    def ground_check(self, target, controller=None, *, departure_xy=None):
        """Gate actuator writes on independent ground, disarm, location and session evidence."""
        self.sync.guard()
        self.monitor_ground = True
        if self.ground_fault:
            raise StopMission(self.ground_fault)
        pose, speed = self.telemetry()
        if self.fcu_state().armed or not self.on_ground():
            raise StopMission("Not confirmed landed and disarmed")
        if controller and self.state != controller:
            raise StopMission("Expected %s at rest, got %s" % (controller, self.state))
        problem = self.rest_error(pose, speed, target, departure_xy=departure_xy)
        if problem:
            raise StopMission(problem)
        return True


class Aircraft(GroundLink):
    """Only used in the validated isolated SITL session."""
    def __init__(self, sync, ctrl, route, cfg):
        if route.vehicle["environment"] != "sim":
            raise StopMission("SITL control requires a simulated vehicle")
        self.ns = "/"+sync.name+"/"
        self.cut_height = None
        self.offboard_at = None
        self.arm_time = rospy.Publisher(self.ns+"arm_sent_at", Time, queue_size=1)
        super().__init__(sync, ctrl, route, cfg)
        self.subscribe(self.ns+"mavros/sys_status", SysStatus, lambda msg: self.save("system_status", msg))

    def verify(self):
        params = rospy.get_param(self.ctrl.prefix)
        if (params["if_physical"] is not False or params["sim_auto_start"] is not False or
                params["goal_heartbeat_timeout"] != 1. or not params["geofence"]["enable"]):
            raise StopMission("Invalid SITL controller settings")
        check_reference_limits(params)
        return params

    def _publish_reference(self, msg):
        # SITL only. Drop packets after acceptance to exercise the actual controller's watchdog.
        if (self.sync.name == "uav2" and self.sync.fault == "ref_loss"
                and self.sync.stage == "VISUAL_LAND" and self.ref_owned):
            if self.phase_name == "DESCEND" and self.cut_height is None:
                self.cut_height = msg.pose.position.z - .06
            if self.cut_height is not None and msg.pose.position.z <= self.cut_height:
                self.cut_height = float("inf")  # no more packets, including a subsequent HOLD
                return
        super()._publish_reference(msg)

    def verify_graph(self):
        self.verify()
        ns = self.ns
        pubs, subs, services = [dict(v) for v in rosgraph.Master(rospy.get_name()).getSystemState()]
        pilot, node = ns+"pilot", self.ctrl.prefix
        check_reference_input(subs, ns)
        if pubs.get(ns+"uav_ctrl/cmd_vel") or pubs.get("/uav_ctrl/cmd_vel"):
            raise StopMission("Unexpected velocity publisher")
        for topic in ("uav_ctrl/cmd_pose", "uav_ctrl/cmd_pose_ref", "uav_ctrl/cmd_touchdown", "uav_ctrl/goal_heartbeat",
                      "precision/enable_vision", "uav_servo/command"):
            expected = [] if topic == "uav_servo/command" and not self.servo else [pilot]
            if pubs.get(ns+topic, []) != expected or pubs.get("/"+topic):
                raise StopMission("Wrong pilot on "+topic)
        for topic, source in (("uav_ctrl/state", node), ("mavros/setpoint_raw/local", node),
                              ("mavros/state", ns+"mavros"), ("mavros/extended_state", ns+"mavros"),
                              ("mavros/sys_status", ns+"mavros"),
                              ("uav_servo/ack", "/recorder"),
                              ("camera/rgb/image_raw", "/gazebo"), ("camera/rgb/camera_info", "/gazebo")):
            if not self.servo and topic == "uav_servo/ack":
                continue
            if not self.vision_enabled and topic.startswith("camera/"):
                continue
            if pubs.get(ns+topic) != [source]:
                raise StopMission("Unexpected publisher on "+ns+topic)
        if self.vision_enabled and pubs.get(ns+"precision/target") != [ns+"vision"]:
            raise StopMission("Expected local vision on "+ns+"precision/target")
        if self.servo and subs.get(ns+"uav_servo/command") != ["/recorder"]:
            raise StopMission("Expected isolated simulated servo")
        for service in ("mavros/cmd/arming", "mavros/set_mode", "mavros/cmd/land"):
            if services.get(ns+service) != [ns+"mavros"]:
                raise StopMission("Unexpected FCU on " + service)
        for service in ("uav_ctrl/land", "uav_ctrl/hover", "uav_ctrl/resume"):
            if services.get(ns+service) != [node]:
                raise StopMission("Unexpected controller service " + service)

    def prepare(self, returning):
        self.phase("PREPARE_BACK" if returning else "PREPARE_OUT")
        end = time.monotonic()+self.cfg["startup_timeout_s"]
        while True:
            self.sync.guard()
            self.ctrl.check()
            if self.state == "WAIT_OFFBOARD" and self.connected() and self.get("fcu", 2.5) and self.on_ground():
                self.ground_check(returning, "WAIT_OFFBOARD")
                self.verify_graph()
                return
            if self.state in ("LINK_LOST", "LAND_FAILED", "RELEASED", "DISARMED", "HOVER"):
                raise StopMission("Controller not in preflight: " + self.state)
            if time.monotonic() >= end:
                raise StopMission("Preflight timed out: state=%s, camera=%s, links=%s" %
                                  (self.state, self.get("camera"), self.connected()))
            time.sleep(.025)

    def offboard(self, returning):
        self.phase("OFFBOARD_BACK" if returning else "OFFBOARD_OUT")
        self.ground_check(returning, "WAIT_OFFBOARD")
        self.offboard_at = now()
        if self.fcu_state().mode != "OFFBOARD":
            response = call_once(self.ns+"mavros/set_mode", SetMode, (0, "OFFBOARD"), self.sync.guard)
            if not response.mode_sent:
                raise StopMission("OFFBOARD request rejected")

    def can_arm(self, returning):
        self.ctrl.check()
        self.ground_check(returning, "WAIT_OFFBOARD")
        if not self.connected():
            raise StopMission("Missing configured peripheral or controller before arm")
        if self.offboard_at is None or self.fcu_state().mode != "OFFBOARD":
            return False
        status = self.get("system_status", .65)
        if status is None:
            return False
        stamp = status.header.stamp.to_sec()
        if stamp <= self.offboard_at or not -.08 <= now()-stamp <= .65:
            return False
        health = status.sensors_health
        # Local SITL-only fault injection. Never change PX4 parameters or ROS telemetry.
        if self.sync.name == "uav2" and self.sync.fault == "no_health" and self.sync.stage == "OFFBOARD_BACK":
            health &= ~BATTERY
        if not (status.sensors_present & status.sensors_enabled & health & BATTERY):
            raise StopMission("PX4 battery unhealthy before joint arm")
        return bool(health & PREARM_CHECK)

    def arm(self, returning):
        if not self.can_arm(returning):
            raise StopMission("PX4 readiness lost before common arm")
        self.phase("ARM_BACK" if returning else "ARM_OUT")
        def dispatch():
            # Wait-for-service may block. Recheck ground, authority and the common time at dispatch.
            msg = self.sync.guard()
            if (not self.can_arm(returning) or not msg.stage.startswith("ARM_") or
                    not 0. <= now()-msg.execute_at.to_sec() <= .10 or
                    now()-msg.header.stamp.to_sec() > .10):
                raise StopMission("Missed or invalid common arming gate")
            self.monitor_ground = False
            self.arm_time.publish(Time(rospy.Time.now()))

        result = call_once(self.ns+"mavros/cmd/arming", CommandBool, (True,), self.sync.guard, dispatch)
        if not result.success:
            raise StopMission("Arm rejected by PX4: %s" % result.result)

    def hovering(self):
        self.ctrl.check()
        fcu = self.fcu_state()
        if self.state not in ("WAIT_OFFBOARD", "HOVER") or fcu.mode != "OFFBOARD":
            raise StopMission("Unexpected authority during arm: %s / %s" % (self.state, fcu.mode))
        self.telemetry()
        return self.state == "HOVER" and self.get("ready") is True and fcu.armed
