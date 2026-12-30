"""One authorized post-delivery relaunch on the local physical MAVROS graph."""
import time

from mavros_msgs.msg import ExtendedState
from mavros_msgs.srv import CommandBool, SetMode
import rospy

from precision_mission.link import StopMission, now
from .aircraft import BATTERY, PREARM_CHECK, call_once
from .plan import distance


class ReturnLaunch:
    """Keep the ground interlock active up to the scheduled service dispatch."""

    def __init__(self, mission):
        self.io, self.sync = mission.link, mission.sync
        self.mission = mission
        self.mode_requested = self.mode_confirmed = None
        self.arm_sent = self.sent_wall = None
        self.was_ready = self.seen_armed = False
        self.deadline = time.monotonic() + min(10., self.io.cfg["startup_timeout_s"])

    def _verify(self):
        io = self.io
        io.site.require_verified()
        if (io.env != "physical" or not self.mission.delivery_complete or
                io.return_arm_attempted or not io.monitor_ground or
                io.verify_ownership() != io.controller_uri):
            raise StopMission("Invalid physical return authorization or controller session")

    def _stationary(self):
        io = self.io
        io.ctrl.check()
        if not io.connected():
            raise StopMission("Lost device or controller before automatic return")
        io.ground_check(True, "WAIT_OFFBOARD", departure_xy=io.route.inbound[0])

    def _before_mode(self):
        if self.sync.stage != "OFFBOARD_BACK" or self.mode_requested is not None:
            raise StopMission("Offboard request outside return preparation")
        self._verify()
        self._stationary()
        self.mode_requested = now()

    def _waiting(self, reason):
        if self.was_ready or self.sync.stage != "OFFBOARD_BACK" or time.monotonic() >= self.deadline:
            raise StopMission("Return readiness unavailable: " + reason)
        rospy.loginfo_throttle(2., "[%s] 等待自动返航条件 %s", self.sync.name, reason)
        return False

    def can_arm(self):
        self._stationary()
        fcu = self.io.fcu_state()
        if self.mode_requested is None or fcu.armed:
            raise StopMission("Unexpected arm or missing OFFBOARD request")
        if fcu.mode != "OFFBOARD" or fcu.header.stamp.to_sec() <= self.mode_requested:
            if self.mode_confirmed is not None:
                raise StopMission("Return OFFBOARD authority withdrawn")
            return self._waiting("new OFFBOARD heartbeat, mode=" + fcu.mode)
        if self.mode_confirmed is None:
            self.mode_confirmed = fcu.header.stamp.to_sec()

        # Physical SYS_STATUS may be published at 1 Hz. A status from the first
        # flight, AUTO.LAND or before the new mode confirmation is not evidence.
        status = self.io.get("system_status", 1.3)
        if status is None:
            return self._waiting("/mavros/sys_status")
        stamp = status.header.stamp.to_sec()
        if stamp <= self.mode_confirmed or not -.08 <= now()-stamp <= 1.3:
            return self._waiting("new SYS_STATUS after OFFBOARD")
        if not (status.sensors_present & status.sensors_enabled & status.sensors_health & BATTERY):
            raise StopMission("PX4 battery unhealthy before return")
        if not status.sensors_health & PREARM_CHECK:
            return self._waiting("PX4 PREARM_CHECK")
        self.was_ready = True
        return True

    def _dispatch(self):
        io = self.io
        if self.sync.stage != "ARM_BACK" or self.arm_sent is not None or not self.was_ready:
            raise StopMission("Unauthorized or repeated return arm")
        # Service lookup may block. Revalidate the actual local providers,
        # telemetry and unchanged two-aircraft commitment immediately before use.
        self._verify()
        if not self.can_arm():
            raise StopMission("Return readiness withdrawn before dispatch")
        order = self.sync.guard()
        stamp = now()
        if (order.stage != "ARM_BACK" or order.execute_at != self.sync.scheduled
                or not 0. <= stamp-order.execute_at.to_sec() <= .10
                or not -.05 <= stamp-order.header.stamp.to_sec() <= .10 or io.ground_fault):
            raise StopMission("Invalid or missed joint return arm window")
        io.return_arm_attempted = True
        self.arm_sent, self.sent_wall = stamp, time.monotonic()
        io.monitor_ground = False

    def hovering(self):
        io = self.io
        io.ctrl.check()
        fcu = io.fcu_state()
        if (self.arm_sent is None or not io.connected() or fcu.mode != "OFFBOARD"
                or io.state not in ("WAIT_OFFBOARD", "HOVER")):
            raise StopMission("Lost return authority or controller during arm")
        pose, _ = io.telemetry()
        ext = io.get("extended", 1.3)
        if (ext is None or not -.08 <= now()-ext.header.stamp.to_sec() <= 1.3
                or ext.landed_state not in (ExtendedState.LANDED_STATE_ON_GROUND,
                                            ExtendedState.LANDED_STATE_TAKEOFF,
                                            ExtendedState.LANDED_STATE_IN_AIR)):
            raise StopMission("Invalid landing state during return takeoff")
        if distance(pose.xyz, io.route.inbound[0]) > .18:
            raise StopMission("Lateral drift before first return goal")
        if self.seen_armed and not fcu.armed:
            raise StopMission("Return arm withdrawn")
        fresh_arm = fcu.armed and fcu.header.stamp.to_sec() > self.arm_sent
        self.seen_armed = self.seen_armed or fresh_arm
        # After dispatch a transition to TAKEOFF/IN_AIR or upward velocity is
        # normal. Require new authority/ready evidence instead of ground stillness.
        return fresh_arm and io.confirmed_since("HOVER", True, self.sent_wall)

    def run(self):
        io = self.io
        io.phase("OFFBOARD_BACK")
        if io.fcu_state().mode == "OFFBOARD":
            self._before_mode()
        else:
            reply = call_once("/mavros/set_mode", SetMode, (0, "OFFBOARD"),
                              self.sync.guard, self._before_mode)
            if not reply.mode_sent:
                raise StopMission("Return OFFBOARD request rejected")
        self.sync.wait("OFFBOARD_BACK", self.can_arm)
        io.phase("SYNC_BACK")
        rospy.logwarn("[%s] 双机已确认返航准备，计划解锁时刻 %.3f，目标高度 %.2f m",
                      self.sync.name, self.sync.scheduled.to_sec(), io.route.target[2])
        self.sync.wait("SYNC_BACK", self.can_arm)
        io.phase("ARM_BACK")
        response = call_once("/mavros/cmd/arming", CommandBool, (True,),
                             self.sync.guard, self._dispatch)
        if not response.success:
            raise StopMission("PX4 rejected return arm: %s" % response.result)
        rospy.loginfo("[%s] 返航解锁请求已受理，发令时间 %.3f，等待双机实际解锁与 HOVER",
                      self.sync.name, self.arm_sent)
        self.sync.wait("ARM_BACK", self.hovering)
