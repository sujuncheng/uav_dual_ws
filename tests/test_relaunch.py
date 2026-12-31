"""The second arming request is only valid at a jointly agreed ground handover."""
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from mavros_msgs.msg import ExtendedState, State, SysStatus
from rospy import Time

from dual_mission.aircraft import BATTERY, PREARM_CHECK, DeliveryFix
from dual_mission.manual import PhysicalAircraft, PhysicalPilot
from dual_mission.msg import Step
from dual_mission.relaunch import ReturnLaunch
from precision_mission.link import StopMission


class TestAutomaticReturn(unittest.TestCase):
    def setUp(self):
        for target in ("dual_mission.aircraft.now", "dual_mission.relaunch.now", "dual_mission.manual.now"):
            clock = patch(target, return_value=10.)
            clock.start()
            self.addCleanup(clock.stop)
        logger = patch("dual_mission.relaunch.rospy.loginfo_throttle")
        logger.start()
        self.addCleanup(logger.stop)
        self.io = io = PhysicalAircraft.__new__(PhysicalAircraft)
        io.data, io._pose_lock, io.last_reference = {}, threading.Lock(), None
        io.env, io.site, io.ctrl, io.sync = "physical", Mock(), Mock(), Mock()
        io.sync.stage, io.sync.name = "OFFBOARD_BACK", "uav2"
        io.sync.remote = False
        io.controller_uri = "http://localhost:33991"
        io.verify_ownership = Mock(return_value=io.controller_uri)
        io.monitor_ground, io.ground_fault, io.return_arm_attempted = True, None, False
        io.connected = Mock(return_value=True)
        io.cfg = dict(ground_xy_m=.16, startup_timeout_s=180.)
        io.servo = dict(position_flu_m=[.08, .02, 0.])
        io.route = SimpleNamespace(inbound=[(1.7, -.5, 1.37, 0.)], target=(1.78, -.48, 1.37, 0.))
        io.delivery_fix = DeliveryFix((2.08, -.48), (2., -.5, 1.37, 0.))
        self.pose = SimpleNamespace(xyz=np.array([2., -.5, .015]), rotation=np.eye(3))
        io.telemetry = Mock(return_value=(self.pose, .01))
        self.ext = ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND)
        self.ext.header.stamp = Time.from_sec(9.95)
        io.save("extended", self.ext)
        self.fcu = State(connected=True, armed=False, mode="OFFBOARD")
        self.fcu.header.stamp = Time.from_sec(9.85)
        io.fcu_state = Mock(return_value=self.fcu)
        self.health = SysStatus(sensors_present=BATTERY, sensors_enabled=BATTERY,
                                sensors_health=BATTERY | PREARM_CHECK)
        self.health.header.stamp = Time.from_sec(9.9)
        io.save("system_status", self.health)
        io.save("state", "WAIT_OFFBOARD")
        io.save("ready", False)
        self.mission = SimpleNamespace(link=io, sync=io.sync, delivery_complete=True)
        self.relaunch = ReturnLaunch(self.mission)
        self.relaunch.mode_requested = 9.8

    def commit(self):
        self.assertTrue(self.relaunch.can_arm())
        self.io.sync.stage = "ARM_BACK"
        self.io.sync.scheduled = Time.from_sec(9.98)
        order = Step(stage="ARM_BACK", execute_at=self.io.sync.scheduled)
        order.header.stamp = Time.from_sec(9.97)
        self.io.sync.guard.return_value = order
        return order

    def test_cannot_rearm_without_a_confirmed_delivery_fix(self):
        self.io.delivery_fix = None
        with self.assertRaisesRegex(StopMission, "Missing visual return departure"):
            self.relaunch.can_arm()
        self.assertFalse(self.io.return_arm_attempted)

    def test_cannot_automatically_arm_outbound_or_before_close(self):
        self.io.sync.stage = "MANUAL_OUT"
        with self.assertRaisesRegex(StopMission, "Unauthorized"):
            self.relaunch._dispatch()
        self.commit()
        self.mission.delivery_complete = False
        with self.assertRaisesRegex(StopMission, "authorization"):
            self.relaunch._dispatch()
        self.assertTrue(self.io.monitor_ground)
        self.assertFalse(self.io.return_arm_attempted)

    def test_mode_request_requires_existing_verified_session_and_can_only_run_once(self):
        self.relaunch.mode_requested = None
        self.io.sync.stage = "MANUAL_OUT"
        with self.assertRaisesRegex(StopMission, "outside return"):
            self.relaunch._before_mode()
        self.io.sync.stage = "OFFBOARD_BACK"
        self.io.site.require_verified.side_effect = ValueError("unverified")
        with self.assertRaisesRegex(ValueError, "unverified"):
            self.relaunch._before_mode()
        self.io.site.require_verified.side_effect = None
        self.relaunch._before_mode()
        self.assertEqual(self.relaunch.mode_requested, 10.)
        with self.assertRaisesRegex(StopMission, "outside return"):
            self.relaunch._before_mode()

    def test_requires_post_mode_heartbeat_and_health(self):
        self.fcu.header.stamp = Time.from_sec(9.75)
        self.assertFalse(self.relaunch.can_arm())
        self.fcu.header.stamp = Time.from_sec(9.85)
        self.health.header.stamp = Time.from_sec(9.82)
        self.assertFalse(self.relaunch.can_arm())
        self.health.header.stamp = Time.from_sec(9.9)
        self.health.sensors_health = BATTERY
        self.assertFalse(self.relaunch.can_arm())
        self.health.sensors_health |= PREARM_CHECK
        self.assertTrue(self.relaunch.can_arm())
        self.health.sensors_health = PREARM_CHECK
        self.assertTrue(self.relaunch.can_arm())

    def test_field_status_requires_only_px4_prearm_after_offboard(self):
        self.health.sensors_present = 16395
        self.health.sensors_enabled = 81931
        self.health.sensors_health = 52480063
        self.health.voltage_battery = 36798
        self.health.battery_remaining = 100
        # The recorded sample was taken before PX4 indicated readiness.
        self.assertFalse(self.relaunch.can_arm())
        self.assertFalse(self.io.return_arm_attempted)
        self.health.sensors_health |= PREARM_CHECK
        self.assertTrue(self.relaunch.can_arm())

    def test_pre_dispatch_ground_and_ownership_veto(self):
        self.commit()
        self.io.verify_ownership.return_value = "http://localhost:34992"
        with self.assertRaisesRegex(StopMission, "session"):
            self.relaunch._dispatch()
        self.io.verify_ownership.return_value = self.io.controller_uri
        self.io.telemetry.return_value = self.pose, .151
        with self.assertRaisesRegex(StopMission, "motion"):
            self.relaunch._dispatch()
        self.io.telemetry.return_value = self.pose, .01
        self.pose.xyz[0] += .181
        with self.assertRaisesRegex(StopMission, "departure radius"):
            self.relaunch._dispatch()
        self.pose.xyz[0] = 2.
        self.io.save("extended", ExtendedState(landed_state=2))
        self.io.save("extended", self.ext)
        with self.assertRaisesRegex(StopMission, "Ground status withdrawn"):
            self.relaunch._dispatch()
        self.assertFalse(self.io.return_arm_attempted)

    def test_new_health_required_even_after_the_commit(self):
        self.commit()
        self.health.sensors_health = BATTERY
        with self.assertRaisesRegex(StopMission, "PREARM_CHECK"):
            self.relaunch._dispatch()
        del self.io.data["system_status"]
        with self.assertRaisesRegex(StopMission, "sys_status"):
            self.relaunch._dispatch()
        self.assertTrue(self.io.monitor_ground)
        self.assertFalse(self.io.return_arm_attempted)

    def test_time_or_authority_changed_after_approval(self):
        order = self.commit()
        order.execute_at = Time.from_sec(9.99)
        with self.assertRaisesRegex(StopMission, "window"):
            self.relaunch._dispatch()
        order.execute_at = self.io.sync.scheduled
        order.header.stamp = Time.from_sec(9.89)
        with self.assertRaisesRegex(StopMission, "window"):
            self.relaunch._dispatch()
        order.header.stamp = Time.from_sec(9.95)
        self.fcu.mode = "POSCTL"
        with self.assertRaisesRegex(StopMission, "withdrawn"):
            self.relaunch._dispatch()
        self.assertFalse(self.io.return_arm_attempted)

    def test_remote_dispatch_uses_leader_release_and_own_echo(self):
        order = self.commit()
        self.io.sync.remote = True
        self.io.sync.scheduled = order.execute_at = Time.from_sec(13.)
        for release, echo in ((12.999, 9.98), (13.02, 9.90), (13.02, 10.01)):
            order.header.stamp = Time.from_sec(release)
            order.uav2_stamp = Time.from_sec(echo)
            with self.assertRaisesRegex(StopMission, "window"):
                self.relaunch._dispatch()
            self.assertFalse(self.io.return_arm_attempted)
        order.uav2_stamp = Time.from_sec(9.97)
        self.relaunch._dispatch()
        self.assertTrue(self.io.return_arm_attempted)
        self.assertEqual(self.relaunch.arm_sent, 10.)

    def test_once_dispatched_takeoff_is_expected_but_requires_new_feedback(self):
        self.commit()
        self.relaunch._dispatch()
        self.assertFalse(self.io.monitor_ground)
        self.assertTrue(self.io.return_arm_attempted)
        with self.assertRaisesRegex(StopMission, "repeated"):
            self.relaunch._dispatch()
        self.io.telemetry.return_value = self.pose, .22
        self.pose.xyz[2] = .32
        self.ext.landed_state = ExtendedState.LANDED_STATE_TAKEOFF
        self.assertFalse(self.relaunch.hovering())
        self.fcu.armed = True
        self.io.save("state", "HOVER")
        self.io.save("ready", True)
        self.assertFalse(self.relaunch.hovering())  # old FCU stamp
        self.fcu.header.stamp = Time.from_sec(10.01)
        self.assertTrue(self.relaunch.hovering())
        self.ext.landed_state = ExtendedState.LANDED_STATE_IN_AIR
        self.assertTrue(self.relaunch.hovering())
        self.fcu.armed = False
        with self.assertRaisesRegex(StopMission, "withdrawn"):
            self.relaunch.hovering()

    def test_hover_needs_new_ready_and_valid_control(self):
        self.commit()
        self.relaunch._dispatch()
        self.fcu.armed = True
        self.fcu.header.stamp = Time.from_sec(10.01)
        self.io.save("state", "HOVER")
        self.io.data["ready"] = self.relaunch.sent_wall-.01, True
        self.assertFalse(self.relaunch.hovering())
        self.io.save("ready", True)
        self.assertTrue(self.relaunch.hovering())
        self.fcu.mode = "POSCTL"
        with self.assertRaisesRegex(StopMission, "authority"):
            self.relaunch.hovering()

    def test_post_arm_keeps_lateral_and_landing_state_protection(self):
        self.commit()
        self.relaunch._dispatch()
        self.pose.xyz[0] += .19
        with self.assertRaisesRegex(StopMission, "Lateral"):
            self.relaunch.hovering()
        self.pose.xyz[0] = 2.
        self.ext.landed_state = ExtendedState.LANDED_STATE_LANDING
        with self.assertRaisesRegex(StopMission, "landing state"):
            self.relaunch.hovering()

    @patch("dual_mission.flight.RoundTrip.at_waypoint", return_value=True)
    def test_cannot_leave_either_vertical_takeoff_without_airborne_evidence(self, _stable):
        pilot = PhysicalPilot.__new__(PhysicalPilot)
        pilot.sync, pilot.link, pilot.plan = self.io.sync, self.io, self.io.route
        for stage in ("OUT_1", "BACK_1"):
            pilot.destination_stage = pilot.sync.stage = stage
            self.ext.header.stamp = Time.from_sec(9.9)
            for landed in (ExtendedState.LANDED_STATE_ON_GROUND, ExtendedState.LANDED_STATE_TAKEOFF):
                self.ext.landed_state = landed
                self.assertFalse(pilot.at_waypoint())
            self.ext.landed_state = ExtendedState.LANDED_STATE_IN_AIR
            self.assertTrue(pilot.at_waypoint())
            self.ext.header.stamp = Time.from_sec(8.)
            self.assertFalse(pilot.at_waypoint())
