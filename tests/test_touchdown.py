"""Out-of-phase MAVROS streams, touchdown settling and retained ground interlocks."""
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from mavros_msgs.msg import ExtendedState, State
from rospy import Time

from dual_mission.aircraft import DeliveryFix
from dual_mission.manual import PhysicalAircraft, PhysicalPilot
from precision_mission.link import StopMission


class TestTouchdown(unittest.TestCase):
    def setUp(self):
        self.t = 10.
        for path in ("dual_mission.aircraft.now", "dual_mission.flight.now", "precision_mission.link.now"):
            clock = patch(path, side_effect=lambda: self.t)
            clock.start()
            self.addCleanup(clock.stop)
        warn = patch("dual_mission.flight.rospy.logwarn_throttle")
        warn.start()
        self.addCleanup(warn.stop)
        self.io = io = PhysicalAircraft.__new__(PhysicalAircraft)
        io.monitor_ground, io.ground_fault = False, None
        io.ctrl, io.sync, io.phase, io.write_servo = Mock(), Mock(), Mock(), Mock()
        io.data, io._pose_lock, io.last_reference = {}, threading.Lock(), None
        io.servo = {"position_flu_m": [.08, 0., -.06]}
        io.route = SimpleNamespace(target=(1.8, -.5, 1.3, 0.), vehicle={})
        io.delivery_fix = DeliveryFix((2.08, -.5), (2., -.5, 1.3, 0.))
        io.cfg = dict(ground_xy_m=.16, landing_timeout_s=5.)
        io.save("state", "LANDED")
        self.pilot = PhysicalPilot(io, {})
        self.pilot.land_time = 9.
        self.pilot.pad = np.array([.03, -.03, 0.])
        self.sample()

    def sample(self, state=10., ext=10., speed=.01, xy=(2., -.5), z=.01,
               armed=False, landed=ExtendedState.LANDED_STATE_ON_GROUND):
        fcu = State(connected=True, armed=armed, mode="OFFBOARD")
        fcu.header.stamp = Time.from_sec(state)
        self.io.save("fcu", fcu)
        status = ExtendedState(landed_state=landed)
        status.header.stamp = Time.from_sec(ext)
        self.io.save("extended", status)
        self.io.save("pose", SimpleNamespace(xyz=np.array([*xy, z]), rotation=np.eye(3), stamp=self.t))
        self.io.save("speed", (self.t, speed))

    def test_target_acquisition_failure_does_not_request_land_or_open(self):
        self.pilot.acquire = Mock(side_effect=StopMission("No stable landing pad"))
        self.pilot.land_request = Mock()
        self.io.delivery_fix = None
        with self.assertRaisesRegex(StopMission, "No stable landing pad"):
            self.pilot.deliver()
        self.pilot.acquire.assert_called_once_with(self.io.route.target, phase="ACQUIRE_TARGET",
                                                   offset_flu=self.io.servo["position_flu_m"])
        self.pilot.land_request.assert_not_called()
        self.io.write_servo.assert_not_called()
        self.assertFalse(self.pilot.delivery_complete)

    def test_both_transfers_require_pose_ref_before_landing(self):
        for target in (True, False):
            self.io.save("state", "POSE_REF")
            self.pilot.land_time = self.t
            self.pilot.touchdown_seen = False
            self.pilot.touchdown_goal = (2., -.5, 0.)
            self.io.send_touchdown = Mock()
            self.sample(armed=True, landed=2)
            self.assertFalse(self.pilot.touchdown(target))
            self.io.save("state", "TOUCHDOWN")
            self.assertFalse(self.pilot.touchdown(target))
            self.io.send_touchdown.assert_called_with(self.pilot.touchdown_goal)
            self.io.save("state", "POSE_REF")
            with self.assertRaisesRegex(StopMission, "Unconfirmed touchdown"):
                self.pilot.touchdown(target)
            self.io.save("state", "POSE_CTRL")
            with self.assertRaisesRegex(StopMission, "Unconfirmed touchdown"):
                self.pilot.touchdown(target)

    def test_no_more_touchdown_packets_after_pilot_takeover_or_disarm(self):
        self.io.save("state", "TOUCHDOWN")
        self.io.send_touchdown = Mock()
        self.sample(armed=True)
        self.io.get("fcu").mode = "POSCTL"
        with self.assertRaisesRegex(StopMission, "OFFBOARD authority"):
            self.pilot.touchdown(True)
        self.sample(armed=False)
        self.assertFalse(self.pilot.touchdown(True))
        self.io.send_touchdown.assert_not_called()
        self.assertFalse(self.pilot.landed)

    def test_periodic_offset_does_not_move_the_disarm_boundary(self):
        self.sample(ext=9.95)
        self.assertFalse(self.pilot.touchdown(True))
        self.t = 11.
        self.sample(state=11., ext=10.95)
        self.assertTrue(self.pilot.touchdown(True))
        self.assertEqual(self.pilot.locked_at, 10.)
        self.io.phase.assert_called_with("TARGET_LOCKED")

    def test_earlier_flight_and_incomplete_disarm_evidence_are_not_accepted(self):
        for kw in (dict(state=9.), dict(ext=9.), dict(armed=True), dict(landed=2)):
            self.sample(**kw)
            self.assertFalse(self.pilot.touchdown(True))
            self.assertIsNone(self.pilot.locked_at)
        self.io.save("state", "LANDING")
        self.sample()
        with self.assertRaisesRegex(StopMission, "Unconfirmed touchdown"):
            self.pilot.touchdown(True)
        self.io.write_servo.assert_not_called()

    def test_initial_settling_waits_without_weakening_the_delivery_gate(self):
        for kw in (dict(speed=.17), dict(z=.32), dict(xy=(2.17, -.5))):
            self.sample(**kw)
            self.assertFalse(self.pilot.touchdown(True))
            self.assertFalse(self.pilot.landed)
        self.io.write_servo.assert_not_called()
        self.sample()
        self.assertTrue(self.pilot.touchdown(True))
        self.sample(speed=.17)
        with self.assertRaisesRegex(StopMission, "motion"):
            self.pilot.touchdown(True)

    def test_lower_platform_offsets_only_target_rest_checks(self):
        # The measured plane can be biased. Never feed that error into the rest reference
        # or the altitude of the next outbound-to-home waypoint.
        self.pilot.landing = dict(pad_z_m=-.18, target_pad_z_m=-.43, handoff_height_m=.4)
        self.pilot.acquire = Mock(return_value=SimpleNamespace(
            target=np.array([2.08, -.5, -.55]), aim_xy=(2., -.5), yaw_goal=0.))
        self.io.check_position = Mock()
        self.pilot.track = self.pilot.land_request = Mock()
        with patch("dual_mission.flight.rospy.loginfo"):
            self.pilot.visual_land(target=True)
        self.assertAlmostEqual(self.io.delivery_fix.ground_z_m, -.25)
        self.assertEqual(self.io.delivery_fix.departure, (2., -.5, 1.3, 0.))
        self.sample(z=.10)
        self.assertFalse(self.pilot.touchdown(True))
        self.sample(z=-.33)
        self.assertTrue(self.pilot.touchdown(True))
        self.assertTrue(self.io.ground_check(True, "LANDED"))
        self.sample(z=-.33, xy=(.03, -.03))
        with self.assertRaisesRegex(StopMission, "height.*expected_z=0.0000"):
            self.pilot.touchdown(False)

    def test_settling_cannot_outlive_original_timeout(self):
        self.sample(speed=.17)
        self.assertFalse(self.pilot.touchdown(True))
        self.t = 14.1
        self.sample(state=14., ext=14.1)
        with self.assertRaisesRegex(StopMission, "Missing landing confirmation.*lock=10"):
            self.pilot.touchdown(True)
        self.io.write_servo.assert_not_called()

    def test_even_a_brief_rearm_or_airborne_report_is_latched_while_settling(self):
        self.sample(ext=9.95)
        self.assertFalse(self.pilot.touchdown(True))
        self.sample(armed=True)
        self.sample()
        with self.assertRaisesRegex(StopMission, "rearm"):
            self.pilot.touchdown(True)

    def test_ground_loss_before_release_is_latched(self):
        self.assertTrue(self.pilot.touchdown(True))
        self.sample(landed=2)
        self.sample()
        with self.assertRaisesRegex(StopMission, "Ground status"):
            self.pilot.touchdown(True)

    def test_return_uses_visual_pad_not_origin_or_delivery_zone(self):
        self.sample(xy=(-.14, 0.))
        self.assertFalse(self.pilot.touchdown(False))
        self.sample(xy=(.17, -.03))
        self.assertTrue(self.pilot.touchdown(False))
        self.io.phase.assert_called_with("HOME_LOCKED")
        self.sample(xy=(.24, .0))
        with self.assertRaisesRegex(StopMission, "outside pad"):
            self.pilot.touchdown(False)
