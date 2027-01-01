"""Offline checks for goal, continuous reference and service handovers."""
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from dual_mission.aircraft import DeliveryFix
from dual_mission.config_paths import waypoint_arrival_defaults
from dual_mission.manual import PhysicalPilot
from precision_mission.link import StopMission, rpc
from precision_mission.mission import PrecisionFlight


class TestWaypointTransfer(unittest.TestCase):
    def setUp(self):
        self.io = Mock()
        self.pilot = PrecisionFlight(self.io, {}, dict(landing={}, waypoint_timeout_s=5.))
        self.point = (0., 0., 1.3, 0.)

    @patch("precision_mission.mission.wait_tick")
    def test_previous_goal_is_held_during_short_loss_of_arrived(self, tick):
        io = self.io
        io.stable.side_effect = [False, True, True]
        io.owns_pose.return_value = True
        tick.side_effect = lambda *_: io.send_goal.assert_not_called()
        self.pilot.go(self.point, "OUT_2")
        io.send_goal.assert_called_once_with(self.point)
        self.assertEqual(io.check.call_count, 3)
        tick.assert_called_once()

    @patch("precision_mission.mission.wait_tick")
    def test_recheck_of_previous_stage_still_gates_the_next_goal(self, tick):
        self.io.stable.return_value = self.io.owns_pose.return_value = True
        previous = Mock(side_effect=(False, True))
        tick.side_effect = lambda *_: self.io.send_goal.assert_not_called()
        self.pilot.go(self.point, "BACK_2", previous_ready=previous)
        self.assertEqual(previous.call_count, 2)
        self.io.send_goal.assert_called_once_with(self.point)

    def test_previous_goal_loss_or_timeout_cannot_authorize_a_new_goal(self):
        io = self.io
        io.stable.return_value = False
        io.owns_pose.return_value = False
        with self.assertRaisesRegex(StopMission, "ownership"):
            self.pilot.go(self.point, "BACK_2")
        io.owns_pose.return_value = True
        with patch("precision_mission.mission.time.monotonic", side_effect=(1., 6.1)):
            with self.assertRaisesRegex(StopMission, "settle"):
                self.pilot.go(self.point, "BACK_2")
        io.send_goal.assert_not_called()

    @patch("precision_mission.mission.rospy.loginfo")
    @patch("precision_mission.mission.wait_tick")
    def test_wait_for_base_is_reported_before_dual_checks(self, tick, log):
        self.io.goal = None
        self.io.owns_pose.return_value = True
        self.io.stable.side_effect = [False, True]
        self.io.check.return_value = SimpleNamespace(xyz=[.12, 0., 1.3]), .11
        with patch("precision_mission.mission.time.monotonic", side_effect=[1., 1., 3.]):
            self.pilot.go(self.point, "OUT_2")
        tick.assert_called_once()
        message, *args = log.call_args.args
        self.assertIn("OUT_2 base_stable=False distance=0.120 m speed=0.110 m/s", message % tuple(args))


class TestTransitArrival(unittest.TestCase):
    def setUp(self):
        self.io = io = Mock()
        out = [(0., 0., 1.3, 0.), (1., 0., 1.3, 0.), (2., 0., 1.3, 0.)]
        io.route = SimpleNamespace(vehicle={"environment": "physical"}, outbound=out, inbound=out[::-1])
        io.delivery_fix = DeliveryFix((2.3, .05), (2.22, .05, 1.3, 0.))
        io.cfg = dict(waypoint_timeout_s=10., waypoint_arrival=waypoint_arrival_defaults(physical=True))
        io.owns_pose.return_value = io.stable.return_value = True
        self.pilot = PhysicalPilot(io, {})
        self.pilot.go = Mock()
        log = patch("dual_mission.flight.rospy.loginfo")
        self.log = log.start()
        self.addCleanup(log.stop)
        clock = patch("dual_mission.manual.now", return_value=10.)
        clock.start()
        self.addCleanup(clock.stop)
        self.io.get.return_value = SimpleNamespace(landed_state=2,
                                                   header=SimpleNamespace(stamp=Mock(to_sec=lambda: 10.)))

    def sample(self, err, speed=.09):
        pose = SimpleNamespace(xyz=np.asarray(self.pilot.destination[:3])+np.array([err, 0., 0.]))
        self.io.check.return_value = (pose, speed)
        return self.pilot.at_waypoint()

    def test_both_legs_and_terminal_points(self):
        def arrive(stage, check):
            self.assertEqual(stage, self.pilot.destination_stage)
            transit = stage in ("OUT_2", "BACK_2")
            self.assertFalse(self.sample(.18))
            self.assertFalse(self.sample(.08, .13))
            self.assertEqual(self.sample(.14, .11), transit)
            self.assertEqual(self.sample(.18, .13), transit)
            self.assertFalse(self.sample(.21))
            self.assertFalse(self.sample(.18))
            self.assertTrue(self.sample(.08))
            self.assertFalse(self.sample(.08, .16))
            self.assertFalse(self.sample(.08, .13))
            self.assertTrue(self.sample(.08))
            self.io.stable.return_value = False
            self.assertFalse(self.sample(.08))
            self.io.stable.return_value = True
            self.assertFalse(self.sample(.18))
            self.assertTrue(self.sample(.08))
            self.assertEqual(self.sample(.11, .11), transit)
            self.assertTrue(self.sample(.08))
            self.assertTrue(check())

        self.io.sync.wait.side_effect = arrive
        for returning in (False, True):
            self.pilot.waypoints(returning)
        self.assertEqual(self.io.sync.wait.call_count, 6)
        self.assertEqual([c.args[0] for c in self.pilot.go.call_args_list],
                         self.io.route.outbound + [self.io.delivery_fix.departure] + self.io.route.inbound[1:])

    def test_simulated_routes_keep_original_threshold(self):
        self.pilot.vehicle["environment"] = "sim"
        self.pilot.route["waypoint_arrival"] = waypoint_arrival_defaults(physical=False)

        def arrive(stage, _check):
            if stage == "OUT_2":
                self.assertTrue(self.sample(.08))
                self.assertFalse(self.sample(.11))

        self.io.sync.wait.side_effect = arrive
        self.pilot.waypoints(False)

    def test_limits_follow_leg_order_and_only_hold_the_current_point(self):
        self.pilot.route["waypoint_arrival"] = dict(
            takeoff=dict(distance_m=.06, speed_mps=.10), approach=dict(distance_m=.08, speed_mps=.10),
            transit=dict(distance_m=.13, speed_mps=.11), transit_hold=dict(distance_m=.18, speed_mps=.14))
        # Two consecutive transit points must each pass the entry test independently.
        out = self.io.route.outbound
        out.insert(2, (1.5, 0., 1.3, 0.))
        self.io.route.inbound = out[::-1]

        def arrive(stage, check):
            if stage in ("OUT_1", "BACK_4"):
                self.assertFalse(self.sample(.07))
                self.assertTrue(self.sample(.05))
            elif stage in ("OUT_4", "BACK_1"):
                self.assertFalse(self.sample(.09))
                self.assertTrue(self.sample(.07))
            else:
                self.assertFalse(self.sample(.14))
                self.assertFalse(self.sample(.12, .12))
                self.assertTrue(self.sample(.12, .10))
                self.assertTrue(self.sample(.17, .13))
            self.assertTrue(check())

        self.io.sync.wait.side_effect = arrive
        for returning in (False, True):
            self.pilot.waypoints(returning)

    def test_vertical_error_and_goal_ownership_still_gate_transit(self):
        def arrive(stage, check):
            if stage != "OUT_2":
                return
            self.io.check.return_value = SimpleNamespace(xyz=np.array([1.12, 0., 1.42])), .06
            self.assertFalse(check())  # 12 cm XY plus 12 cm Z exceeds 15 cm in 3D.
            msg, *args = self.log.call_args.args
            self.assertIn("OUT_2 transit base_stable=True distance=0.170/0.150 m", msg % tuple(args))
            self.assertTrue(self.sample(.12))
            self.io.owns_pose.return_value = False
            with self.assertRaisesRegex(StopMission, "ownership"):
                check()

        self.io.sync.wait.side_effect = arrive
        self.pilot.waypoints(False)


class TestBoundedService(unittest.TestCase):
    def setUp(self):
        wait = patch("precision_mission.link.rospy.wait_for_service")
        proxy = patch("precision_mission.link.rospy.ServiceProxy")
        self.lookup = wait.start()
        self.send = proxy.start().return_value
        self.addCleanup(wait.stop)
        self.addCleanup(proxy.stop)
        self.send.return_value = SimpleNamespace(success=True)

    def test_delayed_lookup_cannot_starve_pose_ref_or_send_repeated_land(self):
        io, guide = Mock(), Mock()
        io.route.vehicle, io.cfg, io.ref_owned = {}, {}, True
        pilot = PhysicalPilot(io, {})
        pilot.approach_deadline = time.monotonic()+4.
        pilot.locked_at = 2.
        io.last_reference = (8., time.monotonic()-.5)
        io.check.return_value = (object(), .01)
        io.navigation_fresh.return_value = True
        command = SimpleNamespace(phase="HANDOFF", reference=(0., 0., .4, None),
                                  error_m=.01, height_m=.40, yaw_error_deg=.0)
        guide.command.return_value = command
        guide.handoff_valid.return_value = True
        lookup_ready = threading.Event()
        reply_ready = threading.Event()

        def refresh(ref, pose):
            self.send.assert_not_called()
            io.last_reference = (9., time.monotonic())
            if io.send_reference.call_count >= 6:
                lookup_ready.set()

        def guard():
            if self.send.call_count:
                reply_ready.set()

        def wait(*args, **kwargs):
            self.assertTrue(lookup_ready.wait(1.))

        def respond():
            self.assertTrue(reply_ready.wait(1.))
            return self.send.return_value

        io.sync.guard.side_effect = guard
        self.lookup.side_effect = wait
        self.send.side_effect = respond
        io.send_reference.side_effect = refresh
        with patch("dual_mission.flight.now", return_value=9.), \
                patch("precision_mission.mission.rospy.loginfo_throttle"):
            pilot.land_request(guide)
        self.send.assert_called_once_with()
        io.end_approach.assert_called_once_with()
        self.assertTrue(pilot.requested_land)
        self.assertEqual(pilot.land_time, 9.)
        self.assertIsNone(pilot.locked_at)

    def test_no_dispatch_if_lookup_times_out_or_final_authority_fails(self):
        release = threading.Event()
        self.lookup.side_effect = lambda *a, **kw: release.wait(.5)
        try:
            with self.assertRaisesRegex(StopMission, "timed out"):
                rpc("land", timeout=.05, allowed=lambda: True)
        finally:
            release.set()
        self.lookup.side_effect = None
        with self.assertRaisesRegex(StopMission, "Authorization withdrawn"):
            rpc("land", allowed=lambda: False, maintain=lambda: True)
        self.send.assert_not_called()

    def test_short_settling_during_lookup_is_bounded_and_rechecked(self):
        allowed = Mock(return_value=True)
        stable = Mock(side_effect=[False, True])
        rpc("land", maintain=stable, allowed=allowed)
        self.assertEqual(stable.call_count, 2)
        allowed.assert_called_once()
        self.send.assert_called_once_with()

    def test_blocked_lookup_cannot_dispatch_after_peer_abort(self):
        release = threading.Event()
        self.lookup.side_effect = lambda *a, **kw: release.wait(.5)
        try:
            with self.assertRaisesRegex(StopMission, "peer"):
                rpc("land", maintain=Mock(side_effect=StopMission("peer aborted")))
        finally:
            release.set()
        self.send.assert_not_called()

    def test_timeout_of_authorization_cannot_trigger_late_service(self):
        release, finished = threading.Event(), threading.Event()

        def authorize():
            release.wait(.5)
            finished.set()
            return True

        dispatch = Mock()
        try:
            with self.assertRaisesRegex(StopMission, "timed out"):
                rpc("land", timeout=.10, allowed=authorize, on_dispatch=dispatch)
        finally:
            release.set()
        self.assertTrue(finished.wait(1.))
        dispatch.assert_not_called()
        self.send.assert_not_called()

    def test_rejection_and_unknown_result_are_not_retried(self):
        self.send.return_value = SimpleNamespace(success=False, message="controller refused")
        with self.assertRaisesRegex(StopMission, "controller refused"):
            rpc("land", allowed=lambda: True)
        self.send.assert_called_once_with()
        self.send.reset_mock()
        self.send.side_effect = OSError("connection dropped")
        with self.assertRaisesRegex(StopMission, "connection dropped"):
            rpc("land", allowed=lambda: True)
        self.send.assert_called_once_with()
