"""Ownership, timing and navigation guards for the one-way transition to POSE_REF."""
from collections import deque
import math
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from geometry_msgs.msg import PoseStamped
from rospy import Time

from dual_mission.aircraft import GroundLink
from dual_mission.sitl import remaps
from precision_mission.guard import check_reference_input, touchdown_speeds
from precision_mission.link import Link, StopMission
from precision_mission.mission import PrecisionFlight


class TestReference(unittest.TestCase):
    def setUp(self):
        self.ros = self.wall = 10.
        for path, callback in (("precision_mission.link.rospy.Time.now", lambda: Time.from_sec(self.ros)),
                               ("precision_mission.link.time.monotonic", lambda: self.wall)):
            clock = patch(path, side_effect=callback)
            clock.start()
            self.addCleanup(clock.stop)
        io = self.io = Link.__new__(Link)
        io._pose_lock = threading.Lock()
        io.data, io.poses = {}, deque()
        io.goal, io.previous = None, Time.from_sec(7.)
        io.last_reference = io.approach_error = io.approach_limits = None
        io.max_lead, io.ref_ttl, io.ref_owned = .6, .30, False
        io.fence = dict(x_min=-1., x_max=1., y_min=-1., y_max=1., z_min=-.1, z_max=3.)
        io.references = Mock()
        io.references.get_num_connections.return_value = 1
        io.save("state", "HOVER")
        io.save("ready", True)
        self.nav = SimpleNamespace(xyz=(0., 0., 1.))
        io.begin_approach(dict(max_pose_step_m=.1, max_yaw_step_deg=12.))

    def send(self, ref=(.05, -.03, 1., 90.)):
        self.io.send_reference(ref, self.nav)

    def test_touchdown_speeds_legacy_profiles_and_bounds(self):
        self.assertEqual(touchdown_speeds({}), (.14, .30))
        self.assertEqual(touchdown_speeds(dict(max_vel_cmd_z=.25)), (.14, .25))
        for bad in (dict(touchdown_speed_mps=0.), dict(touchdown_contact_mps=.1),
                    dict(touchdown_contact_mps=.5), dict(touchdown_speed_mps=float("nan"))):
            with self.assertRaises(ValueError):
                touchdown_speeds(bad)

    def test_touchdown_is_stamped_immutable_map_reference_with_free_yaw(self):
        io = self.io
        io.touchdowns = Mock()
        io.touchdowns.get_num_connections.return_value = 1
        goal = (.1, -.05, 0.)
        io.send_touchdown(goal)
        io.send_touchdown(goal)
        io.touchdowns.publish.assert_called_once()
        packet = io.touchdowns.publish.call_args.args[0]
        self.assertEqual(packet.header.frame_id, "map")
        self.assertEqual(packet.header.stamp.to_sec(), self.ros)
        p = packet.pose.position
        self.assertEqual((p.x, p.y, p.z), goal)
        self.assertEqual(packet.pose.orientation, PoseStamped().pose.orientation)
        self.ros -= .1
        with self.assertRaisesRegex(StopMission, "clock"):
            io.send_touchdown(goal)
        io.touchdowns.get_num_connections.return_value = 0
        with self.assertRaisesRegex(StopMission, "channel"):
            io.send_touchdown(goal)

    def test_release_yaw_is_not_a_zero_degree_command(self):
        self.send()
        self.io.save("state", "POSE_REF")
        self.assertTrue(self.io.ref_owned)
        self.send()  # no duplicate timestamp
        self.ros += .05
        self.send((0., 0., .99, 0.))
        self.ros += .05
        self.send((0., 0., .98, None))
        a, b, c = [call.args[0] for call in self.io.references.publish.call_args_list]
        self.assertTrue(a.header.stamp < b.header.stamp < c.header.stamp)
        self.assertEqual(c.header.frame_id, "map")
        self.assertAlmostEqual(a.pose.orientation.z, math.sqrt(.5))
        self.assertAlmostEqual(a.pose.orientation.w, math.sqrt(.5))
        self.assertEqual(b.pose.orientation.w, 1.)
        q = c.pose.orientation
        self.assertEqual((q.x, q.y, q.z, q.w), (0., 0., 0., 0.))

    def test_watchdog_fallback_between_ticks_latches_even_if_new_owner_appears(self):
        self.send()
        for value in ("POSE_REF", "HOVER", "POSE_REF"):
            self.io.save("state", value)
        self.ros += .04
        self.assertFalse(self.io.ref_owned)
        with self.assertRaisesRegex(StopMission, "Lost POSE_REF"):
            self.send()
        self.io.references.publish.assert_called_once()

    def test_no_stream_restart_after_stall_or_clock_step(self):
        self.send()
        self.io.save("state", "POSE_REF")
        for wall, ros in ((.31, .04), (.05, .31), (.01, -.01), (.16, .16)):
            self.io.ref_ttl = .15 if wall == .16 else .30
            self.io.approach_error = None
            self.ros, self.wall = 10.+ros, 10.+wall
            with self.subTest(wall=wall, ros=ros), self.assertRaisesRegex(StopMission, "interrupted"):
                self.send()
            self.ros, self.wall = 10.04, 10.04
            with self.assertRaisesRegex(StopMission, "interrupted"):
                self.send()
        self.io.references.publish.assert_called_once()

    def test_reference_bounds_and_exclusive_session(self):
        for ref in ((float("nan"), 0., 1., 0.), (1.01, 0., 1., 0.), (0., 0., -.2, 0.),
                    (.4, -.4, .6, None), (.03, .03, 1., float("nan"))):
            with self.subTest(ref=ref), self.assertRaises(StopMission):
                self.send(ref)
        self.io.goal = Time.from_sec(6.)
        with self.assertRaises(StopMission):
            self.send()
        self.io.goal = None
        self.io.references.get_num_connections.return_value = 0
        with self.assertRaises(StopMission):
            self.send()
        self.io.references.get_num_connections.return_value = 1
        self.io.end_approach()
        with self.assertRaises(StopMission):
            self.send()
        self.io.references.publish.assert_not_called()

    def position(self, x, yaw):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = Time.from_sec(self.ros)
        msg.pose.position.x = x
        msg.pose.orientation.z = math.sin(math.radians(yaw)/2)
        msg.pose.orientation.w = math.cos(math.radians(yaw)/2)
        self.io._pose(msg)
        self.ros += .025

    def test_transient_pose_jump_in_peer_wait_or_handover(self):
        for jump in ((.11, 179.), (0., -165.)):
            self.io.poses.clear()
            self.io.approach_error = None
            self.position(0., 179.)
            self.position(.02, -179.)
            self.io.check_approach()
            self.position(*jump)
            self.position(0., 179.)
            with self.subTest(jump=jump), self.assertRaisesRegex(StopMission, "Discontinuous"):
                self.io.check_approach()

    def test_handover_requires_both_fresh_feedback_values(self):
        self.wall = 10.1
        self.io.save("state", "HOVER")
        self.assertFalse(self.io.confirmed_since("HOVER", True, 10.05))
        self.io.save("ready", True)
        self.assertTrue(self.io.confirmed_since("HOVER", True, 10.05))
        self.io.save("ready", False)
        self.assertFalse(self.io.confirmed_since("HOVER", True, 10.05))

    @patch("precision_mission.mission.rpc")
    def test_never_resume_an_unowned_pause(self, rpc):
        io = self.io
        io.save("state", "PAUSED")
        io.save("ready", False)
        io.flight_guard = Mock(return_value=(self.nav, .0))
        flight = PrecisionFlight(io, {}, {"landing": {}})
        flight.approach_deadline = 20.
        with self.assertRaisesRegex(StopMission, "PAUSED"):
            flight.switch_to_reference()
        rpc.assert_not_called()

    def test_airborne_state_is_required_even_while_paused(self):
        io = GroundLink.__new__(GroundLink)
        io.sync, io.ctrl, io.data = Mock(), Mock(), self.io.data
        io.approach_limits = self.io.approach_limits
        io.approach_error, io.last_reference = None, None
        io.fcu_state = Mock(return_value=SimpleNamespace(mode="OFFBOARD", armed=True))
        io.telemetry = Mock(return_value=(self.nav, .0))
        with self.assertRaisesRegex(StopMission, "airborne"):
            io.flight_guard()
        msg = SimpleNamespace(landed_state=2, header=SimpleNamespace(stamp=Time.from_sec(10.)))
        io.data["extended"] = (self.wall, msg)
        io.flight_guard()
        msg.landed_state = 1
        with self.assertRaisesRegex(StopMission, "airborne"):
            io.flight_guard()
        msg.landed_state = 2
        self.ros += 1.4
        with self.assertRaisesRegex(StopMission, "airborne"):
            io.flight_guard()
        msg.header.stamp = Time.from_sec(self.ros)
        io.fcu_state.return_value.mode = "POSCTL"
        with self.assertRaisesRegex(StopMission, "OFFBOARD"):
            io.flight_guard()

    def test_controller_subscriber_required_even_with_recorder(self):
        local = "/uav_ctrl/cmd_pose_ref"
        terminal = "/uav_ctrl/cmd_touchdown"
        with self.assertRaisesRegex(ValueError, "cmd_touchdown"):
            check_reference_input({local: ["/uav_ctrl_node"]})
        check_reference_input({k: ["/uav_ctrl_node"] for k in (local, terminal)})
        for name in ("uav1", "uav2"):
            ns = "/"+name+"/"
            topic = "/"+name+local
            self.assertIn(local+":="+topic, remaps(name))
            self.assertIn(terminal+":=/"+name+terminal, remaps(name))
            check_reference_input({k: ["/recorder", ns+"uav_ctrl_node"]
                                   for k in (topic, "/"+name+terminal)}, ns)
            for subs in ({}, {topic: ["/recorder"]}, {topic: ["/other/uav_ctrl_node"]},
                         {topic: [ns+"uav_ctrl_node"], local: ["/uav_ctrl_node"]}):
                with self.subTest(name=name, subs=subs), self.assertRaises(ValueError):
                    check_reference_input(subs, ns)
