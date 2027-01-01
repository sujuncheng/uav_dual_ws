"""The start signal never grants permission to a stale, paused or single-aircraft graph."""
import concurrent.futures
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, ExtendedState
from rospy import Time
from std_msgs.msg import Bool

from dual_mission.plan import NAMES
from scripts.scene import start_policy
from scripts.wait_for_start import StartGate


class TestPolicy(unittest.TestCase):
    def test_strict_boolean_and_override(self):
        for value in (None, 1, 0, "true", "false", []):
            with self.subTest(value=value), self.assertRaises(ValueError):
                start_policy(dict(uav1={}, uav2={}, sim_auto_start=value), "auto-start")
        self.assertTrue(start_policy(dict(uav1={}, uav2={})))  # legacy field
        cfg = dict(uav1={}, uav2={}, sim_auto_start=False)
        self.assertFalse(start_policy(cfg))
        self.assertTrue(start_policy(cfg, "auto-start"))
        self.assertFalse(start_policy(cfg, "wait-start"))
        with self.assertRaises(ValueError):
            start_policy(dict(uav1={}, uav2={}, sim_autostart=False))


class TestStartSignal(unittest.TestCase):
    def setUp(self):
        wall = patch("scripts.wait_for_start.time.monotonic", return_value=40.)
        self.clock = wall.start()
        self.addCleanup(wall.stop)
        ros = patch("scripts.wait_for_start.rospy.get_time", return_value=10.)
        ros.start()
        self.addCleanup(ros.stop)
        self.gate = StartGate()
        self.pose = PoseStamped()
        self.pose.header.stamp = Time.from_sec(10.)
        self.pose.header.frame_id = "map"
        for name in NAMES:
            self.gate.update(State(connected=True, armed=False), (name, "state"))
            self.gate.update(ExtendedState(landed_state=1), (name, "ground"))
            self.gate.update(Bool(True), (name, "camera"))
            self.gate.update(self.pose, (name, "pose"))

    def test_configured_mode_skips_only_the_camera(self):
        fixed = StartGate(vision_enabled=False)
        for name in NAMES:
            fixed.update(State(connected=True, armed=False), (name, "state"))
            fixed.update(ExtendedState(landed_state=1), (name, "ground"))
            self.assertFalse(fixed.start(None).success)
            fixed.update(self.pose, (name, "pose"))
        self.assertTrue(fixed.start(None).success)
        self.assertIn("camera", StartGate().limits)

    def test_duplicate_triggers_accept_once(self):
        with concurrent.futures.ThreadPoolExecutor(6) as pool:
            answers = list(pool.map(self.gate.start, [None]*10))
        self.assertEqual(sum(answer.success for answer in answers), 1)
        self.assertTrue(self.gate.requested.is_set())

    def test_both_required(self):
        self.assertFalse(StartGate().start(None).success)
        for name in NAMES:
            for key, msg in (("state", State(connected=False)), ("state", State(connected=True, armed=True)),
                             ("ground", ExtendedState(landed_state=2)), ("camera", Bool(False))):
                with self.subTest(name=name, key=key):
                    self.gate.update(msg, (name, key))
                    self.assertFalse(self.gate.start(None).success)
                    self.assertFalse(self.gate.requested.is_set())
                    self.gate.samples[name, key] = 40.
        self.assertTrue(self.gate.start(None).success)

    def test_frozen_time_rejects_even_repeated_poses(self):
        self.clock.return_value = 40.6
        for name in NAMES:
            self.gate.update(self.pose, (name, "pose"))
        self.assertFalse(self.gate.start(None).success)
        for name in NAMES:
            self.pose.header.stamp = Time.from_sec(10.01)
            self.gate.update(self.pose, (name, "pose"))
        self.assertTrue(self.gate.start(None).success)

    def test_stale_ground_evidence(self):
        self.gate.samples["uav2", "ground"] = 35.
        self.assertIn("uav2/ground", self.gate.start(None).message)
        with patch("scripts.wait_for_start.rospy.is_shutdown", return_value=True):
            self.gate.update(SimpleNamespace(landed_state=1), ("uav2", "ground"))
            self.assertFalse(self.gate.start(None).success)
