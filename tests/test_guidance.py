from collections import deque
from pathlib import Path
import threading
from types import SimpleNamespace
from unittest.mock import patch
import unittest

import numpy as np

from precision_mission.config import load_precision, load_vehicle
from precision_mission.geometry import Pose, optical_to_flu, pose_at, rpy_deg, target_in_map
from precision_mission.guidance import LandingGuide
from precision_mission.link import Link, StopMission
from rospy import Time


CFG = Path(__file__).resolve().parents[1] / "src/precision_bringup/config"


def pose(t, xyz=(0, 0, 1), yaw=0):
    half = np.deg2rad(yaw) / 2.
    return Pose(t, np.asarray(xyz, dtype=float), np.asarray([0, 0, np.sin(half), np.cos(half)]))


class TestGeometry(unittest.TestCase):
    def test_signs(self):
        rot = optical_to_flu([0., 0., 0.])
        # Camera right -> vehicle right (-Y), image down -> rear (-X).
        np.testing.assert_allclose(rot @ [0.1, 0.2, 1], [-.2, -.1, -1])
        p = target_in_map(pose(10, (1, 2, 1.1), yaw=90), np.array([.1, -.1, -.1]),
                          rot, np.array([.1, -.2, 1.]))
        np.testing.assert_allclose(p, [1.2, 2.3, 0.], atol=1e-6)
        np.testing.assert_allclose(optical_to_flu([0, 0, 90]) @ [1, 0, 1],
                                   [1, 0, -1], atol=1e-8)

    def test_interpolation_and_missing_pose(self):
        history = [pose(1, yaw=179), pose(1.04, (1, 0, 1), -179)]
        sample = pose_at(history, 1.02)
        np.testing.assert_allclose(sample.xyz, [.5, 0, 1])
        self.assertAlmostEqual(abs(sample.yaw_deg), 180)
        self.assertIsNone(pose_at(history, 1.2))
        self.assertIsNone(pose_at(history, .999))
        self.assertIsNone(pose_at(history, 1.041))
        self.assertIsNone(pose_at(history, 1.02, max_skew=.019))
        self.assertIs(pose_at(history, 1.), history[0])
        self.assertIsNone(pose_at([pose(1), pose(1.2)], 1.1))
        self.assertIsNone(pose_at([], 1))

    def test_rolled_pose(self):
        xyz = np.array([.1, .1, 1.])
        p = Pose(1., xyz, np.array([np.sin(0.08), 0, 0, np.cos(0.08)]))
        r = rpy_deg([np.rad2deg(0.16), 0, 0])
        np.testing.assert_allclose(p.rotation, r)
        expected = xyz + r @ [0., 0., -1.]
        np.testing.assert_allclose(target_in_map(p, np.zeros(3), optical_to_flu([0, 0, 0]),
                                                 [0., 0., 1.]), expected)


class TestGuidance(unittest.TestCase):
    def setUp(self):
        vehicle = load_vehicle(CFG / "sim.yaml", "sim")
        self.params = load_precision(CFG / "precision.yaml", vehicle)["landing"]
        self.guide = LandingGuide(self.params, vehicle["camera"], [0., 0., 1., 0.])
        self.t = 5.

    def feed(self, xy=(0., 0.), pad_z=0., valid=True, gap=.06):
        self.t += gap
        point = [-xy[1], .108 - xy[0], .99 - pad_z] if valid else None
        return self.guide.observe(self.t, self.guide.frame, point, [pose(self.t)], self.t)

    def lock(self, xy=(0., 0.), pad_z=0.):
        for _ in range(self.params["min_frames"]):
            self.assertTrue(self.feed(xy, pad_z))
        self.assertTrue(self.guide.locked)

    def command(self, x=0., y=0., z=1., speed=0., dt=.05):
        self.t += dt
        return self.guide.command(pose(self.t, [x, y, z]), speed)

    def test_repeated_and_short_bursts_do_not_acquire(self):
        self.assertTrue(self.feed())
        for _ in range(15):
            self.assertFalse(self.guide.observe(self.t, self.guide.frame, [0, 0, 1],
                                                [pose(self.t)], self.t))
            self.feed(gap=.005)
        self.assertFalse(self.guide.locked)
        self.assertEqual(self.guide.reason, "short_sample_span")
        with self.assertRaisesRegex(ValueError, "No fixed"):
            self.command()

    def test_nonconsecutive_observations_reject_outlier_and_freeze(self):
        self.feed((.36, -.22))
        for i in range(self.params["min_frames"]):
            self.feed(valid=False)
            self.feed((.145 if i % 2 else .155, -.06))
        self.assertTrue(self.guide.locked)
        self.assertEqual(self.guide.count, 8)
        self.assertFalse(self.feed((-.1, .2)))
        self.assertFalse(self.feed(valid=False, gap=10.))
        np.testing.assert_allclose(self.guide.target, [.15, -.06, 0.], atol=1e-8)
        with self.assertRaises(ValueError):
            self.guide.target[0] = 0.
        self.assertEqual(self.command().phase, "ALIGN")

    def test_incoherent_or_sparse_observations_do_not_lock(self):
        for i in range(24):
            self.feed((.11 if i % 2 else -.14, 0.))
        self.assertFalse(self.guide.locked)
        for _ in range(12):
            self.feed(gap=.6)
        self.assertLess(self.guide.count, self.params["min_frames"])
        self.assertFalse(self.guide.locked)

    def test_interpolate_each_image_before_combining(self):
        for i in range(8):
            self.t += .1
            yaw = 5*i
            x = .005*i
            history = [pose(self.t-.02, [x-.003, 0, 1], yaw-2),
                       pose(self.t+.02, [x+.003, 0, 1], yaw+2)]
            # Pixel-derived camera translation at the midpoint, not at receipt time.
            fwd, left, up = rpy_deg([0, 0, -yaw]) @ [.19-x, -.12, -1.]
            point = [-left, .108-fwd, -up-.01]
            self.assertTrue(self.guide.observe(self.t, self.guide.frame, point, history, self.t+.12))
        np.testing.assert_allclose(self.guide.target, [.19, -.12, 0.], atol=1e-7)

    def test_bad_timing_geometry_or_point_do_not_count(self):
        self.assertFalse(self.feed((1., 0.)))
        self.assertFalse(self.feed(pad_z=.35))
        for frame, point, delay, skew in [("other", [0, 0, 1], .01, .01),
                                          (self.guide.frame, [0, 0, 1], .24, .01),
                                          (self.guide.frame, [0, 0, 1], .1, .09),
                                          (self.guide.frame, [np.nan, 0, 1], .1, .02),
                                          (self.guide.frame, [0, 0, -1], .1, .02)]:
            self.t += .1
            history = [pose(self.t-skew), pose(self.t+skew)]
            self.assertFalse(self.guide.observe(self.t, frame, point, history, self.t+delay))
        self.assertEqual(self.guide.count, 0)

    def test_no_vision_during_alignment_descent_or_handoff(self):
        self.lock((.26, -.13), pad_z=-.12)
        c = self.command()
        self.assertEqual(c.phase, "ALIGN")
        self.assertGreater(c.velocity[0], 0.)
        self.assertLess(c.velocity[1], 0.)
        self.assertEqual(c.velocity[2], 0.)
        self.assertLessEqual(np.linalg.norm(c.velocity[:2]), self.params["max_xy_mps"]+1e-6)
        for i in range(20):
            self.command(.013*(i+1), -.0065*(i+1), speed=.2)
        for _ in range(20):
            self.assertEqual(self.command(.26, -.13, speed=.2).phase, "ALIGN")
            self.assertEqual(self.command(.26, -.13, dt=0).phase, "ALIGN")
        for _ in range(20):
            c = self.command(.26, -.13)
        self.assertEqual(c.phase, "DESCEND")
        self.assertAlmostEqual(c.velocity[2], -self.params["descent_mps"])
        c = self.command(.33, -.13)
        self.assertEqual(c.phase, "ALIGN")
        self.assertEqual(c.velocity[2], 0.)
        for i in range(60):
            c = self.command(.26, -.13, z=1.-.01*i)
        self.assertEqual(c.phase, "DESCEND")
        for _ in range(22):
            c = self.command(.26, -.13, z=.41)
        self.assertEqual(c.phase, "HANDOFF")
        self.assertEqual(c.velocity, (0., 0., 0.))
        self.assertTrue(self.guide.handoff_valid(pose(self.t, [.26, -.13, .41]), .01))
        self.assertFalse(self.guide.handoff_valid(pose(self.t, [.26, -.13, .41]), .18))
        self.assertFalse(self.guide.handoff_valid(pose(self.t, [.30, -.13, .41]), .01))

    def test_replayed_pose_cannot_advance_stability(self):
        self.lock()
        self.command()
        for _ in range(35):
            self.assertEqual(self.command(dt=0).phase, "ALIGN")
        with self.assertRaisesRegex(ValueError, "Discontinuous"):
            self.command(dt=.45)

    def test_position_jump_bounds_and_handoff_floor(self):
        self.lock()
        self.command()
        with self.assertRaisesRegex(ValueError, "outside"):
            self.command(x=1.)
        with self.assertRaisesRegex(ValueError, "Below"):
            self.command(z=.28)
        with self.assertRaisesRegex(ValueError, "Discontinuous"):
            self.command(x=.4)


class TestImageQueue(unittest.TestCase):
    @patch("precision_mission.link.now", return_value=5.03)
    def test_wait_for_second_pose_skip_before_enable_and_discard_stale(self, clock):
        io = Link.__new__(Link)
        io._pose_lock = threading.Lock()
        io.targets = deque()
        io.poses = deque([pose(5.)])
        for t in (4.80, 4.99, 5.01, 5.02):
            io._target(SimpleNamespace(header=SimpleNamespace(stamp=Time.from_sec(t))))
        self.assertEqual(io.observations(5., .23), ([], []))
        io.poses.append(pose(5.015))
        frames, history = io.observations(5., .23)
        self.assertEqual(len(frames), 1)
        self.assertIsNotNone(pose_at(history, frames[0].header.stamp.to_sec()))
        clock.return_value = 5.4
        io.poses.append(pose(5.025))
        self.assertEqual(io.observations(5., .23), ([], []))
        self.assertEqual(len(io.targets), 0)
        io.data = {}
        with self.assertRaisesRegex(StopMission, "Stale"):
            io.telemetry()


if __name__ == "__main__":
    unittest.main()
