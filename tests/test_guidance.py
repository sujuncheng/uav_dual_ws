from pathlib import Path
import unittest

import numpy as np

from precision_mission.config import load_precision, load_vehicle
from precision_mission.geometry import Pose, optical_to_flu, pose_at, rpy_deg, target_in_map
from precision_mission.guidance import LandingGuide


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

    def feed(self, xy=(0., 0.), z=1., pad_z=0., speed=0., valid=True):
        self.t += .05
        sample = pose(self.t, [0, 0, z])
        # Independent pinhole-axis mapping for the nominal downward camera.
        point = [-xy[1], .108 - xy[0], z - .01 - pad_z]
        self.guide.observe(self.t, self.guide.frame, point if valid else None, [sample], self.t, self.t)
        return self.guide.command(sample, speed, self.t, self.t)

    def test_repeated_frames_do_not_acquire(self):
        self.feed()
        for _ in range(10):
            self.assertFalse(self.guide.observe(self.t, self.guide.frame, [0, 0, 1],
                                                [pose(self.t)], self.t, self.t))
        self.assertFalse(self.guide.locked(self.t, self.t))

    def test_alignment_speed_and_descent(self):
        for _ in range(15):
            c = self.feed((.36, -.23))
        self.assertEqual(c.phase, "ALIGN")
        self.assertGreater(c.velocity[0], 0)
        self.assertLess(c.velocity[1], 0)
        self.assertEqual(c.velocity[2], 0)
        self.assertLessEqual(np.linalg.norm(c.velocity[:2]), self.params["max_xy_mps"] + 1e-6)
        for _ in range(25):
            c = self.feed(speed=.2)
        self.assertNotEqual(c.phase, "DESCEND")
        for _ in range(20):
            c = self.feed()
        self.assertEqual(c.phase, "DESCEND")
        self.assertAlmostEqual(c.velocity[2], -self.params["descent_mps"])
        for _ in range(6):
            c = self.feed((0.10, 0))
        self.assertEqual(c.phase, "ALIGN")
        self.assertEqual(c.velocity[2], 0.)

    def test_invalid_frame_brakes_and_requires_reacquisition(self):
        for _ in range(22):
            c = self.feed()
        self.assertEqual(c.phase, "DESCEND")
        c = self.feed(valid=False)
        self.assertEqual(c.phase, "HOLD_LOST")
        self.assertEqual(c.velocity, (0., 0., 0.))
        self.assertEqual(self.feed().phase, "HOLD_LOST")
        for _ in range(6):
            c = self.feed()
        self.assertEqual(c.phase, "ALIGN")

    def test_stale_frame_and_bad_geometry(self):
        for _ in range(8):
            self.feed()
        self.assertFalse(self.guide.locked(self.t, self.t + .5))
        for _ in range(16):
            self.assertEqual(self.feed((1., 0.)).phase, "HOLD_LOST")
            self.assertEqual(self.feed(pad_z=.35).phase, "HOLD_LOST")
        for frame, point, history in [("other", [0, 0, 1], [pose(8.)]),
                                      (self.guide.frame, [0, 0, 1], []),
                                      (self.guide.frame, [np.nan, 0, 1], [pose(8.)]),
                                      (self.guide.frame, [0, 0, -1], [pose(8.)])]:
            self.t += .05
            self.assertFalse(self.guide.observe(self.t, frame, point, history, self.t, self.t))

    def test_visual_height_and_final_stability(self):
        for _ in range(42):
            c = self.feed(z=.34, pad_z=-.12)
        self.assertEqual(c.phase, "DESCEND")
        self.assertLess(c.velocity[2], 0.)
        for _ in range(35):
            c = self.feed(z=.23, pad_z=-.12)
        self.assertEqual(c.phase, "HANDOFF")
        self.assertEqual(c.velocity, (0., 0., 0.))

    def test_aircraft_outside_tracking_area(self):
        with self.assertRaises(ValueError):
            self.guide.command(pose(1., (1., 0., 1.)), 0., 1., 1.)


if __name__ == "__main__":
    unittest.main()
