from collections import deque
from pathlib import Path
import threading
from types import SimpleNamespace
from unittest.mock import patch
import unittest

import cv2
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
        self.vehicle = vehicle
        self.guide = LandingGuide(self.params, vehicle, [0., 0., 1., 0.])
        self.t = 5.

    def test_configured_landing_uses_surveyed_height_and_waypoint_heading(self):
        for x, y, z, yaw in ((4., .3, -.43, 35.), (0., 0., -.18, -15.)):
            cfg = dict(self.params, pad_z_m=z, yaw_offset_deg=90.)
            guide = LandingGuide(cfg, {}, [x, y, 1.3, yaw], vision_enabled=False)
            self.assertTrue(guide.locked)
            guide.start_reference(pose(2., (x, y, 1.3), yaw))
            np.testing.assert_allclose(guide.target, [x, y, z])
            np.testing.assert_allclose(guide.aim_xy, [x, y])
            self.assertEqual(guide.yaw_goal, yaw)
            self.assertFalse(guide.target.flags.writeable)

    def pixels(self, sample, xy, z=0., yaw=0., ids=(2,)):
        """Generate ideal raw corner observations from a known world pose."""
        guide = self.guide
        printed = np.vstack([guide.board.corners(k) for k in ids])
        rot = rpy_deg([0., 0., yaw]) @ optical_to_flu([0., 0., 0.])
        world = np.array([*xy, z]) + np.column_stack((printed, np.zeros(len(printed)))) @ rot.T
        optical = (world - sample.xyz - sample.rotation @ guide.offset) @ (sample.rotation @ guide.rotation)
        return cv2.projectPoints(optical, np.zeros(3), np.zeros(3), guide.model.k, guide.model.d)[0].ravel()

    def feed(self, xy=(0., 0.), pad_z=0., valid=True, gap=.10, yaw=0.):
        self.t += gap
        sample = pose(self.t)
        pixels = self.pixels(sample, xy, pad_z, yaw) if valid else []
        return self.guide.observe(self.t, self.guide.frame, [2], pixels, [sample], self.t)

    def lock(self, xy=(0., 0.), pad_z=0.):
        for _ in range(self.params["min_frames"]):
            self.assertTrue(self.feed(xy, pad_z))
        self.assertTrue(self.guide.locked)

    def command(self, x=0., y=0., z=1., speed=0., dt=.05, yaw=0., fresh=True):
        self.t += dt
        return self.guide.command(pose(self.t, [x, y, z], yaw), speed, fresh)

    def test_repeated_and_short_bursts_do_not_acquire(self):
        self.assertTrue(self.feed())
        for _ in range(15):
            self.assertFalse(self.guide.observe(self.t, self.guide.frame, [2], [],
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
            pixels = self.pixels(pose(self.t, [x, 0, 1], yaw), [.19, -.12], yaw=28.)
            self.assertTrue(self.guide.observe(self.t, self.guide.frame, [2], pixels, history, self.t+.12))
        self.assertAlmostEqual(self.guide.yaw_deg, 28., places=5)
        np.testing.assert_allclose(self.guide.target, [.19, -.12, 0.], atol=1e-7)

    def test_bad_timing_geometry_or_point_do_not_count(self):
        self.assertFalse(self.feed((1., 0.)))
        self.assertFalse(self.feed(pad_z=.35))
        pixels = self.pixels(pose(self.t), (0., 0.))
        for frame, corners, delay, skew in [("other", pixels, .01, .01),
                                           (self.guide.frame, pixels, .45, .01),
                                           (self.guide.frame, pixels, .1, .09),
                                           (self.guide.frame, [np.nan]*8, .1, .02),
                                           (self.guide.frame, [0., 0.]*4, .1, .02)]:
            self.t += .1
            history = [pose(self.t-skew), pose(self.t+skew)]
            self.assertFalse(self.guide.observe(self.t, frame, [2], corners, history, self.t+delay))
        self.assertEqual(self.guide.count, 0)

    def test_no_vision_during_alignment_descent_or_handoff(self):
        self.lock((.26, -.13), pad_z=-.12)
        self.assertEqual(self.command().reference, (0., 0., 1., 0.))
        previous = np.zeros(2)
        for _ in range(35):
            c = self.command(*previous, speed=.2)
            self.assertEqual(c.phase, "ALIGN")
            self.assertGreater(c.reference[0], 0.)
            self.assertLess(c.reference[1], 0.)
            self.assertEqual(c.reference[2], 1.)
            self.assertLessEqual(np.linalg.norm(c.reference[:2]-previous), .010001)
            previous = np.array(c.reference[:2])
        np.testing.assert_allclose(previous, [.26, -.13], atol=1e-7)
        for _ in range(12):
            c = self.command(*previous)
        self.assertEqual(c.phase, "DESCEND")
        self.assertIsNone(c.reference[-1])
        self.assertAlmostEqual(c.reference[2]-self.command(*previous).reference[2],
                               self.params["descent_mps"]*.05)
        self.assertEqual(self.command(.35, -.13).phase, "DESCEND")  # hysteresis
        c = self.command(.38, -.13, .99)
        self.assertEqual(c.phase, "ALIGN")
        self.assertEqual(c.reference[2], .99)
        self.assertIsNone(c.reference[-1])
        phases = set()
        for _ in range(160):
            c = self.command(*previous, z=c.reference[2], yaw=18.)
            phases.add(c.phase)
            self.assertIsNone(c.reference[-1])
            np.testing.assert_allclose(c.reference[:2], [.26, -.13], atol=1e-7)
        self.assertEqual(phases, {"ALIGN", "DESCEND", "SETTLE", "HANDOFF"})
        self.assertEqual(c.phase, "HANDOFF")
        self.assertAlmostEqual(c.reference[2], .28)  # measured -0.12 + handoff 0.40
        self.assertTrue(self.guide.handoff_valid(pose(self.t, [.26, -.13, .29]), .01))
        self.assertFalse(self.guide.handoff_valid(pose(self.t, [.26, -.13, .29]), .18))
        self.assertFalse(self.guide.handoff_valid(pose(self.t, [.34, -.13, .29]), .01))
        self.assertFalse(self.guide.handoff_valid(pose(self.t, [.26, -.13, .36]), .01))

    def test_circular_filter_yaw_offset_and_short_turn(self):
        self.params["yaw_offset_deg"] = 5.
        self.feed(yaw=80.)
        for i in range(8):
            self.feed(yaw=179. if i%2 else -179.)
        self.assertTrue(self.guide.locked)
        self.assertEqual(self.guide.count, 8)
        self.assertAlmostEqual(abs(self.guide.yaw_deg), 180.)
        self.command(yaw=179.)
        self.assertAlmostEqual(self.command(yaw=179.).reference[3], 179.75)
        self.assertAlmostEqual(self.command(yaw=179.).reference[3], -179.50)
        for _ in range(14):
            self.assertEqual(self.command(yaw=162.).phase, "ALIGN")
        for _ in range(14):
            c = self.command(yaw=-175.)
        self.assertEqual(c.phase, "DESCEND")
        self.assertIsNone(c.reference[3])

    def test_outlet_uses_print_heading_plus_offset_for_alignment_and_handoff(self):
        self.params["yaw_offset_deg"] = 15.
        self.guide = LandingGuide(self.params, self.vehicle, [0., 0., 1., 0.], offset_flu=(.12, .05, -.08))
        for _ in range(self.params["min_frames"]):
            self.assertTrue(self.feed((.02, -.03), yaw=75.))
        cmd = self.command()
        for _ in range(300):
            x, y, z, yaw = cmd.reference
            cmd = self.command(x, y, z, yaw=90. if yaw is None else yaw)
            if cmd.phase == "HANDOFF":
                break
        self.assertEqual(cmd.phase, "HANDOFF")
        np.testing.assert_allclose(self.guide.target, [.02, -.03, 0.], atol=1e-6)
        np.testing.assert_allclose(cmd.reference[:3], [.07, -.15, .40], atol=1e-6)
        self.assertTrue(self.guide.handoff_valid(pose(self.t, [.07, -.15, .4], 90.), .0))
        self.assertFalse(self.guide.handoff_valid(pose(self.t, [.02, -.03, .4], 90.), .0))

    def test_delivery_with_heading_disabled_uses_the_held_heading(self):
        self.params["align_yaw"] = False
        self.guide = LandingGuide(self.params, self.vehicle, [0., 0., 1., 0.], offset_flu=(.12, .05))
        self.lock()
        self.command(yaw=-90.)
        np.testing.assert_allclose(self.guide.aim_xy, [-.05, .12], atol=1e-6)

    def test_compensation_cannot_move_aim_outside_landing_area(self):
        self.guide = LandingGuide(self.params, self.vehicle, [0., 0., 1., 0.], offset_flu=(-.5, 0.))
        self.lock((.28, 0.))
        with self.assertRaisesRegex(ValueError, "Compensated landing point"):
            self.command()

    def test_yaw_disabled_and_no_progress_with_stale_telemetry(self):
        self.params["align_yaw"] = False
        self.lock()
        self.assertAlmostEqual(self.command(yaw=45.).reference[3], 45.)
        for _ in range(14):
            c = self.command(yaw=45.)
        self.assertEqual(c.phase, "DESCEND")
        c = self.command(x=.05, yaw=42., fresh=False)
        self.assertEqual(c.phase, "HOLD")
        self.assertEqual(c.reference, (.05, 0., 1., None))
        self.assertEqual(self.command(x=.05, yaw=41.).phase, "ALIGN")

    def test_gap_restarts_collection_without_requiring_every_frame(self):
        for _ in range(7):
            self.feed()
        self.feed(gap=.5)
        self.assertFalse(self.guide.locked)
        self.assertEqual(self.guide.count, 1)
        for _ in range(7):
            self.feed(gap=.25)
        self.assertTrue(self.guide.locked)

    def test_slew_stops_for_a_lagging_airframe(self):
        self.lock((.32, .02))
        for _ in range(55):
            decision = self.command()
            self.assertLessEqual(np.linalg.norm(decision.reference[:2]), .150001)
            self.assertEqual(decision.reference[2], 1.)
        for _ in range(60):
            decision = self.command(.32, .02)
            self.assertGreaterEqual(decision.reference[2], .85)
        self.assertAlmostEqual(decision.reference[2], .85)

    def test_delayed_controller_acceptance_is_not_integrated_as_motion(self):
        self.lock((.30, 0.))
        initial = self.guide.start_reference(pose(self.t))
        for _ in range(10):
            self.t += .05
            self.assertEqual(self.guide.start_reference(pose(self.t, [.005, 0., 1.])), initial)
        self.assertAlmostEqual(self.command(dt=.04).reference[0], .008)

    def test_rebound_during_settling_restarts_handoff(self):
        self.lock()
        decision = self.command()
        for _ in range(140):
            if decision.phase == "SETTLE":
                break
            decision = self.command(z=decision.reference[2])
        self.assertEqual(decision.phase, "SETTLE")
        for _ in range(5):
            self.assertEqual(self.command(z=.42).phase, "SETTLE")
        self.assertEqual(self.command(z=.46).phase, "DESCEND")
        for _ in range(6):
            self.assertEqual(self.command(z=.42).phase, "SETTLE")
        self.assertEqual(self.command(z=.42, dt=.11).phase, "HANDOFF")

    def test_low_hover_rejected_before_position_stream(self):
        self.lock()
        with self.assertRaisesRegex(ValueError, "Insufficient"):
            self.guide.start_reference(pose(self.t, [0, 0, .44]))

    def test_reset_hover_invalidates_an_old_batch(self):
        for _ in range(7):
            self.feed()
        self.guide.reset_hover()
        self.feed()
        self.assertFalse(self.guide.locked)
        self.assertEqual(self.guide.count, 1)

    def test_horizontal_plane_fit_with_roll_and_bad_corner_residual(self):
        sample = Pose(self.t, np.array([.03, .01, 1.30]),
                      np.array([np.sin(.06), 0., 0., np.cos(.06)]))
        ids = [1, 2, 3, 4, 5]
        self.guide.model.d[:] = [-.08, .03, .001, -.001, .0]
        corners = self.pixels(sample, [.07, -.04], .03, 32., ids)
        self.assertTrue(self.guide.observe(self.t, self.guide.frame, ids, corners, [sample], self.t))
        _, center, yaw = self.guide.samples[-1]
        np.testing.assert_allclose(center, [.07, -.04, .03], atol=1e-6)
        self.assertAlmostEqual(yaw, 32., places=4)
        sample = Pose(self.t+.1, sample.xyz, sample.q)
        corners[4] += 25.
        self.assertFalse(self.guide.observe(sample.stamp, self.guide.frame, ids, corners, [sample], sample.stamp))
        self.assertEqual(self.guide.reason, "plane_reprojection")
        tilted = Pose(self.t+.2, sample.xyz, np.array([np.sin(.11), 0., 0., np.cos(.11)]))
        self.assertFalse(self.guide.observe(tilted.stamp, self.guide.frame, ids, corners, [tilted], tilted.stamp))
        self.assertEqual(self.guide.reason, "camera_tilt")
        self.assertEqual(len(self.guide.samples), 1)

    def test_distortion_and_marker_layout_gates(self):
        self.guide.model.d[:] = [.09, -.04, .001, -.001, .008]
        for ids in ([4], [2, 2], [0], [], [2, 524], [1, 3]):
            self.t += .1
            sample = pose(self.t, [0., 0., 1.5], yaw=35.)
            points = self.pixels(sample, [.07, -.06], .02, -25., ids or [2]) if ids != [0] else []
            good = ids in ([2, 524], [1, 3])
            self.assertEqual(self.guide.observe(self.t, self.guide.frame, ids, points, [sample], self.t), good)
        self.assertEqual(len(self.guide.samples), 2)
        for _, center, yaw in self.guide.samples:
            np.testing.assert_allclose(center, [.07, -.06, .02], atol=1e-5)
            self.assertAlmostEqual(yaw, -25., places=4)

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
