"""Offline bearing, timestamp, hold and joint-release checks. No ROS graph or flight."""
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np
from rospy import Time

from precision_mission.acquisition import PadAcquisition, horizontal_fix
from precision_mission.config import load_precision
from precision_mission.geometry import Pose, optical_to_flu
from precision_mission.guidance import LandingGuide
from precision_mission.link import StopMission
from precision_mission.mission import PrecisionFlight
from precision_vision.model import Camera, load_yaml


PROFILE = Path(__file__).resolve().parents[1] / "src/precision_bringup/config/precision.yaml"


def pose(t, x=0., y=0., yaw=0., z=1.30):
    a = np.radians(yaw) / 2.
    return Pose(Time(0, round(t*1e9)).to_sec(), np.array([x, y, z]), np.array([0., 0., np.sin(a), np.cos(a)]))


class TestAcquisition(unittest.TestCase):
    def setUp(self):
        model = Camera(1920, 1080, [1182., 0., 954., 0., 1181., 543., 0., 0., 1.],
                       [.044, -.092, .0011, -.0006, .0])
        self.vehicle = dict(board=dict(marker_size_m=.033, pitch_m=.097, outer_size_m=.332),
                            camera=dict(intrinsics=model, frame_id="optical", position_flu_m=[.09, 0., -.11],
                                        mount_q=[0., .70710678, 0., .70710678]))
        self.cfg = load_precision(PROFILE, self.vehicle)["landing"]
        self.cfg.update(max_radius_m=.50)
        self.guide = LandingGuide(self.cfg, self.vehicle, [0., 0., 1.30, 0.])
        self.hold = PadAcquisition(self.guide, pose(1.), 1.)

    def observation(self, sample, target=(.28, -.08, -.12), ids=(2,)):
        """Independent pinhole projections of a horizontal board with print facing +X."""
        guide = self.guide
        printed = np.vstack([guide.board.corners(k) for k in ids] + [np.zeros((1, 2))])
        board = np.column_stack((-printed[:, 1], -printed[:, 0], np.zeros(len(printed))))
        nominal = optical_to_flu([0., 0., 0.])
        optical = ((board + target - sample.xyz) @ sample.rotation - [.09, 0., -.11]) @ nominal
        pixels = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), guide.model.k, guide.model.d)[0][:, 0]
        return SimpleNamespace(header=SimpleNamespace(stamp=Time(0, round(sample.stamp*1e9)), frame_id="optical"),
                               ids=ids, corners_px=pixels[:-1].ravel(), u=pixels[-1, 0], v=pixels[-1, 1],
                               detected=True, metric_valid=True, reason="ok", reprojection_px=.2)

    def feed(self, sample, target=(.28, -.08, -.12), speed=0., fresh=True, **changes):
        obs = self.observation(sample, target)
        vars(obs).update(changes)
        self.hold.update(sample, speed, fresh, obs, [sample], sample.stamp)
        return obs

    def test_ray_compensates_mount_distortion_yaw_tilt_and_image_time(self):
        p = Pose(1.1, np.array([.02, -.04, 1.3]), np.array([.03, -.03, .707, .707]))
        obs = self.observation(p, [.25, .12, 0.])
        np.testing.assert_allclose(horizontal_fix(self.guide, p, (obs.u, obs.v)), [.25, .12], atol=1e-7)
        # The current attitude is different. Only the capture-time attitude gives +X, +Y.
        self.hold.update(pose(1.15, yaw=-90.), .16, True, obs, [p], 1.15)
        self.assertGreater(self.hold.reference[0], 0.)
        self.assertGreater(self.hold.reference[1], 0.)
        self.assertEqual(self.hold.reference[2:], (1.3, 0.))
        self.assertAlmostEqual(np.linalg.norm(self.hold.reference[:2]), .015)

    def test_first_pixel_or_side_tag_moves_but_never_locks_or_changes_z(self):
        for reason, ids in [("single_satellite", (3,)), ("pixels_only", (2,))]:
            self.hold = PadAcquisition(self.guide, pose(1.), 1.)
            for i in range(1, 16):
                self.feed(pose(1. + i/10.), reason=reason, ids=ids, metric_valid=False, corners_px=[])
            self.assertGreater(self.hold.reference[0], 0.)
            self.assertLess(self.hold.reference[1], 0.)
            self.assertLessEqual(np.linalg.norm(self.hold.reference[:2]), .050001)
            self.assertEqual(self.hold.reference[2:], (1.30, 0.))
            self.assertFalse(self.guide.samples)

    def test_visible_edge_tag_has_bounded_coarse_only_bearing(self):
        self.feed(pose(1.1), ids=(3,), reason="single_satellite", metric_valid=False,
                  corners_px=[], u=1940., v=543.)
        # A centre just to the right of the image steers toward vehicle right.
        self.assertLess(self.hold.reference[1], 0.)
        ref = self.hold.reference
        self.feed(pose(1.2), ids=(3,), reason="single_satellite", metric_valid=False,
                  corners_px=[], u=2400., v=543.)
        self.assertEqual(self.hold.reference, ref)
        self.assertFalse(self.guide.samples)

    def test_wrong_marker_time_frame_and_loss_cannot_advance(self):
        initial = self.hold.reference
        for i, changes in enumerate([dict(ids=(6,)), dict(ids=(2, 2)), dict(ids=()), dict(u=-.1),
                                     dict(v=np.nan), dict(detected=False), dict(reprojection_px=20.),
                                     dict(reason="wrong_face"), dict(fresh=False)]):
            self.feed(pose(1.1 + i/10.), **changes)
            self.assertEqual(self.hold.reference, initial)
        p = pose(2.1)
        obs = self.observation(p)
        self.hold.update(p, .01, True, obs, [], p.stamp)
        self.assertEqual(self.hold.reason, "pose_gap")
        p = pose(2.2)
        obs = self.observation(p)
        obs.header.frame_id = "other"
        self.hold.update(p, 0., True, obs, [p], p.stamp)
        self.assertEqual(self.hold.reference, initial)
        obs = self.feed(pose(2.3))
        last = self.hold.reference
        self.assertNotEqual(initial, last)
        for item in (obs, None, self.observation(pose(2.4))):
            self.hold.update(pose(3.), 0., True, item, [pose(2.4)], 3.)
            self.assertEqual(self.hold.reference, last)
        self.feed(pose(3.1), detected=False)
        self.assertEqual(self.hold.reference, last)

    def test_outside_estimate_cannot_take_aircraft_beyond_its_radius(self):
        for i in range(1, 51):
            self.feed(pose(1.+i/10., *self.hold.reference[:2]), (0., .75, 0.))
            self.assertLess(np.linalg.norm(self.hold.reference[:2]), .5)
        self.assertIn("coarse_radius_limit", self.hold.reason)
        self.assertFalse(self.guide.samples)
        with self.assertRaisesRegex(ValueError, "outside landing"):
            self.feed(pose(6.1, y=.51))
        with self.assertRaisesRegex(ValueError, "height"):
            self.feed(pose(6.2, z=.42))

    def test_approach_corrected_hover_new_frames_and_no_return_to_waypoint(self):
        for i in range(1, 18):
            p = pose(1.+i/10., *self.hold.reference[:2])
            self.feed(p, speed=.13)
            if self.hold.phase == "FINE_SAMPLE":
                break
        self.assertEqual(self.hold.phase, "FINE_SAMPLE")
        self.assertFalse(self.guide.samples)
        held = self.hold.reference
        self.assertGreater(np.linalg.norm(held[:2]), .09)
        for i in range(1, 10):
            p = pose(3.+i/10., *held[:2])
            self.feed(p, speed=.10 if i == 5 else .02)
            self.assertEqual(self.hold.reference, held)
        self.assertTrue(self.guide.locked)
        self.assertEqual(self.guide.count, 8)
        np.testing.assert_allclose(self.guide.target, [.28, -.08, -.12], atol=1e-6)
        self.assertEqual(self.guide.start_reference(p, held), held)
        io = Mock(ref_owned=True)
        io.check.return_value = p, .02
        flight = PrecisionFlight(io, self.vehicle, {"landing": self.cfg})
        flight.approach_deadline = float("inf")
        for t in (4., 4.1, 4.2, 4.3, 4.4):
            io.check.return_value = pose(t, *held[:2]), .02
            self.assertTrue(flight.hold_for_peer(self.guide))
            self.assertEqual(io.send_reference.call_args.args[0], held)
        self.assertEqual(io.send_reference.call_count, 5)
        io.stable.assert_not_called()
        io.check.return_value = pose(4.5), .02
        self.assertFalse(flight.hold_for_peer(self.guide))
        io.ref_owned = False
        with self.assertRaisesRegex(StopMission, "Lost POSE_REF"):
            flight.hold_for_peer(self.guide)

    def test_camera_latency_and_velocity_spike_do_not_remove_adjacent_good_frames(self):
        target = (.04, 0., 0.)
        self.feed(pose(1.1), target)
        for i in range(8):
            capture = pose(1.2 + i*.1)
            # This frame was taken at rest, before a transient on the telemetry channel.
            self.hold.update(pose(capture.stamp+.05), .10, True, None, [], capture.stamp+.05)
            self.hold.update(pose(capture.stamp+.10), .02, True, self.observation(capture, target),
                             [capture], capture.stamp+.10)
        self.assertTrue(self.guide.locked)
        self.assertEqual(self.guide.count, 8)

    def test_no_old_frame_reuse_and_reacquisition_clears_samples(self):
        p = pose(1.1)
        self.hold.update(pose(1.2), .01, True, self.observation(p, (.04, .02, 0.)), [p], 1.2)
        self.assertEqual(self.hold.phase, "FINE_SAMPLE")
        self.feed(pose(1.18), (.02, .02, 0.))
        self.assertFalse(self.guide.samples)
        self.feed(pose(1.3), (.02, .02, 0.))
        self.assertEqual(len(self.guide.samples), 1)
        self.feed(pose(1.4), (.13, 0., 0.))
        self.assertEqual(self.hold.phase, "FINE_SAMPLE")
        self.feed(pose(1.5))
        self.assertEqual(self.hold.phase, "FINE_SAMPLE")
        self.assertEqual(len(self.guide.samples), 2)
        self.assertEqual(self.hold.reference, (0., 0., 1.3, 0.))
        self.feed(pose(1.6))
        self.assertEqual(self.hold.phase, "COARSE")
        self.assertFalse(self.guide.samples)

    def test_bad_plane_is_not_a_coarse_veto_but_cannot_authorize_landing(self):
        self.feed(pose(1.1), (.24, .0, -.35))
        self.assertGreater(self.hold.reference[0], 0.)
        for i in range(1, 15):
            self.feed(pose(1.1+i/10.), (.02, .0, -.35))
        self.assertEqual(self.hold.phase, "FINE_SAMPLE")
        self.assertIn("dz=0.350/0.220", self.hold.reason)
        self.assertFalse(self.guide.locked)
        self.assertFalse(self.guide.samples)

    def run_acquire(self, positions, observations, expected_error=None, *, phase="ACQUIRE"):
        """Exercise the mission loop with a finite list of callback values."""
        io = Mock(max_lead=.6, state="POSE_CTRL", ref_owned=False, phase_name=None)
        io.phase.side_effect = lambda name: setattr(io, "phase_name", name)
        io.confirmed_since.side_effect = lambda state, ready, since: io.state == state
        io.navigation_fresh.return_value = io.stable.return_value = io.owns_pose.return_value = True
        flight = PrecisionFlight(io, self.vehicle, {"landing": self.cfg})
        index = 0

        def check(allowed):
            self.assertIn(io.state, allowed)
            return positions[index], .01

        def rpc(name, allowed, maintain):
            self.assertTrue(maintain())
            self.assertTrue(allowed())
            io.state = {"hover": "PAUSED", "resume": "HOVER"}[name]

        def send(ref, current):
            self.assertIn(io.state, ("HOVER", "POSE_REF"))
            self.assertIsNone(io.goal)
            io.state, io.ref_owned = "POSE_REF", True

        def tick(deadline, error):
            nonlocal index
            index += 1
            self.assertLess(index, len(positions), error)

        def frames(after, age):
            self.assertTrue(io.enable.publish.call_args.args[0])
            p = positions[index]
            return observations(index, p), [p]

        io.send_reference.side_effect, io.check.side_effect, io.observations.side_effect = send, check, frames
        with patch("precision_mission.mission.rpc", side_effect=rpc) as service, \
                patch("precision_mission.mission.wait_tick", side_effect=tick), \
                patch("precision_mission.mission.rospy.loginfo"), \
                patch("precision_mission.mission.rospy.loginfo_throttle"), \
                patch("precision_mission.mission.now", side_effect=lambda: positions[index].stamp), \
                patch("precision_mission.mission.time.monotonic", side_effect=lambda: positions[index].stamp):
            if expected_error:
                with self.assertRaisesRegex(StopMission, expected_error):
                    flight.acquire([0., 0., 1.3, 0.], phase=phase)
                io.publish_pad.assert_not_called()
            else:
                guide = flight.acquire([0., 0., 1.3, 0.], phase=phase)
                self.assertTrue(guide.locked)
                io.publish_pad.assert_called_once()
            self.assertEqual([c.args[0] for c in service.call_args_list], ["hover", "resume"])
            self.assertEqual([c.args[0] for c in io.enable.publish.call_args_list], [True, False])
        return io

    def test_lower_target_uses_its_plane_then_home_uses_original_plane(self):
        self.cfg.update(pad_z_m=-.18, target_pad_z_m=-.43, max_plane_error_m=.25)
        positions = [pose(10.+i/10.) for i in range(24)]
        for phase, expected, measured in (("ACQUIRE_TARGET", -.43, -.55), ("ACQUIRE", -.18, -.13)):
            def frames(i, p):
                return [self.observation(p, (.02, .01, measured))]

            io = self.run_acquire(positions, frames, phase=phase)
            cfg = io.begin_approach.call_args.args[0]
            self.assertEqual(cfg["pad_z_m"], expected)
            self.assertEqual(self.cfg["pad_z_m"], -.18)
            # The expected plane is used for coarse XY. Handoff uses measured depth only.
            guide = LandingGuide(cfg, self.vehicle, [0., 0., 1.30, 0.])
            p = positions[0]
            obs = self.observation(p, (.21, -.02, expected))
            np.testing.assert_allclose(horizontal_fix(guide, p, (obs.u, obs.v)), [.21, -.02], atol=1e-7)
            np.testing.assert_allclose(io.publish_pad.call_args.args[1], [.02, .01, measured], atol=1e-7)
            self.assertAlmostEqual(io.check_position.call_args.args[0][2], measured+.4)

    def test_single_transfer_separate_budgets_and_only_post_hold_frames(self):
        self.cfg["coarse_timeout_s"] = 1.7
        positions = [pose(10.+i/10., min(.19, max(0., (i-2)*.015))) for i in range(31)]

        def frames(i, p):
            return [self.observation(p, (.28, 0., 0.))]

        io = self.run_acquire(positions, frames)
        self.assertEqual([c.args[0] for c in io.phase.call_args_list],
                         ["ACQUIRE", "COARSE", "FINE_SAMPLE", "PAD_LOCKED"])
        refs = [c.args[0] for c in io.send_reference.call_args_list]
        self.assertEqual(refs[0], (0., 0., 1.3, 0.))
        self.assertGreater(refs[-1][0], .09)
        self.assertTrue(all(ref[2:] == refs[0][2:] for ref in refs))
        self.assertEqual(len(set(refs[-9:])), 1)
        stamp, xyz = io.publish_pad.call_args.args
        self.assertGreater(stamp.to_sec(), 12.)
        np.testing.assert_allclose(xyz, [.28, 0., 0.], atol=1e-7)

    def test_no_board_timeout_only_holds_and_disables_recognition(self):
        self.cfg["coarse_timeout_s"] = .5
        positions = [pose(10.+i/10.) for i in range(8)]
        io = self.run_acquire(positions, lambda i, p: [], "No stable landing pad in COARSE")
        self.assertEqual({c.args[0] for c in io.send_reference.call_args_list}, {(0., 0., 1.3, 0.)})

    def test_repeated_reentry_does_not_extend_fine_timeout(self):
        self.cfg["acquire_timeout_s"] = .8
        positions = [pose(10.+i/10.) for i in range(13)]

        def frames(i, p):
            return [self.observation(p, (.02 if i % 3 == 2 else .28, 0., 0.))]

        io = self.run_acquire(positions, frames, "No stable landing pad")
        self.assertGreater(sum(c.args[0] == "FINE_SAMPLE" for c in io.phase.call_args_list), 1)

    def test_old_profiles_and_invalid_coarse_limits(self):
        data = load_yaml(PROFILE)
        names = ["coarse_speed_mps", "coarse_tolerance_m", "coarse_timeout_s"]
        for key in names:
            data["landing"].pop(key)
        with patch("precision_mission.config.load_yaml", return_value=data):
            loaded = load_precision(PROFILE, self.vehicle)["landing"]
            for key in names:
                self.assertEqual(loaded[key], self.cfg[key])
                with patch.dict(loaded, {key: 0}), self.assertRaisesRegex(ValueError, key):
                    load_precision(PROFILE, self.vehicle)
