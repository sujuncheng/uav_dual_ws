"""Project the original board through the camera and back into map."""
from pathlib import Path
import unittest

import cv2
import numpy as np

from precision_vision.model import Board
from precision_vision.plane import estimate_pad
from precision_vision.detector import Detector
from precision_mission.config import load_vehicle, load_precision
from precision_mission.geometry import Pose, optical_to_flu, target_in_map

SRC = Path(__file__).resolve().parents[1] / "src"
from projection_fixture import Projector


class TestProjection(unittest.TestCase):
    def setUp(self):
        cv2.setNumThreads(1)
        cfg = SRC / "precision_bringup/config"
        self.vehicle = load_vehicle(cfg / "sim.yaml", "sim")
        self.route = load_precision(cfg / "precision.yaml", self.vehicle)
        self.cam = self.vehicle["camera"]
        self.detector = Detector(Board(**self.vehicle["board"]))
        self.center = np.array([*self.vehicle["simulation"]["pad_xy_m"], 0.])

    def projector(self):
        return Projector(self.vehicle, self.route, SRC / "precision_vision/data/aruco.png")

    def test_printed_board_multiple_distances_and_headings(self):
        self.cam.update(correction_rpy_deg=[3.5, -1.5, 20.0])
        projection = self.projector()
        for z in (0.55, 1.3, 2.2, 5.0):
            for heading in (-140, -35, 0, 65, 160):
                with self.subTest(z=z, heading=heading):
                    half = np.deg2rad(heading / 2)
                    p = Pose(1., self.center + [.03, -.02, z],
                             np.array([0, 0, np.sin(half), np.cos(half)]))
                    quads = {}
                    result = self.detector.detect(projection.render(p), projection.camera, outlines=quads)
                    self.assertIsNotNone(result.camera_m, str(result))
                    actual = target_in_map(p, self.cam["position_flu_m"],
                                           optical_to_flu(self.cam["correction_rpy_deg"]),
                                           result.camera_m)
                    np.testing.assert_allclose(actual[:2], self.center[:2], atol=.025)
                    self.assertLess(abs(actual[2]), .035 * z)
                    # Exercise the constrained flight solver on the original print, including
                    # nested-only and outer-only detections, with the camera mounting correction.
                    pixels = np.vstack([quads[k] for k in result.ids]).ravel()
                    center, yaw = estimate_pad(self.detector.board, projection.camera, result.ids,
                                               pixels, p.xyz + p.rotation @ projection.offset,
                                               p.rotation @ projection.camera_rot)
                    np.testing.assert_allclose(center[:2], self.center[:2], atol=.025)
                    self.assertLess(abs(center[2]), .035 * z)
                    self.assertAlmostEqual(yaw, self.vehicle["simulation"]["pad_yaw_deg"], delta=2.)

    def test_lone_satellite_is_excluded_from_acquisition(self):
        projection = self.projector()
        pose = Pose(1., self.center + [.03, 0., .43], np.array([0., 0., 0., 1.]))
        image = projection.render(pose)
        # Keep only the upper small marker, in its true off-centre location.
        small = self.detector.detect(image, projection.camera)
        self.assertIn(4, small.ids)
        image[300:, :] = 240
        image[:, :80] = 240
        image[:, 710:] = 240
        candidate = self.detector.detect(image, projection.camera, allow_satellite=True)
        self.assertEqual(candidate.reason, "single_satellite", str(candidate))
        rejected = self.detector.detect(image, projection.camera)
        self.assertEqual(rejected.reason, "no_center")
        self.assertIsNone(rejected.camera_m)


if __name__ == "__main__":
    unittest.main()
