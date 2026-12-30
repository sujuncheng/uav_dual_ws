import math
from pathlib import Path
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from precision_vision.detector import Detector, _outer_candidates
from precision_vision.model import Board, Camera


ROOT = Path(__file__).resolve().parents[1]
ART = ROOT / "src/precision_vision/data/aruco.png"


class TestNestedPad(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)
        cls.gray = cv2.imread(str(ART), 0)
        cls.board = Board(0.07, 0.20, 0.70)
        cls.detector = Detector(cls.board)
        cls.camera = Camera(800, 600, [575., 0., 406., 0., 605., 290., 0., 0., 1.],
                            [-0.08, 0.03, 0.001, -0.001, 0.0])

    def test_raw_calibration_requires_matching_model_size_k_and_d(self):
        cam = self.camera
        other = Camera(cam.width, cam.height, cam.k.copy(), cam.d.copy())
        self.assertTrue(cam.matches(other))
        self.assertFalse(cam.matches(None))
        for field, value in (("width", 640), ("height", 520), ("model", "rational_polynomial"),
                             ("d", cam.d[:-1]), ("d", cam.d+.01), ("k", cam.k*1.1)):
            item = Camera(cam.width, cam.height, cam.k, cam.d)
            setattr(item, field, value)
            self.assertFalse(cam.matches(item), field)

    def test_artwork(self):
        result = self.detector.detect(self.gray)
        self.assertEqual(result.ids, (1, 2, 3, 4, 5))
        self.assertIsNone(result.camera_m)
        self.assertEqual(result.reason, "pixels_only")
        # Independent measurement of the centre square's outer black edges.
        roi = self.gray[750:890, 1080:1220]
        y, x = np.nonzero(roi < 120)
        middle = np.array([1080+(x.min()+x.max())/2, 750+(y.min()+y.max())/2])
        np.testing.assert_allclose(result.pixel, middle, atol=0.7)
        np.testing.assert_allclose(result.delta, middle - [1157.5, 818.], atol=0.7)

    def test_outer_dictionary_and_rotations(self):
        a = cv2.aruco
        d = a.getPredefinedDictionary(a.DICT_5X5_1000)
        draw = a.generateImageMarker if hasattr(a, "generateImageMarker") else a.drawMarker
        outer = np.rot90(draw(d, 524, 700))
        small = cv2.resize(self.gray, (145, 102), interpolation=cv2.INTER_AREA)
        for gray in (small, np.pad(outer, 60, constant_values=255)):
            for turn in range(4):
                rotated = np.ascontiguousarray(np.rot90(gray, turn))
                self.assertEqual(len(list(_outer_candidates(rotated))), 1)
                obs = self.detector.detect(rotated)
                self.assertEqual(obs.ids, (524,))
                self.assertLess(np.linalg.norm(obs.delta), 1.4)

    def test_center_occluded(self):
        gray = self.gray.copy()
        gray[749:893, 1078:1222] = 255
        obs = self.detector.detect(gray)
        self.assertEqual(obs.ids, (1, 3, 4, 5))
        np.testing.assert_allclose(obs.pixel, [1150., 821.], atol=2.)

    def test_center_only_and_no_false_offset_from_one_satellite(self):
        center = self.gray[736:907, 1067:1238].copy()
        obs = self.detector.detect(center)
        self.assertEqual(obs.ids, (2,))
        np.testing.assert_allclose(obs.delta, [-2.7, -0.5], atol=1.)
        left = self.gray[736:907, 727:898].copy()
        self.assertIsNone(self.detector.detect(left).pixel)
        self.assertIsNone(self.detector.detect(np.hstack([center, center])).pixel)

    def test_small_single_side_marker_only_supplies_coarse_board_pixel(self):
        # At quarter scale the printed side tag is about 30 pixels across.
        small = cv2.resize(self.gray, None, fx=.25, fy=.25, interpolation=cv2.INTER_AREA)
        h, w = small.shape
        cam = Camera(w, h, [1182., 0., w/2, 0., 1181., h/2, 0., 0., 1.], [0.]*5)
        detector = Detector(Board(.033, .097, .332))
        board = detector.detect(small, cam)
        self.assertEqual(board.reason, "ok")
        left = np.full_like(small, 255)
        left[185:225, 182:222] = small[185:225, 182:222]
        self.assertIsNone(detector.detect(left, cam).pixel)
        obs = detector.detect(left, cam, allow_satellite=True)
        self.assertEqual((obs.reason, obs.ids), ("single_satellite", (3,)))
        self.assertIsNone(obs.camera_m)
        np.testing.assert_allclose(obs.pixel, board.pixel, atol=5.)

    def test_failed_pose_can_supply_pixels_but_no_metric_fix(self):
        raw = cv2.resize(self.gray, (800, 600), interpolation=cv2.INTER_AREA)
        with patch("precision_vision.detector.cv2.solvePnP", return_value=(False, None, None)):
            obs = self.detector.detect(raw, self.camera)
        self.assertEqual(obs.reason, "pixels_only")
        self.assertIsNone(obs.camera_m)
        np.testing.assert_allclose(np.subtract(obs.pixel, obs.delta), [406., 290.])

    def test_blank_and_unrelated_square(self):
        noise = np.full((300, 300), 255, np.uint8)
        self.assertIsNone(self.detector.detect(noise).pixel)
        noise[30:-30, 30:-30] = 0
        self.assertIsNone(self.detector.detect(noise).pixel)

    def test_distorted_camera_oblique_board(self):
        cam = self.camera
        truth = (0.12, -0.08, 1.34)
        markers = {}
        for key in [1, 3, 4, 5]:
            obj = np.column_stack([self.board.corners(key), np.zeros(4)])
            img = cv2.projectPoints(obj, np.array([0.12, 0.2, -1.8]), np.asarray(truth),
                                    cam.k, cam.d)[0]
            markers[key] = img.reshape(-1, 2)
        obs = self.detector.fit(markers, (800, 600), cam)
        np.testing.assert_allclose(obs.camera_m, truth, atol=1e-5)
        np.testing.assert_allclose(np.subtract(obs.pixel, obs.delta), [406., 290.])
        markers[1] += [30, 40]
        self.assertIsNone(self.detector.fit(markers, (800, 600), cam).camera_m)

    def test_bad_calibration(self):
        with self.assertRaises(ValueError):
            Camera(800, 600, [0] * 9, [0] * 5)
        with self.assertRaises(ValueError):
            Camera(800, 600, self.camera.k, [math.nan] * 5)
        with self.assertRaises(ValueError):
            self.detector.detect(self.gray, self.camera)
        with self.assertRaises(ValueError):
            Camera(800, 600, self.camera.k, [0] * 4, "equidistant")


if __name__ == "__main__":
    unittest.main()
