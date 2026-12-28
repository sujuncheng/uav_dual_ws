"""Operator preview must never mutate the image used by the detector."""
from pathlib import Path
import unittest

import cv2
import numpy as np

from precision_vision.detector import Detection, Detector
from precision_vision.model import Board, Camera
from precision_vision.overlay import annotate, CYAN, AMBER


ROOT = Path(__file__).resolve().parents[1]


class TestOverlay(unittest.TestCase):
    def setUp(self):
        self.camera = Camera.from_yaml(ROOT / "src/precision_bringup/config/sim_camera.yaml")

    def test_standby_respects_channels_and_intrinsics(self):
        for encoding, pixel, expected in (("mono8", 21, [21, 21, 21]),
                                          ("rgb8", [40, 70, 8], [8, 70, 40]),
                                          ("bgr8", [40, 70, 8], [40, 70, 8])):
            shape = (480, 848) if encoding == "mono8" else (480, 848, 3)
            src = np.full(shape, pixel, np.uint8)
            src.setflags(write=False)
            view = annotate(src, encoding, self.camera, "WAYPOINT_3", None, {})
            self.assertEqual(view.shape, (480, 848, 3))
            np.testing.assert_array_equal(view[150, 150], expected)
            np.testing.assert_array_equal(view[240, 424], CYAN)
            self.assertFalse(np.shares_memory(view, src))

    def test_live_outline_matches_input_and_does_not_persist(self):
        src = cv2.imread(str(ROOT / "src/precision_vision/data/aruco.png"), cv2.IMREAD_GRAYSCALE)
        detector = Detector(Board(.07, .2, .7))
        outlines = {}
        before = src.copy()
        result = detector.detect(src, outlines=outlines)
        self.assertEqual(sorted(outlines), [1, 2, 3, 4, 5])
        view = annotate(src, "mono8", None, "ALIGN", result, outlines)
        x, y = np.rint(result.pixel).astype(int)
        np.testing.assert_array_equal(view[y, x], AMBER)
        np.testing.assert_array_equal(src, before)
        blank = np.full_like(src, 180)
        lost = annotate(blank, "mono8", None, "HOLD_LOST", Detection("no_center"), {})
        self.assertFalse(np.any(np.all(lost[100:] == AMBER, axis=2)))
