"""Five inner markers and a nested DICT_5X5_1000/524 landing pad."""
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np

from .model import Board, Camera


@dataclass(frozen=True)
class Detection:
    reason: str
    ids: Tuple[int, ...] = ()
    pixel: Optional[Tuple[float, float]] = None
    delta: Optional[Tuple[float, float]] = None
    camera_m: Optional[Tuple[float, float, float]] = None
    rms: Optional[float] = None


def _side(quad):
    return float(np.min(np.linalg.norm(quad - np.roll(quad, 1, axis=0), axis=1)))


def _outer_candidates(gray):
    """Decode a nested 524. The five inner codes obscure the middle of white cells."""
    # 7x7 printed grid including its black margin. Do not accept plain black squares.
    pattern = np.zeros((7, 7), dtype=np.uint8)
    pattern[1:6, 1:6] = [[0, 1, 1, 1, 0],
                         [0, 1, 0, 1, 0],
                         [1, 1, 1, 0, 1],
                         [0, 1, 1, 0, 0],
                         [1, 1, 1, 0, 1]]
    nested = np.zeros((7, 7), dtype=bool)
    nested[[1, 3, 3, 3, 5], [3, 1, 3, 5, 3]] = True
    _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    contours = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[-2]
    dst = np.float32([[0, 0], [139, 0], [139, 139], [0, 139]])
    for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:32]:
        if cv2.contourArea(contour) < 48 ** 2:
            break
        poly = cv2.approxPolyDP(contour, 0.025 * cv2.arcLength(contour, True), True)
        if len(poly) != 4 or not cv2.isContourConvex(poly):
            continue
        q = np.float32(poly.reshape(4, 2))
        if (_side(q) < 42 or q.min() < 2
                or np.any(q.max(axis=0) >= np.array(gray.shape[::-1]) - 2)):
            continue
        if cv2.contourArea(q, oriented=True) < 0:
            q = q[::-1].copy()
        cv2.cornerSubPix(gray, q, (2, 2), (-1, -1),
                         (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.02))
        patch = cv2.warpPerspective(gray, cv2.getPerspectiveTransform(q, dst), (140, 140))
        if int(patch.max()) - int(patch.min()) < 50:
            continue
        _, binary = cv2.threshold(patch, 0, 1, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
        cells = binary.reshape(7, 20, 7, 20).transpose(0, 2, 1, 3)
        fill = cells[:, :, 2:-2, 2:-2].mean(axis=(2, 3))
        # White gutter around each inserted code. Nested cells have a much lower
        # white fraction than ordinary ones. For all other bits require high contrast.
        gutter = cells.mean(axis=(2, 3))
        for turn in range(4):
            rotated = np.rot90(fill, turn)
            if (np.all(rotated[pattern == 0] < 0.24)
                    and np.all(rotated[(pattern > 0) & ~nested] > 0.76)
                    and np.all(np.rot90(gutter, turn)[nested] > 0.36)):
                # q is clockwise from an arbitrary corner. Convert to code order.
                yield np.roll(q, 1 - turn, axis=0)
                break


class Detector:
    def __init__(self, board: Board):
        self.board = board
        if not hasattr(cv2, "aruco"):
            raise RuntimeError("OpenCV must have the aruco module")
        a = cv2.aruco
        # All five inner IDs are also in the smaller sub-dictionary.
        self.dictionary = a.getPredefinedDictionary(a.DICT_5X5_50)
        self.params = (a.DetectorParameters() if hasattr(a, "ArucoDetector")
                       else a.DetectorParameters_create())
        self.params.cornerRefinementMethod = a.CORNER_REFINE_SUBPIX
        self.params.cornerRefinementWinSize = 2
        self.params.minMarkerPerimeterRate = 0.012
        self.detector = (a.ArucoDetector(self.dictionary, self.params)
                         if hasattr(a, "ArucoDetector") else None)

    def detect(self, gray, camera: Optional[Camera] = None, allow_satellite=False,
               outlines=None):
        if gray is None or gray.dtype != np.uint8 or gray.ndim != 2 or not gray.size:
            raise ValueError("Expected a nonempty mono8 image")
        h, w = gray.shape
        if camera is not None and (camera.width, camera.height) != (w, h):
            raise ValueError("Image dimensions do not match calibration")
        if self.detector:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params)
        markers = {}
        if ids is not None:
            for key, raw in zip(ids.ravel(), corners):
                q = raw.reshape(4, 2)
                if key not in (1, 2, 3, 4, 5) or _side(q) < self.board.min_side_px:
                    continue
                if key in markers:
                    return Detection("duplicate_id")
                # A two-pixel window is useful for distant codes. On large,
                # slightly blurred prints it can miss the actual black edge.
                if _side(q) >= 55:
                    window = min(6, int(_side(q) * 0.06))
                    cv2.cornerSubPix(gray, q, (window, window), (-1, -1),
                                     (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.02))
                markers[int(key)] = q
        if len(markers) < 2:
            outer = list(_outer_candidates(gray))
            if len(outer) > 1:
                return Detection("ambiguous_outer")
            if outer:
                markers[524] = outer[0]
        if outlines is not None:
            outlines.update(markers)
        if len(markers) < 2 and 2 not in markers and 524 not in markers:
            if allow_satellite and camera and markers:
                # The configured min_side_px already applies. Extrapolate using the
                # printed layout, never substitute the centre of a side marker.
                return self.fit(markers, (w, h), camera, auxiliary=True)
            return Detection("no_center", tuple(sorted(markers)))
        result = self.fit(markers, (w, h), camera)
        if camera and result.reason in ("pnp_failed", "geometry_error"):
            # A valid image-plane fit can still give a bearing. This observation
            # carries neither a metric pose nor corners for a landing lock.
            raw = self.fit(markers, (w, h), None)
            if raw.pixel is not None:
                delta = tuple(np.asarray(raw.pixel) - camera.k[:2, 2])
                return Detection("pixels_only", raw.ids, raw.pixel, delta, rms=raw.rms)
        return result

    def fit(self, markers, size, camera, auxiliary=False):
        keys = tuple(sorted(markers))
        obj = np.vstack([self.board.corners(k) for k in keys])
        img = np.vstack([markers[k] for k in keys]).astype(np.float64)
        w, h = size
        try:
            if camera is None:
                # Pixel-only mode, including when just the central square is visible.
                homography, _ = cv2.findHomography(obj, img, 0)
                if homography is None or abs(homography[2, 2]) < 1e-8:
                    return Detection("degenerate", keys)
                fit = cv2.perspectiveTransform(obj[None], homography)[0]
                pixel = homography[:2, 2] / homography[2, 2]
                origin = np.array([(w - 1) / 2, (h - 1) / 2])
                point = None
            else:
                xyz = np.column_stack((obj, np.zeros(len(obj))))
                ok, rvec, tvec = cv2.solvePnP(xyz, img, camera.k, camera.d,
                                               flags=cv2.SOLVEPNP_ITERATIVE)
                if not ok or not np.all(np.isfinite(tvec)):
                    return Detection("pnp_failed", keys)
                rotation = cv2.Rodrigues(rvec)[0]
                if (np.min(xyz @ rotation[2] + tvec[2, 0]) <= 0 or
                        rotation[:, 2] @ tvec[:, 0] <= 0):
                    return Detection("wrong_face", keys)
                projected = cv2.projectPoints(np.vstack((xyz, np.zeros((1, 3)))),
                                              rvec, tvec, camera.k, camera.d)[0].reshape(-1, 2)
                fit, pixel = projected[:-1], projected[-1]
                origin = camera.k[:2, 2]
                point = tuple(map(float, tvec[:, 0]))
        except cv2.error:
            return Detection("geometry_error", keys)
        error = np.linalg.norm(fit - img, axis=1)
        rms = float(np.sqrt(np.mean(error ** 2)))
        threshold = self.board.max_reprojection_px
        if not np.isfinite(rms) or rms > threshold or np.max(error) > 2.5 * threshold:
            return Detection("inconsistent_layout", keys, rms=rms)
        margin = min(w, h) * 0.15 if auxiliary else 0
        if not (-margin <= pixel[0] < w+margin and -margin <= pixel[1] < h+margin):
            return Detection("center_outside", keys)
        reason = "single_satellite" if auxiliary else ("ok" if camera else "pixels_only")
        return Detection(reason, keys, tuple(map(float, pixel)), tuple(map(float, pixel - origin)),
                         None if auxiliary else point, rms)
