"""Board dimensions and the raw optical camera model. No ROS imports."""
from dataclasses import dataclass
import math

import numpy as np
import yaml


class _UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)
            if not isinstance(key, str) or key in result:
                raise ValueError("Invalid or duplicate YAML key: %r" % key)
            result[key] = self.construct_object(value_node, deep=deep)
        return result


def load_yaml(path):
    with open(path, encoding="utf8") as stream:
        data = yaml.load(stream, Loader=_UniqueLoader)
    if not isinstance(data, dict):
        raise ValueError("Expected a YAML mapping in %s" % path)
    return data


def number(value, name, low=-math.inf, high=math.inf):
    if (type(value) not in (float, int) or not math.isfinite(value)
            or not low <= value <= high):
        raise ValueError("Invalid %s: %r (expected %s .. %s)" % (name, value, low, high))
    return float(value)


@dataclass(frozen=True)
class Board:
    marker_size_m: float
    pitch_m: float
    outer_size_m: float
    min_side_px: float = 13.0
    max_reprojection_px: float = 3.0

    def __post_init__(self):
        for name in ("marker_size_m", "pitch_m", "outer_size_m"):
            number(getattr(self, name), name, 0.001, 20)
        number(self.min_side_px, "min_side_px", 8, 500)
        number(self.max_reprojection_px, "max_reprojection_px", 0.1, 10)
        if not (self.marker_size_m < self.pitch_m and
                2 * self.pitch_m + self.marker_size_m < self.outer_size_m):
            raise ValueError("Invalid nested board dimensions")

    def corners(self, marker_id):
        # Board face as printed: +x right, +y down. All six codes are printed
        # 90 degrees counter-clockwise, so canonical corner zero is bottom left.
        xy = {2: (0, 0), 1: (1, 0), 3: (-1, 0), 4: (0, -1), 5: (0, 1), 524: (0, 0)}
        center = np.array(xy[marker_id], dtype=float) * self.pitch_m
        side = self.outer_size_m if marker_id == 524 else self.marker_size_m
        corners = np.array([[-1, 1], [-1, -1], [1, -1], [1, 1]], dtype=float)
        return center + 0.5 * side * corners


class Camera:
    def __init__(self, width, height, k, distortion, model="plumb_bob"):
        if model not in ("plumb_bob", "rational_polynomial"):
            raise ValueError("Expected raw pinhole camera, unsupported distortion model")
        if type(width) is not int or type(height) is not int or min(width, height) <= 0:
            raise ValueError("Invalid image size")
        self.model = model
        self.width, self.height = width, height
        self.k = np.asarray(k, dtype=np.float64).reshape((3, 3))
        self.d = np.asarray(distortion, dtype=np.float64).reshape(-1)
        if not np.isfinite(self.k).all() or not np.isfinite(self.d).all():
            raise ValueError("Non-finite camera calibration")
        if (len(self.d) not in (4, 5, 8, 12, 14) or min(self.k[0, 0], self.k[1, 1]) <= 0
                or not 0 <= self.k[0, 2] < width or not 0 <= self.k[1, 2] < height
                or not np.allclose(self.k[2], [0, 0, 1])
                or not np.allclose([self.k[0, 1], self.k[1, 0]], 0)):
            raise ValueError("Invalid K or distortion coefficients")

    def matches(self, other):
        """Raw PnP uses K and D of the same resolution and distortion model."""
        return (other is not None and (self.width, self.height, self.model) ==
                (other.width, other.height, other.model) and self.d.shape == other.d.shape
                and np.allclose(self.k, other.k) and np.allclose(self.d, other.d))

    @classmethod
    def from_yaml(cls, path):
        data = load_yaml(path)
        return cls(data["image_width"], data["image_height"], data["camera_matrix"]["data"],
                   data["distortion_coefficients"]["data"], data["distortion_model"])

    @classmethod
    def from_info(cls, info):
        return cls(info.width, info.height, info.K, info.D, info.distortion_model)
