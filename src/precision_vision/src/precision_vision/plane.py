"""Fit a stationary horizontal pad to the measured ArUco corners at image time."""
import math

import cv2
import numpy as np


def estimate_pad(board, camera, ids, pixels, xyz, rotation):
    """Return map XYZ and printed-up yaw (degrees). rotation maps optical to map."""
    ids = tuple(ids)
    if (len(ids) != len(set(ids)) or not set(ids).issubset({1, 2, 3, 4, 5, 524})
            or (len(ids) < 2 and 2 not in ids and 524 not in ids)):
        raise ValueError("ambiguous_markers")
    pixels = np.asarray(pixels, dtype=float)
    if pixels.shape != (8*len(ids),) or not np.isfinite(pixels).all():
        raise ValueError("invalid_corners")
    pixels = pixels.reshape(-1, 2)
    if np.any(pixels < 1) or np.any(pixels >= [camera.width-1, camera.height-1]):
        raise ValueError("clipped_corner")
    uv = cv2.undistortPoints(pixels[:, None, :], camera.k, camera.d).reshape(-1, 2)
    rays = np.column_stack((uv, np.ones(len(uv)))) @ rotation.T
    if not np.isfinite(rays).all() or np.any(rays[:, 2] >= -.25):
        raise ValueError("invalid_ground_ray")
    slopes = rays[:, :2] / -rays[:, 2, None]

    # The printed layout uses right/down. At map yaw zero the top of the
    # print faces +X and its left side faces +Y. ArUco orders its own corners.
    xy = -np.vstack([board.corners(k) for k in ids])[:, ::-1]
    centered = xy - xy.mean(axis=0)
    observed = slopes - slopes.mean(axis=0)
    squared = (centered**2).sum()
    a = (centered * observed).sum() / squared
    b = (centered[:, 0]*observed[:, 1] - centered[:, 1]*observed[:, 0]).sum() / squared
    scale = math.hypot(a, b)
    if not math.isfinite(scale) or scale < 1e-8:
        raise ValueError("degenerate_pad")
    # A horizontal board maps to ray slopes by a 2-D rotation, scale and
    # translation. The known metric layout gives the height above the plane.
    rotated = xy @ np.array([[a, b], [-b, a]]) / scale
    offset = (slopes / scale - rotated).mean(axis=0)
    center = xyz + np.array([*offset, -1./scale])
    world = center + np.column_stack((rotated, np.zeros(len(rotated))))
    optical = (world - xyz) @ rotation
    if not np.isfinite(optical).all() or np.any(optical[:, 2] <= 0):
        raise ValueError("pad_behind_camera")
    fitted = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), camera.k, camera.d)[0]
    errors = np.linalg.norm(fitted.reshape(-1, 2) - pixels, axis=1)
    if (not np.isfinite(errors).all() or np.mean(errors**2) > board.max_reprojection_px**2
            or errors.max() > 2.5 * board.max_reprojection_px):
        raise ValueError("plane_reprojection")
    return center, math.degrees(math.atan2(b, a))
