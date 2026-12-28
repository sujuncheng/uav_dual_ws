"""Analytical pinhole test fixture only. Never launched or published to ROS."""
import cv2
import numpy as np

from precision_mission.geometry import optical_to_flu, rpy_deg
from precision_vision.model import Camera


class Projector:
    def __init__(self, vehicle, route, artwork):
        self.image = cv2.imread(str(artwork), cv2.IMREAD_GRAYSCALE)
        if self.image is None or self.image.shape != (1637, 2316):
            raise ValueError("Expected the original aruco.png artwork")
        cam = vehicle["camera"]
        self.camera = Camera.from_yaml(cam["calibration_file"])
        self.offset = np.array(cam["position_flu_m"])
        self.camera_rot = optical_to_flu(cam["correction_rpy_deg"])
        sim = vehicle["simulation"]
        origin = np.array(sim["pad_xy_m"] + [route["landing"]["pad_z_m"]])
        # Printed top points along +map X at yaw 0. Four measured outer black corners.
        self.image_corners = np.float32([[555, 227], [1746, 227], [1746, 1417], [555, 1417]])
        square = np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]])
        board_rot = rpy_deg([0, 0, sim["pad_yaw_deg"]]) @ optical_to_flu([0, 0, 0])
        self.world = origin + square @ board_rot.T * (vehicle["board"]["outer_size_m"] / 2)
        self.blank = np.full((self.camera.height, self.camera.width), 238, np.uint8)

    def render(self, pose):
        rot = pose.rotation
        center = pose.xyz + rot @ self.offset
        points = (self.world - center) @ (rot @ self.camera_rot)
        if np.min(points[:, 2]) < 0.08:
            return self.blank
        pixels = points @ self.camera.k.T
        xy = np.float32(pixels[:, :2] / pixels[:, 2, None])
        transform = cv2.getPerspectiveTransform(self.image_corners, xy)
        return cv2.warpPerspective(self.image, transform, (self.camera.width, self.camera.height),
                                   flags=cv2.INTER_LINEAR, borderValue=238)
