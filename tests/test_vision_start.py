"""Check the single-camera entry point without opening devices or starting a master."""
import os
from pathlib import Path
import shlex
import subprocess
from tempfile import TemporaryDirectory
import unittest

import yaml

from bench_profile import save
from precision_vision.profile import base_camera, inspection_profile


ROOT = Path(__file__).resolve().parents[1]


class TestVisionStart(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.site = Path(tmp.name)/"test site"
        self.vehicle = self.site/"camera only"
        self.camera = self.vehicle/"camera"
        self.camera.mkdir(parents=True)
        self.board = self.site/"uav2/vehicle.yaml"
        self.board.parent.mkdir()
        # No peer, mission, vehicle.yaml in base, flight authorization, servo, or extrinsics.
        save(self.site/"team.yaml", {"uav2": dict(ip=None, base_vehicle="camera only")})
        save(self.board, dict(board=dict(marker_size_m=.07, pitch_m=.2, outer_size_m=.7)))
        save(self.camera/"camera.yaml", dict(width=640, height=480, device_id="/dev/checkCamera",
                                             image_topic="down/image", info_topic="/down/info",
                                             frame_id="down_optical", publish_tf=True, publish_rectified=True))
        save(self.camera/"intrinsics.yaml", dict(
            image_width=640, image_height=480, distortion_model="plumb_bob",
            camera_matrix=dict(data=[425, 0, 320, 0, 425, 240, 0, 0, 1]),
            distortion_coefficients=dict(data=[0.01, 0, 0, 0, 0]),
            rectification_matrix=dict(data=[1, 0, 0, 0, 1, 0, 0, 0, 1]),
            projection_matrix=dict(data=[425, 0, 320, 0, 0, 425, 240, 0, 0, 0, 1, 0])))

    def cli(self, *args, error=False):
        result = subprocess.run(["bash", ROOT/"start_vision.sh", "--check", *args],
                                cwd=self.site, env=dict(os.environ, ROS_MASTER_URI="http://192.0.2.1:11311"),
                                text=True, capture_output=True, timeout=10)
        self.assertEqual(result.returncode, 2 if error else 0, result.stdout + result.stderr)
        if error:
            return result.stderr
        command = shlex.split(result.stdout.splitlines()[-1])
        self.assertEqual(command[:3], ["roslaunch", "precision_bringup", "vision_test.launch"])
        return command[1:]

    def graph(self, *args):
        launch = self.cli(*args)
        nodes = subprocess.check_output(["roslaunch", "--nodes", *launch], text=True, timeout=10)
        params = subprocess.check_output(["roslaunch", "--dump-params", *launch], text=True, timeout=10)
        return set(nodes.split()), yaml.safe_load(params)

    def test_camera_and_always_on_vision_without_flight_profile(self):
        nodes, p = self.graph("--local", "uav2", ".")
        self.assertEqual(nodes, {"/uav_cam_node", "/precision_vision"})
        self.assertIs(p["/precision_vision/standalone"], True)
        self.assertEqual(p["/precision_vision/vehicle_file"], str(self.board))
        self.assertEqual(p["/precision_vision/base_vehicle"], str(self.vehicle))
        self.assertEqual(p["/uav_cam_node/device_id"], "/dev/checkCamera")
        self.assertIs(p["/uav_cam_node/publish_tf"], False)
        self.assertIs(p["/uav_cam_node/publish_rectified"], False)
        board, stream = inspection_profile(self.vehicle, self.board)
        self.assertEqual(board.pitch_m, .2)
        self.assertEqual((stream["image_topic"], stream["info_topic"], stream["frame_id"]),
                         ("/down/image", "/down/info", "down_optical"))
        self.assertIn("intrinsics", stream)
        with self.assertRaisesRegex(ValueError, "mount_xyz_q"):
            base_camera(self.vehicle)

    def test_reuse_camera_does_not_launch_another_driver(self):
        nodes, p = self.graph("--local", "uav2", "--vision-only", ".")
        self.assertEqual(nodes, {"/precision_vision"})
        self.assertIs(p["/precision_vision/standalone"], True)
        self.assertFalse(any(key.startswith("/uav_cam_node/") for key in p))

    def test_explicit_pixel_only_uses_no_calibration_or_field_profile(self):
        self.board.unlink()
        (self.site/"team.yaml").unlink()
        (self.camera/"intrinsics.yaml").unlink()
        nodes, p = self.graph("--pixel-only", "--base-vehicle", "camera only", "--view")
        self.assertEqual(nodes, {"/precision_vision", "/uav_cam_node", "/precision_view"})
        self.assertEqual(p["/precision_vision/vehicle_file"], "")
        self.assertEqual(p["/uav_cam_node/calibration_file"], "")
        self.assertNotIn("intrinsics", inspection_profile(self.vehicle, None)[1])

    def test_metric_test_never_silently_falls_back_to_pixels(self):
        self.assertIn("--local", self.cli(".", error=True))
        (self.camera/"intrinsics.yaml").unlink()
        self.assertIn("intrinsics", self.cli("--local", "uav2", ".", error=True))
        save(self.board, dict(board=dict(marker_size_m=None, pitch_m=.2, outer_size_m=.7)))
        self.assertIn("marker_size_m", self.cli("--local", "uav2", ".", error=True))
