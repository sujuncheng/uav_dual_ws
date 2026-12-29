"""Dry-run the actual ROS launch parser, without starting drivers or contacting the vehicles."""
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np
import yaml

from precision_mission.geometry import Pose
from projection_fixture import Projector

from bench_profile import make_profile, read, save
from dual_mission.deployment import communication_args
from dual_mission.lio import DRIVERS, request_imu, start_lio
from dual_mission.site import load_site


class TestBaseLaunch(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)/"aircraft profile"
        self.folder.mkdir()

    def test_mavros_explicit_system_overrides_default_and_yaml(self):
        # node.launch has a private target_system_id param, which also overrides the YAML.
        save(self.folder/"mavros.yaml", {"target_system_id": 99, "fcu_url": "/dev/other:115200"})
        for system in (1, 2, 42):
            unit = {"target_system_id": system, "fcu_url": "/dev/testFCU:921600"}
            command = communication_args(self.folder, unit)
            self.assertEqual(command[:2], ["uav_bringup", "communication.launch"])
            self.assertIn("tgt_system:="+str(system), command)

    def test_peripherals_launch_consumes_the_selected_base_profile(self):
        folder = self.folder/"field"
        make_profile(folder)
        for name in ("uav1", "uav2"):
            site = load_site(folder, name)
            unit = folder/name/"vehicle.yaml"
            args = ["roslaunch", "--dump-params", "precision_bringup", "peripherals.launch",
                    "vehicle_file:="+str(unit), "base_vehicle:="+str(site.base_vehicle(name))]
            params = yaml.safe_load(subprocess.check_output(args, text=True, timeout=12))
            camera = site.routes[name].vehicle["camera"]
            servo = {k[len("/uav_servo_serial/"):]: v for k, v in params.items()
                     if k.startswith("/uav_servo_serial/")}
            self.assertEqual(servo, site.routes[name].vehicle["servo"])
            self.assertEqual(params["/precision_vision/base_vehicle"], camera["base_vehicle"])
            self.assertEqual(params["/precision_vision/vehicle_file"], str(unit))
            self.assertIs(params["/precision_vision/standalone"], False)
            # --dump-params flattens dictionaries, getParam("/uav_cam_node") preserves them.
            running = {}
            for path, value in params.items():
                if not path.startswith("/uav_cam_node/"):
                    continue
                *parents, key = path[len("/uav_cam_node/"):].split("/")
                node = running
                for part in parents:
                    node = node.setdefault(part, {})
                node[key] = value
            self.assertEqual(running, camera["settings"])
            self.assertEqual(running["calibration_file"], "auto")
            self.assertEqual(running["device_id"], 0 if name == "uav1" else "/dev/testCam")

    def test_check_offline_image_against_base_calibration(self):
        root = Path(__file__).resolve().parents[1]/"src/precision_vision"
        folder = self.folder/"field"
        make_profile(folder)
        site = load_site(folder, "uav2")
        unit = site.routes["uav2"].vehicle
        unit["simulation"] = dict(pad_xy_m=[-.14, -.06], pad_yaw_deg=12.)
        projector = Projector(unit, {"landing": site.landing}, root/"data/aruco.png")
        pose = Pose(1., np.array([0., 0., 1.3]), np.array([0., 0., 0., 1.]))
        image = folder/"sample.png"
        self.assertTrue(cv2.imwrite(str(image), projector.render(pose)))
        args = [sys.executable, root/"scripts/detect_image.py", image, "--vehicle", folder/"uav2/vehicle.yaml",
                "--base-vehicle", site.base_vehicle("uav2")]
        result = json.loads(subprocess.check_output(args, text=True, timeout=10))
        self.assertEqual(result["reason"], "ok")
        np.testing.assert_allclose(result["camera_m"], [.045, .20, 1.29], atol=.015)

    def test_reject_mismatched_launch_before_connecting(self):
        unit = {"target_system_id": 2, "fcu_url": "/dev/testFCU:921600"}
        result = SimpleNamespace(stdout=yaml.safe_dump({"/mavros/fcu_url": unit["fcu_url"],
                                                        "/mavros/target_system_id": 1}))
        with patch("dual_mission.deployment.subprocess.run", return_value=result):
            with self.assertRaisesRegex(RuntimeError, "target_system_id"):
                communication_args(self.folder, unit)

    @patch("dual_mission.lio.check_fcu")
    @patch("dual_mission.lio.check_devices")
    def test_driver_and_mapping_use_local_files(self, _devices, _fcu):
        save(self.folder/"mapping.yaml", {"mapping": {"extrinsic_T": [0.1, 0.2, 0.3]}})
        (self.folder/"lidar.json").write_text("{}")
        for model in DRIVERS:
            save(self.folder/"vehicle.yaml", {"model": model})
            app = Mock()
            app.base = self.folder
            with patch.dict(os.environ):
                start_lio(app, self.folder, ["communication"])
            self.assertEqual([c.args[0] for c in app.launch.call_args_list], ["mavros", "livox", "lio"])
            self.assertEqual(app.run_check.call_args.args[0], "sensors")
            # Inspect actual ROS parameters for each supported driver, never launch the nodes.
            for call in app.launch.call_args_list[1:]:
                key, args = call.args
                self.assertEqual(args[:2], ["roslaunch", "--wait"])
                output = subprocess.check_output(["roslaunch", "--dump-params", *args[2:]],
                                                 text=True, timeout=12)
                params = yaml.safe_load(output)
                if key == "livox":
                    self.assertEqual(params["/user_config_path"], str(self.folder/"lidar.json"))
                else:
                    self.assertEqual(params["/mapping/extrinsic_T"], [.1, .2, .3])
                    self.assertEqual(params["/px4_realsense_bridge_node/input_topic"], "/Odometry")

    def test_frequency_request_requires_positive_response(self):
        with patch("dual_mission.lio.subprocess.run") as call:
            call.return_value = SimpleNamespace(returncode=0, stdout="success: False")
            self.assertFalse(request_imu())
            call.return_value.stdout = "success: True"
            self.assertTrue(request_imu())
            self.assertEqual(call.call_args.args[0][-2:], ["105", "200"])
            call.side_effect = subprocess.TimeoutExpired("rosservice", 3)
            self.assertFalse(request_imu())

    def test_legacy_single_route_cannot_change_dual_waypoints(self):
        site = self.folder/"field"
        make_profile(site)
        before = load_site(site)
        config = read(site/"precision.yaml")
        self.assertEqual(set(config), {"drop", "landing"})
        config.update(waypoints=[[9, 9, 2]], startup_timeout_s=20, waypoint_timeout_s=20,
                      landing_timeout_s=20, hold_s=2)
        config["drop"].update(target=1, height_m=.7, height_reference="fcu", tolerance_xy_m=.05,
                              tolerance_z_m=.05, max_speed_mps=.1, settle_s=.5, open_s=3.)
        save(site/"precision.yaml", config)
        after = load_site(site)
        for name in ("uav1", "uav2"):
            self.assertEqual(before.routes[name].outbound, after.routes[name].outbound)
        self.assertEqual(before.landing, after.landing)
        self.assertEqual(before.cfg, after.cfg)
