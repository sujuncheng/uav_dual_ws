"""Dry-run the actual ROS launch parser, without starting drivers or contacting the vehicles."""
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import yaml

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
            self.assertIn("enable_bridge:=false", command)
            self.assertIn("tgt_system:="+str(system), command)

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
