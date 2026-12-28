from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from mavros_msgs.msg import State
from precision_mission.link import StopMission
from rospy import Time

from bench_profile import make_profile, read, save
from dual_mission.barrier import Barrier
from dual_mission.manual import PhysicalAircraft
from dual_mission.msg import Progress
from dual_mission.network import EXPORTS, local_master
from dual_mission.plan import NAMES, stages
from dual_mission.site import create_site, load_site


class TestSite(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)/"site"
        make_profile(self.folder)

    def change(self, path, key, value):
        file = self.folder/path
        cfg = read(file)
        target = cfg
        *parts, last = key.split(".")
        for part in parts:
            target = target[part]
        target[last] = value
        save(file, cfg)

    def test_template_unverified_wrong_type_and_no_overwrite(self):
        empty = self.folder.parent/"empty"
        create_site(empty)
        with self.assertRaises(FileExistsError):
            create_site(empty)
        with self.assertRaises(ValueError):
            load_site(empty)
        with self.assertRaisesRegex(ValueError, "physical_verified"):
            load_site(self.folder).authorize("round1")
        self.change("team.yaml", "physical_verified", "true")
        with self.assertRaisesRegex(ValueError, "boolean"):
            load_site(self.folder)

    def test_distinct_hardware_and_stable_config_id(self):
        self.change("team.yaml", "physical_verified", True)
        site = load_site(self.folder)
        self.assertEqual(site.master("uav1"), "http://192.0.2.11:11311")
        self.assertEqual([r.vehicle["servo"]["channel"] for r in site.routes.values()], [0, 1])
        self.assertAlmostEqual(site.routes["uav2"].inbound[0][0], 2.70-.08)
        copy = self.folder.parent/"other"
        shutil.copytree(self.folder, copy)
        self.assertEqual(load_site(copy).authorize("trial"), site.authorize("trial"))
        with self.assertRaises(ValueError):
            site.authorize("../a")
        self.change("uav2/camera.yaml", "camera_name", "another")
        self.assertNotEqual(load_site(self.folder).authorize("trial"), site.authorize("trial"))

    def test_reject_sim_or_interchanged_profiles(self):
        invalid = [
            ("team.yaml", "uav2.ip", "192.0.2.11"),
            ("team.yaml", "uav2.fcu_url", "udp://:14541@127.0.0.1:14581"),
            ("team.yaml", "uav1.ip", "127.0.0.1"),
            ("uav1/control.yaml", "use_ext_odom", False),
            ("uav1/control.yaml", "sim_auto_start", True),
            ("uav2/control.yaml", "geofence.x_max", 1.0),
            ("uav2/camera.yaml", "camera_name", "simulated_camera"),
            ("uav1/vehicle.yaml", "environment", "sim"),
            ("uav2/vehicle.yaml", "camera.calibration_file", "../uav1/camera.yaml"),
            ("uav2/vehicle.yaml", "servo.port", "/dev/testFCU"),
            ("mission.yaml", "uav2.origin_xy_m", [0., 1.49]),
            ("mission.yaml", "uav1.camera_position_flu_m", [0, 0, 0]),
            ("precision.yaml", "drop.enabled", False),
        ]
        for file, key, val in invalid:
            original = (self.folder/file).read_text()
            self.change(file, key, val)
            with self.subTest(key=key), self.assertRaises(ValueError):
                load_site(self.folder)
            (self.folder/file).write_text(original)

    def test_no_sitl_arming_or_sitl_master(self):
        site = load_site(self.folder)
        steps = stages(site.routes["uav1"])
        self.assertEqual(steps[1], "MANUAL_OUT")
        self.assertEqual(steps[steps.index("RESTART")+1], "MANUAL_BACK")
        self.assertFalse(any(s.startswith(("ARM_", "SYNC_", "OFFBOARD_")) for s in steps))
        self.assertFalse(hasattr(PhysicalAircraft, "arm") or hasattr(PhysicalAircraft, "offboard"))
        self.assertEqual({item[2] for item in EXPORTS.values()}, {"/dual/step", "/uav2/progress"})
        with patch("dual_mission.network.rosgraph.get_master_uri", return_value="http://127.0.0.1:11321"):
            with self.assertRaisesRegex(RuntimeError, "ROS_IP"):
                local_master(site, "uav1")

    def test_two_ready_replacements_respect_delay(self):
        site = load_site(self.folder)
        b = Barrier(site.cfg, site.routes, "trial", 1., 10.)
        b.step = b.steps.index("RESTART")
        b.released = 1.
        for i in range(52):
            t = 1.0+i*.1
            for name in NAMES:
                msg = Progress(vehicle=name, run_id="trial", step=b.step, stage=b.stage, ready=True, pose_valid=True)
                msg.header.stamp = Time.from_sec(t)
                b.accept(name, msg, t, t+9.)
            b.update(t, t+9.)
            if t < 1.+site.cfg["relaunch_delay_s"]:
                self.assertEqual(b.stage, "RESTART")
        self.assertEqual(b.stage, "MANUAL_BACK")


class TestManualHandover(unittest.TestCase):
    def test_only_grounded_armed_offboard_hover_allows_release(self):
        io = PhysicalAircraft.__new__(PhysicalAircraft)
        io.ctrl = Mock()
        io.data = {}
        io.monitor_ground = False
        io.connected = Mock(return_value=True)
        io.on_ground = Mock(return_value=True)
        io.telemetry = Mock(return_value=(SimpleNamespace(xyz=[0., 0., .015]), .01))
        io.fcu_state = Mock(return_value=State(connected=True, armed=False, mode="OFFBOARD"))
        io.seen_arm = False
        io.save("state", "WAIT_OFFBOARD")
        io.save("ready", False)
        self.assertFalse(io.manual_ready(False))
        io.fcu_state.return_value.armed = True
        self.assertFalse(io.manual_ready(False))
        io.save("state", "HOVER")
        io.save("ready", True)
        self.assertTrue(io.manual_ready(False))
        io.on_ground.return_value = False
        with self.assertRaisesRegex(StopMission, "moved"):
            io.manual_ready(False)
        io.fcu_state.return_value.armed = False
        with self.assertRaisesRegex(StopMission, "withdrawn"):
            io.manual_ready(False)
