from pathlib import Path
import shutil
import threading
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from mavros_msgs.msg import ExtendedState, State, SysStatus
from precision_mission.geometry import camera_rotation, optical_to_flu
from dual_mission.bootstrap import validation_vehicle
from precision_mission.link import StopMission
from rospy import Time

from bench_profile import make_profile, read, save
from dual_mission.barrier import Abort, Barrier
from dual_mission.config_paths import MANUAL_TAKEOFF, waypoint_arrival_defaults
from dual_mission.manual import PhysicalAircraft, report_abort
from dual_mission.msg import Progress
from dual_mission.network import EXPORTS, local_master
from dual_mission.plan import NAMES, Route, check_delivery, stages
from dual_mission.preflight import check_idle, idle_channels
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
        self.change("mission.yaml", "physical_verified", "true")
        with self.assertRaisesRegex(ValueError, "boolean"):
            load_site(self.folder)

    def test_distinct_hardware_and_stable_config_id(self):
        self.change("mission.yaml", "physical_verified", True)
        site = load_site(self.folder)
        self.assertEqual(site.master("uav1"), "http://192.0.2.11:11311")
        self.assertEqual([r.vehicle["servo"]["channel"] for r in site.routes.values()], [0, 1])
        self.assertAlmostEqual(site.routes["uav2"].inbound[0][0], 2.70-.08)
        copy = self.folder.parent/"other"
        shutil.copytree(self.folder, copy)
        self.assertEqual(load_site(copy).authorize("trial"), site.authorize("trial"))
        with self.assertRaises(ValueError):
            site.authorize("../a")
        self.change("uav2/lio/camera/intrinsics.yaml", "camera_name", "another")
        updated = load_site(self.folder)
        self.assertEqual(updated.authorize("trial"), site.authorize("trial"))
        self.assertNotEqual(updated.fingerprint("uav2"), site.fingerprint("uav2"))
        self.assertEqual(updated.fingerprint("uav1"), site.fingerprint("uav1"))

    def test_only_local_hardware_is_needed_on_each_host(self):
        team_digest = load_site(self.folder).digest
        (self.folder/"uav2/lio").rename(self.folder/"uav2/off-board")
        with patch("dual_mission.bootstrap.local_addresses", return_value={"192.0.2.11"}):
            self.assertEqual(validation_vehicle(self.folder), "uav1")
            site = load_site(self.folder, validation_vehicle(self.folder))
        self.assertEqual(site.digest, team_digest)
        self.assertNotIn("camera", site.routes["uav2"].vehicle)
        self.assertEqual(site.routes["uav1"].vehicle["camera"]["image_topic"], "/down1/raw")
        self.assertNotIn("servo", site.routes["uav2"].vehicle)
        self.assertEqual(set(site.controls), {"uav1"})
        self.assertEqual(set(site.connections), {"uav1"})
        with self.assertRaisesRegex(ValueError, "uav2.base_vehicle"):
            load_site(self.folder, "uav2")
        with patch("dual_mission.bootstrap.local_addresses", return_value=set()):
            self.assertIsNone(validation_vehicle(self.folder))

    def test_no_drop_skips_servo_files_and_compensation(self):
        self.change("precision.yaml", "drop.enabled", False)
        for name in NAMES:
            (self.folder/name/"lio/servo/servo.yaml").unlink()
        for vision in (True, False):
            self.change("mission.yaml", "vision_enabled", vision)
            site = load_site(self.folder)
            self.assertFalse(site.cfg["drop_enabled"])
            for route in site.routes.values():
                self.assertNotIn("servo", route.vehicle)
                self.assertEqual("camera" in route.vehicle, vision)
                self.assertEqual(route.outbound[-1], route.target)
            for returning in (True, False):
                cfg = dict(site.cfg, return_after_delivery=returning)
                steps = Barrier(cfg, site.routes, "run", 1., 10.).steps
                self.assertNotIn("RELEASE", steps)
                self.assertNotIn("CLOSE", steps)
                self.assertEqual(steps[steps.index("LAND_TARGET")+1], "RESTART" if returning else "COMPLETE")

    def test_no_vision_ignores_board_and_camera_but_keeps_servo(self):
        original = load_site(self.folder)
        self.change("mission.yaml", "vision_enabled", False)
        fixed = load_site(self.folder)
        self.assertNotEqual(fixed.digest, original.digest)
        for name in NAMES:
            self.assertNotEqual(fixed.fingerprint(name), original.fingerprint(name))
            (self.folder/name/"vehicle.yaml").unlink()
            (self.folder/name/"lio/camera").rename(self.folder/name/"lio/unavailable")
        without = load_site(self.folder)
        self.assertEqual(without.digest, fixed.digest)
        for name in NAMES:
            self.assertEqual(without.fingerprint(name), fixed.fingerprint(name))
            self.assertIn("--servo-only", without.peripheral_args(name))
            self.assertIn("servo", without.routes[name].vehicle)
            self.assertNotIn("camera", without.routes[name].vehicle)
        self.assertNotIn("/precision/camera_ready", idle_channels(False, vision_enabled=False))
        self.assertIn("/precision/camera_ready", idle_channels(False))

    def test_hardware_changes_are_local_and_an_old_controller_cannot_override(self):
        first = load_site(self.folder)
        self.assertEqual(first.connections["uav2"]["target_system_id"], 22)
        self.assertEqual(first.routes["uav2"].vehicle["servo"]["open_deg"], 12)
        for file, key, new in (("servo/servo.yaml", "closed_deg", 81),
                               ("control.yaml", "cruise_speed_xy", .47),
                               ("mavros.yaml", "target_system_id", 5),
                               ("vehicle.yaml", "fcu_url", "/dev/ttyUSB8:115200"),
                               ("mapping.yaml", "common.time_offset_lidar_to_imu", .005)):
            self.change("uav1/lio/"+file, key, new)
            updated = load_site(self.folder)
            self.assertEqual(first.digest, updated.digest)
            self.assertNotEqual(first.fingerprint("uav1"), updated.fingerprint("uav1"))
            self.assertEqual(first.fingerprint("uav2"), updated.fingerprint("uav2"))
            first = updated
        self.assertEqual(first.controls["uav1"]["cruise_speed_xy"], .47)
        self.assertEqual(first.routes["uav1"].vehicle["servo"]["closed_deg"], 81)
        self.assertEqual(first.connections["uav1"]["fcu_url"], "/dev/ttyUSB8:115200")
        save(self.folder/"uav1/control.yaml", {})
        with self.assertRaisesRegex(ValueError, "--migrate"):
            load_site(self.folder, "uav1")

    def test_missing_hardware_never_uses_another_airframe(self):
        for key in ("servo/servo.yaml", "control.yaml", "vehicle.yaml", "mavros.yaml"):
            path = self.folder/"uav2/lio"/key
            saved = path.read_bytes()
            path.unlink()
            self.assertEqual(set(load_site(self.folder, "uav1").connections), {"uav1"})
            with self.assertRaises((ValueError, OSError)):
                load_site(self.folder, "uav2")
            path.write_bytes(saved)

    def test_one_way_site_skips_only_the_home_landing_area(self):
        self.change("mission.yaml", "uav1.origin_xy_m", [0., 1.])
        self.change("mission.yaml", "uav2.origin_xy_m", [0., -1.])
        with self.assertRaisesRegex(ValueError, "返航起点.*2.000 m < 2.900 m"):
            load_site(self.folder, "uav1")
        self.change("mission.yaml", "return_after_delivery", False)
        for name in (None, "uav1", "uav2"):
            load_site(self.folder, name)
        self.change("mission.yaml", "uav2.target", [2.4, .4, 1.3, 0.])
        with self.assertRaisesRegex(ValueError, "投放点.*2.000 m < 2.900 m"):
            load_site(self.folder, "uav2")

    def test_delivery_is_checked_after_compensation_including_split_flight(self):
        # Nominal endpoints are well separated. The measured outlets bring the last legs together.
        points = read(self.folder/"mission.yaml")["uav1"]["waypoints"]
        points[-1] = [2.70, -1.65, 1.3, 0.]
        self.change("mission.yaml", "uav1.waypoints", points)
        load_site(self.folder)
        self.change("uav2/lio/servo/servo.yaml", "position_flu_m", [0., -.45, 0.])
        with self.assertRaisesRegex(ValueError, "delivery leg"):
            load_site(self.folder)
        one, two = (load_site(self.folder, n) for n in NAMES)
        endpoints = {"uav1": one.routes["uav1"].outbound[-1][:2],
                     "uav2": two.routes["uav2"].outbound[-1][:2]}
        for xy in ([], [float("nan"), 2.], [0., 200.], endpoints["uav2"]):
            with self.assertRaises(ValueError):
                check_delivery(one.routes, dict(endpoints, uav2=xy), one.cfg["min_separation_m"])
        gate = Barrier(one.cfg, one.routes, "run", 1., 10.)
        for name in NAMES:
            packet = Progress(vehicle=name, run_id="run", stage="PREPARE", ready=True, pose_valid=True,
                              delivery_xy_m=endpoints[name])
            packet.leader_stamp = packet.header.stamp = Time.from_sec(1.)
            gate.accept(name, packet, 1., 10.)
        with self.assertRaisesRegex(Abort, "delivery leg"):
            gate.update(1., 10.)
        self.assertEqual(gate.stage, "PREPARE")
        # The same two segments must remain safe when the corrections come from vision.
        with self.assertRaisesRegex(ValueError, "delivery leg"):
            check_delivery(one.routes, endpoints, one.cfg["min_separation_m"],
                           visual_radius=one.landing["max_radius_m"])

    def test_calibration_override_and_mount_convention(self):
        cam = self.folder/"uav1/lio/camera"
        (cam/"intrinsics.yaml").rename(cam/"actual.yaml")
        with self.assertRaisesRegex(ValueError, "Missing intrinsics"):
            load_site(self.folder, "uav1")
        self.change("uav1/lio/camera/camera.yaml", "calibration_file", "actual.yaml")
        unit = load_site(self.folder, "uav1").routes["uav1"].vehicle
        self.assertEqual(Path(unit["camera"]["calibration_file"]), cam/"actual.yaml")
        self.assertEqual(unit["camera"]["position_flu_m"], [.03, -.015, -.01])
        np.testing.assert_allclose(camera_rotation(unit["camera"]), optical_to_flu([0, 0, 0]), atol=1e-9)
        self.change("uav1/lio/camera/extrinsics.yaml", "mount_xyz_q", [.04, .01, -.05, -.5, .5, .5, .5])
        self.change("uav1/lio/camera/camera.yaml", "publish_tf", False)
        changed = load_site(self.folder, "uav1").routes["uav1"].vehicle["camera"]
        np.testing.assert_allclose(camera_rotation(changed), optical_to_flu([0, 0, 90]), atol=1e-9)

    def test_no_low_altitude_field_of_view_requirement(self):
        # A 24 cm offset cannot see the centre marker at handoff, but sees it at acquisition.
        self.change("uav1/lio/camera/extrinsics.yaml", "mount_xyz_q", [.24, 0., -.01, 0, .70710678, 0, .70710678])
        site = load_site(self.folder, "uav1")
        self.assertEqual(site.landing["handoff_height_m"], .4)

    def test_pad_heights_follow_the_shared_profile_and_each_approach(self):
        self.change("precision.yaml", "landing.pad_z_m", -.18)
        flat = load_site(self.folder, "uav1")
        self.assertEqual(flat.landing["target_pad_z_m"], -.18)
        self.assertEqual(flat.target_ground_z, 0.)
        self.change("precision.yaml", "landing.target_pad_z_m", -.43)
        with patch("dual_mission.plan.check_view") as view:
            site = load_site(self.folder, "uav1")
        self.assertNotEqual(flat.digest, site.digest)
        self.assertEqual(site.digest, load_site(self.folder, "uav2").digest)
        self.assertAlmostEqual(site.target_ground_z, -.25)
        route = site.routes["uav1"]
        self.assertEqual([c.args[1]["pad_z_m"] for c in view.call_args_list], [-.18, -.43, -.43])
        np.testing.assert_allclose([c.args[2] for c in view.call_args_list],
                                   [route.outbound[0][2]+.18, route.target[2]+.43, route.target[2]+.43])
        self.assertEqual(site.landing["pad_z_m"], -.18)
        self.assertEqual(site.routes["uav1"].target, flat.routes["uav1"].target)

    def test_target_height_requires_numbers_clearance_and_fenced_rest_position(self):
        self.change("precision.yaml", "landing.pad_z_m", -.18)
        for bad in (True, None, "0", float("nan"), float("inf")):
            self.change("precision.yaml", "landing.target_pad_z_m", bad)
            with self.subTest(bad=bad), self.assertRaisesRegex(ValueError, "target_pad_z_m"):
                load_site(self.folder, "uav1")
        self.change("precision.yaml", "landing.target_pad_z_m", -.69)
        with self.assertRaisesRegex(ValueError, "Target rest.*outside controller fence"):
            load_site(self.folder, "uav1")
        self.change("precision.yaml", "landing.target_pad_z_m", 1.0)
        with self.assertRaisesRegex(ValueError, "Target waypoint too low"):
            load_site(self.folder, "uav1")
        self.change("precision.yaml", "landing.pad_z_m", -.32)
        with self.assertRaisesRegex(ValueError, "Home pad_z_m"):
            load_site(self.folder, "uav1")

    def test_legacy_velocity_fields_do_not_change_the_stream_or_force_yaw(self):
        file = self.folder/"precision.yaml"
        cfg = read(file)
        for name in ("align_yaw", "max_sample_gap_s", "max_yaw_rate_deg_s", "stable_poses",
                     "acquire_max_speed_mps", "max_tilt_deg", "yaw_offset_deg", "max_pose_step_m"):
            cfg["landing"].pop(name)
        cfg["landing"].update(kp_xy=.8, damping_xy=.3, ki_xy=.2, loss_timeout_s=3.)
        save(file, cfg)
        landing = load_site(self.folder, "uav1").landing
        self.assertFalse(landing["align_yaw"])
        self.assertEqual(landing["max_sample_gap_s"], .35)
        self.assertFalse({"kp_xy", "ki_xy", "damping_xy", "loss_timeout_s"} & set(landing))

    def test_arrival_defaults_for_new_and_existing_sites(self):
        file = self.folder/"mission.yaml"
        mission = read(file)
        expected = waypoint_arrival_defaults(physical=True)
        self.assertEqual(mission.pop("waypoint_arrival"), expected)
        save(file, mission)
        old = file.read_bytes()
        site = load_site(self.folder, "uav1")
        self.assertEqual(site.cfg["waypoint_arrival"], expected)
        self.assertEqual(file.read_bytes(), old)
        mission["waypoint_arrival"] = dict(transit=dict(distance_m=.17), approach=dict(speed_mps=.08))
        save(file, mission)
        local = load_site(self.folder, "uav1")
        expected["transit"]["distance_m"] = .17
        expected["approach"]["speed_mps"] = .08
        self.assertEqual(local.cfg["waypoint_arrival"], expected)
        self.assertNotEqual(local.digest, site.digest)
        self.assertEqual(local.digest, load_site(self.folder, "uav2").digest)

    def test_arrival_limits_are_validated_before_start(self):
        file = self.folder/"mission.yaml"
        mission = read(file)
        for bad in (None, [], dict(middle={}), dict(takeoff=False), dict(transit=dict(speed=.11)),
                    dict(approach=dict(distance_m=0)), dict(transit=dict(speed_mps=True)),
                    dict(transit=dict(speed_mps=float("nan"))), dict(takeoff=dict(distance_m=.51)),
                    dict(transit_hold=dict(distance_m=.14)), dict(transit_hold=dict(speed_mps=.11))):
            with self.subTest(bad=bad):
                mission["waypoint_arrival"] = bad
                save(file, mission)
                with self.assertRaisesRegex(ValueError, "waypoint_arrival"):
                    load_site(self.folder, "uav1")

    def test_physical_takeoff_limits_and_legacy_profiles(self):
        file = self.folder/"mission.yaml"
        mission = read(file)
        self.assertEqual(mission.pop("manual_takeoff"), MANUAL_TAKEOFF)
        save(file, mission)
        site = load_site(self.folder, "uav1")
        self.assertEqual(site.cfg["manual_takeoff"], MANUAL_TAKEOFF)
        mission["manual_takeoff"] = dict(max_speed_mps=.4)
        save(file, mission)
        local = load_site(self.folder, "uav1")
        self.assertEqual(local.cfg["manual_takeoff"], dict(MANUAL_TAKEOFF, max_speed_mps=.4))
        self.assertNotEqual(local.digest, site.digest)
        self.assertEqual(local.digest, load_site(self.folder, "uav2").digest)
        for bad in (False, [], dict(max_height_m=.25), dict(max_xy_m=0), dict(max_xy_m=.41),
                    dict(max_speed_mps=float("inf")), dict(max_speed_mps=True), dict(max_z_m=.70)):
            with self.subTest(bad=bad):
                mission["manual_takeoff"] = bad
                save(file, mission)
                with self.assertRaisesRegex(ValueError, "manual_takeoff"):
                    load_site(self.folder, "uav1")

    def test_invalid_sampling_parameters_refused(self):
        for key, value in (("min_frames", 2), ("max_pose_skew_s", .4), ("max_scatter_m", .7),
                           ("sample_window_s", 14), ("min_sample_span_s", 3.1), ("stable_s", -.1),
                           ("max_sample_gap_s", .01), ("align_yaw", "false"), ("stable_poses", True),
                           ("max_pose_step_m", -1.), ("max_yaw_step_deg", 360.),
                           ("yaw_tolerance_deg", 0.), ("max_tilt_deg", float("nan")),
                           ("track_max_speed_mps", 0.), ("max_yaw_rate_deg_s", 100.)):
            original = (self.folder/"precision.yaml").read_text()
            self.change("precision.yaml", "landing."+key, value)
            with self.subTest(key=key), self.assertRaises(ValueError):
                load_site(self.folder, "uav1")
            (self.folder/"precision.yaml").write_text(original)

    def test_reject_sim_or_interchanged_profiles(self):
        invalid = [
            ("team.yaml", "uav2.ip", "192.0.2.11"),
            ("team.yaml", "uav2.fcu_url", "udp://:14541@127.0.0.1:14581"),
            ("team.yaml", "uav1.ip", "127.0.0.1"),
            ("uav1/lio/control.yaml", "use_ext_odom", False),
            ("uav1/lio/control.yaml", "sim_auto_start", True),
            ("uav2/lio/control.yaml", "geofence.x_max", 1.0),
            ("uav1/lio/control.yaml", "pose_timeout", 0.),
            ("uav1/lio/control.yaml", "max_carrot_dist", -.1),
            ("uav2/lio/camera/intrinsics.yaml", "camera_name", "simulated_camera"),
            ("uav1/vehicle.yaml", "environment", "sim"),
            ("uav2/vehicle.yaml", "camera", {"calibration_file": "camera.yaml"}),
            ("uav2/lio/camera/camera.yaml", "device_id", "/dev/testServo"),
            ("uav2/lio/camera/camera.yaml", "width", 320),
            ("uav2/lio/camera/camera.yaml", "info_topic", "/down2/raw"),
            ("uav2/lio/camera/camera.yaml", "calibration_file", ""),
            ("uav2/lio/camera/extrinsics.yaml", "mount_xyz_q", []),
            ("uav2/lio/camera/extrinsics.yaml", "mount_xyz_q", [0, 0, 0, 0, 0, 0, 1]),
            ("uav2/lio/servo/servo.yaml", "port", "/dev/testFCU"),
            ("uav2/lio/vehicle.yaml", "fcu_url", "udp://:14541@127.0.0.1:14581"),
            ("uav2/lio/mavros.yaml", "target_system_id", False),
            ("uav2/lio/servo/servo.yaml", "channel", None),
            ("uav2/vehicle.yaml", "servo", {"port": "/dev/testServo"}),
            ("team.yaml", "physical_verified", True),
            ("mission.yaml", "uav2.origin_xy_m", [0., 1.49]),
            ("mission.yaml", "uav1.camera_position_flu_m", [0, 0, 0]),
            ("precision.yaml", "drop.enabled", "false"),
        ]
        for file, key, val in invalid:
            original = (self.folder/file).read_text()
            self.change(file, key, val)
            with self.subTest(key=key), self.assertRaises(ValueError):
                load_site(self.folder)
            (self.folder/file).write_text(original)

    def test_manual_out_and_joint_automatic_return_with_separate_masters(self):
        site = load_site(self.folder)
        steps = stages(site.routes["uav1"])
        self.assertEqual(steps[1], "MANUAL_OUT")
        launch = steps.index("RESTART") + 1
        self.assertEqual(steps[launch:launch+4], ["OFFBOARD_BACK", "SYNC_BACK", "ARM_BACK", "BACK_4"])
        self.assertFalse(set(steps).intersection({"MANUAL_BACK", "ARM_OUT", "SYNC_OUT", "OFFBOARD_OUT"}))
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
                msg.leader_stamp = msg.header.stamp = Time.from_sec(t)
                b.accept(name, msg, t, t+9.)
            b.update(t, t+9.)
            if t < 1.+site.cfg["relaunch_delay_s"]:
                self.assertEqual(b.stage, "RESTART")
        self.assertEqual(b.stage, "OFFBOARD_BACK")


class TestAbortEvidence(unittest.TestCase):
    @patch("dual_mission.manual.rospy.logwarn")
    @patch("dual_mission.manual.rospy.logerr")
    @patch("dual_mission.manual.rospy.is_shutdown")
    def test_keep_original_cause_after_ros_or_pause_failure(self, shutdown, _error, _warn):
        for closing in (True, False):
            shutdown.return_value = closing
            sync, pilot = Mock(), Mock()
            sync.name, sync.stage = "uav1", "MANUAL_OUT"
            sync.publish.side_effect = RuntimeError("ROS unavailable")
            pilot.abort.side_effect = StopMission("Pause not confirmed")
            with self.subTest(closing=closing), TemporaryDirectory() as temp:
                report_abort(sync, Path(temp), pilot, "first error")
                self.assertEqual((Path(temp)/"abort.txt").read_text(), "uav1 MANUAL_OUT first error\n")
                self.assertEqual(pilot.abort.call_count, int(not closing))
                self.assertEqual(sync.publish.called, not closing)


class TestManualHandover(unittest.TestCase):
    def setUp(self):
        self.io = io = PhysicalAircraft.__new__(PhysicalAircraft)
        io.ctrl = Mock()
        io.data = {}
        io._pose_lock = threading.Lock()
        io.last_reference = None
        io.monitor_ground = False
        io.connected = Mock(return_value=True)
        io.route = SimpleNamespace(inbound=[(2., -.5, 1.3, 0.)])
        clock = patch("dual_mission.aircraft.now", return_value=10.)
        clock.start()
        self.addCleanup(clock.stop)
        self.ext = ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND)
        self.ext.header.stamp = Time.from_sec(9.95)
        io.save("extended", self.ext)
        io.telemetry = Mock(return_value=(SimpleNamespace(xyz=[0., 0., .015]), .01))
        io.fcu_state = Mock(return_value=State(connected=True, armed=False, mode="OFFBOARD"))
        io.cfg = dict(manual_takeoff=MANUAL_TAKEOFF.copy())
        io.sync = Mock(name="sync")
        io.sync.name = "uav1"
        for level in ("loginfo", "logwarn"):
            logger = patch("dual_mission.manual.rospy." + level)
            logger.start()
            self.addCleanup(logger.stop)
        io.begin_manual()
        io.save("state", "WAIT_OFFBOARD")
        io.save("ready", False)

    def ready(self):
        io = self.io
        io.fcu_state.return_value.armed = True
        io.save("state", "HOVER")
        io.save("ready", True)
        return io.manual_ready()

    def test_field_air_report_after_joint_ready_keeps_manual_authorization(self):
        io = self.io
        self.assertFalse(io.manual_ready())
        io.fcu_state.return_value.armed = True
        self.assertFalse(io.manual_ready())
        self.assertTrue(self.ready())
        # uav1 reported IN_AIR 51 ms after uav2 READY, before OUT_1.
        io.telemetry.return_value = SimpleNamespace(xyz=[-.0110, -.0275, -.0060]), .0089
        self.ext.header.stamp = Time.from_sec(9.998)
        self.ext.landed_state = ExtendedState.LANDED_STATE_IN_AIR
        self.assertTrue(io.manual_ready())
        self.assertFalse(io.on_ground())  # still airborne for every ground-only operation
        io.fcu_state.return_value.armed = False
        with self.assertRaisesRegex(StopMission, "withdrawn"):
            io.manual_ready()

    def test_reported_manual_out_timeline_advances_only_after_both_ready(self):
        routes = {n: Route((0., y), (2., y, 1.3, 0.), [(0., 0., 1.3, 0.)],
                           {"environment": "physical"}) for n, y in zip(NAMES, (1.2, -1.2))}
        cfg = dict(startup_timeout_s=180., min_separation_m=1., heartbeat_timeout_s=1.5,
                   return_after_delivery=True)
        gate = Barrier(cfg, routes, "run", 1798633455., 100.)
        gate.step = gate.steps.index("MANUAL_OUT")
        self.assertTrue(self.ready())
        for offset in (.517, 1.327, 1.378, 1.43, 1.50):
            t = 1798633455.+offset
            if offset >= 1.378:
                self.ext.landed_state = ExtendedState.LANDED_STATE_IN_AIR
                self.ext.header.stamp = Time.from_sec(9.998)
                self.io.telemetry.return_value = SimpleNamespace(xyz=[-.011, -.0275, -.006]), .0089
            for name, ready in zip(NAMES, (self.io.manual_ready(), offset >= 1.327)):
                m = Progress(vehicle=name, run_id="run", step=gate.step, stage="MANUAL_OUT",
                             ready=ready, pose_valid=True)
                m.leader_stamp = m.header.stamp = Time.from_sec(t)
                if name == "uav1":
                    m.local_position.x, m.local_position.y, m.local_position.z = self.io.telemetry.return_value[0].xyz
                self.assertTrue(gate.accept(name, m, t, 100.+offset))
            gate.update(t, 100.+offset)
            self.assertEqual(gate.stage, "MANUAL_OUT" if offset < 1.5 else "OUT_1")

    def test_one_invalid_camera_frame_only_waits_before_manual_arm(self):
        io = self.io
        io.connected.side_effect = lambda require_camera=True: not require_camera
        self.assertFalse(io.manual_ready())
        io.camera_wait_since -= 1.31
        with self.assertRaisesRegex(StopMission, "Camera readiness"):
            io.manual_ready()
        io.connected.side_effect = None
        self.assertFalse(io.manual_ready())
        self.assertIsNone(io.camera_wait_since)
        io.connected.return_value = False
        with self.assertRaisesRegex(StopMission, "Peripheral"):
            io.manual_ready()
        io.connected.side_effect = lambda require_camera=True: not require_camera
        with self.assertRaisesRegex(StopMission, "Peripheral"):
            self.ready()

    def test_takeoff_can_precede_hover_but_cannot_release_with_old_ready(self):
        io = self.io
        io.telemetry.return_value = SimpleNamespace(xyz=[.19, .0, .32]), .22
        io.fcu_state.return_value.armed = True
        self.ext.landed_state = ExtendedState.LANDED_STATE_TAKEOFF
        self.assertFalse(io.manual_ready())
        io.save("state", "HOVER")
        io.data["ready"] = (io.manual_since - .01, True)
        self.assertFalse(io.manual_ready())
        io.save("ready", True)
        self.assertTrue(io.manual_ready())
        self.ext.landed_state = ExtendedState.LANDED_STATE_IN_AIR
        self.assertTrue(io.manual_ready())
        io.fcu_state.return_value.mode = "POSCTL"
        with self.assertRaisesRegex(StopMission, "OFFBOARD authority withdrawn"):
            io.manual_ready()

    def test_air_report_before_heartbeat_waits_without_issuing_a_goal(self):
        io = self.io
        self.ext.landed_state = ExtendedState.LANDED_STATE_IN_AIR
        io.save("state", "HOVER")
        io.save("ready", True)
        self.assertFalse(io.manual_ready())
        start = io.pending_air_since
        io.fcu_state.return_value.mode = "POSCTL"
        io.fcu_state.return_value.armed = True
        self.assertFalse(io.manual_ready())
        self.assertEqual(io.pending_air_since, start)
        io.fcu_state.return_value.mode = "OFFBOARD"
        self.assertTrue(io.manual_ready())
        self.assertIsNone(io.pending_air_since)

    def test_persistent_air_without_authority_fails_closed(self):
        self.ext.landed_state = ExtendedState.LANDED_STATE_TAKEOFF
        self.assertFalse(self.io.manual_ready())
        self.io.pending_air_since -= 1.31
        self.ext.landed_state = ExtendedState.LANDED_STATE_IN_AIR
        with self.assertRaisesRegex(StopMission, "airborne without armed OFFBOARD"):
            self.io.manual_ready()

    def test_manual_takeoff_bounds_and_diagnostics(self):
        io = self.io
        pose = SimpleNamespace(xyz=[.25, 0., .50])
        io.telemetry.return_value = pose, .50
        self.assertTrue(self.ready())
        for x, z, speed, reason in ((0., -.301, .1, "z outside"), (0., .501, .1, "z outside"),
                                    (0., 0., .501, "speed>0.50m/s"), (.251, 0., .1, "dxy>0.25m"),
                                    (.28, .6, .55, "speed>0.50m/s, dxy>0.25m")):
            with self.subTest(reason=reason):
                pose.xyz = [x, 0., z]
                io.telemetry.return_value = pose, speed
                with self.assertRaises(StopMission) as error:
                    io.manual_ready()
                self.assertIn(reason, str(error.exception))
                self.assertIn("ref_xy=(0.0000,0.0000)", str(error.exception))
                self.assertIn(f"speed={speed:.4f}m/s", str(error.exception))
        io.cfg["manual_takeoff"]["max_speed_mps"] = .2
        pose.xyz = [0., 0., 0.]
        io.telemetry.return_value = pose, .22
        with self.assertRaisesRegex(StopMission, "speed>0.20m/s"):
            io.manual_ready()

    def test_no_handover_on_unknown_landing_stale_or_missing_state(self):
        io = self.io
        self.assertTrue(self.ready())
        for value in (0, 4, 99):
            self.ext.landed_state = value
            with self.subTest(state=value), self.assertRaisesRegex(StopMission, "landed_state=%d" % value):
                io.manual_ready()
        self.ext.landed_state = ExtendedState.LANDED_STATE_IN_AIR
        self.ext.header.stamp = Time.from_sec(8.6)
        with self.assertRaisesRegex(StopMission, "extended_state stamp age=1.400s"):
            io.manual_ready()
        del io.data["extended"]
        with self.assertRaisesRegex(StopMission, "extended_state missing"):
            io.manual_ready()


class TestIdleEvidence(unittest.TestCase):
    @patch("dual_mission.preflight.rospy.get_time", return_value=100.)
    @patch("dual_mission.preflight.rospy.Subscriber")
    def test_ground_check_requires_fresh_status_without_battery_flags(self, subscribe, _now):
        status = SysStatus(sensors_present=16395, sensors_enabled=81931, sensors_health=52480063,
                           voltage_battery=36798, battery_remaining=100)
        status.header.stamp = Time.from_sec(99.9)

        def observe(topic, kind, callback, callback_args, queue_size):
            msg = kind()
            if hasattr(msg, "header"):
                msg.header.stamp = Time.from_sec(99.9)
            if topic == "/mavros/sys_status":
                msg = status
            elif topic == "/mavros/state":
                msg.connected = True
            elif topic == "/mavros/extended_state":
                msg.landed_state = ExtendedState.LANDED_STATE_ON_GROUND
            elif topic == "/mavros/local_position/pose":
                msg.header.frame_id = "map"
            elif topic == "/uav_ctrl/state":
                msg.data = "WAIT_OFFBOARD"
            elif topic == "/uav_ctrl/localization_status":
                msg.data = "OK"
            elif topic == "/precision/camera_ready":
                msg.data = True
            callback(msg, callback_args)
            return Mock()

        subscribe.side_effect = observe
        check_idle(timeout=.5)
        status.voltage_battery = 36902
        check_idle(timeout=.5)
        status.header.stamp = Time.from_sec(98.)
        with self.assertRaisesRegex(RuntimeError, "/mavros/sys_status .*invalid stamp"):
            check_idle(timeout=0.)

    @patch("dual_mission.preflight.rospy.get_time", return_value=100.)
    @patch("dual_mission.preflight.rospy.Subscriber")
    def test_shutdown_distinguishes_fresh_armed_from_missing_messages(self, subscribe, _now):
        def observe(topic, _kind, callback, callback_args, queue_size):
            if topic == "/mavros/state":
                msg = State(connected=True, armed=True, mode="OFFBOARD")
            elif topic == "/mavros/extended_state":
                msg = ExtendedState(landed_state=ExtendedState.LANDED_STATE_IN_AIR)
            else:
                return Mock()
            msg.header.stamp = Time.from_sec(99.9)
            callback(msg, callback_args)
            return Mock()

        subscribe.side_effect = observe
        with self.assertRaises(RuntimeError) as error:
            check_idle(timeout=0., controller_only=True)
        self.assertIn("connected=True armed=True mode=OFFBOARD", str(error.exception))
        self.assertIn("landed_state=2", str(error.exception))
        self.assertIn("/mavros/local_position/pose [no message]", str(error.exception))
