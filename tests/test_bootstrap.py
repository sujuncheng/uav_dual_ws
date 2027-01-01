from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import signal
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rospkg

from bench_profile import make_profile, read, save
from dual_mission.bootstrap import configure, identify, local_addresses, team_addresses
from dual_mission.deployment import Deployment, deploy, make_lio_profile
from dual_mission.site import load_site


class TestBootstrap(unittest.TestCase):
    def setUp(self):
        self.ips = {"uav1": "192.0.2.11", "uav2": "192.0.2.12"}
        self.team = {n: {"ip": ip} for n, ip in self.ips.items()}

    def test_only_active_nonloopback_ipv4(self):
        def addr(ip, **extra):
            return dict(local=ip, family="inet", scope="global", **extra)
        links = [dict(flags=["LOOPBACK"], addr_info=[addr("192.0.2.12")]),
                 dict(flags=["UP"], addr_info=[
                     addr("192.0.2.11"), dict(addr("169.254.1.1"), scope="link"),
                     addr("192.0.2.12", tentative=True), dict(family="inet6")])]
        with patch("dual_mission.bootstrap.subprocess.check_output", return_value=json.dumps(links)) as command:
            self.assertEqual(local_addresses(), {"192.0.2.11"})
            self.assertIn("up", command.call_args.args[0])

    def test_reject_unusable_and_repeated_addresses(self):
        for bad in (None, "localhost", "0.0.0.0", "127.0.0.1", "169.254.1.9", "224.0.0.1",
                    "255.255.255.255", "192.0.2.11", "192.0.2.12/24", "::1", "192.0.2.12:11311"):
            self.team["uav2"]["ip"] = bad
            with self.subTest(ip=bad), self.assertRaises(ValueError):
                team_addresses(self.team)

    def test_never_guess_between_hosts(self):
        for local in ([], ["10.0.0.2"], list(self.ips.values())):
            with self.subTest(local=local), self.assertRaises(ValueError):
                identify(self.ips, local)
        self.assertEqual(identify(self.ips, ["192.0.2.12", "10.0.0.2"]), "uav2")
        with self.assertRaises(ValueError):
            identify(self.ips, ["192.0.2.11"], "uav2")

    def test_network_only_before_camera_or_fcu_configuration(self):
        stale = dict(ROS_HOSTNAME="old", ROS_IP="wrong", ROS_MASTER_URI="http://localhost:11321",
                     ROS_NAMESPACE="/gazebo", ROS_IPV6="on")
        with TemporaryDirectory() as tmp, patch.dict(os.environ, stale, clear=True), redirect_stdout(io.StringIO()):
            folder = Path(tmp)
            save(folder/"team.yaml", self.team)
            with patch("dual_mission.bootstrap.local_addresses", return_value=[self.ips["uav2"]]):
                self.assertEqual(configure(folder), "uav2")
                self.assertEqual(os.environ["ROS_MASTER_URI"], "http://192.0.2.12:11311")
                self.assertEqual(os.environ["ROS_IP"], self.ips["uav2"])
                for key in ("ROS_HOSTNAME", "ROS_IPV6", "ROS_NAMESPACE"):
                    self.assertNotIn(key, os.environ)
                configure(folder, pair=True)
                self.assertEqual(os.environ["ROS_NAMESPACE"], "/uav2")
                os.environ["DUAL_SITL_RUN"] = "sitl"
                with self.assertRaises(RuntimeError):
                    configure(folder)

    def test_owned_packages_resolve_in_this_checkout(self):
        packages = rospkg.RosPack()
        source = Path(__file__).resolve().parents[1]/"src"
        for package in ("dual_mission", "precision_vision", "precision_bringup", "precision_mission"):
            self.assertEqual(Path(packages.get_path(package)).resolve(), source/package)
        board = source/"precision_bringup/models/precision_landing_pad/materials/textures/aruco.png"
        self.assertEqual(board.read_bytes(), (source/"precision_vision/data/aruco.png").read_bytes())


class TestManagedDeployment(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.folder = self.root/"field"
        make_profile(self.folder)

    def test_unverified_fails_before_any_child_or_master(self):
        with patch("dual_mission.deployment.Deployment") as supervisor:
            with self.assertRaisesRegex(ValueError, "physical_verified"):
                deploy(load_site(self.folder), "uav1")
            supervisor.assert_not_called()

    def test_lio_copy_has_selected_system_and_preserves_source(self):
        team = read(self.folder/"team.yaml")
        team["uav2"]["base_vehicle"] = "measurements/aircraft two"
        save(self.folder/"team.yaml", team)
        profile = self.folder/team["uav2"]["base_vehicle"]
        profile.parent.mkdir(parents=True)
        (self.folder/"uav2/lio").rename(profile)
        save(profile/"mavros.yaml", {"target_system_id": 42, "key": True})
        out = self.root/"out"
        with patch("dual_mission.deployment.subprocess.run") as validator:
            make_lio_profile(load_site(self.folder), "uav2", self.root, out)
            self.assertEqual(validator.call_args.args[0][-2:], ["lio", out])
        self.assertEqual(read(out/"mavros.yaml")["target_system_id"], 42)
        self.assertEqual(read(out/"vehicle.yaml")["fcu_url"], "/dev/testFCU:921600")
        for file in ("vehicle.yaml", "mapping.yaml", "mavros.yaml", "lidar.json"):
            self.assertEqual((profile/file).read_bytes(), (out/file).read_bytes())

    def test_missing_base_measurements_fail_closed(self):
        site = load_site(self.folder)
        (site.base_vehicle("uav1")/"mapping.yaml").unlink()
        with self.assertRaisesRegex(ValueError, "uav1.base_vehicle"):
            make_lio_profile(site, "uav1", self.root, self.root/"out")

    def test_late_servo_command_registration_and_timeout_detail(self):
        app = Deployment.__new__(Deployment)
        app.master, app.processes = Mock(), {}
        ack, cmd = "/uav_servo/ack", "/uav_servo/command"
        registered = [[(ack, ["/uav_servo_serial"])], [(cmd, ["/uav_servo_serial"])], []]
        partial = [registered[0], [], []]
        app.master.getSystemState.side_effect = [partial, registered, partial]
        with patch("dual_mission.deployment.time.sleep"), redirect_stdout(io.StringIO()):
            app.wait_interfaces("servo", 1., (ack,), (cmd,))
            self.assertEqual(app.master.getSystemState.call_count, 2)
            with self.assertRaisesRegex(RuntimeError, "servo.*"+cmd):
                app.wait_interfaces("servo", 0., (ack,), (cmd,))

    @patch("dual_mission.deployment.master_port", return_value=True)
    def test_master_startup_retries_only_transient_connection_errors(self, _port):
        app = Deployment.__new__(Deployment)
        app.site, app.name = load_site(self.folder), "uav1"
        with patch("dual_mission.deployment.local_master",
                   side_effect=[ConnectionRefusedError(), RuntimeError("wrong graph"), Mock()]):
            self.assertFalse(app.master_ready())
            with self.assertRaisesRegex(RuntimeError, "wrong graph"):
                app.master_ready()
            self.assertTrue(app.master_ready())

    @patch("dual_mission.deployment.recover_before_start")
    def test_deploy_keeps_first_error_when_ground_cleanup_fails(self, _recover):
        with patch("dual_mission.deployment.Deployment") as supervisor, \
                patch("dual_mission.deployment.signal.signal"), patch("sys.stderr", io.StringIO()) as err, \
                patch("dual_mission.deployment.Path", return_value=self.root):
            app = supervisor.return_value
            app.flight.side_effect = RuntimeError("first error")
            app.shutdown.side_effect = RuntimeError("still armed")
            with self.assertRaisesRegex(RuntimeError, "first error"):
                deploy(Mock(), "uav1")
            self.assertIn("still armed", err.getvalue())
            app.flight.side_effect = None
            with self.assertRaisesRegex(RuntimeError, "still armed"):
                deploy(Mock(), "uav1")

    def test_deploy_reads_only_the_current_abort_evidence(self):
        app = Deployment.__new__(Deployment)
        app.site, app.name, app.log = Mock(), "uav1", self.root/"deploy_uav1_x"
        app.site.authorize.return_value = "current_session"
        for session in ("old_session", "current_session"):
            run = self.root/"physical_uav1"/session
            run.mkdir(parents=True)
            (run/"abort.txt").write_text(session+" local")
        self.assertEqual(app.flight_error("current", [1, None]), "current_session local")
        leader = self.root/"physical_leader"/"current_session"
        leader.mkdir(parents=True)
        events = leader/"events.jsonl"
        events.write_text('{"event":"ABORT","reason":"peer lost"}\n')
        self.assertEqual(app.flight_error("current", [1, 1]), "peer lost")
        events.write_text('{"event":')
        self.assertEqual(app.flight_error("current", [1, 1]), "current_session local")
        app.site.authorize.return_value = "different"
        self.assertIn("different", app.flight_error("different", [1, None]))

    def test_failed_ground_evidence_keeps_controller_mavros_and_master(self):
        app = Deployment.__new__(Deployment)
        app.site = load_site(self.folder)
        app.processes = {k: Mock() for k in ("pilot", "controller", "lio", "roscore", "peripherals")}
        for child in app.processes.values():
            child.poll.return_value = None
        app.platform_lock = None
        app.log = self.root
        pilot = app.processes["pilot"]
        with patch("dual_mission.deployment.check_idle", side_effect=RuntimeError("No ground evidence")):
            with patch("sys.stderr", io.StringIO()), self.assertRaisesRegex(RuntimeError, "ground"):
                app.shutdown()
        pilot.send_signal.assert_called_once_with(signal.SIGINT)
        for child in app.processes.values():
            child.send_signal.assert_not_called()

    def test_handover_requires_owner_and_terminal_landed_state(self):
        app = Deployment.__new__(Deployment)
        app.site = load_site(self.folder)
        app.name, app.owner, app.controller = "uav1", "/uav1/pilot", "original"
        app.processes = {}
        app.stop = Mock()
        app.start_controller = Mock()
        wrong = SimpleNamespace(data="LANDED", _connection_header={"callerid": "/other"})
        with patch("dual_mission.deployment.check_idle"), patch(
                "dual_mission.deployment.check_platform", return_value="different") as platform:
            with self.assertRaises(RuntimeError):
                app.handover()
            platform.return_value = "original"
            with patch("dual_mission.deployment.rospy.wait_for_message", return_value=wrong):
                with self.assertRaises(RuntimeError):
                    app.handover()
                wrong._connection_header["callerid"] = "/uav_ctrl_node"
                wrong.data = "LANDING"
                with self.assertRaises(RuntimeError):
                    app.handover()
        app.stop.assert_not_called()
        app.start_controller.assert_not_called()
