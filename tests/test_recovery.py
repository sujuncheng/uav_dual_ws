"""Offline checks only. No ROS master, flight nodes or real devices."""
from contextlib import nullcontext, redirect_stdout
import fcntl
from io import StringIO
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import psutil
from rospy import Time

from dual_mission import recovery as rec
from dual_mission.deployment import deployment_lock, recover_before_start


class TestGroundWatch(unittest.TestCase):
    def setUp(self):
        self.clock = 100.
        for key in ("rospy.get_time", "time.monotonic"):
            mock = patch.object(getattr(rec, key.split(".")[0]), key.split(".")[1], side_effect=lambda: self.clock)
            mock.start()
            self.addCleanup(mock.stop)
        self.watch = rec.GroundWatch()

    def sample(self, t, caller="/mavros", armed=False, landed=1, speed=0., z=0., lag=0.):
        self.clock = t
        for topic, (kind, _, _) in self.watch.channels.items():
            msg = kind()
            msg.header.stamp = Time.from_sec(t-lag)
            msg.header.frame_id = "map"
            msg._connection_header = {"callerid": caller}
            if topic == "/mavros/state":
                msg.connected, msg.armed = True, armed
            elif topic == "/mavros/extended_state":
                msg.landed_state = landed
            elif topic.endswith("/pose"):
                msg.pose.position.x, msg.pose.position.z = 2., z
            else:
                msg.twist.linear.z = speed
            self.watch.observe(msg, topic)

    def settle(self):
        for t in (100.1, 100.3, 100.5, 100.7):
            self.sample(t)
        self.watch.require()

    def test_latched_and_single_samples_are_never_ground_evidence(self):
        self.sample(100.1, lag=.25)
        self.assertFalse(self.watch.samples)
        self.sample(100.2)
        self.assertEqual(len(self.watch.missing()), 4)
        self.sample(101.)
        self.assertIn("/mavros/local_position/pose", self.watch.missing())

    def test_fresh_grounded_target_is_allowed_until_stream_expires(self):
        self.settle()
        self.clock += .4
        with self.assertRaisesRegex(RuntimeError, "pose"):
            self.watch.require()

    def test_controller_replacement_and_cleanup_use_platform_relative_z(self):
        for levels in ((-.25,), (0., -.25)):
            self.clock = 100.
            self.watch = rec.GroundWatch(levels)
            for t in (100.1, 100.3, 100.5, 100.7):
                self.sample(t, z=-.33)
            self.watch.require()
            self.sample(100.8, z=-.56)
            with self.assertRaisesRegex(RuntimeError, "未确认"):
                self.watch.require()

    def test_armed_airborne_and_wrong_sources_are_sticky_vetoes(self):
        for problem in (dict(armed=True), dict(landed=2), dict(speed=.4), dict(z=.5), dict(caller="/other")):
            with self.subTest(problem=problem):
                self.clock = 100.
                self.watch = rec.GroundWatch()
                self.settle()
                self.sample(100.8, **problem)
                self.sample(100.9)
                with self.assertRaisesRegex(RuntimeError, "未确认|来源"):
                    self.watch.require()


class TestManagedRecovery(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.addCleanup(os.chdir, Path.cwd())
        os.chdir(tmp.name)
        self.run = Path(tmp.name)/"logs/deploy_uav1_example"
        self.run.mkdir(parents=True)
        self.site = SimpleNamespace(team={"uav1": {"ip": "192.0.2.11"}}, folder=Path("config/local/physical"),
                                    target_ground_z=-.25,
                                    fingerprint=lambda name: "digest",
                                    connections={"uav1": {"fcu_url": "tty", "target_system_id": 1}})
        self.master = Mock()
        self.master.getParam.side_effect = {"/mavros/fcu_url": "tty", "/mavros/target_system_id": 1}.__getitem__
        self.master.getPid.return_value = os.getpid()
        self.pubs = [(topic, ["/mavros"]) for topic in rec.idle_channels(True)]
        self.pubs.append(("/mavros/setpoint_raw/target_local", ["/mavros"]))
        self.master.getSystemState.return_value = (self.pubs, [], [])

    def inert_child(self, key="mavros", separate_session=True, wrong_command=False):
        # Exercise real /proc descriptors, uid, session and command line on
        # a private sleeping Python process. Never run the ROS executable.
        script = self.run/("roscore" if key == "roscore" else "roslaunch")
        script.write_text("import time\ntime.sleep(20)\n")
        args = (["-p", "11311"] if key == "roscore" else
                ["--wait", *rec.LAUNCHERS[key], "mavros_config:="+str(self.run/"lio/mavros.yaml")])
        if wrong_command:
            args[0] = "--different"
        with (self.run/(key+".log")).open("a") as output:
            child = subprocess.Popen([sys.executable, script, *args], start_new_session=separate_session,
                                     stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT)

        def reap():
            if child.poll() is None:
                child.terminate()
            child.wait(timeout=3)

        self.addCleanup(reap)
        return psutil.Process(child.pid)

    def test_recognizes_existing_logs_and_only_interrupts_its_own_launcher(self):
        proc = self.inert_child()
        self.assertEqual(rec.launch_log(proc, "mavros", "uav1"), self.run)
        with self.assertRaisesRegex(RuntimeError, "日志"):
            rec.launch_log(proc, "mavros", "uav2")
        with self.assertRaisesRegex(RuntimeError, "日志"):
            rec.launch_log(proc, "lio", "uav1")
        guard = Mock(side_effect=RuntimeError("armed"))
        with self.assertRaisesRegex(RuntimeError, "armed"):
            rec.stop_owned(proc, "mavros", "uav1", self.run, guard)
        self.assertTrue(proc.is_running())
        with redirect_stdout(StringIO()):
            rec.stop_owned(proc, "mavros", "uav1", self.run, lambda: None)
        self.assertFalse(proc.is_running())

    def test_wrong_arguments_session_or_replaced_log_are_never_adopted(self):
        with self.assertRaisesRegex(RuntimeError, "启动命令"):
            rec.launch_log(self.inert_child(wrong_command=True), "mavros", "uav1")
        with self.assertRaisesRegex(RuntimeError, "独立启动"):
            rec.launch_log(self.inert_child(separate_session=False), "mavros", "uav1")
        proc = self.inert_child()
        path = self.run/"mavros.log"
        path.rename(self.run/"previous.log")
        path.touch()
        with self.assertRaisesRegex(RuntimeError, "日志"):
            rec.launch_log(proc, "mavros", "uav1")

    def test_master_and_nodes_must_belong_to_the_same_deployment(self):
        mavros = self.inert_child()
        core = self.inert_child("roscore")
        with patch.object(rec, "node_parent", return_value=mavros):
            run, found = rec.inspect_stack(self.master, self.site, "uav1")
            self.assertEqual((run, found), (self.run, {"mavros": mavros}))
            with patch.object(rec.psutil.Process, "parent", return_value=core):
                self.assertEqual(rec.inspect_stack(self.master, self.site, "uav1")[1]["roscore"], core)
            self.pubs[0][1].append("/other")
            with self.assertRaisesRegex(RuntimeError, "唯一"):
                rec.inspect_stack(self.master, self.site, "uav1")

    def test_stale_registration_foreign_host_and_missing_mavros_are_preserved(self):
        self.master.lookupNode.return_value = "http://192.0.2.12:2312"
        with self.assertRaisesRegex(RuntimeError, "不属于本机"):
            rec.inspect_stack(self.master, self.site, "uav1")
        self.master.lookupNode.return_value = "http://192.0.2.11:2312"
        with patch.object(rec, "ServerProxy", side_effect=ConnectionRefusedError()):
            with self.assertRaisesRegex(RuntimeError, "失效注册"):
                rec.inspect_stack(self.master, self.site, "uav1")
        self.pubs.clear()
        self.assertEqual(rec.inspect_stack(self.master, self.site, "uav1"), (None, {}))
        self.pubs.append(("/uav_ctrl/state", ["/uav_ctrl_node"]))
        with self.assertRaisesRegex(RuntimeError, "缺少 /mavros"):
            rec.inspect_stack(self.master, self.site, "uav1")

    def test_duplicate_launch_lock_and_command_sources_block_recovery(self):
        with deployment_lock("uav1"):
            with self.assertRaisesRegex(RuntimeError, "原终端"), deployment_lock("uav1"):
                self.fail("duplicate launcher")
        for topic, node in (("/rosout", "/uav1/pilot"), ("/dual/step", "/leader"),
                            ("/uav_ctrl/cmd_pose", "/test"), ("/mavros/setpoint_raw/local", "/foreign")):
            with self.assertRaisesRegex(RuntimeError, "拒绝回收"):
                rec.check_commands(([(topic, [node])], [], []), "uav1")

    def test_only_matching_stack_stops_in_order_and_ground_is_rechecked(self):
        processes = {key: Mock() for key in (*rec.LAUNCHERS, "roscore")}
        guard = Mock()
        order = list(rec.LAUNCHERS)
        inventory = [(self.run, {k: processes[k] for k in order[i:]+["roscore"]}) for i in range(len(order))]
        self.master.getSystemState.return_value = ([], [], [])
        with patch.object(rec, "grounded", return_value=nullcontext(guard)), \
                patch.object(rec, "inspect_stack", side_effect=inventory), \
                patch.object(rec, "launch_log", return_value=self.run), redirect_stdout(StringIO()):
            rec.stop_stack(self.master, self.site, "uav1", self.run, processes)
        self.assertEqual(guard.call_count, len(order))
        for key in order:
            processes[key].send_signal.assert_called_once_with(signal.SIGINT)
        processes["roscore"].send_signal.assert_not_called()

    def test_owner_change_and_timeout_never_force_stop(self):
        proc = Mock()
        with patch.object(rec, "grounded", return_value=nullcontext(Mock())), \
                patch.object(rec, "inspect_stack", return_value=(self.run, {"mavros": Mock()})):
            with self.assertRaisesRegex(RuntimeError, "归属发生变化"):
                rec.stop_stack(self.master, self.site, "uav1", self.run, {"mavros": proc})
        proc.send_signal.assert_not_called()
        proc.wait.side_effect = psutil.TimeoutExpired(24)
        with patch.object(rec, "launch_log", return_value=self.run), redirect_stdout(StringIO()):
            with self.assertRaisesRegex(RuntimeError, "未正常退出"):
                rec.stop_owned(proc, "mavros", "uav1", self.run, Mock())
        proc.send_signal.assert_called_once_with(signal.SIGINT)

    def test_status_and_absent_master_cannot_stop_devices(self):
        with patch.object(rec, "master_port", side_effect=(False, True)), \
                patch.object(rec, "local_master", return_value=self.master), \
                patch.object(rec, "inspect_stack", return_value=(self.run, {"mavros": Mock()})), \
                patch.object(rec, "stop_stack") as stop, patch.object(rec.rospy, "init_node") as init, \
                redirect_stdout(StringIO()):
            self.assertEqual(rec.recover(self.site, "uav1"), 0)
            self.assertEqual(rec.recover(self.site, "uav1", inspect_only=True), 0)
        stop.assert_not_called()
        init.assert_not_called()

    def test_active_base_lock_blocks_before_any_node_or_signal(self):
        base = Path.cwd()
        with (base/"logs/launch.lock").open("a") as lock, patch.object(rec, "master_port", return_value=True), \
                patch.object(rec, "local_master", return_value=self.master), \
                patch.object(rec, "inspect_stack", return_value=(self.run, {"mavros": Mock()})), \
                patch.object(rec, "base_workspace", return_value=base), patch.object(rec, "stop_stack") as stop, \
                patch.object(rec.rospy, "init_node") as init, redirect_stdout(StringIO()):
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with self.assertRaisesRegex(RuntimeError, "底座启动锁"):
                rec.recover(self.site, "uav1")
        stop.assert_not_called()
        init.assert_not_called()

    def test_mixed_logs_and_changed_master_are_preserved(self):
        self.pubs.append(("/uav_ctrl/state", ["/uav_ctrl_node"]))
        with patch.object(rec, "node_parent", side_effect=(Mock(), Mock())), \
                patch.object(rec, "launch_log", side_effect=(self.run, self.run.parent/"deploy_uav1_other")):
            with self.assertRaisesRegex(RuntimeError, "同一轮"):
                rec.inspect_stack(self.master, self.site, "uav1")
        self.pubs.clear()
        core = Mock()
        with patch.object(rec, "launch_log", return_value=self.run), \
                patch.object(psutil.Process, "parent", return_value=Mock()):
            with self.assertRaisesRegex(RuntimeError, "保留 Master"):
                rec.stop_core(self.master, "uav1", self.run, core)
        core.send_signal.assert_not_called()

    def test_recovery_finishes_ros_subscriptions_before_owned_master(self):
        base = Path.cwd()
        self.pubs.clear()
        processes = {"mavros": Mock(), "roscore": Mock()}
        guard = Mock()
        events = []
        for key, proc in processes.items():
            proc.send_signal.side_effect = lambda sig, role=key: events.append(role)
        with patch.object(rec, "master_port", return_value=True), patch.object(rec, "local_master", return_value=self.master), \
                patch.object(rec, "inspect_stack", return_value=(self.run, processes)), \
                patch.object(rec, "base_workspace", return_value=base), patch.object(rec.rospy, "init_node"), \
                patch.object(rec.rospy, "signal_shutdown", side_effect=lambda reason: events.append("unregister")), \
                patch.object(rec, "grounded", return_value=nullcontext(guard)), \
                patch.object(rec, "launch_log", return_value=self.run), \
                patch.object(psutil.Process, "parent", return_value=processes["roscore"]), redirect_stdout(StringIO()):
            self.assertEqual(rec.recover(self.site, "uav1"), 0)
        self.assertEqual(events, ["mavros", "unregister", "roscore"])
        guard.assert_called_once_with()

    def test_clean_start_skips_cleanup_and_existing_master_uses_separate_check(self):
        with patch("dual_mission.deployment.master_port", side_effect=(False, True, True)), \
                patch("dual_mission.deployment.subprocess.run") as run:
            recover_before_start(self.site, "uav1")
            run.assert_not_called()
            run.return_value.returncode = 0
            recover_before_start(self.site, "uav1")
            run.assert_called_once_with([sys.executable, "scripts/physical.py", "--cleanup",
                                         "--expected-profile", "digest", self.site.folder])
            run.return_value.returncode = 1
            with self.assertRaisesRegex(RuntimeError, "--status"):
                recover_before_start(self.site, "uav1")
