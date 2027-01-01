from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from mavros_msgs.msg import State, ExtendedState, SysStatus
from rospy import Time
from precision_mission.link import StopMission

from dual_mission.aircraft import Aircraft, DeliveryFix, samples_after_lock
from dual_mission.channel import Channel
from dual_mission.msg import Step


class TestGround(unittest.TestCase):
    @patch("dual_mission.aircraft.now", return_value=41.)
    def test_joint_arm_requires_new_px4_health_on_each_leg(self, _now):
        io = Aircraft.__new__(Aircraft)
        io.ctrl, io.sync, io.ground_check = Mock(), Mock(), Mock()
        io.sync.name, io.sync.fault = "uav2", "none"
        io.connected = Mock(return_value=True)
        io.fcu_state = Mock(return_value=State(connected=True, mode="OFFBOARD"))
        io.offboard_at = 40.7
        battery, prearm = 1 << 25, 1 << 28
        status = SysStatus(sensors_present=battery, sensors_enabled=battery,
                           sensors_health=battery | prearm)
        io.get = Mock(return_value=status)
        for stamp in (40., 40.7, 41.09):
            status.header.stamp = Time.from_sec(stamp)
            self.assertFalse(io.can_arm(True))
        status.header.stamp = Time.from_sec(40.9)
        self.assertTrue(io.can_arm(True))
        io.get.assert_called_with("system_status", .65)
        io.get.return_value = None
        self.assertFalse(io.can_arm(True))
        io.get.return_value = status
        io.fcu_state.return_value.mode = "AUTO.LOITER"
        self.assertFalse(io.can_arm(True))
        io.fcu_state.return_value.mode = "OFFBOARD"
        status.sensors_health = battery
        self.assertFalse(io.can_arm(False))
        status.sensors_health |= prearm
        self.assertTrue(io.can_arm(False))
        for key in ("sensors_present", "sensors_enabled", "sensors_health"):
            old = getattr(status, key)
            setattr(status, key, old & ~battery)
            with self.assertRaisesRegex(StopMission, "battery unhealthy"):
                io.can_arm(True)
            setattr(status, key, old)
        io.sync.fault, io.sync.stage = "no_health", "OFFBOARD_BACK"
        with self.assertRaisesRegex(StopMission, "battery unhealthy"):
            io.can_arm(True)
        self.assertEqual(status.sensors_health, battery | prearm)

    def test_require_post_disarm_samples_in_ros_time(self):
        locked_at = 46.5
        ext = ExtendedState(landed_state=1)
        point = SimpleNamespace(stamp=46.51)
        ext.header.stamp = Time.from_sec(46.49)
        self.assertFalse(samples_after_lock(point, ext, locked_at))
        ext.header.stamp = Time.from_sec(46.5)
        self.assertTrue(samples_after_lock(point, ext, locked_at))
        point.stamp = 46.499
        self.assertFalse(samples_after_lock(point, ext, locked_at))

    def test_rearm_or_loss_of_ground_is_latched(self):
        for key, msg in (("fcu", State(connected=True, armed=True)),
                         ("fcu", State(connected=False, armed=False)),
                         ("extended", ExtendedState(landed_state=2))):
            io = Aircraft.__new__(Aircraft)
            io.data, io.ground_fault, io.monitor_ground, io.sync = {}, None, True, Mock()
            io.save(key, msg)
            io.save("extended", ExtendedState(landed_state=1))
            io.save("fcu", State(connected=True, armed=False))
            with self.assertRaisesRegex(StopMission, "Unexpected rearm|Ground status"):
                io.ground_check(True)

    def test_ground_delivery_requires_rotated_outlet_and_no_motion(self):
        io = Aircraft.__new__(Aircraft)
        io.sync, io.ground_fault = Mock(), None
        io.cfg, io.route = {"ground_xy_m": .05}, SimpleNamespace(target=(1.80, 1., 1.2, 0))
        io.delivery_fix = None
        io.servo = {"position_flu_m": [.11, .04, -.09]}
        io.fcu_state = Mock(return_value=State(connected=True, armed=False))
        io.on_ground = Mock(return_value=True)
        pose = SimpleNamespace(xyz=np.array([2.04, .89, .02]),
                               rotation=np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]]))
        io.telemetry = Mock(return_value=(pose, .0))
        with self.assertRaisesRegex(StopMission, "Missing delivery fix"):
            io.ground_check(True)
        io.delivery_fix = DeliveryFix((2., 1.), (2.04, .89, 1.2, 0.))
        self.assertTrue(io.ground_check(True))
        io.telemetry.return_value = pose, .3
        with self.assertRaisesRegex(StopMission, "motion"):
            io.ground_check(True)
        io.telemetry.return_value = pose, .0
        pose.xyz[2] = .8
        with self.assertRaisesRegex(StopMission, "height"):
            io.ground_check(True)
        pose.xyz[:] = [2., 1., .02]
        with self.assertRaisesRegex(StopMission, "Outlet"):
            io.ground_check(True)
        io.cfg["vision_enabled"] = False
        self.assertTrue(io.ground_check(True))
        pose.xyz[0] += .1
        with self.assertRaisesRegex(StopMission, "Airframe"):
            io.ground_check(True)

    def test_unarmed_airborne_and_landed_armed_rejected(self):
        for armed, on_ground in ((True, True), (False, False)):
            io = Aircraft.__new__(Aircraft)
            io.sync, io.ground_fault = Mock(), None
            io.telemetry = Mock(return_value=(None, 0.))
            io.on_ground = Mock(return_value=on_ground)
            io.fcu_state = Mock(return_value=State(connected=True, armed=armed))
            with self.assertRaisesRegex(StopMission, "Not confirmed"):
                io.ground_check(True)


class TestOrders(unittest.TestCase):
    @patch("dual_mission.channel.now", return_value=10.)
    @patch("dual_mission.channel.time.monotonic", return_value=11.)
    def test_leader_stale_skipped_abort(self, _clock, _now):
        sync = Channel.__new__(Channel)
        sync.timeout = 1.5
        sync.steps = ["PREPARE", "OFFBOARD_OUT", "ARM_OUT"]
        sync.step, sync.waiting = 0, True
        command = Step(step=0, stage="PREPARE")
        command.header.stamp = Time.from_sec(10.)
        sync.inbox = (9., command)
        with self.assertRaisesRegex(StopMission, "heartbeat"):
            sync.guard()
        sync.inbox = (10.95, command)
        command.step, command.stage = 2, "ARM_OUT"
        with self.assertRaisesRegex(StopMission, "Unexpected"):
            sync.guard()
        command.abort_reason = "peer missing"
        with self.assertRaisesRegex(StopMission, "peer missing"):
            sync.guard()

    @patch("dual_mission.channel.now", return_value=10.)
    @patch("dual_mission.channel.time.monotonic", return_value=11.)
    def test_commit_cannot_replace_offered_time(self, _clock, _now):
        sync = Channel.__new__(Channel)
        sync.steps, sync.step, sync.waiting = ["SYNC_OUT", "ARM_OUT"], 0, True
        sync.timeout, sync.scheduled = 1.5, Time.from_sec(10.14)
        msg = Step(step=1, stage="ARM_OUT", execute_at=Time.from_sec(10.24))
        msg.header.stamp = Time.from_sec(10.)
        sync.inbox = (11., msg)
        with self.assertRaisesRegex(StopMission, "arming time"):
            sync.guard()
        msg.execute_at = sync.scheduled
        self.assertIs(sync.guard(), msg)

    @patch("dual_mission.channel.now", return_value=10.)
    @patch("dual_mission.channel.time.sleep")
    def test_arrival_withdrawn_at_transition(self, _sleep, _now):
        sync = Channel.__new__(Channel)
        sync.steps, sync.step = ["OUT_2", "OUT_3"], 0
        sync.guard = Mock(side_effect=[Step(step=0, stage="OUT_2"),
                                      Step(step=1, stage="OUT_3", execute_at=Time.from_sec(10.))])
        sync.publish = Mock()
        with self.assertRaisesRegex(StopMission, "withdrawn"):
            sync.wait("OUT_2", Mock(side_effect=[True, False]))
        self.assertEqual(sync.step, 0)
        sync.publish.assert_called_with(False)

    @patch("dual_mission.channel.now", return_value=10.)
    @patch("dual_mission.channel.time.sleep")
    def test_late_commit_cannot_unlock(self, _sleep, _now):
        sync = Channel.__new__(Channel)
        sync.steps, sync.step = ["SYNC_BACK", "ARM_BACK"], 0
        old = Step(step=1, stage="ARM_BACK", execute_at=Time.from_sec(9.8))
        old.header.stamp = Time.from_sec(10.)
        sync.guard = Mock(side_effect=[Step(step=0, stage="SYNC_BACK"), old])
        sync.publish = Mock()
        with self.assertRaisesRegex(StopMission, "Missed"):
            sync.wait("SYNC_BACK", lambda: True)
        self.assertEqual(sync.step, 0)

    def test_wrong_sender_or_other_run_ignored(self):
        sync = Channel.__new__(Channel)
        sync.run_id, sync.inbox = "flight42", None
        msg = Step(run_id="flight41", step=1)
        msg._connection_header = {"callerid": "/leader"}
        sync.receive(msg)
        self.assertIsNone(sync.inbox)
        msg.run_id = "flight42"
        msg._connection_header["callerid"] = "/old_node"
        sync.receive(msg)
        self.assertIsNone(sync.inbox)
        msg._connection_header["callerid"] = "/leader"
        sync.receive(msg)
        self.assertEqual(sync.inbox[1], msg)
