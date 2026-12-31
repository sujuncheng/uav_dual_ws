import unittest
from rospy import Time

from dual_mission.barrier import Abort, Barrier
from dual_mission.msg import Progress
from dual_mission.plan import NAMES
from test_plan import plan


class TestBarrier(unittest.TestCase):
    def setUp(self):
        cfg, routes, landing = plan()
        self.b = Barrier(cfg, routes, "new", 1., 10., landing_radius=landing["max_radius_m"])
        self.b.step = self.b.steps.index("OUT_2")

    def report(self, n, t, ready=True):
        msg = Progress(vehicle=n, run_id="new", step=self.b.step, stage=self.b.stage,
                       ready=ready, pose_valid=True, goal_stamp=Time.from_sec(.9))
        if self.b.stage == "ACQUIRE_TARGET" and ready:
            msg.delivery_xy_m = self.b.routes[n].target[:2]
        if self.b.stage.startswith("SYNC_"):
            msg.arm_at = Time.from_sec(self.b.execute_at)
        msg.header.stamp = Time.from_sec(t)
        return msg

    def tick(self, t, flags=(True, True)):
        for n, value in zip(NAMES, flags):
            if value is not None:
                self.b.accept(n, self.report(n, t, value), t, t+9.)
        return self.b.update(t, t+9.)

    def test_early_pilot_waits_and_readiness_can_be_withdrawn(self):
        for i in range(8):
            self.tick(1.+i*.1, (True, False))
        self.assertEqual(self.b.stage, "OUT_2")
        self.tick(1.8)
        self.tick(1.9)
        self.tick(2., (False, True))
        for i in range(4):
            self.tick(2.1+i*.1)
        self.assertEqual(self.b.stage, "OUT_2")
        self.tick(2.5)
        self.assertEqual(self.b.stage, "OUT_3")
        self.assertFalse(self.b.reports)

    def test_replay_wrong_vehicle_and_wrong_session(self):
        b = self.b
        self.tick(1.1)
        for field, value in [("step", b.step-1), ("run_id", "old"), ("vehicle", "uav2")]:
            msg = self.report("uav1", 1.2)
            setattr(msg, field, value)
            self.assertFalse(b.accept("uav1", msg, 1.2, 10.2))
        self.assertFalse(b.accept("uav1", self.report("uav1", 1.1), 1.2, 10.2))
        self.assertFalse(b.accept("uav1", self.report("uav1", 1.5), 1.2, 10.2))
        with self.assertRaises(Abort):
            msg = self.report("uav1", 1.3)
            msg.stage = "BACK_2"
            b.accept("uav1", msg, 1.3, 10.3)

    def test_missing_heartbeat_never_reuses_old_arrival(self):
        self.tick(1.05)
        for i in range(1, 10):
            self.tick(1.05+i*.1, (True, None))
        self.assertEqual(self.b.stage, "OUT_2")
        with self.assertRaisesRegex(Abort, "heartbeat expired"):
            self.tick(2.7, (True, None))

    def test_goal_id_control_and_bad_pose(self):
        msg = self.report("uav1", 1.1)
        msg.goal_stamp = Time()
        with self.assertRaisesRegex(Abort, "goal stamp"):
            self.b.accept("uav1", msg, 1.1, 10.1)
        msg = self.report("uav1", 1.1)
        msg.pose_valid = False
        self.b.accept("uav1", msg, 1.1, 10.1)
        with self.assertRaisesRegex(Abort, "lost localization"):
            self.b.update(1.1, 10.1)

    def test_min_separation_live(self):
        msg = self.report("uav1", 1.15)
        msg.local_position.y = -2.0
        self.b.accept("uav1", msg, 1.15, 10.15)
        with self.assertRaisesRegex(Abort, "minimum"):
            self.tick(1.15, (None, True))

    def test_cannot_reuse_goal_or_swap_it_while_waiting(self):
        self.tick(1.1)
        msg = self.report("uav1", 1.2)
        msg.goal_stamp = Time.from_sec(1.)
        with self.assertRaisesRegex(Abort, "Changed goal"):
            self.b.accept("uav1", msg, 1.2, 10.2)
        for i in range(2, 6):
            self.tick(1.+i*.1)
        self.assertEqual(self.b.stage, "OUT_3")
        with self.assertRaisesRegex(Abort, "fresh goal stamp"):
            self.tick(1.6)

    def test_clock_guards(self):
        with self.assertRaisesRegex(Abort, "clock"):
            self.b.update(.99, 10.1)
        with self.assertRaisesRegex(Abort, "clock"):
            self.b.update(1., 12.1)

    def test_joint_target_fix_required_before_landing_and_release(self):
        b = self.b
        b.step = b.steps.index("ACQUIRE_TARGET")
        self.tick(1.1, (True, False))
        self.tick(1.4, (True, False))
        self.assertEqual(b.stage, "ACQUIRE_TARGET")
        self.tick(1.5)
        self.tick(1.7)
        self.assertEqual(b.stage, "LAND_TARGET")
        self.assertGreater(b._deadline(), b.cfg["landing_timeout_s"] + b.cfg["post_disarm_delay_s"])
        self.tick(1.8)
        self.tick(2., (False, True))
        self.tick(2.1)
        self.tick(2.4)
        self.assertEqual(b.stage, "LAND_TARGET")
        self.tick(2.7)
        self.assertEqual(b.stage, "RELEASE")

    def test_target_lock_must_include_valid_return_geometry(self):
        b = self.b
        b.step = b.steps.index("ACQUIRE_TARGET")
        for bad in ([], [2., float("nan")], [2.4, 3.4], [20., -6.]):
            m = self.report("uav2", 1.1)
            m.delivery_xy_m = bad
            b.accept("uav2", m, 1.1, 10.1)
            with self.assertRaisesRegex(Abort, "endpoint|delivery leg"):
                self.tick(1.1, (True, None))
            b.reports.clear()

    def test_release_wait_and_relaunch_delay(self):
        b = self.b
        b.step = b.steps.index("RELEASE")
        b.cfg["open_s"] = .5
        b.cfg["relaunch_delay_s"] = 3.0
        for i in range(6):
            self.tick(1.+i*.1, (True, False))
        self.assertIsNone(b.released)
        self.tick(1.6)
        self.assertEqual(b.released, 1.6)
        for i in range(1, 57):
            self.tick(1.6+i*.05)
            self.assertNotEqual(b.stage, "ARM_BACK")
        self.assertEqual(b.stage, "SYNC_BACK")
        offer = b.execute_at
        self.assertAlmostEqual(offer, 4.60)
        self.tick(4.45)
        self.assertEqual(b.stage, "ARM_BACK")
        self.assertEqual(offer, b.execute_at)

    def test_joint_schedule_missing_ack_never_commits(self):
        b = self.b
        b.step, b.execute_at = b.steps.index("SYNC_BACK"), 1.5
        for i in range(1, 8):
            self.tick(1.+i*.05, (True, None))
            self.assertEqual(b.stage, "SYNC_BACK")
        with self.assertRaisesRegex(Abort, "Missing joint"):
            self.tick(1.41, (True, None))

    def test_wrong_schedule_never_commits(self):
        b = self.b
        b.step, b.execute_at = b.steps.index("SYNC_OUT"), 1.45
        msg = self.report("uav2", 1.1)
        msg.arm_at = Time.from_sec(1.55)
        with self.assertRaisesRegex(Abort, "different arming time"):
            b.accept("uav2", msg, 1.1, 10.1)

    def test_joint_arm_rejects_late_sync_veto(self):
        b = self.b
        b.step = b.steps.index("SYNC_BACK")
        msg = self.report("uav2", 1.2)
        msg.error = "Ground status withdrawn"
        b.step += 1
        self.assertEqual(b.stage, "ARM_BACK")
        with self.assertRaisesRegex(Abort, "Ground status withdrawn"):
            b.accept("uav2", msg, 1.22, 10.22)

    def test_transition_veto_preserves_first_failure_instead_of_waiting_for_heartbeat(self):
        b = self.b
        msg = self.report("uav1", 1.1)
        msg.error = "Readiness withdrawn at OUT_2"
        b.step += 1
        with self.assertRaisesRegex(Abort, "uav1 OUT_2.*Readiness withdrawn"):
            b.accept("uav1", msg, 1.12, 10.12)
        self.assertFalse(b.accept("uav1", msg, 1.2+b.cfg["heartbeat_timeout_s"], 12.))
        msg.error = ""
        self.assertFalse(b.accept("uav1", msg, 1.12, 10.12))
        self.assertFalse(b.reports)

    def test_error_votes_veto_progress(self):
        self.b.step = self.b.steps.index("RELEASE")
        msg = self.report("uav2", 1.1)
        msg.error = "no ack"
        with self.assertRaisesRegex(Abort, "no ack"):
            self.b.accept("uav2", msg, 1.1, 10.1)
