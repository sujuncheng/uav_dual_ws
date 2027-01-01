"""Use real Step/Progress messages with independent clocks, no ROS master or flight nodes."""
import unittest
from unittest.mock import patch

from rospy import Time

from dual_mission.barrier import Abort, Barrier
from dual_mission.channel import Channel, order_window
from dual_mission.msg import Progress, Step
from dual_mission.plan import Route
from precision_mission.link import StopMission


class TestPeerTiming(unittest.TestCase):
    def setUp(self):
        self.cfg = dict(heartbeat_timeout_s=1.5, startup_timeout_s=45., min_separation_m=1.,
                        waypoint_timeout_s=20., hold_s=.35, relaunch_delay_s=5., return_after_delivery=True)
        self.routes = {name: Route((0., y), (2., 0., 1.3, 0.),
                                   [(0., 0., 1.3, 0.), (2., 0., 1.3, 0.)],
                                   {"environment": "physical"})
                       for name, y in (("uav1", 1.2), ("uav2", -1.2))}

    def gate(self, stage):
        gate = Barrier(self.cfg, self.routes, "test", 100., 50.)
        gate.step = gate.steps.index(stage)
        return gate

    def progress(self, gate, now, skew, delay=.03):
        report = Progress(vehicle="uav2", run_id="test", step=gate.step, stage=gate.stage, ready=True,
                          pose_valid=True, goal_stamp=Time.from_sec(now+skew-.1))
        report.header.stamp = Time.from_sec(now+skew)
        report.leader_stamp = Time.from_sec(now-delay)
        return report

    def test_early_and_late_pilot_goals_use_their_own_clock(self):
        for skew in (-3., -.060, .06, 7.):
            gate = self.gate("OUT_1")
            for i in range(18):
                t = 100.+.025*i
                local = self.progress(gate, t, 0.)
                local.vehicle = "uav1"
                remote = self.progress(gate, t, skew)
                local.goal_stamp = Time.from_sec(99.5)
                remote.goal_stamp = Time.from_sec(99.5+skew)
                self.assertTrue(gate.accept("uav1", local, t, t-50.))
                self.assertTrue(gate.accept("uav2", remote, t, t-50.))
                gate.update(t, t-50.)
                if gate.stage == "OUT_2":
                    break
            self.assertEqual(gate.stage, "OUT_2")
            self.assertEqual(gate.uav2_stamp, remote.header.stamp)

    def test_duplicates_and_stale_echo_cannot_replace_readiness(self):
        gate = self.gate("OUT_1")
        report = self.progress(gate, 100., .06)
        self.assertTrue(gate.accept("uav2", report, 100., 50.))
        self.assertFalse(gate.accept("uav2", report, 100.02, 50.02))
        stale = self.progress(gate, 101., .06, delay=1.6)
        self.assertFalse(gate.accept("uav2", stale, 101., 51.))
        with self.assertRaisesRegex(Abort, "heartbeat|did not enter"):
            gate.update(101.6, 51.6)

    def test_sync_echo_survives_transition_without_carrying_old_readiness(self):
        gate = self.gate("SYNC_BACK")
        gate.execute_at = 100.45
        msg = self.progress(gate, 100.2, .06)
        msg.arm_at = Time.from_sec(gate.execute_at)
        self.assertTrue(gate.accept("uav2", msg, 100.2, 50.2))
        gate.step += 1
        gate.reports.clear()
        msg.header.stamp = Time.from_sec(100.46)
        msg.leader_stamp = Time.from_sec(100.38)
        self.assertFalse(gate.accept("uav2", msg, 100.4, 50.4))
        self.assertEqual(gate.uav2_stamp, msg.header.stamp)
        self.assertFalse(gate.reports)
        msg.header.stamp = Time.from_sec(100.47)
        msg.error = "ground lost"
        with self.assertRaisesRegex(Abort, "ground lost"):
            gate.accept("uav2", msg, 100.41, 50.41)

    @patch("dual_mission.channel.rospy.Subscriber")
    @patch("dual_mission.channel.rospy.Publisher")
    def test_bootstrap_echo_uses_the_leader_stamp_and_requires_a_return(self, _pub, _sub):
        for skew in (-2.3, -.06, .06, 6.):
            pilot = Channel("uav2", "test", self.routes["uav2"], self.cfg, "none")
            msg = Step(run_id="test", step=0, stage="PREPARE")
            msg._connection_header = {"callerid": "/leader"}
            msg.header.stamp = Time.from_sec(100.)
            with patch("dual_mission.channel.now", return_value=100.+skew), \
                    patch("dual_mission.channel.rospy.Time.now", return_value=Time.from_sec(100.+skew)):
                pilot.receive(msg)
                pilot.guard()
                out = pilot.reports.publish.call_args.args[0]
                self.assertEqual(out.leader_stamp, msg.header.stamp)
                self.assertEqual(out.header.stamp, Time.from_sec(100.+skew))
                pilot.step = 1
                msg.step, msg.stage = 1, "MANUAL_OUT"
                msg.uav2_stamp = out.header.stamp
                pilot.guard()
                msg.uav2_stamp = Time.from_sec(98.+skew)
                with self.assertRaisesRegex(StopMission, "heartbeat"):
                    pilot.guard()

    @patch("dual_mission.channel.rospy.Subscriber")
    @patch("dual_mission.channel.rospy.Publisher")
    def test_actual_barrier_and_channel_exchange_until_return_release(self, _pub, _sub):
        for skew in (-3., -.06, .06, 2.):
            gate = self.gate("OFFBOARD_BACK")
            gate.released = 94.
            pilot = Channel("uav2", "test", self.routes["uav2"], self.cfg, "none")
            pilot.step = gate.step
            clock = 100.
            next_step = 100.025

            def publish(report):
                report.pose_valid = True
                gate.accept("uav2", report, clock, clock-50.)

            def announce():
                msg = Step(run_id="test", stage=gate.stage, step=gate.step, execute_at=Time.from_sec(gate.execute_at),
                           uav2_stamp=gate.uav2_stamp or Time.from_sec(clock+skew-.02))
                msg.header.stamp = Time.from_sec(clock)
                msg._connection_header = {"callerid": "/leader"}
                pilot.receive(msg)

            def tick(dt):
                nonlocal clock, next_step
                clock += dt
                self.assertLess(clock, 102., "Return handshake failed to progress")
                if clock < next_step:
                    return
                next_step += .025
                local = self.progress(gate, clock, 0.)
                local.vehicle = "uav1"
                local.arm_at = Time.from_sec(gate.execute_at)
                local.ready = gate.stage != "ARM_BACK"
                gate.accept("uav1", local, clock, clock-50.)
                gate.update(clock, clock-50.)
                announce()

            pilot.reports.publish.side_effect = publish
            with patch("dual_mission.channel.time.monotonic", side_effect=lambda: clock-50.), \
                    patch("dual_mission.channel.time.sleep", side_effect=tick), \
                    patch("dual_mission.channel.now", side_effect=lambda: clock+skew), \
                    patch("dual_mission.channel.rospy.Time.now", side_effect=lambda: Time.from_sec(clock+skew)):
                announce()
                pilot.wait("OFFBOARD_BACK", lambda: True)
                self.assertEqual(pilot.stage, "SYNC_BACK")
                self.assertAlmostEqual(pilot.scheduled.to_sec(), gate.execute_at)
                self.assertLess(clock, gate.execute_at-.1)
                pilot.wait("SYNC_BACK", lambda: True)
                self.assertEqual(pilot.stage, "ARM_BACK")
                self.assertGreaterEqual(clock, gate.execute_at)
                early, late, _ = order_window(pilot.guard(), clock+skew, True)
                self.assertTrue(0. <= early <= late <= .1)

    def test_remote_arm_window_uses_leader_release_and_local_round_trip(self):
        for skew in (-5., -.060, .060, 3.):
            t = 100.+skew
            msg = Step(stage="ARM_BACK", execute_at=Time.from_sec(100.))
            msg.uav2_stamp = Time.from_sec(t-.023)
            msg.header.stamp = Time.from_sec(99.99)
            self.assertLess(order_window(msg, t, True)[0], 0.)
            msg.header.stamp = Time.from_sec(100.012)
            early, late, age = order_window(msg, t, True)
            self.assertAlmostEqual(early, .012)
            self.assertAlmostEqual(late, .035)
            self.assertAlmostEqual(age, .023)
            self.assertGreater(order_window(msg, t+.09, True)[1], .10)
