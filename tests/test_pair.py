"""Exercise the read-only CHECK handshake without any ROS connections."""
from contextlib import nullcontext, redirect_stdout
from io import StringIO
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from rospy import Time

from dual_mission.network import check_pair


class TestPairTiming(unittest.TestCase):
    def handshake(self, arrivals, *, timeout=4.):
        site = SimpleNamespace(digest="test", routes={"uav2": SimpleNamespace(outbound=[(2., .5)])},
                               cfg=dict(heartbeat_timeout_s=1.5))
        clock, pub = 10., Mock()
        self.sent = []
        self.output = StringIO()
        pub.publish.side_effect = lambda msg: self.sent.append((msg.step, msg.run_id))

        def tick(dt):
            nonlocal clock
            clock += dt
            i = len(self.sent)
            key = arrivals.get(round((clock-10.)/.05), .01)
            if key is None:
                return
            age, run_id = (key, "check:test:flight:"+"a"*24) if isinstance(key, float) else key
            packet = SimpleNamespace(_connection_header={"callerid": "/leader"}, stage="CHECK",
                                     step=int(i >= 19), run_id=run_id,
                                     header=SimpleNamespace(stamp=Time.from_sec(clock-age)))
            callback = subscribe.call_args.args[2]
            callback(packet)

        with patch("dual_mission.network.share_publisher", return_value=nullcontext()), \
                patch("dual_mission.network.rospy.get_name", return_value="/uav2/pilot"), \
                patch("dual_mission.network.rospy.get_time", side_effect=lambda: clock), \
                patch("dual_mission.network.rospy.Time.now", side_effect=lambda: Time.from_sec(clock)), \
                patch("dual_mission.network.rospy.Subscriber") as subscribe, \
                patch("dual_mission.network.rospy.Publisher", return_value=pub), \
                patch("dual_mission.network.time.monotonic", side_effect=lambda: clock), \
                patch("dual_mission.network.time.sleep", side_effect=tick), redirect_stdout(self.output):
            return check_pair(site, timeout, negotiate=True)

    def test_delayed_old_probe_cannot_select_session_or_count_toward_twenty(self):
        self.assertEqual(self.handshake({1: (.24, "check:test:flight:"+"b"*24)}), "a"*24)
        self.assertTrue(all(run.endswith("a"*24) for _, run in self.sent))
        self.assertTrue(all(step == 0 for step, _ in self.sent[:19]))
        self.assertEqual(self.sent[19][0], 1)
        self.assertIn("跳过 1 帧", self.output.getvalue())

    def test_one_late_frame_and_one_duplicate_need_fresh_replacements(self):
        # The original stamp is repeated once, then a >200 ms packet follows a gap.
        self.handshake({2: .06, 4: None, 5: None, 6: None, 7: None, 8: .21})
        self.assertIn("跳过 2 帧", self.output.getvalue())
        self.assertEqual(next(i for i, (step, _) in enumerate(self.sent) if step), 25)

    def test_repeated_delay_clock_reversal_future_and_different_session_fail(self):
        for samples, message in (({1: .22, 2: .25, 3: .23}, "Repeated"),
                                 ({2: .08}, "clock"), ({1: -.06}, "clock"),
                                 ({2: (.02, "check:test:flight:"+"b"*24)}, "批次"),
                                 ({1: 1.51}, "link")):
            with self.subTest(samples=samples), self.assertRaisesRegex(RuntimeError, message):
                self.handshake(samples)

    def test_peer_disappearing_after_first_ack_cannot_complete_check(self):
        with self.assertRaisesRegex(RuntimeError, "Lost peer"):
            self.handshake({i: None for i in range(21, 85)})
