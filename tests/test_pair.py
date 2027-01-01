"""Exercise the read-only CHECK handshake without any ROS connections."""
from contextlib import nullcontext, redirect_stdout
from concurrent.futures import ThreadPoolExecutor
from io import BytesIO, StringIO
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from rospy import Time

from dual_mission.msg import Step
from dual_mission.network import check_pair, share_publisher
from dual_mission.plan import Route


class TestPairTiming(unittest.TestCase):
    def handshake(self, arrivals, *, timeout=4., skew=.01, echo=True, leader=False, register=None):
        route = SimpleNamespace(outbound=[(2., .5)])
        site = SimpleNamespace(digest="test", routes={"uav1": route, "uav2": route},
                               cfg=dict(heartbeat_timeout_s=1.5, min_separation_m=1.0, vision_enabled=True))
        clock, pub = 10., Mock()
        self.sent = []
        self.output = StringIO()
        pub.publish.side_effect = lambda msg: self.sent.append((msg.step, msg.run_id, msg.header.stamp))

        def tick(dt):
            nonlocal clock
            clock += dt
            i = len(self.sent)
            key = arrivals.get(round((clock-10.)/.05), skew)
            if key is None:
                return
            age, run_id = (key, "check:test:flight:"+"a"*24) if isinstance(key, float) else key
            returned = self.sent[0 if echo == "frozen" else -1][2] if i and echo else Time()
            packet = SimpleNamespace(_connection_header={"callerid": "/uav2/pilot" if leader else "/leader"},
                                     vehicle="uav2", delivery_xy_m=(2., .5), stage="CHECK",
                                     leader_stamp=returned, uav2_stamp=returned, step=int(i >= 3),
                                     run_id=run_id, header=SimpleNamespace(stamp=Time.from_sec(clock-age)))
            callback = subscribe.call_args.args[2]
            callback(packet)

        with patch("dual_mission.network.share_publisher", return_value=nullcontext(register or Mock())), \
                patch("dual_mission.network.rospy.get_name", return_value="/leader" if leader else "/uav2/pilot"), \
                patch("dual_mission.network.secrets.token_hex", return_value="a"*24), \
                patch("dual_mission.network.check_delivery"), \
                patch("dual_mission.network.rospy.get_time", side_effect=lambda: clock), \
                patch("dual_mission.network.rospy.Time.now", side_effect=lambda: Time.from_sec(clock)), \
                patch("dual_mission.network.rospy.Subscriber") as subscribe, \
                patch("dual_mission.network.rospy.Publisher", return_value=pub), \
                patch("dual_mission.network.time.monotonic", side_effect=lambda: clock), \
                patch("dual_mission.network.time.sleep", side_effect=tick), redirect_stdout(self.output):
            return check_pair(site, timeout, negotiate=True)

    def test_both_endpoints_exchange_serialized_ros_messages_with_offset_clocks(self):
        # Each end runs the production handshake. The transport is an in-memory
        # byte stream, so reusing a mutable ROS message cannot fake an echo.
        context = threading.local()
        inboxes = {}
        routes = {name: Route((0., y), (2., 0., 1.3, 0.), [(0., 0., 1.3, 0.), (2., 0., 1.3, 0.)],
                              {"environment": "physical"}) for name, y in (("uav1", 1.2), ("uav2", -1.2))}
        site = SimpleNamespace(digest="test", routes=routes,
                               cfg=dict(heartbeat_timeout_s=1.5, min_separation_m=1., vision_enabled=False))

        def run(caller, negotiate):
            context.caller = caller
            context.skew = -.06 if caller == "/leader" else 0.
            return check_pair(site, timeout=3., negotiate=negotiate)

        def subscriber(topic, kind, cb, **kwargs):
            inboxes[topic] = cb
            return Mock()

        def publisher(topic, kind, **kwargs):
            def publish(msg):
                cb = inboxes.get(topic)
                if cb:
                    data = BytesIO()
                    msg.serialize(data)
                    packet = kind().deserialize(data.getvalue())
                    packet._connection_header = {"callerid": context.caller}
                    cb(packet)
            return SimpleNamespace(publish=publish, unregister=lambda: None)

        with patch("dual_mission.network.rospy") as ros, \
                patch("dual_mission.network.share_publisher", side_effect=lambda *a, **k: nullcontext(Mock())), \
                ThreadPoolExecutor(2) as pool, redirect_stdout(StringIO()):
            ros.Subscriber.side_effect, ros.Publisher.side_effect = subscriber, publisher
            ros.get_name.side_effect = lambda: context.caller
            ros.Time.now.side_effect = lambda: Time.from_sec(time.time()+context.skew)
            ros.is_shutdown.return_value = False
            for negotiate in (False, True):
                inboxes.clear()
                a, b = [pool.submit(run, role, negotiate) for role in ("/leader", "/uav2/pilot")]
                token = a.result(timeout=5.)
                self.assertEqual(token, b.result(timeout=5.))
                self.assertEqual(len(token), 24 if negotiate else 0)

    def test_both_roles_ignore_absolute_clock_skew_and_keep_session(self):
        for leader in (True, False):
            for skew in (-.060, .060, -2.4, 1.8):
                with self.subTest(leader=leader, skew=skew):
                    self.assertEqual(self.handshake({}, skew=skew, leader=leader), "a"*24)
                    self.assertIn("双向通信通过", self.output.getvalue())
                    self.assertTrue(all(run.endswith("a"*24) for _, run, _ in self.sent))

    def test_repeated_or_reordered_probe_never_aborts_or_confirms(self):
        self.handshake({2: .06, 3: .17, 4: .22, 5: .27, 6: .32})
        self.assertTrue(all(step == 0 for step, _, _ in self.sent[:6]))
        self.assertIn("双向通信通过", self.output.getvalue())

    def test_gap_longer_than_heartbeat_can_recover_while_on_ground(self):
        self.handshake({i: None for i in range(5, 44)})
        self.assertIn("双向通信通过", self.output.getvalue())

    def test_retry_check_after_peer_replaces_master(self):
        register = Mock(side_effect=[ConnectionRefusedError(), None, None])
        self.handshake({i: None for i in range(1, 24)}, register=register)
        self.assertEqual(register.call_count, 2)
        self.assertIn("双向通信通过", self.output.getvalue())

    def test_only_republish_if_our_own_registration_disappeared(self):
        master = Mock()
        site = SimpleNamespace(team={"uav1": {"ip": "192.0.2.11"}},
                               master=lambda name: "http://"+name+":11311")
        uri = "http://192.0.2.11:32100/"
        pub = SimpleNamespace(resolved_name="/dual/step", data_class=Step)
        owners = []
        master.getSystemState.return_value = ([("/dual/step", owners)], [], [])
        master.lookupNode.return_value = uri
        with patch("dual_mission.network.rospy.get_name", return_value="/leader"), \
                patch("dual_mission.network.rospy.get_node_uri", return_value=uri), \
                patch("dual_mission.network.rosgraph.get_master_uri", return_value=site.master("uav1")), \
                patch("dual_mission.network.rosgraph.Master", return_value=master), \
                patch("dual_mission.network.check_master"), share_publisher(site, pub, checking=True) as register:
            register()
            owners.append("/leader")
            register()
            self.assertEqual(master.registerPublisher.call_count, 1)
            owners.clear()
            register()
            owners.append("/leader")
            master.lookupNode.return_value = "http://192.0.2.11:22222/"
            with self.assertRaisesRegex(RuntimeError, "Competing"):
                register()
            self.assertEqual(master.registerPublisher.call_count, 2)
        master.unregisterPublisher.assert_called_once_with("/dual/step", uri)

    def test_unrelated_session_is_not_an_ack(self):
        with self.assertRaisesRegex(RuntimeError, "批次"):
            self.handshake({2: (.02, "check:test:flight:"+"b"*24)})

    def test_one_way_or_disconnected_peer_cannot_complete_check(self):
        with self.assertRaisesRegex(RuntimeError, "联检超时"):
            self.handshake({}, echo=False)
        with self.assertRaisesRegex(RuntimeError, "联检超时"):
            self.handshake({}, echo="frozen")
        with self.assertRaisesRegex(RuntimeError, "联检超时"):
            self.handshake({i: None for i in range(5, 85)})
