"""Register two existing ROS1 publishers on the peer master, never command interfaces."""
from collections import OrderedDict
from contextlib import contextmanager
from http.client import HTTPException
import os
from queue import Empty, SimpleQueue
import re
import secrets
import socket
import time
from urllib.parse import urlsplit

import rosgraph
import rospy

from .msg import Progress, Step
from .plan import check_delivery


def local_master(site, name):
    expected_ip = site.team[name]["ip"]
    if (rosgraph.get_master_uri().rstrip("/") != site.master(name)
            or os.environ.get("ROS_IP") != expected_ip or os.environ.get("ROS_HOSTNAME")
            or os.environ.get("ROS_NAMESPACE", "/") not in ("", "/", "/"+name)
            or os.environ.get("DUAL_SITL_RUN") or os.environ.get("DUAL_SIM_FAULT")):
        raise RuntimeError("Check ROS_IP, local ROS_MASTER_URI and clean physical environment on "+name)
    # Reject running a second aircraft persona from the first aircraft.
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind((expected_ip, 0))
    master = rosgraph.Master("/dual_preflight")
    check_master(master, site.master(name))
    return master


def check_master(master, uri):
    if (master.getUri().rstrip("/") != uri or
            (master.hasParam("/use_sim_time") and master.getParam("/use_sim_time") is not False)):
        raise RuntimeError("Expected an independent physical ROS master at "+uri)
    pubs = dict(master.getSystemState()[0])
    if pubs.get("/clock") or "/gazebo/model_states" in pubs:
        raise RuntimeError("Simulation clock or Gazebo detected")


def ensure_unused(master, caller):
    if any(caller in nodes for group in master.getSystemState() for _, nodes in group):
        raise RuntimeError("Node already registered on ROS master: "+caller)


# Fixed mapping. Publishers keep their normal ROS caller IDs and direct TCPROS connections.
EXPORTS = {
    "/leader": ("uav1", "uav2", "/dual/step", Step),
    "/uav2/pilot": ("uav2", "uav1", "/uav2/progress", Progress),
}


@contextmanager
def share_publisher(site, pub, checking=False):
    caller = rospy.get_name()
    source, dest, topic, message = EXPORTS[caller]
    uri = rospy.get_node_uri()
    if (urlsplit(uri).hostname != site.team[source]["ip"] or pub.resolved_name != topic
            or pub.data_class is not message or rosgraph.get_master_uri().rstrip("/") != site.master(source)):
        raise RuntimeError("Invalid cross-master publisher")
    remote = rosgraph.Master(caller, master_uri=site.master(dest))
    registered = False

    def register():
        nonlocal registered
        check_master(remote, site.master(dest))
        owners = dict(remote.getSystemState()[0]).get(topic)
        if owners:
            if registered and owners == [caller] and remote.lookupNode(caller) == uri:
                return
            raise RuntimeError("Competing publisher on "+topic)
        ensure_unused(remote, caller)
        remote.registerPublisher(topic, message._type, uri)
        registered = True

    try:
        if not checking:
            register()
        yield register
    finally:
        if registered:
            try:
                remote.unregisterPublisher(topic, uri)
            except Exception as exc:
                rospy.logwarn("Check stale publisher %s at %s: %s", topic, site.master(dest), exc)


def check_pair(site, timeout=45., negotiate=False):
    """Exercise both real TCPROS paths with a non-flight ID and no pilot or control I/O."""
    caller = rospy.get_name()
    peer = "/uav2/pilot" if caller == "/leader" else "/leader"
    _, _, outbound, kind = EXPORTS[caller]
    _, _, inbound, remote_kind = EXPORTS[peer]
    # A diagnostic cannot complete a flight handshake, even with an identical profile.
    prefix = "check:"+site.digest+(":flight:" if negotiate else "")
    token = secrets.token_hex(12) if negotiate and caller == "/leader" else ""
    msg = kind(run_id=prefix+token, stage="CHECK")
    if caller == "/uav2/pilot":
        msg.vehicle = "uav2"
        msg.delivery_xy_m = site.routes["uav2"].outbound[-1][:2]
    pub = rospy.Publisher(outbound, kind, queue_size=1, tcp_nodelay=True)
    inbox = SimpleQueue()
    received_field, sent_field = (("leader_stamp", "uav2_stamp") if caller == "/leader"
                                  else ("uav2_stamp", "leader_stamp"))
    sent = OrderedDict()

    def receive(packet):
        inbox.put((packet, time.monotonic()))

    sub = rospy.Subscriber(inbound, remote_kind, receive, queue_size=2, tcp_nodelay=True)
    deadline = time.monotonic()+timeout
    count = 0
    previous = last = confirmed = None
    timeout_s = site.cfg["heartbeat_timeout_s"]
    try:
        # A peer may still be replacing the previous deployment's Master.
        # Only CHECK may restore a lost registration, never an active flight.
        next_registration = 0.
        with share_publisher(site, pub, checking=True) as register:
            print("[check] 等待另一台机载电脑，联检期间不发送控制指令")
            while time.monotonic() < deadline and not rospy.is_shutdown():
                current = time.monotonic()
                if current >= next_registration and (last is None or current-last > 1.):
                    next_registration = current+1.
                    try:
                        register()
                    except (OSError, HTTPException):
                        time.sleep(.1)
                        continue
                try:
                    while True:
                        packet, wall = inbox.get_nowait()
                        if (packet._connection_header.get("callerid") != peer or packet.stage != "CHECK"
                                or packet.step not in (0, 1)):
                            raise RuntimeError("Peer role or check mode mismatch")
                        stamp = packet.header.stamp
                        if not stamp or (previous is not None and stamp <= previous):
                            continue
                        if negotiate and not token:
                            if not re.fullmatch(re.escape(prefix)+r"[0-9a-f]{24}", packet.run_id):
                                raise RuntimeError("对机未进入同一任务，检查启动方式和两机配置")
                            token = packet.run_id[len(prefix):]
                            msg.run_id = prefix+token
                        if packet.run_id != msg.run_id:
                            raise RuntimeError("对机配置、检查模式或批次不一致")
                        if caller == "/leader":
                            if packet.vehicle != "uav2":
                                raise RuntimeError("Wrong aircraft in peer check")
                            check_delivery(site.routes, {"uav1": site.routes["uav1"].outbound[-1][:2],
                                                        "uav2": packet.delivery_xy_m}, site.cfg["min_separation_m"],
                                           visual_radius=None if site.cfg["vision_enabled"] else 0.)
                        previous = stamp
                        setattr(msg, sent_field, stamp)
                        # Only an echo of our own recent probe proves a round trip.
                        # A delayed/duplicate packet is harmless. No synchronized clocks.
                        outgoing = sent.pop(getattr(packet, received_field).to_nsec(), None)
                        if outgoing is None or not 0. <= wall-outgoing <= timeout_s:
                            continue
                        last = wall
                        count += 1
                        msg.step = 1
                        if not packet.step:
                            confirmed = None
                        elif confirmed is None:
                            confirmed = wall
                except Empty:
                    pass
                current = time.monotonic()
                if last is not None and current-last > timeout_s:
                    # The other aircraft may still be starting. Keep negotiating
                    # within the existing startup deadline instead of exiting.
                    last = confirmed = None
                    msg.step = 0
                if confirmed is not None and current-confirmed >= .5 and last-confirmed >= .20:
                    print("[check] 双向通信通过，本机收到 %d 次往返回执" % count)
                    return token
                if not negotiate or token:
                    msg.header.stamp = rospy.Time.now()
                    sent[msg.header.stamp.to_nsec()] = current
                    if len(sent) > 128:
                        sent.popitem(last=False)
                    pub.publish(msg)
                time.sleep(.05)
        raise RuntimeError("双机联检超时，未收到本轮持续双向回执。检查对机启动状态、版本和网络")
    finally:
        sub.unregister()
        pub.unregister()
