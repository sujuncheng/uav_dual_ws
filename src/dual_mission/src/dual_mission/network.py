"""Register two existing ROS1 publishers on the peer master, never command interfaces."""
from contextlib import contextmanager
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
def share_publisher(site, pub):
    caller = rospy.get_name()
    source, dest, topic, message = EXPORTS[caller]
    uri = rospy.get_node_uri()
    if (urlsplit(uri).hostname != site.team[source]["ip"] or pub.resolved_name != topic
            or pub.data_class is not message or rosgraph.get_master_uri().rstrip("/") != site.master(source)):
        raise RuntimeError("Invalid cross-master publisher")
    remote = rosgraph.Master(caller, master_uri=site.master(dest))
    check_master(remote, site.master(dest))
    ensure_unused(remote, caller)
    if dict(remote.getSystemState()[0]).get(topic):
        raise RuntimeError("Competing publisher on "+topic)
    try:
        remote.registerPublisher(topic, message._type, uri)
        yield
    finally:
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
    def receive(packet):
        inbox.put((packet, rospy.get_time(), time.monotonic()))

    sub = rospy.Subscriber(inbound, remote_kind, receive, queue_size=2, tcp_nodelay=True)
    deadline = time.monotonic()+timeout
    count = dropped = consecutive = 0
    previous = last = done = None
    ages = []
    try:
        with share_publisher(site, pub):
            print("[check] 等待另一台机载电脑，联检期间不发送控制指令")
            while time.monotonic() < deadline and not rospy.is_shutdown():
                try:
                    while True:
                        packet, received, wall = inbox.get_nowait()
                        if (packet._connection_header.get("callerid") != peer or packet.stage != "CHECK"
                                or packet.step not in (0, 1)):
                            raise RuntimeError("Peer role or check mode mismatch")
                        stamp = packet.header.stamp
                        age = received-stamp.to_sec()
                        if (not stamp or age < -.05 or age > site.cfg["heartbeat_timeout_s"] or
                                (previous is not None and stamp < previous)):
                            raise RuntimeError("Peer clock or link invalid: age=%.3fs, previous=%s stamp=%s" %
                                               (age, previous, stamp))
                        if age > .20 or stamp == previous:
                            # A delayed/duplicate CHECK frame never counts or sets the session.
                            dropped += 1
                            consecutive += 1
                            if consecutive >= 3:
                                raise RuntimeError("Repeated stale or duplicate CHECK frames: age=%.3fs" % age)
                            continue
                        consecutive = 0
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
                                                        "uav2": packet.delivery_xy_m}, site.cfg["min_separation_m"])
                        ages.append(age)
                        previous, last = packet.header.stamp, wall
                        count += 1
                        if count >= 20:
                            msg.step = 1  # acknowledge reception, never a mission transition
                            if packet.step == 1 and done is None:
                                done = last+.5
                except Empty:
                    pass
                if last is not None and time.monotonic()-last > site.cfg["heartbeat_timeout_s"]:
                    raise RuntimeError("Lost peer during field check")
                if done is not None and time.monotonic() >= done and time.monotonic()-last <= .20:
                    print("[check] 双向通信通过，收取 %d 帧，时间戳差 %.1f .. %.1f ms，跳过 %d 帧" %
                          (count, min(ages)*1000, max(ages)*1000, dropped))
                    return token
                if not negotiate or token:
                    msg.header.stamp = rospy.Time.now()
                    pub.publish(msg)
                time.sleep(.05)
        raise RuntimeError("Dual field check timed out")
    finally:
        sub.unregister()
        pub.unregister()
