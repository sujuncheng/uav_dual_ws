"""Reclaim only a previous managed deployment after fresh, local ground evidence."""
from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
import signal
import threading
import time
from urllib.parse import urlsplit
from xmlrpc.client import Error as RpcError, ServerProxy, Transport

try:
    import psutil
except ImportError as exc:
    raise RuntimeError("检查上轮进程需要 python3-psutil，请安装该软件包后重试") from exc
import rospy

from .deployment import base_workspace, deployment_lock, master_port
from .network import local_master
from .preflight import check_fcu, idle_channels


# The command-line patterns and the per-launch log descriptors are also present
# on older deployments which exited without writing any PID file.
LAUNCHERS = {
    "peripherals": ("precision_bringup", "peripherals.launch"),
    "controller": ("uav_ctrl", "ctrl.launch"),
    "lio": ("uav_bringup", "localization.launch"),
    "livox": ("livox_ros_driver2",),
    "mavros": ("uav_bringup", "communication.launch"),
}
NODES = {
    "mavros": ("/mavros",),
    "controller": ("/uav_ctrl_node",),
    "peripherals": ("/uav_cam_node", "/uav_servo_serial", "/precision_vision"),
    "lio": ("/laserMapping", "/px4_realsense_bridge_node"),
    "livox": ("/livox_lidar_publisher2",),
}
COMMANDS = ("/uav_ctrl/cmd_pose", "/uav_ctrl/cmd_pose_ref", "/uav_ctrl/cmd_touchdown", "/uav_ctrl/goal_heartbeat",
            "/uav_ctrl/cmd_vel", "/uav_servo/command", "/precision/enable_vision", "/precision/phase")


class _Transport(Transport):
    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = 1.5
        return conn


def node_parent(master, node, ip):
    """Match a live node on this aircraft to the process that launched it."""
    uri = master.lookupNode(node)
    addr = urlsplit(uri)
    if addr.scheme != "http" or addr.hostname != ip or not addr.port:
        raise RuntimeError(f"{node} 不属于本机 ROS 网络，保留进程 {uri}")
    try:
        with ServerProxy(uri, transport=_Transport()) as api:
            code, _, pid = api.getPid("/dual_recovery")
        if code != 1 or type(pid) is not int or pid <= 1:
            raise ValueError("invalid getPid response")
        return psutil.Process(pid).parent()
    except (OSError, ValueError, psutil.Error, RpcError) as exc:
        raise RuntimeError(f"{node} 已注册但无法核实进程，可能是失效注册或网络异常。保留现场 {uri}") from exc


def launch_log(proc, key, name):
    """A node name or PID alone never proves ownership. Check the live parent and both log FDs."""
    if proc is None or not proc.is_running() or proc.uids().real != os.getuid() or os.getsid(proc.pid) != proc.pid:
        raise RuntimeError(f"{key} 不属于本用户的独立启动进程")
    fd = Path("/proc")/str(proc.pid)/"fd"
    log = Path(os.readlink(fd/"1"))
    run = log.parent
    if (run.parent != Path("logs").resolve() or not run.name.startswith("deploy_"+name+"_")
            or log.name != key+".log" or not log.is_file() or log.resolve() != log
            or not all(log.samefile(fd/n) for n in ("1", "2"))):
        raise RuntimeError(f"{key} 未使用本工作空间本机的启动日志，可能由其他终端启动")
    args = proc.cmdline()
    if args and Path(args[0]).name.startswith("python"):
        args = args[1:]
    if key == "roscore":
        valid = args and Path(args[0]).name == "roscore" and args[1:] == ["-p", "11311"]
    else:
        prefix = ("--wait", *LAUNCHERS[key])
        valid = (args and Path(args[0]).name == "roslaunch" and
                 tuple(args[1:1+len(prefix)]) == prefix)
        if key == "mavros":
            valid = valid and "mavros_config:="+str(run/"lio/mavros.yaml") in args
    if not valid:
        raise RuntimeError(f"{key} 的启动命令与本项目不符，保留进程")
    return run


def check_commands(graph, name):
    pubs = dict(graph[0])
    nodes = {n for group in graph for _, owners in group for n in owners}
    active = {"/"+name+"/pilot"} | ({"/leader"} if name == "uav1" else set())
    if nodes & active:
        raise RuntimeError("本机任务节点仍注册，拒绝回收 "+str(sorted(nodes & active)))
    for topic, owners in pubs.items():
        if (topic in COMMANDS or topic.startswith("/mavros/setpoint_")) and owners:
            if (topic == "/mavros/setpoint_raw/local" and owners == ["/uav_ctrl_node"] or
                    topic.startswith("/mavros/setpoint_") and owners == ["/mavros"]):
                continue
            raise RuntimeError(f"存在控制源 {topic} {owners}，拒绝回收")
    return nodes


def inspect_stack(master, site, name):
    """All recognized devices must map to a single old launch directory."""
    graph = master.getSystemState()
    nodes = check_commands(graph, name)
    if "/mavros" not in nodes:
        if any(set(group) & nodes for group in NODES.values()):
            raise RuntimeError("仍有设备节点但缺少 /mavros，无法确认锁桨，保留进程")
        return None, {}
    ip = site.team[name]["ip"]
    processes, run = {}, None
    for key, group in NODES.items():
        for node in group:
            if node not in nodes:
                continue
            proc = node_parent(master, node, ip)
            try:
                folder = launch_log(proc, key, name)
            except (OSError, RuntimeError, psutil.Error) as exc:
                raise RuntimeError(f"{node} 归属不明，保留进程。{exc}") from exc
            if run is None:
                run = folder
            if folder != run or processes.setdefault(key, proc) != proc:
                raise RuntimeError(f"{node} 与其他设备不属于同一轮启动，保留现场")
    check_fcu(master, site, name)
    pubs = dict(graph[0])
    for topic in idle_channels(True):
        if pubs.get(topic) != ["/mavros"]:
            raise RuntimeError("无法确认本机 MAVROS 是唯一发布者 "+topic)
    # An independently started master is allowed, but it is never ours to stop.
    try:
        core = psutil.Process(master.getPid()).parent()
        if launch_log(core, "roscore", name) == run:
            processes["roscore"] = core
    except (OSError, RuntimeError, psutil.Error):
        pass
    return run, processes


class GroundWatch:
    """Keep MAVROS evidence live until immediately before stopping its launcher."""

    def __init__(self, ground_zs=(0.,)):
        self.channels = idle_channels(True, ground_zs=ground_zs)
        self.start = rospy.get_time()
        self.samples = {}
        self.fault = None
        self.lock = threading.Lock()

    def observe(self, msg, topic):
        stamp = msg.header.stamp.to_sec()
        _, limit, valid = self.channels[topic]
        with self.lock:
            if self.fault:
                return
            if (msg._connection_header or {}).get("callerid") != "/mavros":
                self.fault = "无法确认消息来源 "+topic
                return
            # Never use the latched heartbeat from before this check.
            if stamp <= self.start or not -.08 <= rospy.get_time()-stamp <= limit:
                return
            if not valid(msg):
                self.fault = "未确认落地、锁桨或静止 "+topic
                if topic == "/mavros/state":
                    self.fault += f" connected={msg.connected} armed={msg.armed} mode={msg.mode}"
                elif topic == "/mavros/extended_state":
                    self.fault += f" landed_state={msg.landed_state}"
                return
            wall = time.monotonic()
            first, last, received = self.samples.get(topic, (stamp, 0., 0.))
            if stamp > last:
                if wall-received > limit or stamp-last > limit:
                    first = stamp
                self.samples[topic] = (first, stamp, wall)

    def missing(self):
        with self.lock:
            if self.fault or rospy.is_shutdown():
                raise RuntimeError(self.fault or "ROS 已退出，停止回收")
            now, wall = rospy.get_time(), time.monotonic()
            missing = []
            for topic, (_, limit, _) in self.channels.items():
                first, last, received = self.samples.get(topic, (0., 0., 0.))
                if last-first < .5 or not -.08 <= now-last <= limit or wall-received > limit:
                    missing.append(topic)
            return missing

    def require(self):
        missing = self.missing()
        if missing:
            raise RuntimeError("无法持续确认落地锁桨，保留剩余进程 "+", ".join(missing))


@contextmanager
def grounded(ground_zs):
    watch = GroundWatch(ground_zs)
    subscriptions = []
    try:
        for topic, (kind, _, _) in watch.channels.items():
            subscriptions.append(rospy.Subscriber(topic, kind, watch.observe, callback_args=topic, queue_size=5))
        end = time.monotonic()+7.
        while watch.missing() and time.monotonic() < end:
            time.sleep(.05)
        watch.require()
        yield watch.require
    finally:
        for sub in subscriptions:
            sub.unregister()


def stop_owned(proc, key, name, run, guard):
    if launch_log(proc, key, name) != run:
        raise RuntimeError("启动进程归属已变化，停止回收 "+key)
    guard()
    print(f"[cleanup] 关闭上一轮 {key} PID={proc.pid}")
    # psutil checks the captured process creation time before signalling.
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=24.)
    except psutil.TimeoutExpired as exc:
        raise RuntimeError(key+" 未正常退出，保留其余进程，未强制结束") from exc


def wait_unregister(master, key, name):
    # roslaunch can exit just before the Master finishes processing unregister.
    deadline = time.monotonic()+2.
    while True:
        pending = set(NODES[key]) & check_commands(master.getSystemState(), name)
        if not pending:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError("节点尚未注销，保留其余进程 "+str(sorted(pending)))
        time.sleep(.05)


def stop_stack(master, site, name, run, processes):
    """Do not adopt children or stop an external Master on any failure path."""
    remaining = dict(processes)
    with grounded((0., site.target_ground_z)) as guard:
        for key in LAUNCHERS:
            if key not in remaining:
                continue
            current_run, live = inspect_stack(master, site, name)
            if current_run != run or live != remaining:
                raise RuntimeError("上一轮节点或进程归属发生变化，停止回收")
            stop_owned(remaining.pop(key), key, name, run, guard)
            wait_unregister(master, key, name)


def stop_core(master, name, run, core):
    if core is not None:
        def idle_master():
            nodes = check_commands(master.getSystemState(), name)
            if (any(set(group) & nodes for group in NODES.values()) or
                    psutil.Process(master.getPid()).parent() != core):
                raise RuntimeError("Master 仍有设备节点或归属已变化，保留 Master")

        stop_owned(core, "roscore", name, run, idle_master)


def recover(site, name, inspect_only=False):
    label = "[status]" if inspect_only else "[cleanup]"
    if not master_port(site.team[name]["ip"]):
        print(label, name, "本机 11311 无 ROS Master")
        return 0

    def inspect():
        master = local_master(site, name)
        run, processes = inspect_stack(master, site, name)
        if run is None:
            print(label, "本机 Master 正在运行，未发现遗留的飞行底座")
        else:
            print(label, name, "底座日志", run, {k: p.pid for k, p in processes.items()})
        return master, run, processes

    if inspect_only:
        inspect()
        return 0
    with deployment_lock(name):
        master, run, processes = inspect()
        if not processes:
            return 0
        base_logs = base_workspace()/"logs"
        base_logs.mkdir(exist_ok=True)
        with (base_logs/"launch.lock").open("a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError("底座启动锁已被占用，未回收任何进程") from exc
            rospy.init_node("dual_cleanup", argv=["dual_cleanup"], anonymous=True)
            try:
                print(label, "等待本机新鲜的落地、锁桨和静止证据，不发送飞行或舵机指令")
                stop_stack(master, site, name, run, processes)
            finally:
                rospy.signal_shutdown("Physical recovery finished")
            stop_core(master, name, run, processes.get("roscore"))
    print(label, "上一轮底座已退出，保留历史日志")
    return 0
