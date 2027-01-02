"""Supervise only the local aircraft. The pilot alone owns flight and servo commands."""
from contextlib import contextmanager
import fcntl
import json
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time

import rospkg
import rospy
from std_msgs.msg import String
import yaml

from precision_vision.model import load_yaml
from .lio import start_lio
from .network import ensure_unused, local_master
from .preflight import check_fcu, check_idle, check_platform
from .site import load_site


def base_workspace():
    root = Path(rospkg.RosPack().get_path("uav_ctrl")).resolve().parents[1]
    for item in ("scripts/vehicle.py", "scripts/check_inputs.py", "scripts/check_sensors.py"):
        if not (root/item).is_file():
            raise RuntimeError("需使用已构建的 uav_base_ws 源码工作空间，缺少 "+str(root/item))
    return root


def make_lio_profile(site, name, base, out):
    """Stage a per-run copy without editing the original calibration."""
    profile = site.base_vehicle(name)
    out.mkdir()
    for file in ("vehicle.yaml", "lidar.json", "mapping.yaml", "mavros.yaml"):
        if not (profile/file).is_file():
            raise ValueError("缺少底座机体档案 %s，请检查 team.yaml 的 %s.base_vehicle" % (profile/file, name))
        shutil.copyfile(profile/file, out/file)
    # Keep all calibrated files byte-for-byte identical to the source.
    from uav_bringup.profile import flight_connection
    if flight_connection(load_yaml(out/"vehicle.yaml"), load_yaml(out/"mavros.yaml")) != site.connections[name]:
        raise ValueError("复制期间飞控档案发生变化，请重新检查底座")
    subprocess.run([sys.executable, base/"scripts/vehicle.py", "lio", out], check=True, timeout=10)
    return out


def master_port(ip):
    try:
        with socket.create_connection((ip, 11311), timeout=.5):
            return True
    except OSError:
        return False


def communication_args(profile, unit):
    # node.launch applies private <param> values after <rosparam>. A YAML ID alone is ineffective.
    args = ["uav_bringup", "communication.launch",
            "fcu_url:="+unit["fcu_url"], "tgt_system:="+str(unit["target_system_id"]),
            "mavros_config:="+str(profile/"mavros.yaml")]
    result = subprocess.run(["roslaunch", "--dump-params", *args], stdout=subprocess.PIPE,
                            check=True, text=True, timeout=12)
    params = yaml.safe_load(result.stdout)
    for key in ("fcu_url", "target_system_id"):
        if params.get("/mavros/"+key) != unit[key]:
            raise RuntimeError("MAVROS 启动参数不匹配 "+key)
    return args


class Deployment:
    def __init__(self, site, name):
        self.site, self.name = site, name
        self.peer = "uav2" if name == "uav1" else "uav1"
        self.unit = site.connections[name]
        self.timeout = site.cfg["startup_timeout_s"]
        self.base = base_workspace()
        self.control = site.control_file(name)
        self.log = Path(tempfile.mkdtemp(prefix="deploy_"+name+"_", dir="logs")).resolve()
        self.processes = {}
        self.master = self.controller = self.platform_lock = None
        self.return_request = threading.Event()
        self.owner = "/"+name+"/pilot"
        self.cli = ["bash", "start_physical.sh", "--expected-profile", site.fingerprint(name)]
        print("[deploy]", name, self.log)

    def launch(self, key, args, visible=False):
        if key in self.processes:
            raise RuntimeError("Refusing duplicate process "+key)
        with (self.log/(key+".log")).open("a") as output:
            child = subprocess.Popen(args, start_new_session=True, stdin=subprocess.DEVNULL,
                                     stdout=None if visible else output, stderr=subprocess.STDOUT)
        self.processes[key] = child
        print("[deploy] %s PID=%d" % (key, child.pid))
        return child

    def stop(self, key):
        child = self.processes.get(key)
        if child is None:
            return
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            child.wait(timeout=24)
        del self.processes[key]

    def healthy(self, skip=()):
        for key, child in self.processes.items():
            if key not in skip and child.poll() is not None:
                raise RuntimeError("%s 意外退出 (%d)，检查 %s" % (key, child.returncode, self.log))

    def wait(self, label, condition, timeout, skip=(), missing=None):
        deadline = time.monotonic()+timeout
        print("[deploy]", label)
        while True:
            self.healthy(skip)
            if condition():
                return
            if time.monotonic() >= deadline or rospy.is_shutdown():
                detail = "，缺少 " + ", ".join(missing) if missing else ""
                if missing and "/uav_ctrl/cmd_touchdown" in missing:
                    detail += "。请先更新并重新编译 uav_base_ws"
                raise RuntimeError("等待超时或 ROS 退出，"+label+detail)
            time.sleep(.15)

    def run_check(self, key, args, timeout):
        task = self.launch(key, args, visible=True)
        self.wait(key, lambda: task.poll() is not None, timeout, (key,))
        del self.processes[key]
        if task.returncode:
            raise RuntimeError("检查失败 "+key)

    def master_ready(self):
        if not master_port(self.site.team[self.name]["ip"]):
            return False
        try:
            self.master = local_master(self.site, self.name)
            return self.master.hasParam("/run_id")
        except (ConnectionError, socket.timeout):
            # roscore may listen on TCP before its XML-RPC interface is ready.
            return False

    def start_master(self):
        if not master_port(self.site.team[self.name]["ip"]):
            self.launch("roscore", ["roscore", "-p", "11311"])
        self.wait("本机独立 ROS Master", self.master_ready, 15)
        for node in ("/mavros", "/uav_ctrl_node", "/uav_cam_node", "/uav_servo_serial",
                     "/precision_vision", "/laserMapping", "/px4_realsense_bridge_node", self.owner):
            ensure_unused(self.master, node)
        if self.name == "uav1":
            ensure_unused(self.master, "/leader")
        pubs = dict(self.master.getSystemState()[0])
        for topic in ("/mavros/state", "/Odometry", "/mavros/odometry/out", "/uav_ctrl/state",
                      "/uav_ctrl/cmd_pose", "/uav_ctrl/cmd_pose_ref", "/uav_ctrl/cmd_touchdown", "/uav_ctrl/cmd_vel", "/uav_ctrl/goal_heartbeat",
                      "/uav_servo/command", "/precision/enable_vision", "/precision/phase",
                      "/mavros/setpoint_raw/local", "/mavros/setpoint_position/local",
                      "/mavros/setpoint_velocity/cmd_vel", "/mavros/setpoint_velocity/cmd_vel_unstamped"):
            if pubs.get(topic):
                raise RuntimeError("存在其他本机控制或设备进程 "+topic)
        rospy.init_node("dual_bringup", argv=[sys.argv[0]], anonymous=True, disable_signals=True)

    def published(self, *topics):
        pubs = dict(self.master.getSystemState()[0])
        return all(pubs.get(t) for t in topics)

    def wait_interfaces(self, label, timeout, publishers, subscribers=(), services=()):
        """Wait for all registrations in one snapshot, then check_platform verifies owners."""
        missing = []

        def registered():
            graph = self.master.getSystemState()
            missing.clear()
            for group, expected in zip(graph, (publishers, subscribers, services)):
                nodes = dict(group)
                missing.extend(topic for topic in expected if not nodes.get(topic))
            return not missing

        self.wait(label, registered, timeout, missing=missing)

    def start_controller(self, returning=False):
        if load_site(self.site.folder, self.name).fingerprint(self.name) != self.site.fingerprint(self.name):
            raise RuntimeError("实机参数在运行中发生变化")
        ensure_unused(self.master, "/uav_ctrl_node")
        check_fcu(self.master, self.site, self.name)
        self.run_check("inputs", [sys.executable, self.base/"scripts/check_inputs.py", "physical",
                                  self.control], 18)
        check_idle(controller_only=True, ground_zs=(self.site.target_ground_z if returning else 0.,))
        self.launch("controller", ["roslaunch", "--wait", "uav_ctrl", "ctrl.launch",
                                   "config_file:="+str(self.control), "if_physical:=true",
                                   "use_ext_odom:=true", "sim_auto_start:=false"])
        self.wait_interfaces("底座控制器", 20,
                             ("/uav_ctrl/state", "/uav_ctrl/localization_status", "/uav_ctrl/ready",
                              "/mavros/setpoint_raw/local", "/uav_ctrl/accepted_stamp", "/uav_ctrl/cancelled_stamp"),
                             ("/uav_ctrl/cmd_pose_ref", "/uav_ctrl/cmd_touchdown", "/uav_ctrl/goal_heartbeat"),
                             ("/uav_ctrl/land", "/uav_ctrl/hover", "/uav_ctrl/resume"))
        current = check_platform(self.site, self.name, peripherals=returning,
                                 owner=self.owner if returning else None)
        if current == self.controller:
            raise RuntimeError("控制器会话未更新")
        self.controller = current

    def start_platform(self):
        profile = make_lio_profile(self.site, self.name, self.base, self.log/"lio")
        vision, drop = self.site.cfg["vision_enabled"], self.site.cfg["drop_enabled"]
        if vision or drop:
            self.run_check("drivers", ["rosrun", "precision_bringup", "peripherals.py", "--physical",
                                       "--check-only", *self.site.peripheral_args(self.name)], 15)
        communication = communication_args(profile, self.unit)
        self.start_master()
        start_lio(self, profile, communication)
        self.wait("MAVROS、FAST-LIO 与里程计桥接", lambda: self.published(
            "/mavros/state", "/mavros/extended_state", "/Odometry", "/mavros/odometry/out"), self.timeout)
        self.start_controller()
        if vision or drop:
            self.launch("peripherals", self.cli+["--peripherals", self.name, self.site.folder])
            topics = ["/uav_servo/ack"] if drop else []
            if vision:
                camera = self.site.routes[self.name].vehicle["camera"]
                topics.extend([camera["image_topic"], camera["info_topic"],
                               "/precision/camera_ready", "/precision/target"])
            label = "相机、视觉与舵机串口桥" if vision and drop else "相机与视觉" if vision else "舵机串口桥"
            self.wait_interfaces(label, 45, topics, ("/uav_servo/command",) if drop else ())
        print("[deploy] 开始地面预检（最长 20 秒）")
        check_idle(timeout=20., vision_enabled=vision)
        if check_platform(self.site, self.name) != self.controller:
            raise RuntimeError("本机控制器已变更")

    def pair(self, prepare):
        self.wait("对机 "+self.peer+" 的 ROS Master", lambda: master_port(self.site.team[self.peer]["ip"]),
                  self.timeout)
        receipt = self.log/"session"
        args = self.cli+["--check-pair", self.name, self.site.folder]
        if not prepare:
            args += ["--session-file", receipt]
        self.run_check("pair", args, self.timeout+30)
        if prepare:
            print("[deploy] 联检通过，未启动任务或发送舵机指令")
            return None
        token = receipt.read_text()
        print("[deploy] 双机批次", self.site.authorize(token))
        return token

    def observe(self, msg):
        if msg._connection_header.get("callerid") == self.owner and msg.data == "REPLACE_CONTROLLER":
            self.return_request.set()

    def handover(self):
        # Only our pilot asks, after both target ground phases complete. Require independent ground evidence.
        if not self.site.cfg["return_after_delivery"]:
            raise RuntimeError("本轮在目标点结束，拒绝更换返航控制器")
        self.healthy()
        if check_platform(self.site, self.name, owner=self.owner) != self.controller:
            raise RuntimeError("拒绝更换其他控制器")
        check_idle(controller_only=True, ground_zs=(self.site.target_ground_z,))
        state = rospy.wait_for_message("/uav_ctrl/state", String, timeout=2.)
        if state._connection_header.get("callerid") != "/uav_ctrl_node" or state.data != "LANDED":
            raise RuntimeError("未确认本机控制器已进入 LANDED")
        self.healthy()
        print("[deploy] 确认落地锁桨，保留定位与通信，仅更换本次启动的控制器")
        self.stop("controller")
        self.start_controller(returning=True)

    def flight_error(self, token, codes):
        """Read evidence only from this deployment, never from the most recent folder."""
        session = self.site.authorize(token)
        root = self.log.parent
        pilot = root/("physical_"+self.name)/session/"abort.txt"
        events = root/"physical_leader"/session/"events.jsonl"
        try:
            if self.name == "uav1" and events.is_file():
                last = json.loads(events.read_text(encoding="utf-8").splitlines()[-1])
                if last.get("event") == "ABORT":
                    return str(last["reason"])
        except (OSError, ValueError, IndexError, AttributeError, KeyError):
            pass
        try:
            reason = pilot.read_text(encoding="utf-8").strip()
            if reason:
                return reason
        except (OSError, UnicodeError):
            pass
        return "批次 %s 退出码 %s，请检查本轮任务日志 %s" % (
            session, dict(zip(("pilot", "leader"), codes)), self.log)

    def flight(self, token):
        check_idle(vision_enabled=self.site.cfg["vision_enabled"])
        if check_platform(self.site, self.name) != self.controller:
            raise RuntimeError("本机控制器已变更")
        subscription = rospy.Subscriber("/precision/phase", String, self.observe, queue_size=5)
        try:
            tasks = [self.launch("pilot", self.cli+["--pilot", self.name, self.site.folder, token], True)]
            if self.name == "uav1":
                tasks.append(self.launch("leader", self.cli+["--leader", self.site.folder, token], True))
            replaced = False
            while True:
                self.healthy(("pilot", "leader"))
                codes = [task.poll() for task in tasks]
                if any(code not in (None, 0) for code in codes) or rospy.is_shutdown():
                    raise RuntimeError("双机任务异常结束，请核对两机状态。"+self.flight_error(token, codes))
                if all(code == 0 for code in codes):
                    if self.site.cfg["return_after_delivery"] and not replaced:
                        raise RuntimeError("任务缺少返航控制器交接")
                    print("[deploy] 本机任务完成")
                    return
                if not replaced and self.return_request.is_set():
                    self.handover()
                    replaced = True
                time.sleep(.05)
        finally:
            subscription.unregister()

    def shutdown(self):
        try:
            for key in ("leader", "pilot", "pair", "inputs", "sensors", "drivers"):
                self.stop(key)
            if "controller" in self.processes or ("lio" in self.processes and
                                                  self.processes["lio"].poll() is None):
                # Never dismantle the physical control stack with missing/airborne telemetry.
                check_idle(timeout=4., controller_only=True, ground_zs=(0., self.site.target_ground_z))
                if self.controller and self.processes.get("controller") and (
                        self.processes["controller"].poll() is None and
                        self.master.lookupNode("/uav_ctrl_node") != self.controller):
                    raise RuntimeError("本机控制器所有权已变更")
            self.stop("peripherals")
            self.stop("controller")
            if "mavros" in self.processes or "lio" in self.processes:
                ensure_unused(self.master, "/uav_ctrl_node")
            self.stop("lio")
            self.stop("livox")
            self.stop("mavros")
            self.stop("roscore")
        except Exception:
            live = {k: p.pid for k, p in self.processes.items() if p.poll() is None}
            print("[deploy] 未能确认安全退出，请飞手接管并核查。保留进程", live, "日志", self.log,
                  file=sys.stderr)
            raise
        finally:
            if self.platform_lock is not None:
                self.platform_lock.close()
            if rospy.core.is_initialized():
                rospy.signal_shutdown("Local deployment finished")


@contextmanager
def deployment_lock(name):
    """A cleanup and a launch must never manage the same aircraft concurrently."""
    with (Path("logs")/("deploy_"+name+".lock")).open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(name+" 已有实机启动器或回收操作正在运行，请先核对原终端") from exc
        yield


def recover_before_start(site, name):
    # Recovery uses a short-lived ROS node. Keep it separate so this process
    # can subsequently start and bind to a fresh master and /run_id.
    if not master_port(site.team[name]["ip"]):
        return
    result = subprocess.run([sys.executable, "scripts/physical.py", "--cleanup",
                             "--expected-profile", site.fingerprint(name), site.folder])
    if result.returncode:
        raise RuntimeError("旧 ROS 环境未能安全回收，未启动本轮任务。可用 bash start_physical.sh --status 核对")


def deploy(site, name, prepare=False):
    if not prepare:
        site.require_verified()

    def interrupt(_signal, _frame):
        raise KeyboardInterrupt

    recover_before_start(site, name)
    with deployment_lock(name):
        app = Deployment(site, name)
        for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
            signal.signal(sig, interrupt)
        completed = False
        try:
            app.start_platform()
            token = app.pair(prepare)
            if not prepare:
                app.flight(token)
            completed = True
        finally:
            for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
                signal.signal(sig, signal.SIG_IGN)
            try:
                app.shutdown()
            except Exception as cleanup:
                if completed:
                    raise
                # An airborne cleanup veto must never replace the first mission error.
                print("[deploy] 退出复核未通过，以下为次生错误。", cleanup, file=sys.stderr)
    return 0
