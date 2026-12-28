"""Start the base ROS packages as independent processes on the local physical graph."""
import fcntl
import os
from pathlib import Path
import subprocess
import sys

from precision_vision.model import load_yaml
from .preflight import check_fcu


DRIVERS = {"mid360": "msg_MID360.launch", "mid360s": "msg_MID360s.launch", "mid360l": "msg_MID360l.launch"}


def request_imu():
    # Same message and measured-rate checks as the base platform. No flight commands.
    try:
        result = subprocess.run(["rosservice", "call", "/mavros/set_message_interval", "105", "200"],
                                capture_output=True, text=True, timeout=3)
    except subprocess.TimeoutExpired:
        return False
    return result.returncode == 0 and "success: True" in result.stdout


def check_devices(base, unit):
    from livox_ros_driver2.msg import CustomMsg
    if CustomMsg._type != "livox_ros_driver2/CustomMsg":
        raise RuntimeError("请检查底座 full 构建")
    port = Path(unit["fcu_url"].rsplit(":", 1)[0])
    if not port.is_char_device() or not os.access(port, os.R_OK | os.W_OK):
        raise RuntimeError("请检查飞控串口设备和读写权限 "+str(port))
    (base/"logs").mkdir(exist_ok=True)
    lock = (base/"logs/launch.lock").open("a")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        existing = subprocess.run(["pgrep", "-f", r"^([^ ]*/)?(livox_ros_driver2_node|fastlio_mapping(_c)?|"
                                   r"px4_realsense_bridge_node|mavros_node|uav_ctrl_node)( |$)"],
                                  capture_output=True, timeout=3)
        if existing.returncode != 1:
            raise RuntimeError("发现已有飞控、雷达或控制器进程，拒绝重复接入设备")
    except BaseException:
        lock.close()
        raise
    return lock


def start_lio(app, profile, communication):
    """Keep MAVROS independent of the driver and the mapping launch across both legs."""
    app.platform_lock = check_devices(app.base, app.unit)
    model = load_yaml(profile/"vehicle.yaml")["model"]
    os.environ["UAV_DATA_DIR"] = str(profile/"data")
    app.launch("mavros", ["roslaunch", "--wait", *communication])
    app.wait("MAVROS 飞控连接与消息频率服务", lambda: app.published("/mavros/state") and
             dict(app.master.getSystemState()[2]).get("/mavros/set_message_interval") == ["/mavros"], 25)
    check_fcu(app.master, app.site, app.name)
    app.wait("请求 HIGHRES_IMU 200 Hz", request_imu, 20)
    app.launch("livox", ["roslaunch", "--wait", "livox_ros_driver2", DRIVERS[model],
                         "config_file:="+str(profile/"lidar.json")])
    app.run_check("sensors", [sys.executable, app.base/"scripts/check_sensors.py"], 18)
    app.launch("lio", ["roslaunch", "--wait", "uav_bringup", "localization.launch", "rviz:=false",
                       "config_file:="+str(profile/"mapping.yaml")])
