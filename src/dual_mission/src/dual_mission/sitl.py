"""Runtime checks and naming shared by the two pilots and the leader."""
import os
import socket
from pathlib import Path

import rosgraph
import rospkg
import rospy

from .plan import load_plan, NAMES


def session():
    run = Path(os.environ["DUAL_SITL_RUN"]).resolve()
    if (not run.is_dir() or not (run/"field.json").is_file() or
            rosgraph.get_master_uri() != "http://127.0.0.1:11321" or
            rospy.get_param("/use_sim_time", False) is not True or
            {name for _, name in socket.if_nameindex()} != {"lo"} or os.geteuid() != 0 or
            Path("/proc/self/uid_map").read_text().split()[2:] != ["1"]):
        raise RuntimeError("Requires an isolated, loopback-only start_sim.sh session")
    for i, name in enumerate(NAMES):
        prefix = "/"+name+"/mavros/"
        if (rospy.get_param(prefix+"target_system_id") != i+1 or
                rospy.get_param(prefix+"fcu_url") != "udp://:%d@127.0.0.1:%d" % (14540+i, 14580+i)):
            raise RuntimeError("Wrong MAVROS connection on " + name)
    packages = rospkg.RosPack()
    ctrl = Path(packages.get_path("uav_ctrl"))/"config/uav_ctrl.yaml"
    cfg, routes, landing = load_plan(run/"mission.yaml", packages.get_path("precision_bringup"), ctrl)
    return run, cfg, routes, landing, ctrl


def remaps(name):
    # The base controller and precision library use absolute, single-vehicle topic names.
    if name not in NAMES:
        raise ValueError("Unknown aircraft")
    groups = {
        "mavros": "state extended_state local_position/pose local_position/velocity_local "
                  "setpoint_raw/local cmd/land set_mode cmd/arming param/set",
        "uav_ctrl": "state ready arrived accepted_stamp reached_stamp rejected_stamp cancelled_stamp "
                    "localization_status bridge_delay hover resume land cmd_pose cmd_vel goal_heartbeat",
        "precision": "camera_ready phase enable_vision target pad_map debug_image",
        "uav_servo": "command ack",
    }
    return ["/%s/%s:=/%s/%s/%s" % (group, topic, name, group, topic)
            for group, fields in groups.items() for topic in fields.split()]
