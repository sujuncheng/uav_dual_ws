#!/usr/bin/env python3
"""Read-only preflight. Refuse ambiguous topics and shared camera/FCU namespaces."""
import json
import os
from pathlib import Path
import sys
import time

import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, State
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Bool
from dual_mission.plan import NAMES


def main(run, launch):
    deadline = time.monotonic()+15.
    while not rospy.has_param("/uav2/mavros/target_system_id"):
        os.kill(launch, 0)
        if time.monotonic() > deadline:
            raise RuntimeError("Missing SITL roslaunch parameters")
        time.sleep(.1)
    rospy.init_node("check_field")
    master = rosgraph.Master(rospy.get_name())
    seen, subs, sources = {}, [], {}
    vision = (run/"vision_enabled").read_text().strip() == "true"
    channels = {"mavros/state": State, "mavros/extended_state": ExtendedState,
                "mavros/local_position/pose": PoseStamped, "mavros/local_position/velocity_local": TwistStamped}
    if vision:
        channels.update({"camera/rgb/camera_info": CameraInfo, "precision/camera_ready": Bool})

    def save(msg, path):
        seen[path] = (time.monotonic(), msg)

    for i, name in enumerate(NAMES):
        ns = "/" + name + "/"
        for topic, kind in channels.items():
            path = ns + topic
            subs.append(rospy.Subscriber(path, kind, save, callback_args=path, queue_size=1))
            sources[path] = ("/gazebo" if topic.startswith("camera/") else ns +
                             ("vision" if topic.startswith("precision/") else "mavros"))
        if vision:
            sources[ns+"camera/rgb/image_raw"] = "/gazebo"
            sources[ns+"precision/target"] = ns+"vision"
        if (rospy.get_param(ns+"mavros/target_system_id") != i+1 or
                rospy.get_param(ns+"mavros/fcu_url") != "udp://:%d@127.0.0.1:%d" % (14540+i, 14580+i)):
            raise RuntimeError("Wrong PX4 instance at " + ns)
    deadline = time.monotonic()+65
    while time.monotonic() < deadline and not rospy.is_shutdown():
        os.kill(launch, 0)
        pubs = dict(master.getSystemState()[0])
        errors = {k: pubs.get(k) for k, v in sources.items() if pubs.get(k) != [v]}
        result = {}
        for name in NAMES:
            ns = "/" + name + "/"
            data = {k: seen[ns+k][1] for k in channels
                    if ns+k in seen and time.monotonic()-seen[ns+k][0] < 2.5}
            if len(data) != len(channels):
                errors[name] = sorted(set(channels)-data.keys())
                continue
            fcu = data["mavros/state"]
            pose = data["mavros/local_position/pose"]
            if (not fcu.connected or fcu.armed or
                    data["mavros/extended_state"].landed_state != ExtendedState.LANDED_STATE_ON_GROUND or
                    pose.header.frame_id != "map" or not pose.header.stamp):
                errors[name] = str((pose.header.frame_id, fcu.connected, fcu.armed,
                                    data["mavros/extended_state"].landed_state))
            result[name] = dict(system=rospy.get_param(ns+"mavros/target_system_id"))
            if vision:
                camera = data["camera/rgb/camera_info"]
                if not data["precision/camera_ready"].data or camera.header.frame_id != name+"/camera_optical_frame":
                    errors[name+"/camera"] = str((camera.header.frame_id, data["precision/camera_ready"].data))
                result[name].update(topic=ns+"camera/rgb/image_raw", source="/gazebo",
                                    frame=camera.header.frame_id, size=[camera.width, camera.height], K=list(camera.K))
        if not errors:
            (run/"field.json").write_text(json.dumps(result, indent=2))
            for name, info in result.items():
                print("[field]", name, "PX4 SYS_ID", info["system"], info.get("topic", "vision disabled"))
            return
        time.sleep(.15)
    raise RuntimeError("SITL preflight timeout: %s" % errors)


if __name__ == "__main__":
    main(Path(sys.argv[1]), int(sys.argv[2]))
