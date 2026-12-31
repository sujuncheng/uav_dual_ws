#!/usr/bin/env python3
"""Master of the two ROS pilots. No flight, camera or actuator command publishers."""
import sys

import rospy
from dual_mission.coordinator import coordinate
from dual_mission.msg import Step
from dual_mission.sitl import session


def main():
    rospy.init_node("leader")
    run, cfg, routes, landing, _ = session()
    pub = rospy.Publisher("/dual/step", Step, queue_size=1, tcp_nodelay=True)
    return coordinate(run, cfg, routes, pub, landing_radius=landing["max_radius_m"])


if __name__ == "__main__":
    sys.exit(main())
