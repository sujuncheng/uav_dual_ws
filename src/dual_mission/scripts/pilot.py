#!/usr/bin/env python3
"""A single namespace owns this aircraft for both flights, including the grounded interval."""
import sys
import time

import rospy
from precision_mission.link import StopMission
from dual_mission.flight import RoundTrip
from dual_mission.aircraft import Aircraft, Controller
from dual_mission.channel import Channel
from dual_mission.sitl import remaps, session


class Pilot(RoundTrip):
    def launch(self, returning):
        io = self.link
        leg = "BACK" if returning else "OUT"
        if returning:
            # Keep the estimator running. Only retire the terminal, one-flight controller.
            io.ground_check(True, "LANDED")
            if not self.landed or not self.delivery_complete:
                raise StopMission("Return without completed target ground phase")
            io.ctrl.stop(lambda: io.ground_check(True))
            io.ground_check(True)
            io.ctrl.start("back")
            self.requested_land = self.landed = False
            io.goal = None
        io.prepare(returning)
        if not returning and io.cfg["drop_enabled"]:
            io.phase("INIT_CLOSED")
            io.write_servo(False, lambda: io.ground_check(False, "WAIT_OFFBOARD"))
        self.sync.wait("RESTART" if returning else "PREPARE",
                       lambda: io.ground_check(returning, "WAIT_OFFBOARD") and io.connected())
        io.offboard(returning)
        self.sync.wait("OFFBOARD_"+leg, lambda: io.can_arm(returning))
        io.phase("SYNC_"+leg)
        self.sync.wait("SYNC_"+leg, lambda: io.can_arm(returning))
        io.arm(returning)
        self.sync.wait("ARM_"+leg, io.hovering)


def main():
    name = rospy.get_namespace().strip("/")
    rospy.init_node("pilot", argv=sys.argv+remaps(name))
    run, cfg, routes, landing, ctrl_file = session()
    route = routes[name]
    sync = Channel(name, run.name, route, cfg, rospy.get_param("~fault", "none"))
    ctrl = Controller(name, run, ctrl_file)
    mission = None
    try:
        sync.start()
        ctrl.start("out")
        mission = Pilot(Aircraft(sync, ctrl, route, cfg), landing)
        mission.run()
        rospy.spin()
    except Exception as exc:
        if not rospy.is_shutdown():
            rospy.logerr("[%s] %s", name, exc)
            sync.publish(error=str(exc) or repr(exc))
            if mission:
                mission.abort()
            for _ in range(15):
                if rospy.is_shutdown():
                    break
                sync.publish(error=str(exc) or repr(exc))
                time.sleep(.04)
            raise
    finally:
        ctrl.stop()


if __name__ == "__main__":
    main()
