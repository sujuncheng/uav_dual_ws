"""Run a two-pilot barrier and publish only mission stages."""
import json
from queue import Empty, SimpleQueue
import time

import rospy
from dual_mission.barrier import Abort, Barrier
from dual_mission.msg import Progress, Step
from dual_mission.plan import NAMES


def coordinate(run, cfg, routes, pub, *, landing_radius):
    events = (run/"events.jsonl").open("w", buffering=1)
    incoming = SimpleQueue()
    subscriptions = [rospy.Subscriber("/"+n+"/progress", Progress, lambda m, key=n: incoming.put((key, m)),
                                      queue_size=8, tcp_nodelay=True) for n in NAMES]
    deadline = time.monotonic()+5.
    while not rospy.Time.now():
        if time.monotonic() > deadline:
            raise Abort("No ROS clock")
        time.sleep(.02)
    gate = Barrier(cfg, routes, run.name, rospy.Time.now().to_sec(), time.monotonic(),
                   landing_radius=landing_radius)

    def log(what, **fields):
        record = dict(t=rospy.get_time(), step=gate.step, stage=gate.stage, event=what, **fields)
        print("[dual %7.3f] %-15s %-10s" % (record["t"], gate.stage, what),
              " ".join("%s=%s" % item for item in fields.items()), flush=True)
        events.write(json.dumps(record)+"\n")

    def announce(reason=""):
        msg = Step(run_id=run.name, step=gate.step, stage=gate.stage, abort_reason=reason,
                   execute_at=rospy.Time.from_sec(gate.execute_at))
        if gate.uav2_stamp is not None:
            msg.uav2_stamp = gate.uav2_stamp
        msg.header.stamp = rospy.Time.now()
        pub.publish(msg)

    log("BEGIN")
    try:
        while not rospy.is_shutdown():
            while True:
                try:
                    name, msg = incoming.get_nowait()
                except Empty:
                    break
                if msg._connection_header.get("callerid") != "/"+name+"/pilot":
                    raise Abort("Wrong progress publisher for " + name)
                old = gate.reports.get(name)
                if gate.accept(name, msg, rospy.get_time(), time.monotonic()):
                    if msg.ready and (not old or not old[2].ready):
                        extra = {"arm_at": msg.arm_at.to_sec()} if msg.arm_at else {}
                        log("READY", vehicle=name, goal=msg.goal_stamp.to_nsec(), **extra)
                    elif not msg.ready and old and old[2].ready:
                        log("WITHDRAW", vehicle=name)
            previous = gate.step
            if gate.update(rospy.get_time(), time.monotonic()):
                log("DONE")
                return 0
            if previous != gate.step:
                log("BEGIN", execute_at=gate.execute_at)
            announce()
            time.sleep(.025)
    except (Abort, RuntimeError) as exc:
        log("ABORT", reason=str(exc))
        for _ in range(15):
            if rospy.is_shutdown():
                break
            announce(str(exc))
            time.sleep(.04)
        return 1
    finally:
        events.close()
        for sub in subscriptions:
            sub.unregister()
    return 1
