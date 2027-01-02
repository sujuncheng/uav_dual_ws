#!/usr/bin/env python3
"""Reconstruct the flight using a passive ROS observer and Gazebo truth, never leader success alone."""
import csv
import json
import math
from pathlib import Path
import sys

import cv2
from dual_mission.plan import distance, load_run, NAMES, stages, target_ground_z
from precision_mission.config import servo_angles
from precision_vision.detector import Detector
from precision_vision.model import Board, Camera, load_yaml


def load_lines(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def require(condition, reason):
    if not condition:
        raise RuntimeError("SITL validation failed: "+reason)


def same_position(a, b):
    return len(a) == len(b) and all(abs(x-y) < 1.e-6 for x, y in zip(a, b))


def verify_approach(run, name, route, landing, sim, mine, start, *, target, vision):
    """Validate each landing independently, including its own reference stream."""
    acquire, descend, locked = (("ACQUIRE_TARGET", "LAND_TARGET", "TARGET_LOCKED") if target
                                else ("ACQUIRE", "VISUAL_LAND", "HOME_LOCKED"))
    prefix = name+"_target" if target else name
    point = route.target if target else route.inbound[-1]
    expected = point if target or not vision else sim["pad_xy_m"]
    board_yaw = route.target[3] if target else sim["pad_yaw_deg"]
    leg = [v for v in mine if (v["t"] < start.get("RESTART", math.inf)) == target]

    def records(key):
        return [v for v in leg if v["event"] == key]

    def phases(value):
        return [v for v in records("phase") if v["value"] == value]

    enable = [e for e in records("vision") if e["value"]]
    images, refs, pads = records("image"), records("reference"), records("pad")
    states = [e["value"] for e in records("controller")]
    require(not records("velocity") and "VEL_CTRL" not in states and states.count("POSE_REF") == 1 and
            states[-6:] == ["POSE_CTRL", "PAUSED", "HOVER", "POSE_REF", "TOUCHDOWN", "LANDED"],
            name+" missing handover or interrupted POSE_REF session")
    coarse, fine = phases("COARSE"), phases("FINE_SAMPLE")
    require(len(pads) == len(phases("PAD_LOCKED")) == 1 and refs and
            pads[0]["source"] == "/"+name+"/pilot" and pads[0]["frame"] == "map" and
            start[acquire] <= refs[0]["t"] <= pads[0]["t"] <= start[descend] and
            phases("ALIGN") and phases("DESCEND") and phases("SETTLE") and
            phases("HANDOFF") and phases(locked),
            name+" expected one fixed map target before joint approach and navigation-only descent")
    if vision:
        require(len(enable) == 1 and enable[0]["t"] >= start[acquire] and not records("vision")[-1]["value"],
                name+" visual gate")
        off = [e for e in records("vision") if not e["value"] and e["t"] >= enable[0]["t"]]
        require(len(off) == 1 and coarse and fine and
                refs[0]["t"] <= coarse[0]["t"] <= fine[-1]["t"] <= pads[0]["t"] and off[0]["t"] <= start[descend],
                name+" expected coarse hold and new samples")
        # Phase events are timed by the passive observer, which can trail the sender.
        stamps = {e["stamp"] for e in images if e["stamp"] <= pads[0]["stamp"]
                  and e["stamp"]*1e-9 >= fine[-1]["t"]-.03}
        require(len(stamps) >= landing["min_frames"] and
                (max(stamps)-min(stamps))*1e-9 >= landing["min_sample_span_s"] and
                images[0]["t"] >= start[acquire] and max(e["stamp"] for e in images)*1e-9 <= start[descend],
                name+" missing post-coarse samples")
    else:
        z = landing["target_pad_z_m" if target else "pad_z_m"]
        require(not (enable or images or coarse or fine) and same_position(pads[0]["xyz"], (*point[:2], z)),
                name+" expected configured map XYZ without vision")
    xyz = pads[0]["xyz"]
    lock_error = distance(xyz, expected)
    require(lock_error < .08, name+" wrong locked XY in the local frame")
    require(all(m["source"] == "/"+name+"/pilot" and m["frame"] == "map"
                and m["valid_q"] and m["stamp"]*1e-9 >= start[acquire] for m in refs),
            name+" invalid source, frame, time or quaternion")
    before = [m for m in refs if m["stamp"]*1e-9 < start[descend]]
    waiting = [m for m in before if m["stamp"]*1e-9 >= fine[-1]["t"]] if vision else before
    require(waiting and all(same_position(m["xyz"], waiting[0]["xyz"]) for m in waiting)
            and all(m["yaw"] == refs[0]["yaw"] and
                    distance(m["xyz"], point) <= landing["max_radius_m"] for m in before),
            name+" changed hold at the peer barrier or exceeded the landing area")
    speed = min(landing["coarse_speed_mps"], landing["max_xy_mps"])
    require(all(distance(a["xyz"], b["xyz"]) <= .10*speed+1e-6
                for a, b in zip(before, before[1:])), name+" excessive coarse step")
    if vision and distance(refs[0]["xyz"], xyz) > landing["coarse_tolerance_m"] + .06:
        require(distance(waiting[0]["xyz"], xyz) < distance(refs[0]["xyz"], xyz),
                name+" offset board did not get closer during coarse alignment")
    gaps = [(b["stamp"]-a["stamp"])*1.e-9 for a, b in zip(refs, refs[1:])]
    require(gaps and min(gaps) > 0. and max(gaps) < .30, name+" reference stream gap")
    release_yaw = next((i for i, m in enumerate(refs) if m["yaw"] is None), 0)
    require(release_yaw > 1 and all(m["yaw"] is None for m in refs[release_yaw:]),
            name+" missing or reversed yaw release")
    require(all(abs(m["xyz"][2]-refs[0]["xyz"][2]) < 1e-6 for m in refs[:release_yaw]),
            name+" Z changed before alignment")
    turns = [abs((math.degrees(b["yaw"]-a["yaw"])+180.) % 360. - 180.)
             for a, b in zip(refs[:release_yaw-1], refs[1:release_yaw])]
    require(max(turns) <= .10*landing["max_yaw_rate_deg_s"]+1e-6, name+" excessive yaw step")
    heading = math.degrees(refs[release_yaw-1]["yaw"])
    expected_yaw = board_yaw+landing["yaw_offset_deg"] if vision else point[3]
    actual_heading = math.degrees(refs[release_yaw]["truth"][3])
    if not vision or landing["align_yaw"]:
        require(abs((heading-expected_yaw+180.) % 360. - 180.) < 5., name+" print heading mismatch")
        require(abs((actual_heading-expected_yaw+180.) % 360. - 180.) <= landing["yaw_tolerance_deg"],
                name+" aircraft not aligned at yaw release")
    floor = xyz[2]+landing["handoff_height_m"]
    aim = xyz[:2]
    if target and vision and "servo" in route.vehicle:
        dx, dy = route.vehicle["servo"]["position_flu_m"][:2]
        a = math.radians(heading)
        aim = [xyz[0]-dx*math.cos(a)+dy*math.sin(a), xyz[1]-dx*math.sin(a)-dy*math.cos(a)]
    require(all(distance(m["xyz"], aim) < 1e-6 and m["xyz"][2] >= floor-1e-6
                for m in refs[release_yaw:]) and abs(refs[-1]["xyz"][2]-floor) < 1e-6,
            name+" moving pad or incorrect relative handoff height")
    leases, setpoints = records("touchdown"), records("setpoint")
    rest_z = target_ground_z(landing) if target else 0.
    require(leases and setpoints and all(m["source"] == "/"+name+"/pilot" and
            m["frame"] == "map" and m["yaw"] is None and
            same_position(m["xyz"], (*aim, rest_z)) for m in leases), name+" bad touchdown reference")
    stream = refs[-1:] + leases
    require(all(0 < b["stamp"]-a["stamp"] < 300000000 for a, b in zip(stream, stream[1:])),
            name+" interrupted touchdown reference")
    # MAVLink ignores PZ, acceleration and heading. XY and zero yaw rate stay controlled.
    require(all(m["source"] == "/"+name+"/uav_ctrl_node" and m["frame"] == 1 and
                m["mask"] == (4 | 64 | 128 | 256 | 1024) and m["yaw_rate"] == 0. and
                same_position(m["xyz"][:2], aim) and m["v"][:2] == [0., 0.] and
                -.4 <= m["v"][2] < 0. for m in setpoints), name+" unsafe terminal setpoint")
    require(all(not e["value"][1] or e["value"][2] == "OFFBOARD" for e in records("fcu")) and
            records("ground")[-1]["value"] == 1 and not records("fcu")[-1]["value"][1],
            name+" mode change while armed or unconfirmed disarm")
    # Check the actual body heading as well as the command mask. Turning during
    # initial alignment is intentional, so measure only the terminal interval.
    entry = phases("LAND_TARGET" if target else "LAND_HOME")
    require(len(entry) == 1 and entry[0]["truth"], name+" missing touchdown entry pose")
    terminal = [e for e in leg if entry[0]["t"] <= e["t"] <= records("fcu")[-1]["t"] and e["truth"]]
    yaw_delta = max(abs(math.degrees(math.remainder(e["truth"][3]-entry[0]["truth"][3], math.tau)))
                    for e in terminal)
    require(yaw_delta <= landing["yaw_tolerance_deg"], name+" excessive terminal rotation")
    for a, b in zip(refs, refs[1:]):
        require(distance(a["xyz"], b["xyz"]) <= .10*landing["max_xy_mps"]+1e-6 and
                a["xyz"][2]-b["xyz"][2] <= .10*landing["descent_mps"]+1e-6,
                name+" excessive reference step")
    if vision:
        detector = Detector(Board(**route.vehicle["board"]))
        calibration = Camera.from_yaml(route.vehicle["camera"]["calibration_file"])
        raw = cv2.imread(str(run/(prefix+"_acquired_raw.png")), cv2.IMREAD_GRAYSCALE)
        debug = cv2.imread(str(run/(prefix+"_acquired_debug.png")))
        require(raw is not None and debug is not None and raw.shape == debug.shape[:2] and
                detector.detect(raw, calibration).camera_m is not None,
                name+" invalid captured acquisition images")
    return dict(camera_frames=len(images), fixed_pad_map=xyz, airframe_xy=aim,
                lock_xy_error_m=lock_error, vision_off_s=off[0]["t"] if vision else None,
                references=len(refs), max_reference_gap_s=max(gaps),
                approach_yaw_deg=heading, measured_yaw_at_descent_deg=actual_heading,
                handoff_z_m=refs[-1]["xyz"][2], rest_z_m=rest_z,
                touchdown_setpoints=len(setpoints), max_down_mps=max(-m["v"][2] for m in setpoints),
                max_touchdown_yaw_change_deg=yaw_delta)


def verify(run):
    events = load_lines(run/"events.jsonl")
    observed = load_lines(run/"observed.jsonl")
    with (run/"trajectory.csv").open() as file:
        trace = list(csv.DictReader(file))
    field = json.loads((run/"field.json").read_text())
    cfg, routes, landing = load_run(run)
    simulation = load_yaml(run/"simulation.yaml")
    returning = cfg["return_after_delivery"]
    vision = cfg["vision_enabled"]
    drop = cfg["drop_enabled"]
    sequence = stages(routes["uav1"], return_after_delivery=returning, drop_enabled=drop)
    begins = [e for e in events if e["event"] == "BEGIN"]
    require([e["stage"] for e in begins] == sequence and events[-1]["event"] == "DONE",
            "unexpected stage sequence")
    require(trace and all(e["event"] not in ("bad_command", "bad_image") for e in observed),
            "missing truth, repeated command or crossed camera")
    start = {e["stage"]: e["t"] for e in begins}
    joints = {}
    for index, stage in enumerate(sequence[:-1]):
        ready = {}
        for e in events:
            if e["step"] != index:
                continue
            if e["event"] == "READY":
                ready[e["vehicle"]] = e
            if e["event"] == "WITHDRAW":
                ready.pop(e["vehicle"], None)
        require(set(ready) == set(NAMES), "premature transition after "+stage)
        if stage.startswith(("OUT_", "BACK_")):
            require(begins[index+1]["t"] >= max(v["t"] for v in ready.values())+cfg["hold_s"]-.01,
                    "hold shortened at "+stage)
        joints[stage] = ready
    closest = min(math.hypot(float(r["x1"])-float(r["x2"]), float(r["y1"])-float(r["y2"])) for r in trace)
    require(closest >= cfg["min_separation_m"], "minimum distance breached")
    delay_start = max(v["t"] for v in joints["RELEASE" if drop else "LAND_TARGET"].values())
    results = dict(vision_enabled=vision, drop_enabled=drop, minimum_separation_m=closest,
                   release_confirmed_s=delay_start if drop else None,
                   return_after_delivery=returning, requested_wait_s=cfg["relaunch_delay_s"] if returning else None,
                   vehicles={})
    for i, name in enumerate(NAMES, 1):
        route = routes[name]
        mine = [v for v in observed if v["name"] == name]

        def records(key):
            return [v for v in mine if v["event"] == key]

        require(field[name]["system"] == i, name+" wrong system")
        if vision:
            require(field[name]["source"] == "/gazebo" and field[name]["topic"] == "/"+name+"/camera/rgb/image_raw"
                    and field[name]["frame"] == name+"/camera_optical_frame", name+" camera namespace")
        target_info = verify_approach(run, name, route, landing, simulation[name], mine, start, target=True, vision=vision)
        plan, home_info = route.outbound, {}
        if returning:
            home_info = verify_approach(run, name, route, landing, simulation[name], mine, start, target=False, vision=vision)
            departure = (*target_info["airframe_xy"], *route.target[2:])
            plan = plan + (departure,) + route.inbound[1:]
        points = records("goal")
        require(len(points) == len(plan), "wrong waypoint count "+name)
        require(len(set(p["id"] for p in points)) == len(points), "duplicate goal stamp")
        reached = {p["value"]: p["t"] for p in records("reached")}
        for order, goal, point in zip([s for s in sequence if s.startswith(("OUT_", "BACK_"))], plan, points):
            stamp = point["id"]
            require(stamp == joints[order][name]["goal"] and stamp in reached and
                    start[order] <= point["t"] <= reached[stamp] <= joints[order][name]["t"]+.06,
                    name+" wrong or missing arrival at "+order)
            require(point["source"] == "/"+name+"/pilot" and same_position(point["xyz"], goal[:3])
                    and abs(math.remainder(point["yaw"]-math.radians(goal[3]), math.tau)) < 1.e-6,
                    name+" route mismatch at "+order)
        servos = records("servo")
        if drop:
            require(len(servos) == 3 and [s["opened"] for s in servos] == [False, True, False] and
                    all(s["ack"] and s["source"] == "/"+name+"/pilot" and
                        s["command"][1:] == servo_angles(route.vehicle["servo"], s["opened"]) for s in servos),
                    name+" incorrect servo order/ack")
            release = servos[1]
            st = release["state"]
            require(st["controller"] == "LANDED" and st["fcu"][:2] == [True, False] and st["ground"] == 1
                    and release["truth"][2] < .09, name+" release without grounded disarm")
            require(release["t"] >= max(v["t"] for v in joints["LAND_TARGET"].values())+
                    cfg["post_disarm_delay_s"]-.01, "premature opening")
            require(servos[2]["t"]-release["t"] >= cfg["open_s"]-.01, "premature close")
            x, y, _, a = release["truth"]
            dx, dy = route.vehicle["servo"]["position_flu_m"][:2]
            outlet = (x+dx*math.cos(a)-dy*math.sin(a), y+dx*math.sin(a)+dy*math.cos(a))
            measured = outlet if vision else (x, y)
        else:
            phases = records("phase")
            require(not servos and not any(v["value"] in ("INIT_CLOSED", "RELEASE", "CLOSE") for v in phases),
                    name+" unexpected servo action")
            locked = next(v for v in phases if v["value"] == "TARGET_LOCKED")
            measured = locked["truth"][:2]
        delivery_error = distance(measured, route.field(route.target))
        require(delivery_error <= cfg["ground_xy_m"], name+" ground truth delivery error")
        controllers = [v for v in records("controller") if v["value"] == "LANDED"]
        flights = []
        for state in records("fcu"):
            if not flights or flights[-1][1] != state["value"][1]:
                flights.append((state["t"], state["value"][1]))
        count = 2 if returning else 1
        require([v for t, v in flights] == [False]+[True, False]*count and len(controllers) == count,
                name+" unexpected flight or disarm count")
        if drop:
            require(flights[2][0] <= release["t"] < servos[2]["t"] < (flights[3][0] if returning else start["COMPLETE"]),
                    "actuator command outside the locked interval")
        else:
            require(flights[2][0] <= locked["t"] < (flights[3][0] if returning else start["COMPLETE"]),
                    name+" target lock outside the disarmed interval")
        arms = [e["value"]*1.e-9 for e in records("arm_request")]
        require(len(arms) == count, name+" unexpected number of arm requests")
        for when, stage in zip(arms, ("ARM_OUT", "ARM_BACK")):
            scheduled = begins[sequence.index(stage)]["execute_at"]
            offer = stage.replace("ARM_", "SYNC_")
            require(scheduled == begins[sequence.index(offer)]["execute_at"] and
                    all(abs(e["arm_at"]-scheduled) < 1.e-7 for e in joints[offer].values()),
                    "joint arming time not acknowledged")
            require(-.001 <= when-scheduled <= .10, "missed scheduled arm time")
        require(float(trace[-1]["z"+str(i)]) < .09 and records("ground")[-1]["value"] == 1, name+" final landing")
        if returning:
            require(arms[1] >= delay_start+cfg["relaunch_delay_s"]-.01, "relaunch delay not respected")
            final_xy = tuple(float(trace[-1][k+str(i)]) for k in "xy")
            home_info["home_error_m"] = distance(final_xy, route.field(simulation[name]["pad_xy_m"]) if vision else route.origin)
            require(home_info["home_error_m"] < .08, name+" final home position")
            home_info["wait_until_rearm_s"] = arms[1]-delay_start
        lifts = [next(float(r["t"]) for r in trace if float(r["t"]) >= t and float(r["z"+str(i)]) > .15)
                 for t in arms]
        results["vehicles"][name] = dict(goals=len(points), release_s=release["t"] if drop else None,
                                         arm_request_s=arms, armed_feedback_s=[t for t, armed in flights if armed],
                                         liftoff_s=lifts, delivery_error_m=delivery_error,
                                         target_approach=target_info, final_disarmed=True, **home_info)
    a, b = results["vehicles"].values()
    for key in ("arm_request_s", "armed_feedback_s", "liftoff_s"):
        results[key[:-2]+"_skew_s"] = [abs(x-y) for x, y in zip(a[key], b[key])]
    require(max(results["arm_request_skew_s"]) < .10, "arming request skew")
    require(max(results["liftoff_skew_s"]) < .4, "liftoff skew")
    return results


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    result = verify(folder)
    (folder/"result.json").write_text(json.dumps(result, indent=2)+"\n")
    if result["return_after_delivery"]:
        print("[SITL] PASS   min distance %.3f m, relaunch skew %.0f ms, home errors %.1f / %.1f mm" %
              (result["minimum_separation_m"], result["arm_request_skew_s"][1]*1000,
               *(v["home_error_m"]*1000 for v in result["vehicles"].values())))
    else:
        print("[SITL] PASS   both aircraft finished disarmed at target, no rearm")
