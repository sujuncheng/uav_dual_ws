#!/usr/bin/env python3
"""A negative case passes only if each vehicle really stopped at the expected barrier."""
import json
from pathlib import Path
import sys

from check_sitl import load_lines, require
from dual_mission.plan import NAMES
from precision_vision.model import load_yaml


def verify(run, fault):
    events = load_lines(run/"events.jsonl")
    observed = load_lines(run/"observed.jsonl")
    cfg = load_yaml(run/"mission.yaml")
    stage, symptom = {
        "link_loss": ("OUT_2", "uav2 did not enter"),
        "no_ack": ("RELEASE", "Servo ACK missing"),
        "no_health": ("OFFBOARD_BACK", "PX4 battery unhealthy"),
        "no_sync": ("SYNC_BACK", "Missing joint arming confirmation"),
        "ref_loss": ("VISUAL_LAND", "Lost POSE_REF"),
        "no_pad": ("ACQUIRE", "No stable landing pad"),
        "no_target_pad": ("ACQUIRE_TARGET", "No stable landing pad"),
    }[fault]
    last = events[-1]
    require(last["event"] == "ABORT" and last["stage"] == stage and symptom in last["reason"],
            "expected "+fault+" at "+stage)
    summary = dict(fault=fault, stage=last["stage"], reason=last["reason"], vehicles={})
    home_fault = fault in ("ref_loss", "no_pad")
    if home_fault:
        restart, = [e["t"] for e in events if e["stage"] == "RESTART" and e["event"] == "BEGIN"]
    for name in NAMES:
        mine = [e for e in observed if e["name"] == name]
        servos = [e for e in mine if e["event"] == "servo"]
        states = [e["value"] for e in mine if e["event"] == "controller"]
        require("LANDING" not in states, name+" unexpected AUTO.LAND request")
        goals = [e for e in mine if e["event"] == "goal"]
        images = [e for e in mine if e["event"] == "image"]
        count = len(cfg[name]["waypoints"])+1
        require(all(e["event"] not in ("velocity", "bad_command", "bad_image") for e in mine),
                name+" continued after "+fault)
        require(any(e.get("value") == "ABORT" for e in mine), "missing local abort")
        if home_fault:
            require(states.count("POSE_REF") == 2 and states.count("TOUCHDOWN") == 1 and
                    len(servos) == 3 and any(e.get("value") == "TARGET_LOCKED" for e in mine),
                    name+" missing successful visual delivery before home fault")
        leg = [e for e in mine if not home_fault or e["t"] >= restart]
        refs = [e for e in leg if e["event"] == "reference"]
        if fault == "link_loss":
            require(not refs and "POSE_REF" not in states, name+" premature reference")
        elif fault in ("no_ack", "no_sync", "no_health"):
            require(refs and states.count("POSE_REF") == 1 and states.count("TOUCHDOWN") == 1 and
                    any(e.get("value") == "TARGET_LOCKED" for e in mine), name+" missing visual delivery")
        if fault == "ref_loss":
            require(len(goals) == 2*count and refs and
                    not any(e.get("value") == "LAND_HOME" for e in mine),
                    name+" skipped approach, resumed, or landed after stream loss")
            if name == "uav2":
                require(any(e["yaw"] is None for e in refs) and
                        refs[-1]["xyz"][2] < refs[0]["xyz"][2]-.03, "no real descent before cutoff")
                require(states[-1] == "HOVER" and "Position reference expired" in
                        (run/"uav2_back.log").read_text(), "uav2 watchdog did not hold")
                hold = [e["t"] for e in mine if e["event"] == "controller" and e["value"] == "HOVER"][-1]
                require(refs[-1]["t"] < hold, "uav2 resumed after fallback")
                summary["stream_cut"] = dict(vehicle=name, last_reference_s=refs[-1]["t"],
                                             fallback_s=hold, last_reference_z_m=refs[-1]["xyz"][2])
            else:
                require(states[-1] == "PAUSED", "peer did not abort its reference stream")
        elif fault == "link_loss":
            require(len(goals) == 2 and states[-1] == "PAUSED" and len(servos) == 1 and not servos[0]["opened"],
                    name+" did not pause at second goal")
        elif fault == "no_ack":
            require(len(goals) == count and states[-1] == "LANDED" and
                    [e["opened"] for e in servos] == [False, True] and
                    servos[-1]["ack"] == (name == "uav1") and not servos[-1]["state"]["fcu"][1] and
                    not any(e.get("value") == "ARM_BACK" for e in mine), "retry or unexpected takeoff")
        elif fault in ("no_sync", "no_health"):
            require(len(goals) == count and len(servos) == 3 and not servos[-1]["opened"] and
                    len([e for e in mine if e["event"] == "arm_request"]) == 1 and
                    [e for e in mine if e["event"] == "fcu"][-1]["value"][1] is False and
                    states[-1] == "WAIT_OFFBOARD", name+" armed without joint readiness")
        else:
            require(refs and states.count("POSE_REF") == (2 if home_fault else 1) and
                    all(e["xyz"][2] == refs[0]["xyz"][2] and e["yaw"] == refs[0]["yaw"] for e in refs)
                    and not any(e.get("value") in ("ALIGN", "DESCEND", "LAND_TARGET", "LAND_HOME") for e in leg),
                    name+" started final approach without joint pad lock")
            if name == "uav2":
                require(all(e["xyz"] == refs[0]["xyz"] for e in refs), "moved without a board")
            pads = [e for e in leg if e["event"] == "pad"]
            require(len(pads) == (1 if name == "uav1" else 0) and
                    not [e for e in mine if e["event"] == "vision"][-1]["value"],
                    name+" acquisition did not stop cleanly")
            require(len(goals) == (2 if home_fault else 1)*count and states[-1] == "PAUSED" and
                    states.count("TOUCHDOWN") == int(home_fault) and
                    any(e["event"] == "image" for e in leg) == (name == "uav1") and
                    len(servos) == (3 if home_fault else 1) and
                    (home_fault or not any(s["opened"] for s in servos)), "unverified visual hold")
        summary["vehicles"][name] = dict(
            controller=states[-1], goals=len(goals),
            arm_requests=sum(e["event"] == "arm_request" for e in mine),
            last_armed=[e for e in mine if e["event"] == "fcu"][-1]["value"][1],
            open_commands=sum(s["opened"] for s in servos),
            confirmed_opens=sum(s["opened"] and s["ack"] for s in servos),
            valid_camera_frames=len(images),
            visual_commands=len(refs))
    (run/"fault_result.json").write_text(json.dumps(summary, indent=2)+"\n")
    print("[SITL] fault passed", fault, last["reason"])


if __name__ == "__main__":
    verify(Path(sys.argv[1]), sys.argv[2])
