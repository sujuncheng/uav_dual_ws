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
        "no_sync": ("SYNC_BACK", "Missing joint arming confirmation"),
        "no_pad": ("ACQUIRE", "No stable landing pad"),
    }[fault]
    last = events[-1]
    require(last["event"] == "ABORT" and last["stage"] == stage and symptom in last["reason"],
            "expected "+fault+" at "+stage)
    summary = dict(fault=fault, stage=last["stage"], reason=last["reason"], vehicles={})
    for name in NAMES:
        mine = [e for e in observed if e["name"] == name]
        servos = [e for e in mine if e["event"] == "servo"]
        states = [e["value"] for e in mine if e["event"] == "controller"]
        goals = [e for e in mine if e["event"] == "goal"]
        images = [e for e in mine if e["event"] == "image"]
        count = len(cfg[name]["waypoints"])+1
        require(all(e["event"] not in ("velocity", "bad_command", "bad_image") for e in mine),
                name+" continued after "+fault)
        require(any(e.get("value") == "ABORT" for e in mine), "missing local abort")
        if fault == "link_loss":
            require(len(goals) == 2 and states[-1] == "PAUSED" and len(servos) == 1 and not servos[0]["opened"],
                    name+" did not pause at second goal")
        elif fault == "no_ack":
            require(len(goals) == count and states[-1] == "LANDED" and
                    [e["opened"] for e in servos] == [False, True] and
                    servos[-1]["ack"] == (name == "uav1") and not servos[-1]["state"]["fcu"][1] and
                    not any(e.get("value") == "ARM_BACK" for e in mine), "retry or unexpected takeoff")
        elif fault == "no_sync":
            require(len(goals) == count and len(servos) == 3 and not servos[-1]["opened"] and
                    len([e for e in mine if e["event"] == "arm_request"]) == 1 and
                    [e for e in mine if e["event"] == "fcu"][-1]["value"][1] is False and
                    states[-1] == "WAIT_OFFBOARD", name+" armed without peer time confirmation")
        else:
            pads = [e for e in mine if e["event"] == "pad"]
            require(len(pads) == (1 if name == "uav1" else 0) and
                    not [e for e in mine if e["event"] == "vision"][-1]["value"],
                    name+" acquisition did not stop cleanly")
            require(len(goals) == 2*count and states[-1] == "PAUSED" and states.count("LANDING") == 1 and
                    bool(images) == (name == "uav1") and len(servos) == 3, "unverified visual hold")
        summary["vehicles"][name] = dict(
            controller=states[-1], goals=len(goals),
            arm_requests=sum(e["event"] == "arm_request" for e in mine),
            last_armed=[e for e in mine if e["event"] == "fcu"][-1]["value"][1],
            open_commands=sum(s["opened"] for s in servos),
            confirmed_opens=sum(s["opened"] and s["ack"] for s in servos),
            valid_camera_frames=len(images),
            visual_commands=sum(e["event"] == "velocity" for e in mine))
    (run/"fault_result.json").write_text(json.dumps(summary, indent=2)+"\n")
    print("[SITL] fault passed", fault, last["reason"])


if __name__ == "__main__":
    verify(Path(sys.argv[1]), sys.argv[2])
