#!/usr/bin/env python3
"""Build a portable, offline playback from one validated dual SITL run."""
import argparse
import csv
import json
from pathlib import Path

import yaml


def lines(path):
    with path.open() as source:
        for line in source:
            yield json.loads(line)


def payload(run):
    result = json.loads((run/"result.json").read_text())
    cfg = yaml.safe_load((run/"mission.yaml").read_text())
    vision = cfg.get("vision_enabled", True)
    pads = yaml.safe_load((run/"simulation.yaml").read_text())
    flights = []
    for name in ("uav1", "uav2"):
        aircraft = cfg[name]
        x, y = aircraft["origin_xy_m"]

        def world(p):
            return [round(x+p[0], 4), round(y+p[1], 4)]

        obs = [e for e in lines(run/"observed.jsonl") if e["name"] == name]
        states = []
        for event in obs:
            key = event["event"]
            if key in ("fcu", "phase", "ground", "vision"):
                value = event["value"]
            elif key == "servo":
                value = [event["opened"], event["command"][1+aircraft["servo"]["channel"]]]
            else:
                continue
            states.append([round(event["t"], 3), key, value])
        goals = [world(e["xyz"]) for e in obs if e["event"] == "goal"]
        home = world(pads[name]["pad_xy_m"]) if vision else [x, y]
        flights.append(dict(goals=goals[:len(aircraft["waypoints"])+1], pad=home,
                            target=world(aircraft["target"]), states=states, metrics=result["vehicles"][name]))
    gates = [[round(e["t"], 3), e["stage"], e["event"], e.get("vehicle")]
             for e in lines(run/"events.jsonl")]
    with (run/"trajectory.csv").open() as file:
        data = [[round(float(v), 4) for v in row[:7]] for row in list(csv.reader(file))[1:]]
    if not data or gates[-1][2] != "DONE":
        raise ValueError("A complete, verified SITL session is required")
    return dict(flights=flights, gates=gates, samples=data, hold=cfg["hold_s"],
                returning=cfg.get("return_after_delivery", True), vision=vision, drop=result.get("drop_enabled", True),
                delay=cfg["relaunch_delay_s"], closest=result["minimum_separation_m"])


def generate(run, out):
    template = Path(__file__).with_name("replay.html").read_text()
    data = json.dumps(payload(run), allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    out.write_text(template.replace("__FLIGHT_DATA__", data))
    print("[SITL] 回放", out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("out", type=Path, nargs="?")
    args = parser.parse_args()
    generate(args.run, args.out or args.run/"replay.html")
