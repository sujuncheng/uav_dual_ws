#!/usr/bin/env python3
"""Optional GUI regression, confined to the private Xvfb display created by session.sh."""
import ctypes
import json
import os
from pathlib import Path
import re
import subprocess
import time

from PyQt5.QtWidgets import QApplication
import rosgraph


def main():
    if (os.environ.get("DUAL_VIRTUAL_SCREEN") != "1" or os.environ.get("DISPLAY") != ":99" or
            os.geteuid() != 0 or Path("/proc/self/uid_map").read_text().split()[2:] != ["1"]):
        raise RuntimeError("GUI capture only on the private simulation display")
    run = Path(os.environ["DUAL_SITL_RUN"])
    app = QApplication([])
    screen = app.primaryScreen()
    x11 = ctypes.cdll.LoadLibrary("libX11.so.6")
    x11.XOpenDisplay.restype = ctypes.c_void_p
    display = ctypes.c_void_p(x11.XOpenDisplay(None))
    saved = set()
    master = rosgraph.Master("/gui_test")
    deadline = time.monotonic()+220
    layout = None
    while time.monotonic() < deadline:
        app.processEvents()
        time.sleep(.15)
        path = run/"events.jsonl"
        if not path.exists() or not path.stat().st_size:
            continue
        stage = json.loads(path.read_text().splitlines()[-1])["stage"]
        if layout is None:
            windows = subprocess.check_output(["xwininfo", "-root", "-tree"], text=True)
            (run/"windows.txt").write_text(windows)
            names = ["Gazebo", "UAV1 / RGB", "UAV1 / ArUco", "UAV2 / RGB", "UAV2 / ArUco"]
            by_title = {title: int(handle, 16) for handle, title in
                        re.findall(r'^     (0x[0-9a-f]+) "([^"]+)"', windows, re.M)}
            if not set(names).issubset(by_title):
                continue
            layout = [(0, 0, 2200, 946), (0, 948, 548, 424), (550, 948, 548, 424),
                      (1100, 948, 548, 424), (1650, 948, 548, 424)]
            for title, rect in zip(names, layout):
                handle = by_title[title]
                x11.XMoveResizeWindow(display, handle, *rect)
                x11.XRaiseWindow(display, handle)
            x11.XSync(display, False)
            print("Verified Gazebo and four rqt windows")
        key = {"OUT_3": "route", "VISUAL_LAND": "landing"}.get(stage)
        if key and key not in saved:
            topics = dict(master.getSystemState()[1])
            selected = {"/"+name+"/"+topic: topics.get("/"+name+"/"+topic, [])
                        for name in ("uav1", "uav2") for topic in ("camera/rgb/image_raw", "precision/debug_image")}
            if not all(any("rqt" in node.lower() for node in connections) for connections in selected.values()):
                print("No rqt subscriber yet", selected)
                continue
            time.sleep(1.25 if key == "landing" else .45)
            frame = screen.grabWindow(0, 0, 0, 2200, 1372)
            if not frame.save(str(run/(key+"_windows.png"))):
                raise RuntimeError("Could not save GUI frame")
            (run/"gui_topics.json").write_text(json.dumps(selected, indent=2))
            saved.add(key)
            if len(saved) == 2:
                print("GUI PASS")
                return
    raise RuntimeError("GUI test incomplete")


if __name__ == "__main__":
    main()
