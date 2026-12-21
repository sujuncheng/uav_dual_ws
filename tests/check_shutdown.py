#!/usr/bin/env python3
"""Interrupt an active simulation, immediately reopen check-only, interrupt again."""
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def exercise(flying):
    args = ["bash", "start_sim.sh", "--gui", "--view", "raw"]
    if not flying:
        args.extend(["--check", "--keep-open"])
    env = dict(os.environ, DUAL_VIRTUAL_SCREEN="1", DUAL_CHECK_GUI="0", DUAL_SIM_FAULT="none")
    mode = "flight" if flying else "check"
    transcript = ROOT/"logs"/("shutdown_"+mode+".log")
    with transcript.open("w") as output:
        child = subprocess.Popen(args, cwd=ROOT, start_new_session=True, env=env,
                                 stdout=output, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic()+100.
            while time.monotonic() < deadline and child.poll() is None:
                text = transcript.read_text()
                if ("OUT_2" if flying else "Ctrl+C") in text:
                    break
                time.sleep(.2)
            else:
                raise RuntimeError("No valid session. Inspect "+str(transcript))
            folder = Path(text.splitlines()[0].split(" ", 1)[1])
            require(folder.parent == ROOT/"logs", "Unexpected run directory")
            if not flying:
                require("CHECK PASS" in text and not (folder/"pilots.log").exists(),
                        "Check-only started a flight")
            start = time.monotonic()
            os.killpg(child.pid, signal.SIGINT)
            require(child.wait(timeout=30) == 130, "Missing normal interrupt status")
            elapsed = time.monotonic()-start
            require("[SITL] exit=130 " in transcript.read_text(), "Cleanup did not finish")
            for log in ("platform.log", "pilots.log") if flying else ("platform.log",):
                data = (folder/log).read_text()
                require(not any(s in data for s in ("escalating to", "XIO:", "SIGKILL", "Assertion `")),
                        "Unexpected process exit in "+str(folder/log))
            require(subprocess.call(["flock", "-n", str(ROOT/"logs/sitl.lock"), "true"]) == 0,
                    "Lock retained after interruption")
            print("[shutdown]", mode, "PASS %.2fs" % elapsed, folder, flush=True)
        finally:
            if child.poll() is None:
                child.terminate()
                child.wait(timeout=30)


if __name__ == "__main__":
    (ROOT/"logs").mkdir(exist_ok=True)
    exercise(True)
    exercise(False)
