#!/usr/bin/env python3
"""Exercise a real, paused, resumed and manually triggered dual SITL without contacting host ROS."""
import os
from pathlib import Path
import subprocess
import tempfile
import time

import yaml

from check_shutdown import require, ROOT


def run():
    source = ROOT/"src/dual_mission/config"
    logs = ROOT/"logs"
    logs.mkdir(exist_ok=True)
    transcript = logs/"manual_test.log"
    env = dict(os.environ, DUAL_SIM_FAULT="none", DUAL_CHECK_GUI="0", ROS_IP="127.0.0.1",
               ROS_MASTER_URI="http://127.0.0.1:11321")
    for key in ("ROS_HOSTNAME", "ROS_NAMESPACE", "HTTP_PROXY", "HTTPS_PROXY", "http_proxy", "https_proxy"):
        env.pop(key, None)

    def command(args, ok=True):
        proc = subprocess.run(args, cwd=ROOT, capture_output=True, text=True, env=env, timeout=15)
        require((proc.returncode == 0) == ok, str(args) + ": " + proc.stdout + proc.stderr)
        return proc.stdout

    start = ["bash", "start_sim.sh"]
    with tempfile.TemporaryDirectory(dir=logs) as tmp, transcript.open("w") as out:
        field = yaml.safe_load((source/"simulation.yaml").read_text())
        field["sim_auto_start"] = False
        config = Path(tmp)/"manual.yaml"
        config.write_text(yaml.safe_dump(field))
        child = subprocess.Popen(start+["--headless", "--simulation", str(config)], cwd=ROOT, env=env,
                                 start_new_session=True, stdout=out, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic()+100
            while "等待启动" not in transcript.read_text():
                require(time.monotonic() < deadline and child.poll() is None, "See "+str(transcript))
                time.sleep(.2)
            pid = (logs/"sitl.lock").read_text().strip()
            require(pid.isdecimal() and os.path.samefile("/proc/"+pid+"/fd/9", logs/"sitl.lock")
                    and not os.path.samefile("/proc/"+pid+"/ns/net", "/proc/self/ns/net"), "Wrong simulation")
            enter = ["nsenter", "--target", pid, "--user", "--net", "--preserve-credentials", "--"]
            folder = Path(transcript.read_text().splitlines()[0].split(" ", 1)[1])
            command(start+["--headless"], ok=False)
            command(enter+["rosservice", "call", "/gazebo/pause_physics"])
            time.sleep(1.)
            reply = command(start+["--start"], ok=False)
            require("success: False" in reply, "A paused world must reject the trigger")
            command(enter+["rosservice", "call", "/gazebo/unpause_physics"])
            delay = yaml.safe_load((source/"mission.yaml").read_text())["startup_timeout_s"]+2.
            print("[manual] waiting beyond startup timeout %.1fs" % delay, flush=True)
            time.sleep(delay)
            nodes = command(enter+["rosnode", "list"]).splitlines()
            for name in ("uav1", "uav2"):
                require("/"+name+"/mavros" in nodes and "/"+name+"/vision" in nodes, "Platform died")
                state = command(enter+["rostopic", "echo", "-n1", "/"+name+"/mavros/state"])
                require("connected: True" in state and "armed: False" in state, name+" not disarmed")
            require(not any(x.endswith(("/pilot", "/leader", "/uav_ctrl_node", "/recorder")) for x in nodes)
                    and not (folder/"pilots.log").exists(), "Mission started during wait")
            require("success: True" in command(start+["--start"]), "Manual start not accepted")
            command(start+["--start"], ok=False)
            require(child.wait(timeout=260) == 0 and "[SITL] PASS" in transcript.read_text(),
                    "Mission failed: "+str(transcript))
            command(start+["--start"], ok=False)
            print("[manual] PASS", folder)
        finally:
            if child.poll() is None:
                child.terminate()
                child.wait(timeout=30)


if __name__ == "__main__":
    run()
