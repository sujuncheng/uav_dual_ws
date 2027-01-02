"""End-to-end hardware interface test under tests/run_physical_mock.sh only."""
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

import rosgraph

from bench_profile import TARGET_REST_Z, bench_pads
from dual_mission.plan import NAMES
from dual_mission.site import load_site


def check(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def inspect_graphs(masters, vision=True):
    for name in NAMES:
        pubs = dict(masters[name].getSystemState()[0])
        index = name[-1]
        for endpoint in ("raw", "info"):
            check(pubs.get("/down"+index+"/"+endpoint, []) == (["/uav_cam_node"] if vision else []),
                  "Wrong camera profile")
        if not vision:
            check(not pubs.get("/precision/target") and not pubs.get("/precision/camera_ready"),
                  "Unexpected vision publishers")
        check(not pubs.get("/usb_cam/image_raw"), "Unexpected fallback to default image topic")
        check(pubs.get("/dual/step") == ["/leader"], "Missing leader")
        check(pubs.get("/uav2/progress") == ["/uav2/pilot"], "Missing peer progress")
        check(bool(pubs.get("/uav1/progress")) == (name == "uav1"), "Unexpected uav1 export")
        check(pubs.get("/uav_ctrl/cmd_pose") == ["/"+name+"/pilot"], "Foreign flight publisher")
        check(pubs.get("/uav_ctrl/cmd_touchdown") == ["/"+name+"/pilot"], "Foreign touchdown stream")
        check(pubs.get("/uav_ctrl/cmd_pose_ref") == ["/"+name+"/pilot"], "Foreign position stream")
        check(not pubs.get("/uav_ctrl/cmd_vel"), "Unexpected velocity publisher")
        check(pubs.get("/uav_servo/command") == ["/"+name+"/pilot"], "Foreign servo publisher")
        check(pubs.get("/mavros/setpoint_raw/local") == ["/uav_ctrl_node"], "Foreign controller")


def main(other, run, mode):
    check({s[1] for s in socket.if_nameindex()} == {"lo", "dual1"}
          and Path("/proc/self/uid_map").read_text().split()[2:] == ["1"]
          and not os.path.samefile("/proc/self/ns/net", "/proc/%s/ns/net" % other),
          "Requires two private network namespaces")
    site = load_site("/tmp/dual_bench")
    check([site.team[n]["ip"] for n in NAMES] == ["192.0.2.11", "192.0.2.12"], "Unexpected test hosts")
    masters = {n: rosgraph.Master("/test", site.master(n)) for n in NAMES}
    children = {}

    def launch(name, label, *args):
        ip = site.team[name]["ip"]
        env = dict(os.environ, ROS_MASTER_URI=site.master(name), ROS_IP=ip, ROS_HOME="/tmp/ros_"+name)
        if args[:2] == ("bash", "start_physical.sh"):
            env.update(ROS_MASTER_URI="http://127.0.0.1:11555", ROS_IP="192.0.2.99",
                       ROS_HOSTNAME="invalid.host", ROS_NAMESPACE="/stale", ROS_IPV6="on")
        prefix = [] if name == "uav1" else ["nsenter", "--target", other, "--net", "--"]
        # Each process must cope with having no copy of the peer's entire hardware profile.
        peer = "uav2" if name == "uav1" else "uav1"
        prefix.extend(["unshare", "--mount", "--", "bash", "-ec",
                       'mount -t tmpfs tmpfs "$1"; shift; exec "$@"',
                       "bench", str(site.base_vehicle(peer))])
        path = run/(name+"_"+label+".log")
        with path.open("w") as output:
            proc = subprocess.Popen(prefix+list(args), env=env, stdout=output, stderr=subprocess.STDOUT,
                                    start_new_session=True)
        children[path] = proc
        return proc

    def healthy():
        for path, child in children.items():
            if child.poll() is not None:
                raise RuntimeError(path.name+" exited: "+path.read_text()[-1050:])

    def controller(name, label):
        return launch(name, label, "roslaunch", "--wait", "uav_ctrl", "ctrl.launch",
                      "config_file:="+str(site.control_file(name)), "if_physical:=true",
                      "sim_auto_start:=false")

    def wait_ok(child):
        code = child.wait(timeout=25)
        path = next(p for p, c in children.items() if c is child)
        check(code == 0, path.name+" failed: "+path.read_text()[-1300:])
        del children[path]

    if mode in ("--auto", "--handover-fault", "--arm-reject"):
        return automatic(site, run, launch, masters, None if mode == "--auto" else mode[2:])
    for name in NAMES:
        launch(name, "master", "roscore", "-p", "11311")
    start = time.monotonic()
    while True:
        healthy()
        try:
            if all(masters[n].getUri().rstrip("/") == site.master(n) and masters[n].hasParam("/run_id")
                   for n in NAMES):
                break
        except OSError:
            pass
        check(time.monotonic()-start < 10., "ROS masters unavailable")
        time.sleep(.1)

    controllers = {}
    for name in NAMES:
        for node in ("mavros", "uav_cam_node", "precision_vision", "uav_servo_serial"):
            launch(name, node, sys.executable, "tests/mock_devices.py", name, node)
    time.sleep(2.)
    healthy()
    ctrl_start = launch("uav1", "controller_cli", "bash", "start_physical.sh", "--controller", "uav1",
                        str(site.folder))
    wait_ok(ctrl_start)
    controllers["uav2"] = controller("uav2", "out")
    deadline = time.monotonic()+35.
    while True:
        healthy()
        if all("/uav_ctrl/state" in dict(m.getSystemState()[0]) for m in masters.values()):
            break
        check(time.monotonic() < deadline, "Controllers did not register")
        time.sleep(.2)
    time.sleep(1.5)
    entry = ("bash", "start_physical.sh")
    folder = str(site.folder)
    checks = [launch(n, "check", *entry, "--check", n, folder) for n in NAMES]
    for child in checks:
        wait_ok(child)
    print("[mock] independent masters, fresh grounded checks PASS")
    # Exercise diagnostics before verification, and prove flight remains blocked.
    mission = site.folder/"mission.yaml"
    verified = mission.read_text()
    mission.write_text(verified.replace("physical_verified: true", "physical_verified: false"))
    refused = launch("uav1", "unverified", *entry, "--pilot", "uav1", folder, "blocked")
    check(refused.wait(timeout=10) != 0, "Unverified pilot accepted")
    check("physical_verified" in (run/"uav1_unverified.log").read_text(), "Wrong refusal reason")
    del children[run/"uav1_unverified.log"]
    pair = [launch(n, "pair", *entry, "--check-pair", n, folder) for n in NAMES]
    for child in pair:
        wait_ok(child)
    for name in NAMES:
        check("双向通信通过" in (run/(name+"_pair.log")).read_text(), "Pair diagnostic failed")
        check("servo (" not in (run/(name+"_uav_servo_serial.log")).read_text(), "Servo output in check")
        check(not set(dict(masters[name].getSystemState()[0])).intersection(
            {"/uav_ctrl/cmd_pose", "/uav_ctrl/cmd_pose_ref", "/uav_ctrl/cmd_touchdown", "/uav_ctrl/cmd_vel"}), "Flight output in check")
    mission.write_text(verified)
    print("[mock] unverified flight rejected, both non-actuating field diagnostics PASS")
    pilots = [launch(n, "pilot", *entry, "--pilot", n, folder, "bench") for n in NAMES]
    time.sleep(3.)
    healthy()
    leader = launch("uav1", "leader", *entry, "--leader", folder, "bench")
    replaced = set()
    inspected = False
    while leader.poll() is None:
        for name in NAMES:
            if name in replaced or not (site.folder/name/"replace").is_file():
                continue
            print("[mock] replacing terminal controller", name)
            if name == "uav1":
                # The real --controller wrapper detaches roslaunch. Retire only the mocked LANDED node.
                stop = launch(name, "retire", "rosnode", "kill", "/uav_ctrl_node")
                wait_ok(stop)
                time.sleep(.6)
            else:
                old = controllers[name]
                old.send_signal(signal.SIGINT)
                wait_ok(old)
            controllers[name] = controller(name, "back")
            replaced.add(name)
        if not inspected and "MANUAL_OUT" in (run/"uav1_leader.log").read_text():
            inspect_graphs(masters)
            inspected = True
            print("[mock] cross-master topic isolation PASS")
        for c in pilots:
            if c.poll() not in (None, 0):
                wait_ok(c)
        time.sleep(.1)
    wait_ok(leader)
    for child in pilots:
        wait_ok(child)
    check(replaced == set(NAMES) and inspected, "Skipped handover")
    path = Path("logs/physical_leader")/site.authorize("bench")/"events.jsonl"
    verify_result(site, path, run, controllers)


def automatic(site, run, launch, masters, fault):
    entry = ("bash", "start_physical.sh")
    mission = site.folder/"mission.yaml"
    original = mission.read_text()
    mission.write_text(original.replace("physical_verified: true", "physical_verified: false"))
    for name in NAMES:
        check(launch(name, "ip", *entry, "--network").wait(10) == 0, "Network identity failed")
        env = (run/(name+"_ip.log")).read_text()
        check("[network] "+name+" " in env and "ROS_MASTER_URI="+site.master(name) in env,
              "Wrong local master")
    check(launch("uav1", "wrong", *entry, "--check", "uav2").wait(10) != 0, "Wrong airframe accepted")
    check("本机为 uav1" in (run/"uav1_wrong.log").read_text(), "Wrong refusal reason")
    check(launch("uav1", "blocked", *entry).wait(10) != 0 and
          "physical_verified" in (run/"uav1_blocked.log").read_text(), "Unverified task accepted")
    check(not list(Path("logs").glob("deploy_*")), "Unverified startup touched devices")
    print("[mock] IP discovery, stale shell environment and startup guards PASS")
    for label, options in (("prepare", ["--prepare"]), ("auto", [])):
        tasks = {}
        expect_abort = fault and label == "auto"
        if expect_abort:
            (site.folder/fault).touch()
        for name in (("uav1", "uav2") if label == "prepare" else ("uav2", "uav1")):
            tasks[name] = launch(name, label, *entry, *options)
            if len(tasks) == 1:
                time.sleep(2.)
        checked = False
        deadline = time.monotonic()+100.
        while True:
            for name, task in tasks.items():
                if not expect_abort and task.poll() not in (None, 0):
                    raise RuntimeError(name+" "+label+" failed: "+(run/(name+"_"+label+".log")).read_text()[-1600:])
            if label == "auto" and not checked and "MANUAL_OUT" in (run/"uav1_auto.log").read_text():
                inspect_graphs(masters, site.cfg["vision_enabled"])
                checked = True
                print("[mock] two one-command starts, cross-master topic isolation PASS")
            if all(t.poll() is not None for t in tasks.values()):
                check(all(t.returncode == (1 if expect_abort else 0) for t in tasks.values()),
                      "Unexpected exit status in "+label)
                break
            check(time.monotonic() < deadline, "Timed out in "+label)
            time.sleep(.1)
        for name in NAMES:
            output = (run/(name+"_"+label+".log")).read_text()
            check("双向通信通过" in output, "Missing pair check")
            if label == "prepare":
                check("servo (" not in (run/(name+"_uav_servo_serial.log")).read_text(), "Servo output in check")
                check(not list(Path("logs").glob("physical_*/**/events.jsonl")), "Unexpected mission")
            else:
                returning = site.cfg["return_after_delivery"]
                check(checked and output.count("仅更换本次启动的控制器") == int(returning), "Wrong replacement count")
                check("MANUAL_OUT" in output and ("OFFBOARD_BACK" in output) == returning
                      and "MANUAL_BACK" not in output, "Unexpected launch sequence")
            if expect_abort and name == {"handover-fault": "uav2", "arm-reject": "uav1"}[fault]:
                evidence = "landed_state=2" if fault == "handover-fault" else "armed=True mode=OFFBOARD"
                check("保留进程" in output and evidence in output, "Missing evidence for retained controller")
                check(masters[name].lookupNode("/uav_ctrl_node"), "Discarded active controller")
                continue
            try:
                masters[name].getUri()
            except OSError:
                pass
            else:
                raise RuntimeError("Owned roscore still running after "+label)
        if label == "prepare":
            print("[mock] unattended paired field diagnostics, no actuator writes, clean shutdown PASS")
            mission.write_text(original)
    path, = Path("logs/physical_leader").glob("*/events.jsonl")
    for name in NAMES:
        check((Path("logs/physical_"+name)/path.parent.name).is_dir(), "Different pilot session")
    check(path.parent.name.endswith("_"+site.digest), "Wrong profile digest")
    if fault:
        return verify_handover_abort(path, run, fault)
    verify_result(site, path, run)


def verify_handover_abort(path, run, fault):
    (run/"events.jsonl").write_bytes(path.read_bytes())
    events = [json.loads(line) for line in path.read_text().splitlines()]
    if fault == "handover-fault":
        stage, reason = "OFFBOARD_BACK", "Ground status withdrawn"
        check([e["vehicle"] for e in events if e["stage"] == stage and e["event"] == "READY"]
              == ["uav2"], "Expected only uav2 to be ready")
    else:
        stage, reason = "ARM_BACK", "PX4 rejected return arm"
    check(events[-1]["stage"] == stage and events[-1]["event"] == "ABORT"
          and reason in events[-1]["reason"], "Missing joint abort reason")
    check(not any(e["stage"].startswith("BACK_") for e in events), "Unexpected return stage")
    for name in NAMES:
        log = (run/(name+"_auto.log")).read_text()
        check("双机任务中止" in log and "map goal" not in log.split("[precision] OFFBOARD_BACK")[-1],
              "Missing pilot warning or unexpected goal")
        report = (Path("logs/physical_"+name)/path.parent.name/"abort.txt").read_text()
        check(stage in report and reason in report, "Missing local diagnostic")
        io, = [p for p in Path("logs").glob("deploy_"+name+"_*/lio.log") if (p.parent/"pilot.log").exists()]
        check(io.read_text().count("arm request") == (0 if fault == "handover-fault" else 1),
              "Unexpected or repeated arming")
    print("[mock] PASS ", fault, "both aborted without return goals or retries")


def verify_result(site, path, run, controllers=None):
    events = [json.loads(line) for line in path.read_text().splitlines()]
    (run/"events.jsonl").write_bytes(path.read_bytes())
    check(events[-1]["event"] == "DONE", "No completed flight")
    begins = {e["stage"]: e["t"] for e in events if e["event"] == "BEGIN"}
    returning = site.cfg["return_after_delivery"]
    if returning:
        check(begins["OFFBOARD_BACK"]-begins["RELEASE"] >= site.cfg["relaunch_delay_s"], "Early return")
    else:
        check(list(begins)[-5:] == ["ACQUIRE_TARGET", "LAND_TARGET", "RELEASE", "CLOSE", "COMPLETE"],
              "Missing delivery or unexpected return")
        for stage in ("CLOSE", "COMPLETE"):
            check({e["vehicle"] for e in events if e["stage"] == stage and e["event"] == "READY"} == set(NAMES),
                  "Missing paired completion")
    check(not {"ARM_OUT", "OFFBOARD_OUT", "SYNC_OUT", "MANUAL_BACK"}.intersection(begins),
          "Wrong manual/automatic launch boundary")
    if returning:
        schedule, = [e["execute_at"] for e in events if e["event"] == "BEGIN" and e["stage"] == "SYNC_BACK"]
        ready = [e for e in events if e["event"] == "READY" and e["stage"] == "ARM_BACK"]
        check({e["vehicle"] for e in ready} == set(NAMES), "Missing armed feedback")
    for name in NAMES:
        servo = (run/(name+"_uav_servo_serial.log")).read_text().splitlines()
        opened = "(0, 90, 90)" if name == "uav1" else "(90, 12, 90)"
        check([s for s in servo if s.startswith("servo ")] == ["servo (90, 90, 90)", "servo "+opened,
                                                               "servo (90, 90, 90)"], "Wrong local servo sequence")
        if controllers:
            fcu_log = run/(name+"_mavros.log")
            check(controllers[name].poll() is None, "Mission stopped the external controller")
        else:
            fcu_log, = [p for p in Path("logs").glob("deploy_"+name+"_*/lio.log")
                        if (p.parent/"pilot.log").exists()]
        log = fcu_log.read_text().splitlines()
        land = [tuple(map(float, s.split()[2:])) for s in log if s.startswith("offboard descent ")]
        route = site.routes[name]
        if name == "uav1":
            for stage in (("OUT_2", "BACK_2") if returning else ("OUT_2",)):
                offsets = [abs(float(s.split()[-1])-route.outbound[1][1]) for s in log
                           if s.startswith("transit "+stage+" ")]
                check(offsets and min(offsets) > .09, "Missing off-centre transit readiness at "+stage)
        expected_z = [TARGET_REST_Z, 0.] if returning else [TARGET_REST_Z]
        check(len(land) == len(expected_z), "Wrong landing count")
        check(not any(s.startswith(("land request", "invalid lock request", "invalid touchdown output"))
                      for s in log), "Unexpected AUTO.LAND, mixed setpoint or disarm")
        check([float(s.split()[-1]) for s in log if s.startswith("lock request ")] == expected_z,
              "Expected one normal disarm per platform, only after touchdown")
        check([float(s.split()[-1]) for s in log if s.startswith("touchdown z ")] == expected_z,
              "Touchdowns did not use the two platform elevations")
        check("invalid free-yaw output" not in log, "Controller did not hold XYZ")
        cursor = 0
        for i, pad in enumerate(bench_pads(name, route)[:len(expected_z)]):
            x, y, z, yaw = land[i]
            if not site.cfg["vision_enabled"]:
                point = route.target if i == 0 else route.outbound[0]
                pad = dict(pad, pad_xy_m=point[:2], pad_yaw_deg=point[3])
            elif i == 0:
                dx, dy = route.vehicle["servo"]["position_flu_m"][:2]
                a = math.radians(yaw)
                x, y = x+dx*math.cos(a)-dy*math.sin(a), y+dx*math.sin(a)+dy*math.cos(a)
            check(math.dist((x, y), pad["pad_xy_m"]) < .04, "Missed bench pad %d" % i)
            check(abs(z-pad["pad_z_m"]-site.landing["handoff_height_m"]) <= .05 and
                  abs(yaw-pad["pad_yaw_deg"]) < 2., "Unexpected handoff height or approach yaw")
            acquire, locked = (("ACQUIRE_TARGET", "TARGET_LOCKED"), ("ACQUIRE", "HOME_LOCKED"))[i]
            end = log.index("phase "+locked, cursor)+1
            leg = log[cursor:end]
            cursor = end
            free, = [j for j, s in enumerate(leg) if s.startswith("free yaw at")]
            check(leg.index("phase ALIGN") < free < leg.index("phase HANDOFF"),
                  "Controller did not release yaw during descent")
            required = [acquire, "COARSE", "FINE_SAMPLE", "PAD_LOCKED", "ALIGN", "DESCEND",
                        "SETTLE", "HANDOFF", locked]
            if not site.cfg["vision_enabled"]:
                check("phase COARSE" not in leg and "phase FINE_SAMPLE" not in leg, "Unexpected image acquisition")
                del required[1:3]
            phases = [s[6:] for s in leg if s.startswith("phase ") and s[6:] in required]
            check(phases == required, "Unexpected landing sequence: "+str(phases))
        check(sum(s.startswith("mock operator ready") for s in log) == 1, "Return needed operator input")
        if not returning:
            check(not any(s.startswith(("mode request", "arm request", "phase REPLACE_CONTROLLER",
                                        "phase BACK_")) for s in log), "Unexpected relaunch after delivery")
            check(sum(s.startswith("goal ") for s in log) == len(route.outbound), "Wrong outbound goal count")
            continue
        mode, = [s for s in log if s.startswith("mode request")]
        arm, = [s for s in log if s.startswith("arm request")]
        confirmed, = [float(s.split()[-1]) for s in log if s.startswith("arm confirmed")]
        check(confirmed <= min(e["t"] for e in ready if e["vehicle"] == name),
              "Service response mistaken for actual arm")
        check(mode.startswith("mode request OFFBOARD") and arm.startswith("arm request True"),
              "Unexpected request")
        check(float(mode.split()[-1]) >= begins["OFFBOARD_BACK"] and
              0. <= float(arm.split()[-1])-schedule < .15, "Wrong joint arming time")
        goals = [tuple(map(float, s.split()[1:])) for s in log if s.startswith("goal ")]
        check(len(goals) == 2*len(route.outbound), "Unexpected goal count")
        n = len(route.outbound)
        first = goals[n]
        check(first[3] >= max(e["t"] for e in ready) and math.dist(first[:2], land[0][:2]) < .04
              and first[2] == route.target[2], "Missing joint takeoff over the corrected delivery point")
        expected = route.outbound + route.inbound[1:]
        check([g[:3] for g in goals[:n]+goals[n+1:]] == [p[:3] for p in expected], "Changed route")
        for stage in ("MANUAL_OUT", "ACQUIRE_TARGET", "LAND_TARGET", "OFFBOARD_BACK", "SYNC_BACK",
                      "ARM_BACK", "ACQUIRE", "VISUAL_LAND"):
            check(any(e.get("vehicle") == name and e["stage"] == stage and e["event"] == "READY"
                      for e in events), "Skipped launch readiness")
    print("[mock] PASS ", "two landings and two controllers per aircraft" if returning else
          "both aircraft disarmed at target, one release and close each, no replacement or rearm")


if __name__ == "__main__":
    main(sys.argv[1], Path(sys.argv[2]), sys.argv[3])
