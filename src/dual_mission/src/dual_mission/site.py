"""Measured, paired physical profiles. No ROS master or device access in this module."""
from dataclasses import dataclass
import hashlib
from pathlib import Path
import re

import rospkg
from precision_mission.guard import check_reference_limits
from precision_mission.config import fields, integer, load_precision, load_vehicle
from precision_vision.model import load_yaml, number

from .bootstrap import NAMES, team_addresses
from .config_paths import populate, site_templates, vehicle_directory
from .plan import check_approach, check_separation, make_route, mission_settings


def create_site(folder):
    """Create a new review copy without overwriting field measurements."""
    base = Path(rospkg.RosPack().get_path("uav_ctrl"))/"config/uav_ctrl.yaml"
    folder.mkdir(parents=True, exist_ok=False)
    populate(folder, site_templates(base), physical=True)


def check_team(team):
    fields(team, "physical_verified uav1 uav2", "team")
    if type(team["physical_verified"]) is not bool:
        raise ValueError("physical_verified must be a YAML boolean")
    team_addresses(team)
    for name in NAMES:
        unit = team[name]
        optional = " base_vehicle" if "base_vehicle" in unit else ""
        fields(unit, "ip fcu_url target_system_id"+optional, name)
        if optional and (not isinstance(unit["base_vehicle"], str) or not unit["base_vehicle"].strip()):
            raise ValueError("Invalid base_vehicle for "+name)
        if not re.fullmatch(r"/dev/[A-Za-z0-9._/+:-]+:[1-9][0-9]*", str(unit["fcu_url"])):
            raise ValueError("Expected a local serial MAVROS fcu_url for "+name)
        integer(unit["target_system_id"], name+".target_system_id", 1, 255)


def check_controller(params):
    if (params.get("if_physical") is not True or params.get("sim_auto_start", False) is not False
            or params.get("use_ext_odom") is not True or params.get("if_modify_vel_param") is not False
            or params.get("ext_odom_topic") != "/Odometry"
            or params.get("bridge_odom_topic") != "/mavros/odometry/out"
            or params["geofence"].get("enable") is not True):
        raise ValueError("Require physical controller, monitored LIO, manual start, fence and no parameter writes")
    number(params["goal_heartbeat_timeout"], "goal_heartbeat_timeout", .3, 2.)
    check_reference_limits(params)
    for axis in "xyz":
        lo, hi = [number(params["geofence"][axis+suffix], axis+suffix) for suffix in ("_min", "_max")]
        if not lo <= 0. < hi:
            raise ValueError("Controller fence must include the local origin")


@dataclass(frozen=True)
class Site:
    folder: Path
    team: dict
    cfg: dict
    routes: dict
    controls: dict
    landing: dict
    digest: str

    def base_vehicle(self, name):
        return vehicle_directory(self.folder, self.team, name)

    def fingerprint(self, name):
        # Shared mission ID plus local hardware identity, never compared to the peer's camera.
        cam = self.routes[name].vehicle["camera"]
        return self.digest+"_"+cam["digest"]

    def master(self, name):
        return "http://%s:11311" % self.team[name]["ip"]

    def require_verified(self):
        if self.team["physical_verified"] is not True:
            raise ValueError("未完成实机验收，physical_verified 必须为 true 才能运行任务")

    def authorize(self, run):
        self.require_verified()
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,47}", run):
            raise ValueError("Invalid run ID. Use letters, digits, _ or -")
        return run+"_"+self.digest


def load_site(path, local_name=None):
    """Validate both routes, and only the local camera when deployed on one aircraft."""
    if local_name is not None and local_name not in NAMES:
        raise ValueError("Unknown vehicle " + str(local_name))
    folder = Path(path).expanduser().resolve()
    team = load_yaml(folder/"team.yaml")
    check_team(team)
    cfg = mission_settings(folder/"mission.yaml")
    files = [folder/p for p in ("team.yaml", "mission.yaml", "precision.yaml")]
    routes, controls = {}, {}
    for name in NAMES:
        unit = folder/name
        profile = vehicle_directory(folder, team, name)
        peer = local_name is not None and local_name != name
        vehicle = load_vehicle(unit/"vehicle.yaml", "physical", base_vehicle=profile, peer=peer)
        devices = [vehicle["servo"]["port"], team[name]["fcu_url"].rsplit(":", 1)[0]]
        if not peer:
            device = vehicle["camera"]["device"]
            devices.append("/dev/video%d" % device if type(device) is int else device)
        if any(not d.startswith("/dev/") for d in devices) or len(set(devices)) != len(devices):
            raise ValueError("Expected separate camera, servo and FCU devices on "+name)
        files.extend((unit/"vehicle.yaml", unit/"control.yaml"))
        controls[name] = load_yaml(unit/"control.yaml")
        check_controller(controls[name])
        fence = controls[name]["geofence"]
        routes[name] = make_route(name, cfg[name], vehicle, fence)
        precision = load_precision(folder/"precision.yaml", vehicle)
        landing = precision["landing"]
        if abs(landing["pad_z_m"]) > .30:
            raise ValueError("This mission requires flat, same-level landing areas")
        check_approach(routes[name], landing, fence)
    check_separation(routes, landing["max_radius_m"], cfg["min_separation_m"])
    # Hardware files live on different computers. Both check the same route, board, servo and limits.
    h = hashlib.sha256()
    for file in files:
        h.update(file.relative_to(folder).as_posix().encode()+b"\x00")
        h.update(hashlib.sha256(file.read_bytes()).digest())
    return Site(folder, team, cfg, routes, controls, landing, h.hexdigest()[:20])
