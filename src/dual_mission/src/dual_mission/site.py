"""Measured, paired physical profiles. No ROS master or device access in this module."""
from dataclasses import dataclass
import hashlib
from pathlib import Path
import re

from precision_mission.guard import check_reference_limits
from precision_mission.config import fields, load_precision, load_vehicle
from precision_vision.model import load_yaml, number

from .bootstrap import NAMES, team_addresses
from .config_paths import legacy_site, populate, site_templates, vehicle_directory
from .plan import check_approach, check_separation, make_route, mission_settings, target_ground_z


def create_site(folder):
    """Create a new review copy without overwriting field measurements."""
    folder.mkdir(parents=True, exist_ok=False)
    populate(folder, site_templates(), physical=True)


def check_team(team):
    fields(team, "uav1 uav2", "team.yaml")
    team_addresses(team)
    for name in NAMES:
        unit = team[name]
        fields(unit, "ip base_vehicle", "team.yaml " + name)
        if not isinstance(unit["base_vehicle"], str) or not unit["base_vehicle"].strip():
            raise ValueError("Invalid base_vehicle for "+name)


def _device_settings(profile, vehicle):
    from uav_bringup.profile import flight_connection
    link = flight_connection(load_yaml(profile/"vehicle.yaml"), load_yaml(profile/"mavros.yaml"))
    if not re.fullmatch(r"/dev/[A-Za-z0-9._/+:-]+:[1-9][0-9]*", link["fcu_url"]):
        raise ValueError("Expected a local serial MAVROS fcu_url in "+str(profile/"vehicle.yaml"))
    paths = [link["fcu_url"].rsplit(":", 1)[0]]
    if "servo" in vehicle:
        paths.append(vehicle["servo"]["port"])
    if "camera" in vehicle:
        device = vehicle["camera"]["device"]
        paths.append("/dev/video%d" % device if type(device) is int else device)
    if (any(not p.startswith("/dev/") or ".." in Path(p).parts for p in paths)
            or len({Path(p).resolve() for p in paths}) != len(paths)):
        raise ValueError("Expected separate camera, servo and FCU devices in "+str(profile))
    return link


def _digest(root, files, protocol=b""):
    h = hashlib.sha256(protocol)
    for key in files:
        h.update(key.encode()+b"\x00")
        h.update(hashlib.sha256((root/key).read_bytes()).digest())
    return h.hexdigest()[:20]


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
    connections: dict
    hardware_ids: dict
    landing: dict
    digest: str

    def base_vehicle(self, name):
        return vehicle_directory(self.folder, self.team, name)

    def control_file(self, name):
        return self.base_vehicle(name)/"control.yaml"

    def peripheral_args(self, name):
        mode = [] if self.cfg["vision_enabled"] else ["--servo-only"]
        return mode + ["--base-vehicle", str(self.base_vehicle(name)), str(self.folder/name/"vehicle.yaml"),
                       str(self.folder/"precision.yaml")]

    @property
    def target_ground_z(self):
        return target_ground_z(self.landing)

    def fingerprint(self, name):
        # Capture at load time. Later checks compare fresh settings with the startup snapshot.
        return self.digest+"_"+self.hardware_ids[name]

    def master(self, name):
        return "http://%s:11311" % self.team[name]["ip"]

    def require_verified(self):
        if self.cfg["physical_verified"] is not True:
            raise ValueError("未完成实机验收，physical_verified 必须为 true 才能运行任务")

    def authorize(self, run):
        self.require_verified()
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,47}", run):
            raise ValueError("Invalid run ID. Use letters, digits, _ or -")
        return run+"_"+self.digest


def load_site(path, local_name=None):
    """Validate shared inputs plus the hardware actually installed on this computer."""
    if local_name is not None and local_name not in NAMES:
        raise ValueError("Unknown vehicle " + str(local_name))
    folder = Path(path).expanduser().resolve()
    team = load_yaml(folder/"team.yaml")
    if legacy_site(folder, team):
        raise ValueError("检测到旧场地配置，请先执行 bash init_local_config.sh --migrate " + str(folder))
    check_team(team)
    cfg = mission_settings(folder/"mission.yaml", physical=True)
    vision = cfg["vision_enabled"]
    precision = load_precision(folder/"precision.yaml")
    landing = precision["landing"]
    cfg["drop_enabled"] = drop = precision["drop"]["enabled"]
    if abs(landing["pad_z_m"]) > .30:
        raise ValueError("Home pad_z_m must be within 0.30 m of the takeoff map origin")
    routes, controls, connections, hardware_ids = {}, {}, {}, {}
    for name in NAMES:
        peer = local_name is not None and local_name != name
        profile = None if peer else vehicle_directory(folder, team, name)
        if not peer and not profile.is_dir():
            raise ValueError("请核对 team.yaml 的 %s.base_vehicle，缺少目录 %s" % (name, profile))
        vehicle = load_vehicle(folder/name/"vehicle.yaml", "physical", base_vehicle=profile, peer=peer,
                               vision_enabled=vision, drop_enabled=drop)
        fence = None
        if not peer:
            connections[name] = _device_settings(profile, vehicle)
            controls[name] = load_yaml(profile/"control.yaml")
            check_controller(controls[name])
            fence = controls[name]["geofence"]
            files = ["vehicle.yaml", "mavros.yaml", "control.yaml"]
            if drop:
                files.append("servo/servo.yaml")
            local = _digest(profile, files + ["mapping.yaml", "lidar.json"])
            hardware_ids[name] = local + ("_"+vehicle["camera"]["digest"] if vision else "_no_camera")
        routes[name] = make_route(name, cfg[name], vehicle, fence, vision_enabled=vision, drop_enabled=drop)
        if not peer:
            check_approach(routes[name], landing, fence, return_after_delivery=cfg["return_after_delivery"],
                           vision_enabled=vision)
    # The leader verifies the final segment with the peer's compensated XY during CHECK and PREPARE.
    check_separation(routes, landing["max_radius_m"], cfg["min_separation_m"],
                     return_after_delivery=cfg["return_after_delivery"], defer_delivery=local_name is not None,
                     vision_enabled=vision)
    shared = site_templates() if vision else ("team.yaml", "mission.yaml", "precision.yaml")
    return Site(folder, team, cfg, routes, controls, connections, hardware_ids, landing,
                # Old binaries apply different transit limits even with identical legacy YAML.
                _digest(folder, shared, protocol=b"dual-round-trip-v6\0"))
