"""Route validation and common stage order. No Gazebo queries or ROS graph calls."""
from dataclasses import dataclass
import math
from pathlib import Path

from precision_mission.config import (approach_settings, check_clearance, check_view, fields,
                                      load_precision, load_vehicle, vector)
from precision_mission.geometry import body_xy
from precision_mission.guard import check_reference_limits
from precision_vision.model import load_yaml, number
from uav_client import validate_mission

from .bootstrap import NAMES
from .config_paths import MANUAL_TAKEOFF, waypoint_arrival_defaults


@dataclass(frozen=True)
class Route:
    origin: tuple
    target: tuple
    outbound: tuple
    vehicle: dict

    @property
    def inbound(self):
        return self.outbound[::-1]

    def field(self, xy):
        return (self.origin[0]+xy[0], self.origin[1]+xy[1])


def distance(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def segment_distance(a, b, c, d):
    """Minimum XY separation allowing the two pilots to traverse a leg at different speeds."""
    def side(p, q, r):
        return (q[0]-p[0])*(r[1]-p[1]) - (q[1]-p[1])*(r[0]-p[0])

    def gap(p, q, r):
        dx, dy = q[0]-p[0], q[1]-p[1]
        den = dx*dx + dy*dy
        if den == 0.:
            return distance(p, r)
        f = max(0., min(1., ((r[0]-p[0])*dx + (r[1]-p[1])*dy) / den))
        return distance((p[0]+f*dx, p[1]+f*dy), r)

    if side(a, b, c)*side(a, b, d) < 0 and side(c, d, a)*side(c, d, b) < 0:
        return 0.
    return min(gap(a, b, c), gap(a, b, d), gap(c, d, a), gap(c, d, b))


def peripherals(entry, vehicle):
    """Resolve independent airframe parameters for each simulated vehicle."""
    camera = entry["camera_position_flu_m"]
    vector(camera, "camera_position_flu_m", 3, 2.)
    vehicle["camera"]["position_flu_m"] = list(camera)
    if "servo" not in vehicle:
        return
    servo = entry["servo"]
    fields(servo, "position_flu_m channel idle_deg closed_deg open_deg ack_timeout_s", "servo")
    vehicle["servo"].update(servo)
    from uav_servo.configuration import validate_servo
    validate_servo(vehicle["servo"], simulated=True)


def make_route(name, entry, vehicle, fence, *, vision_enabled=True, drop_enabled=True):
    if vehicle["environment"] == "physical":
        fields(entry, "origin_xy_m waypoints target", name)
    else:
        servo_field = " servo" if drop_enabled or "servo" in entry else ""
        fields(entry, "origin_xy_m waypoints target camera_position_flu_m" + servo_field, name)
        peripherals(entry, vehicle)
    origin = tuple(vector(entry["origin_xy_m"], "origin_xy_m", 2, 100))
    points = validate_mission(entry["waypoints"])[0]
    target = validate_mission([entry["target"]])[0][0]
    if points[0][:2] != (0., 0.):
        raise ValueError(name + " must take off vertically at [0, 0]")
    if any(p[3] is None for p in points+[target]):
        raise ValueError("Each waypoint requires yaw_deg to retrace the same heading")
    # Only visual delivery aligns the outlet. Otherwise the airframe aims at the centre.
    if drop_enabled and "servo" not in vehicle and (fence is not None or vehicle["environment"] != "physical"):
        raise ValueError("Missing local servo calibration")
    if drop_enabled and vision_enabled and "servo" in vehicle:
        xy = body_xy(target, target[3], vehicle["servo"]["position_flu_m"])
        points.append((*xy, *target[2:]))
    else:
        # A remote peer reports its own actual endpoint before takeoff.
        points.append(target)
    if fence is not None and not fence["enable"]:
        raise ValueError("Controller fence must be enabled")
    for p in points:
        if fence is not None and not all(fence[k+"_min"] <= v <= fence[k+"_max"] for k, v in zip("xyz", p)):
            raise ValueError(name + " waypoint outside controller fence")
        if p[2] < 0.7 or abs(p[3]) > 360:
            raise ValueError("Expected a cruise height >= 0.7 m and a finite yaw +/-360 deg")
    return Route(origin, tuple(target), tuple(points), vehicle)


def check_delivery(routes, endpoints, minimum, *, visual_radius=None):
    """Check both final legs from the XY coordinates computed by their owning pilots."""
    limit = math.hypot(2., 2.) if visual_radius is None else visual_radius
    legs = []
    for name in NAMES:
        route, xy = routes[name], endpoints[name]
        if (len(xy) != 2 or not all(math.isfinite(v) for v in xy)
                or distance(xy, route.target) > limit + 1e-8):
            raise ValueError("Invalid compensated endpoint from " + name)
        if visual_radius is None and "servo" in route.vehicle and distance(xy, route.outbound[-1]) > 1e-8:
            raise ValueError("Compensated endpoint differs from local airframe " + name)
        legs.extend((route.field(route.outbound[-2]), route.field(xy)))
    if segment_distance(*legs) < minimum:
        raise ValueError("Unsafe horizontal separation at delivery leg")


def check_separation(routes, radius, minimum, *, return_after_delivery=True, defer_delivery=False, vision_enabled=True):
    a, b = (routes[n] for n in NAMES)
    count = len(a.outbound)
    if count != len(b.outbound):
        raise ValueError("Both pilots need the same number of waypoint barriers")
    # Only a visual landing can move each aircraft by the full correction radius.
    # A one-way mission still needs separation at takeoff, even with no transit points.
    home = distance(a.origin, b.origin)
    target = distance(a.field(a.target), b.field(b.target))
    visual_min = minimum + 2*radius
    problems = []
    if not vision_enabled:
        for name, gap in (("起点", home), ("投放点", target)):
            if gap < minimum:
                problems.append(f"{name}固定点间距 {gap:.3f} m < {minimum:.3f} m")
    elif return_after_delivery and home < visual_min:
        problems.append("Insufficient separation between visual landing areas (返航起点) "
                        f"origin_xy_m 间距 {home:.3f} m < {visual_min:.3f} m，return_after_delivery=true")
    elif not return_after_delivery and home < minimum:
        problems.append("Insufficient separation at takeoff (单程起点) "
                        f"origin_xy_m 间距 {home:.3f} m < {minimum:.3f} m，return_after_delivery=false")
    if vision_enabled and target < visual_min:
        problems.append("Insufficient separation between target visual landing areas (投放点) "
                        f"场地坐标间距 {target:.3f} m < {visual_min:.3f} m")
    if problems:
        raise ValueError(" | ".join(problems) +
                         f" (min_separation_m={minimum:.3f}, max_radius_m={radius:.3f})")
    for i in range(1, count-1):
        leg = [r.field(r.outbound[j]) for r in (a, b) for j in (i-1, i)]
        if segment_distance(*leg) < minimum:
            raise ValueError("Unsafe horizontal separation at leg %d" % i)
    if not defer_delivery:
        check_delivery(routes, {name: routes[name].outbound[-1][:2] for name in NAMES}, minimum)


def _arrival_settings(overrides, physical):
    arrival = waypoint_arrival_defaults(physical=physical)
    if not isinstance(overrides, dict):
        raise ValueError("waypoint_arrival must be a YAML mapping")
    for kind, group in overrides.items():
        path = "waypoint_arrival." + str(kind)
        if kind not in arrival:
            raise ValueError("Unexpected " + path)
        if not isinstance(group, dict):
            raise ValueError(path + " must be a YAML mapping")
        for key, value in group.items():
            if key not in arrival[kind]:
                raise ValueError("Unexpected %s.%s" % (path, key))
            arrival[kind][key] = number(value, path+"."+key, .01, .50)
    # A partial override must never create a tighter exit band than entry.
    hold = arrival["transit_hold"]
    for key, entry in arrival["transit"].items():
        if key not in overrides.get("transit_hold", {}):
            hold[key] = max(hold[key], entry)
        elif hold[key] < entry:
            raise ValueError("waypoint_arrival.transit_hold." + key + " must be >= transit." + key)
    return arrival


def mission_settings(mission_file, *, physical=False):
    cfg = load_yaml(mission_file)
    for key in ("return_after_delivery", "vision_enabled"):
        if type(cfg.setdefault(key, True)) is not bool:
            raise ValueError("mission.yaml %s must be a YAML boolean" % key)
    cfg["waypoint_arrival"] = _arrival_settings(cfg.get("waypoint_arrival", {}), physical)
    if physical:
        limits = cfg.setdefault("manual_takeoff", {})
        if not isinstance(limits, dict):
            raise ValueError("manual_takeoff must be a YAML mapping")
        for key, value in MANUAL_TAKEOFF.items():
            limits.setdefault(key, value)
        fields(limits, " ".join(MANUAL_TAKEOFF), "manual_takeoff")
        number(limits["max_xy_m"], "manual_takeoff.max_xy_m", .05, .40)
        # Even the lowest permitted first waypoint is above this envelope.
        number(limits["max_z_m"], "manual_takeoff.max_z_m", .10, .60)
        number(limits["max_speed_mps"], "manual_takeoff.max_speed_mps", .05, .60)
    fields(cfg, "uav1 uav2 hold_s post_disarm_delay_s relaunch_delay_s open_s ground_xy_m "
           "return_after_delivery vision_enabled min_separation_m startup_timeout_s waypoint_timeout_s landing_timeout_s "
           "heartbeat_timeout_s waypoint_arrival" + (" physical_verified manual_takeoff" if physical else ""), "mission")
    if physical and type(cfg["physical_verified"]) is not bool:
        raise ValueError("mission.yaml physical_verified must be a YAML boolean")
    for key in ("startup_timeout_s", "waypoint_timeout_s", "landing_timeout_s"):
        number(cfg[key], key, 5, 600)
    for key in ("hold_s", "post_disarm_delay_s"):
        number(cfg[key], key, 0, 30)
    number(cfg["open_s"], "open_s", 0.1, 30)
    number(cfg["relaunch_delay_s"], "relaunch_delay_s", 0, 600)
    number(cfg["ground_xy_m"], "ground_xy_m", 0.03, 0.30)
    number(cfg["min_separation_m"], "min_separation_m", 1., 20)
    number(cfg["heartbeat_timeout_s"], "heartbeat_timeout_s", 0.5, 3.)
    return cfg


def target_ground_z(landing):
    """Resting airframe map Z, assuming the same gear clearance on both platforms."""
    return landing["target_pad_z_m"] - landing["pad_z_m"]


def check_approach(route, landing, fence, *, return_after_delivery=True, vision_enabled=True):
    radius = landing["max_radius_m"] if vision_enabled else 0.
    if distance(route.outbound[-1], route.target) > radius:
        raise ValueError("Compensated delivery waypoint outside target landing area")
    check_clearance(route.vehicle, landing)
    outlet = route.vehicle.get("servo", {}).get("position_flu_m")
    for label, point, offset in (("Home", route.outbound[0], None), ("Target", route.target, outlet)):
        target = label == "Target"
        if not target and not return_after_delivery:
            continue
        cfg = approach_settings(landing, target=target)
        height = point[2] - cfg["pad_z_m"]
        if height <= cfg["handoff_height_m"] + .08:
            raise ValueError(label + " waypoint too low for landing approach")
        rest_z = target_ground_z(landing) if target else 0.
        handoff_z = cfg["pad_z_m"] + cfg["handoff_height_m"]
        if not .02 < handoff_z - rest_z <= .70:
            raise ValueError(label + " handoff must be (0.02, 0.70] m above the resting airframe")
        for part, z in (("rest", rest_z), ("handoff", handoff_z)):
            if not fence["z_min"] <= z <= fence["z_max"]:
                raise ValueError(f"{label} {part} map Z={z:.3f} m outside controller fence")
        if vision_enabled and "camera" in route.vehicle:
            # The coarse approach starts over the offset waypoint and ends near the board centre.
            check_view(route.vehicle, cfg, height)
            if offset is not None:
                check_view(route.vehicle, cfg, height, offset)
        for axis, value in zip("xy", point):
            if value-radius < fence[axis+"_min"] or value+radius > fence[axis+"_max"]:
                mode = "visual" if vision_enabled else "configured"
                raise ValueError(f"{label} {mode} approach outside controller fence")


def load_plan(mission_file, precision, controller_file):
    cfg = mission_settings(mission_file)
    root = Path(precision) / "config"
    controller = load_yaml(controller_file)
    check_reference_limits(controller)
    fence = controller["geofence"]
    precision_cfg = load_precision(root / "precision.yaml")
    landing = precision_cfg["landing"]
    cfg["drop_enabled"] = precision_cfg["drop"]["enabled"]
    routes = {}
    for name in NAMES:
        vehicle = load_vehicle(root / "sim.yaml", "sim", drop_enabled=cfg["drop_enabled"])
        vehicle["camera"]["frame_id"] = name + "/camera_optical_frame"
        routes[name] = make_route(name, cfg[name], vehicle, fence, vision_enabled=cfg["vision_enabled"],
                                  drop_enabled=cfg["drop_enabled"])
        # A board location is solely a property of the world, never sent to a pilot.
        vehicle.pop("simulation")
        check_approach(routes[name], landing, fence, return_after_delivery=cfg["return_after_delivery"],
                       vision_enabled=cfg["vision_enabled"])
    check_separation(routes, landing["max_radius_m"], cfg["min_separation_m"],
                     return_after_delivery=cfg["return_after_delivery"], vision_enabled=cfg["vision_enabled"])
    return cfg, routes, landing


def load_run(run):
    """All SITL processes read the same immutable run inputs, even after a manual wait."""
    return load_plan(run/"mission.yaml", run, run/"config/control.yaml")


def stages(route, *, return_after_delivery=True, drop_enabled=True):
    n = len(route.outbound)
    out = (["MANUAL_OUT"] if route.vehicle["environment"] == "physical"
           else ["OFFBOARD_OUT", "SYNC_OUT", "ARM_OUT"])
    steps = (["PREPARE"] + out + ["OUT_%d" % i for i in range(1, n+1)] +
             ["ACQUIRE_TARGET", "LAND_TARGET"])
    if drop_enabled:
        steps += ["RELEASE", "CLOSE"]
    if return_after_delivery:
        steps += (["RESTART", "OFFBOARD_BACK", "SYNC_BACK", "ARM_BACK"] +
                  ["BACK_%d" % i for i in range(n, 0, -1)] + ["ACQUIRE", "VISUAL_LAND"])
    return steps + ["COMPLETE"]
