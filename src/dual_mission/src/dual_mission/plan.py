"""Route validation and common stage order. No Gazebo queries or ROS graph calls."""
from dataclasses import dataclass
import math
from pathlib import Path

from precision_mission.config import check_view, fields, integer, load_precision, load_vehicle, vector
from precision_mission.guard import check_reference_limits
from precision_vision.model import load_yaml, number
from uav_client import validate_mission

from .bootstrap import NAMES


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
    servo = entry["servo"]
    fields(servo, "position_flu_m channel idle_deg closed_deg open_deg ack_timeout_s", "servo")
    vector(servo["position_flu_m"], "servo.position_flu_m", 3, 2.)
    idle = servo["idle_deg"]
    if not isinstance(idle, list) or len(idle) not in (3, 6):
        raise ValueError("Expected three or six servo angles")
    for angle in idle + [servo["closed_deg"], servo["open_deg"]]:
        integer(angle, "servo angle", 0, 180)
    integer(servo["channel"], "servo.channel", 0, len(idle)-1)
    if servo["closed_deg"] == servo["open_deg"]:
        raise ValueError("The open and closed angles must differ")
    number(servo["ack_timeout_s"], "ack_timeout_s", .1, 5.)
    vehicle["servo"].update(servo)


def make_route(name, entry, vehicle, fence):
    if vehicle["environment"] == "physical":
        fields(entry, "origin_xy_m waypoints target", name)
    else:
        fields(entry, "origin_xy_m waypoints target camera_position_flu_m servo", name)
        peripherals(entry, vehicle)
    origin = tuple(vector(entry["origin_xy_m"], "origin_xy_m", 2, 100))
    points = validate_mission(entry["waypoints"])[0]
    target = validate_mission([entry["target"]])[0][0]
    if points[0][:2] != (0., 0.):
        raise ValueError(name + " must take off vertically at [0, 0]")
    if any(p[3] is None for p in points+[target]):
        raise ValueError("Each waypoint requires yaw_deg to retrace the same heading")
    # Only compensate the outlet once. The exact compensated point is also the return takeoff.
    x, y, z, yaw = target
    dx, dy = vehicle["servo"]["position_flu_m"][:2]
    theta = math.radians(yaw)
    points.append((x - dx*math.cos(theta) + dy*math.sin(theta),
                   y - dx*math.sin(theta) - dy*math.cos(theta), z, yaw))
    if not fence["enable"]:
        raise ValueError("Controller fence must be enabled")
    for p in points:
        if not all(fence[k+"_min"] <= v <= fence[k+"_max"] for k, v in zip("xyz", p)):
            raise ValueError(name + " waypoint outside controller fence")
        if p[2] < 0.7 or abs(p[3]) > 360:
            raise ValueError("Expected a cruise height >= 0.7 m and a finite yaw +/-360 deg")
    return Route(origin, tuple(target), tuple(points), vehicle)


def check_separation(routes, radius, minimum):
    a, b = (routes[n] for n in NAMES)
    count = len(a.outbound)
    if count != len(b.outbound):
        raise ValueError("Both pilots need the same number of waypoint barriers")
    if distance(a.origin, b.origin) < minimum + 2*radius:
        raise ValueError("Insufficient separation between visual landing areas")
    for i in range(1, count):
        leg = [r.field(r.outbound[j]) for r in (a, b) for j in (i-1, i)]
        if segment_distance(*leg) < minimum:
            raise ValueError("Unsafe horizontal separation at leg %d" % i)


def mission_settings(mission_file):
    cfg = load_yaml(mission_file)
    fields(cfg, "uav1 uav2 hold_s post_disarm_delay_s relaunch_delay_s open_s ground_xy_m "
           "min_separation_m startup_timeout_s waypoint_timeout_s landing_timeout_s "
           "heartbeat_timeout_s", "mission")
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


def check_approach(route, landing, fence):
    if route.outbound[0][2] <= landing["pad_z_m"] + landing["handoff_height_m"] + 0.08:
        raise ValueError("Home waypoint too low for vision")
    if "camera" in route.vehicle:
        check_view(route.vehicle, landing, route.outbound[0][2] - landing["pad_z_m"])
    for axis in "xy":
        if min(-fence[axis+"_min"], fence[axis+"_max"]) < landing["max_radius_m"]:
            raise ValueError("Visual approach outside controller fence")


def load_plan(mission_file, precision, controller_file):
    cfg = mission_settings(mission_file)
    root = Path(precision) / "config"
    controller = load_yaml(controller_file)
    check_reference_limits(controller)
    fence = controller["geofence"]
    routes = {}
    for name in NAMES:
        vehicle = load_vehicle(root / "sim.yaml", "sim")
        vehicle["camera"]["frame_id"] = name + "/camera_optical_frame"
        routes[name] = make_route(name, cfg[name], vehicle, fence)
        landing = load_precision(root / "precision.yaml", vehicle)["landing"]
        # A board location is solely a property of the world, never sent to a pilot.
        vehicle.pop("simulation")
        check_approach(routes[name], landing, fence)
    check_separation(routes, landing["max_radius_m"], cfg["min_separation_m"])
    return cfg, routes, landing


def load_run(run):
    """All SITL processes read the same immutable run inputs, even after a manual wait."""
    return load_plan(run/"mission.yaml", run, run/"config/control.yaml")


def stages(route):
    n = len(route.outbound)
    def launch(leg):
        if route.vehicle["environment"] == "physical":
            return ["MANUAL_"+leg]
        return ["OFFBOARD_"+leg, "SYNC_"+leg, "ARM_"+leg]

    return (["PREPARE"] + launch("OUT") +
            ["OUT_%d" % i for i in range(1, n+1)] +
            ["LAND_TARGET", "RELEASE", "CLOSE", "RESTART"] + launch("BACK") +
            ["BACK_%d" % i for i in range(n, 0, -1)] +
            ["ACQUIRE", "VISUAL_LAND", "COMPLETE"])
