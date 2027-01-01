#!/usr/bin/env python3
"""Generate two stock PX4 downward-looking aircraft, isolated ports and four textured pads."""
import argparse
from copy import deepcopy
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import rospkg
import yaml
from dual_mission.config_paths import calibration_path, sim_sources
from dual_mission.plan import NAMES, load_run
from precision_mission.config import fields, vector
from precision_vision.model import Camera, load_yaml, number


def numbers(values):
    return " ".join("%.12g" % v for v in values)


def sdf(models, name):
    source = (models / name / (name + ".sdf")).read_text()
    return ET.fromstring(source[source.index("<sdf"):])


def write(root, path):
    ET.ElementTree(root).write(str(path), encoding="utf-8", xml_declaration=True)


def variant(run, models, name, suffix, tree):
    # Leave the inner model names intact. The stock joints reference iris::base_link.
    key = name + "_" + suffix
    dest = run / "models" / key
    dest.mkdir(parents=True)
    shutil.copyfile(models / name / "model.config", dest / "model.config")
    write(tree, dest / (name + ".sdf"))
    return "model://" + key


COLORS = {"uav1": "0.00 0.70 0.80 1", "uav2": "1.00 0.39 0.035 1"}


def paint(link, name, color, pose, size):
    visual = ET.SubElement(link, "visual", name=name)
    ET.SubElement(visual, "pose").text = numbers(pose)
    ET.SubElement(visual, "cast_shadows").text = "false"
    box = ET.SubElement(ET.SubElement(visual, "geometry"), "box")
    ET.SubElement(box, "size").text = numbers(size)
    material = ET.SubElement(visual, "material")
    for tag in ("ambient", "diffuse"):
        ET.SubElement(material, tag).text = color


def route_paint(name, route):
    """Visuals only, below the board and target textures. No collision or flight feedback."""
    model = ET.Element("model", name=name+"_route")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="path")
    points = [route.field(p) for p in route.outbound]
    for j, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        count = max(1, math.ceil(length/.21))
        if length > .01:
            for k in range(count):
                f = (k+.5)/count
                paint(link, "leg_%d_%d" % (j, k), COLORS[name],
                      (a[0]+f*dx, a[1]+f*dy, .0005, 0., 0., math.atan2(dy, dx)),
                      (.57*length/count, .019, .0002))
        if j:
            paint(link, "turn_%d" % j, COLORS[name], (*a, .0007, 0., 0., math.pi/4), (.10, .10, .0001))
    return model


def validate_mount(models, name, camera, height):
    """Check the optical axis and the ray to the pad at acquisition against the stock Iris visual."""
    # The binary STL is in metres, unscaled and coincident with base_link in the PX4 SDF.
    mesh = models / "iris/meshes/iris.stl"
    triangles = np.fromfile(mesh, dtype=[("normal", "<3f4"), ("vertices", "<9f4"),
                                          ("attribute", "<u2")], offset=84)
    if not len(triangles) or mesh.stat().st_size != 84 + triangles.nbytes:
        raise ValueError("Expected the binary PX4 Iris mesh at %s" % mesh)
    origin = np.array(camera["position_flu_m"])
    faces = triangles["vertices"].reshape(-1, 3, 3).astype(float)
    a, b, c = faces[faces[:, :, 2].min(axis=1) < origin[2]-.001].transpose(1, 0, 2)
    # Two-sided Möller–Trumbore segment tests. The camera near plane is 1 mm below its origin.
    edge1, edge2, delta = b-a, c-a, origin-a
    q = np.cross(delta, edge1)
    for xy in (origin[:2], (0., 0.)):
        ray = np.array([*xy, -height])-origin
        p = np.cross(ray, edge2)
        det = (p*edge1).sum(axis=1)
        with np.errstate(invalid="ignore", divide="ignore"):
            u = (delta*p).sum(axis=1)/det
            v = (q*ray).sum(axis=1)/det
            depth = (q*edge2).sum(axis=1)/det
            hits = ((np.abs(det) > 1.e-12) & (u >= 0.) & (v >= 0.) & (u+v <= 1.) &
                    (-ray[2]*depth > .001) & (depth < 1.))
        if hits.any():
            raise ValueError("%s camera_position_flu_m %s 下视光路被 Iris 机身遮挡，"
                             "请调整相机安装位置" % (name, list(origin)))


def aircraft(run, models, name, index, route):
    camera = route.vehicle["camera"]
    iris = sdf(models, "iris")
    paint(iris.find("model/link[@name='base_link']"), "team_color", COLORS[name],
          (0, 0, .066, 0, 0, 0), (.13, .075, .008))
    mavlink = iris.find("model/plugin[@name='mavlink_interface']")
    if mavlink.findtext("use_tcp") != "1" or mavlink.findtext("serialEnabled") != "0":
        raise ValueError("Only TCP SITL with the serial port disabled is supported")
    for tag, base in (("mavlink_tcp_port", 4560), ("mavlink_udp_port", 14560),
                      ("sdk_udp_port", 14540)):
        mavlink.find(tag).text = str(base + index)

    depth = sdf(models, "depth_camera")
    sensor = depth.find("model/link/sensor[@type='depth']")
    plugin = sensor.find("plugin[@filename='libgazebo_ros_openni_kinect.so']")
    plugin.find("updateRate").text = "0"  # Only the sensor gates RGB and CameraInfo.
    plugin.find("robotNamespace").text = "/" + name
    plugin.find("frameName").text = camera["frame_id"]
    sensor.find("update_rate").text = str(camera["fps"])
    intrinsics = Camera.from_yaml(camera["calibration_file"])
    width, height, k = intrinsics.width, intrinsics.height, intrinsics.k
    if (intrinsics.model != "plumb_bob" or len(intrinsics.d) != 5 or not np.allclose(
            [k[0, 0], k[0, 2], k[1, 2]], [k[1, 1], (width+1)/2, (height+1)/2])):
        raise ValueError("Gazebo pinhole requires fx=fy, cx=(width+1)/2, cy=(height+1)/2 and plumb_bob")
    sensor.find("camera/image/width").text = str(width)
    sensor.find("camera/image/height").text = str(height)
    sensor.find("camera/horizontal_fov").text = str(2 * math.atan(width / (2 * k[0, 0])))
    model = sdf(models, "iris_downward_depth_camera").find("model")
    model.set("name", name)
    model.find("include[uri='model://iris']/uri").text = variant(run, models, "iris", name, iris)
    mount = model.find("include[uri='model://depth_camera']")
    mount.find("uri").text = variant(run, models, "depth_camera", name, depth)
    if any(camera["correction_rpy_deg"]):
        raise ValueError("This field requires a vertical camera with the top of the image forward")
    mount.find("pose").text = numbers([*camera["position_flu_m"], 0, math.pi/2, 0])
    # PX4's external vision plugin reports displacement from this model's initial pose.
    model.append(sdf(models, "iris_vision").find("model/plugin[@filename='libgazebo_vision_plugin.so']"))
    ET.SubElement(model, "pose").text = numbers([*route.origin, .06, 0, 0, 0])
    return model


def start_policy(sim, override="config"):
    # Earlier --simulation files had just the two pads and always started automatically.
    sim.setdefault("sim_auto_start", True)
    fields(sim, "uav1 uav2 sim_auto_start", "simulation")
    if type(sim["sim_auto_start"]) is not bool:
        raise ValueError("sim_auto_start must be a YAML boolean")
    if override != "config":
        sim["sim_auto_start"] = {"wait-start": False, "auto-start": True}[override]
    return sim["sim_auto_start"]


def snapshot(run, sources, start_mode="config"):
    """Take a portable copy before any ROS or PX4 process is started."""
    config = run/"config"
    config.mkdir()
    for key in ("mission.yaml", "precision.yaml", "control.yaml", "sim.yaml"):
        shutil.copyfile(sources[key], (run if key == "mission.yaml" else config)/key)
    vehicle = load_yaml(config/"sim.yaml")
    camera = calibration_path(sources, vehicle)
    if vehicle["camera"]["calibration_file"] != "sim_camera.yaml":
        vehicle["camera"]["calibration_file"] = "sim_camera.yaml"
        (config/"sim.yaml").write_text(yaml.safe_dump(vehicle, sort_keys=False))
    shutil.copyfile(camera, config/"sim_camera.yaml")
    sim = load_yaml(sources["simulation.yaml"])
    auto = start_policy(sim, start_mode)
    (run/"simulation.yaml").write_text(yaml.safe_dump(sim, sort_keys=False))
    (run/"sim_auto_start").write_text(str(auto).lower()+"\n")
    for key, path in sources.items():
        print("[config]", key, "->", camera if key == "sim_camera.yaml" else path)
    return sim


def stage_pad(run, precision, board):
    # The texture's outer black square is exactly one model unit. Preserve the printed ratios.
    size = board["outer_size_m"]
    if (not math.isclose(board["marker_size_m"], size/10, rel_tol=1e-5) or
            not math.isclose(board["pitch_m"], size*2/7, rel_tol=1e-5)):
        raise ValueError("sim.yaml 码板比例错误，marker_size_m 应为外码的 1/10，pitch_m 为 2/7")
    model = "precision_landing_pad"
    dest = run/"models"/model
    shutil.copytree(precision/"models"/model, dest)
    sdf_file = dest/"model.sdf"
    pad = ET.parse(sdf_file).getroot()
    pad.find(".//visual[@name='board']/geometry/mesh/scale").text = numbers([size, size, 1])
    write(pad, sdf_file)


def prepare(run, models, sources, precision, missing="", start_mode="config"):
    sim = snapshot(run, sources, start_mode)
    cfg, routes, landing = load_run(run)
    vision = cfg["vision_enabled"]
    (run / "vision_enabled").write_text(str(vision).lower()+"\n")
    stage_pad(run, precision, routes[NAMES[0]].vehicle["board"])
    scene = ET.parse(precision / "worlds/precision_landing.world").getroot()
    world = scene.find("world")
    world.find("gui/camera/pose").text = "-5.6 0 5.1 0 0.600 0"
    # Match the damped flat deck used in the team's inlet SITL rather than a rigid collision.
    world.find("physics/ode/solver/iters").text = "40"
    constraints = world.find("physics/ode/constraints")
    constraints.clear()
    ET.SubElement(constraints, "contact_surface_layer").text = "0.0001"
    surface = world.find("model[@name='ground_plane']/link/collision/surface")
    for mu in ("mu", "mu2"):
        surface.find("friction/ode/"+mu).text = "1"
    contact = ET.SubElement(ET.SubElement(surface, "contact"), "ode")
    for key, value in (("kp", "12000"), ("kd", "135"), ("min_depth", "0.0001")):
        ET.SubElement(contact, key).text = value
    pad = world.find("include[name='precision_landing_pad']")
    zone = world.find("model[@name='drop_zone']")
    world.remove(pad)
    world.remove(zone)
    for index, name in enumerate(NAMES):
        route = routes[name]
        if vision:
            for z in {route.inbound[-1][2], route.target[2]}:
                validate_mount(models, name, route.vehicle["camera"], z - landing["pad_z_m"])
        fields(sim[name], "pad_xy_m pad_yaw_deg", name)
        offset = vector(sim[name]["pad_xy_m"], "pad_xy_m", 2, 10)
        yaw = number(sim[name]["pad_yaw_deg"], "pad_yaw_deg", -360, 360)
        if vision and cfg["return_after_delivery"] and math.hypot(*offset) >= landing["max_radius_m"]:
            raise ValueError("Board outside the home acquisition area")
        if landing["pad_z_m"] != 0. or landing["target_pad_z_m"] != 0.:
            raise ValueError("Flat Gazebo world requires pad_z_m and target_pad_z_m to be zero")
        # The target is the nominal outlet/board centre, not the offset airframe waypoint.
        for key, xy, heading in (("home", offset, yaw), ("target", route.target, route.target[3])):
            if missing == (name if key == "home" else name+"_target"):
                continue
            p = deepcopy(pad)
            p.find("name").text = name + "_" + key
            p.find("pose").text = numbers([*route.field(xy), .004, 0, 0, math.radians(heading)])
            world.append(p)
        world.append(route_paint(name, route))
        world.append(aircraft(run, models, name, index, route))
        # The vision node resolves this relative to its archived vehicle file.
        vehicle = deepcopy(route.vehicle)
        vehicle["camera"]["calibration_file"] = "config/sim_camera.yaml"
        (run / (name + ".yaml")).write_text(yaml.safe_dump(vehicle))
    write(scene, run / "dual.world")
    print("[field] 2 PX4 instances, 2 cameras, landing pads:", len(world.findall("include[name]")))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("run", "models"):
        parser.add_argument(arg, type=Path)
    for arg in ("mission", "simulation"):
        parser.add_argument(arg, type=lambda value: Path(value) if value else None)
    parser.add_argument("--missing", choices=("", *NAMES, *(n+"_target" for n in NAMES)), default="")
    parser.add_argument("--start-mode", choices=("config", "auto-start", "wait-start"), default="config")
    args = parser.parse_args()
    packages = rospkg.RosPack()
    try:
        controller = Path(packages.get_path("uav_ctrl"))/"config/uav_ctrl.yaml"
        inputs = sim_sources(args.mission, args.simulation, controller)
        prepare(args.run, args.models, inputs, Path(packages.get_path("precision_bringup")),
                args.missing, args.start_mode)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as err:
        parser.error(str(err))
