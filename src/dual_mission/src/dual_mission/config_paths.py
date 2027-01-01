"""Resolve local dual flight profiles without loading ROS or contacting the aircraft."""
import argparse
import os
import shutil
import tempfile
from pathlib import Path

try:
    import yaml
except ImportError as exc:
    raise SystemExit("缺少 PyYAML，请安装 python3-yaml 后重试。") from exc


def _layout():
    module = Path(__file__).resolve()
    if module.parents[1].name == "src":
        return module.parents[3], module.parents[4]
    # An in-tree Catkin install uses the same local files as devel.
    import rospkg
    share = Path(rospkg.RosPack().get_path("dual_mission")).parent
    prefix = share.parent
    return share, prefix.parent if prefix.name == "install" else prefix


PACKAGES, ROOT = _layout()
DUAL = PACKAGES/"dual_mission/config"
PRECISION = PACKAGES/"precision_bringup/config"
LOCAL = ROOT/"config/local"
LEGACY = ROOT/"vehicles/field"
AIRCRAFT = ("uav1", "uav2")
# Applies only while pilots hand over the first takeoff, never to disarm or delivery.
MANUAL_TAKEOFF = dict(max_xy_m=.25, max_z_m=.50, max_speed_mps=.50)


def waypoint_arrival_defaults(*, physical):
    """Independent limits for each stage, including profiles predating waypoint_arrival."""
    limits = {kind: dict(distance_m=.09, speed_mps=.10)
              for kind in ("takeoff", "transit", "transit_hold", "approach")}
    if physical:
        limits["transit"].update(distance_m=.15, speed_mps=.12)
        limits["transit_hold"].update(distance_m=.20, speed_mps=.15)
    return limits


def base_control():
    base = Path(os.environ.get("UAV_BASE_WS", Path.home()/"uav_base_ws")).expanduser()
    if "UAV_BASE_WS" not in os.environ and not base.is_dir():
        base = ROOT.parent/"uav_base_ws"
    return base/"src/uav_ctrl/config/uav_ctrl.yaml"


def present(path, *, directory=False):
    """A broken link, permission problem or wrong file type must not select other settings."""
    try:
        path.lstat()
    except FileNotFoundError:
        return False
    if not (path.is_dir() if directory else path.is_file()):
        raise ValueError("配置路径不可用 " + str(path))
    return True


def physical_folder():
    folder = LOCAL/"physical"
    if present(LOCAL, directory=True) and present(folder, directory=True):
        return folder
    # Reinitializing after removing config/local must not follow our own dangling compatibility link.
    if LEGACY.is_symlink() and os.readlink(LEGACY) == os.path.relpath(folder, LEGACY.parent):
        return folder
    return LEGACY if present(LEGACY, directory=True) else folder


def sim_templates(controller=None):
    return {"mission.yaml": DUAL/"mission.yaml", "simulation.yaml": DUAL/"simulation.yaml",
            "precision.yaml": PRECISION/"precision.yaml", "sim.yaml": PRECISION/"sim.yaml",
            "sim_camera.yaml": PRECISION/"sim_camera.yaml", "control.yaml": controller or base_control()}


def sim_sources(mission=None, simulation=None, controller=None):
    """Explicit route/scene > whole local file > package default."""
    overrides = {"mission.yaml": mission, "simulation.yaml": simulation}
    present(LOCAL, directory=True)
    result = {}
    for key, default in sim_templates(controller).items():
        explicit = overrides.get(key)
        if explicit is not None:
            path = Path(explicit).expanduser().absolute()
        else:
            path = LOCAL/key if present(LOCAL/key) else default
        result[key] = path
    return result


def calibration_path(sources, vehicle):
    name = vehicle["camera"]["calibration_file"]
    if not isinstance(name, str) or not name.strip():
        raise ValueError("Invalid camera.calibration_file in sim.yaml")
    if name == "sim_camera.yaml":
        return sources[name]
    return sources["sim.yaml"].parent/Path(name).expanduser()


def _vehicle_reference(team, name):
    if not isinstance(team, dict) or not isinstance(team.get(name), dict):
        raise ValueError("请检查 team.yaml 中的 " + name + "，需要该机的配置项")
    ref = team[name].get("base_vehicle", name+"/lio")
    if not isinstance(ref, str) or not ref.strip():
        raise ValueError("请填写 team.yaml 中的 " + name + ".base_vehicle 目录")
    return Path(ref).expanduser()


def vehicle_directory(folder, team, name):
    return (folder/_vehicle_reference(team, name)).resolve()


def site_templates():
    files = {"team.yaml": DUAL/"physical.example.yaml", "mission.yaml": DUAL/"mission.yaml",
             "precision.yaml": PRECISION/"precision.yaml"}
    for name in AIRCRAFT:
        files[name+"/vehicle.yaml"] = PRECISION/"physical.example.yaml"
    return files


def physical_mission(source):
    # Start from the tracked reference route, never from a user's SITL flight plan.
    mission = yaml.safe_load(source.read_text(encoding="utf-8"))
    for name in AIRCRAFT:
        del mission[name]["camera_position_flu_m"], mission[name]["servo"]
    mission["startup_timeout_s"] = 180
    mission["manual_takeoff"] = MANUAL_TAKEOFF.copy()
    mission["waypoint_arrival"] = waypoint_arrival_defaults(physical=True)
    return ("# 实机示例航线。核实两机原点、轴向、航线和投放口位置后再审核。\n"
            "# 航点为 [x, y, z, yaw_deg]，单位为米和度。开启视觉时 target 的 XY 是投放码板预期中心。\n"
            "# 首点在本机原点正上方。两机航点数量相同，返航由任务程序自动倒序。\n"
            + "# 首飞由飞手确认。return_after_delivery 为 true 时，双机投放并闭合后自动解锁返航。\n"
            + "# 设为 false 时，完成目标点地面流程后结束。无舵机时设置 precision.yaml 的 drop.enabled 为 false。\n"
            + "# vision_enabled 为 false 时不启用相机和识别。机体对准 target XY 或本机 (0,0)，不补偿投放口。\n"
            + "# 投放点与起点的板面 map Z 分别取 precision.yaml 中的 target_pad_z_m 与 pad_z_m。\n"
            + "# manual_takeoff 仅用于 MANUAL_OUT，限制水平偏移、起飞过渡的最高 map Z 和三轴合速度。\n"
            + "# waypoint_arrival 为底座确认稳定后的三维距离和合速度上限，去程、返程分别从首点开始计。\n"
            + "# takeoff 首点，transit 中途点，transit_hold 中途已到位等对机，approach 降落前末点。\n"
            + "# relaunch_delay_s 从双机打开回执齐全开始。现场验收完成后再授权，更新配置后重新核查。\n"
            + yaml.safe_dump(dict(physical_verified=False, **mission), sort_keys=False, default_flow_style=None)).encode()


def populate(folder, templates, *, physical=False, verbose=False):
    missing = [key for key in templates if not present(folder/key)]
    if physical:
        team = {} if "team.yaml" in missing else yaml.safe_load((folder/"team.yaml").read_text())
        if legacy_site(folder, team):
            raise ValueError("场地仍含旧硬件参数，先执行 bash init_local_config.sh --migrate " + str(folder))
        if missing and "mission.yaml" not in missing:
            mission = yaml.safe_load((folder/"mission.yaml").read_text())
            if not isinstance(mission, dict) or mission.get("physical_verified") is not False:
                raise ValueError("请先核查并将 mission.yaml 中 physical_verified 设为 false 再补齐 " + str(folder))
    # Read all required sources first. A missing base checkout cannot leave half a profile.
    data = {}
    for key in missing:
        source = templates[key]
        if key.endswith("control.yaml") and not source.is_file():
            raise ValueError("找不到底座控制器模板 %s，请先检出 uav_base_ws 或设置 UAV_BASE_WS" % source)
        data[key] = physical_mission(source) if physical and key == "mission.yaml" else source.read_bytes()
    for key in templates:
        dest = folder/key
        if key in data:
            dest.parent.mkdir(parents=True, exist_ok=True)
            with dest.open("xb") as stream:
                stream.write(data[key])
        if verbose:
            print("[创建]" if key in data else "[保留]", dest)


def adopt_legacy():
    """Keep one real Windows-editable folder and a compatibility path for WSL launchers."""
    dest = LOCAL/"physical"
    # Never move a linked/mounted archive or break a reference outside the site directory.
    portable = (LEGACY.resolve() == LEGACY and dest.resolve() == dest and not LEGACY.is_mount()
                and not any(p.is_symlink() for p in LEGACY.rglob("*")))
    if portable and present(LEGACY/"team.yaml"):
        team = yaml.safe_load((LEGACY/"team.yaml").read_text(encoding="utf-8"))
        for name in AIRCRAFT:
            ref = _vehicle_reference(team, name)
            if not ref.is_absolute() and ".." in ref.parts:
                portable = False
    if not portable:
        print("[保留] 旧场地使用外部路径或链接，继续使用", LEGACY)
        return LEGACY
    # rename is local to one filesystem. Do not copy or rewrite measured values.
    LEGACY.rename(dest)
    try:
        LEGACY.symlink_to(os.path.relpath(dest, LEGACY.parent), target_is_directory=True)
    except OSError:
        dest.rename(LEGACY)
        raise
    print("[迁移]", LEGACY, "->", dest, "（旧路径保留 WSL 兼容链接）")
    return dest


class _ProfileLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError("旧场地存在重复的 YAML 字段，拒绝迁移")
        return result


def legacy_site(folder, team):
    return (isinstance(team, dict) and "physical_verified" in team or
            any((folder/name/"control.yaml").exists() for name in AIRCRAFT))


def migrate(folder):
    """Archive the previous seven flat files. Never guess which hardware values to overwrite."""
    folder = folder.expanduser().resolve()
    files = list(site_templates()) + [name+"/control.yaml" for name in AIRCRAFT]
    team = yaml.load((folder/"team.yaml").read_text(), Loader=_ProfileLoader)
    if not legacy_site(folder, team):
        print("[保留] 当前场地无需迁移", folder)
        return
    # Only convert the known previous format. Do not move linked files or external hardware.
    for key in files:
        path = folder/key
        if not path.is_file() or path.resolve() != path:
            raise ValueError("旧档案缺少文件或使用外部链接，请先核对 " + str(path))
    if (not isinstance(team, dict) or set(team) != {"physical_verified", *AIRCRAFT}
            or type(team["physical_verified"]) is not bool):
        raise ValueError("请核对旧 team.yaml 和 physical_verified")
    mission = yaml.load((folder/"mission.yaml").read_text(), Loader=_ProfileLoader)
    if not isinstance(mission, dict) or "physical_verified" in mission:
        raise ValueError("旧 mission.yaml 格式不匹配")
    migrated = {"mission.yaml": dict(physical_verified=False, **mission), "team.yaml": {}}
    for name in AIRCRAFT:
        unit = team[name]
        key = name+"/vehicle.yaml"
        vehicle = yaml.load((folder/key).read_text(), Loader=_ProfileLoader)
        if (not isinstance(unit, dict) or not {"ip", "fcu_url", "target_system_id"} <= set(unit)
                or set(unit) - {"ip", "base_vehicle", "fcu_url", "target_system_id"}
                or not isinstance(vehicle, dict) or set(vehicle) != {"environment", "board", "servo"}
                or vehicle["environment"] != "physical" or not isinstance(vehicle["servo"], dict)):
            raise ValueError("请核对旧档案 " + name + " 的 team.yaml 和 vehicle.yaml")
        _vehicle_reference(team, name)
        migrated["team.yaml"][name] = dict(base_vehicle=unit.get("base_vehicle", name+"/lio"), ip=unit["ip"])
        migrated[key] = {"board": vehicle["board"]}

    backups = ROOT/"config/backups"
    backups.mkdir(parents=True, exist_ok=True)
    archive = Path(tempfile.mkdtemp(prefix=folder.name+"-", dir=str(backups)))
    print("[原始档案备份]", archive)
    for key in files:
        (archive/key).parent.mkdir(exist_ok=True)
        shutil.copy2(folder/key, archive/key)
    for name in AIRCRAFT:
        old = yaml.safe_load((archive/name/"vehicle.yaml").read_text())
        # Provide a standalone import candidate for the owner of this aircraft.
        (archive/name/"servo.yaml").write_text(yaml.safe_dump(old["servo"], sort_keys=False))
    try:
        for key, data in migrated.items():
            dest = folder/key
            with tempfile.NamedTemporaryFile(dir=dest.parent, mode="w", delete=False) as tmp:
                if key == "mission.yaml":
                    tmp.write("# 实机任务，完成现场验收后再授权。航点为 [x, y, z, yaw_deg]。\n")
                elif key == "team.yaml":
                    tmp.write("# 每台电脑按 IP 匹配机号，实机设备从各自的 base_vehicle 读取。\n")
                else:
                    tmp.write("# 起点降落板。三个长度均为米，像素参数按实机识别效果调整。\n")
                tmp.write(yaml.safe_dump(data, sort_keys=False, allow_unicode=True,
                                         default_flow_style=None if key == "mission.yaml" else False))
            os.replace(tmp.name, dest)
        for name in AIRCRAFT:
            (folder/name/"control.yaml").unlink()  # archived above, never delete the base controller
    except BaseException:
        for key in files:
            shutil.copy2(archive/key, folder/key)
        raise
    print("[迁移] 实机任务已取消授权。请比对备份中的串口、系统 ID、servo.yaml 和 control.yaml，"
          "仅在各自底座机体档案维护。未改写底座。")


def initialize():
    folder = physical_folder()
    populate(LOCAL, sim_templates(), verbose=True)
    if folder == LEGACY:
        if present(LEGACY/"team.yaml") and legacy_site(LEGACY, yaml.safe_load((LEGACY/"team.yaml").read_text())):
            raise ValueError("旧场地尚未转换，请先运行 bash init_local_config.sh --migrate")
        folder = adopt_legacy()
    populate(folder, site_templates(), physical=True, verbose=True)
    print("[实机] 请核对", folder/"team.yaml", "及两机的码板，实机授权在 mission.yaml。硬件和控制器均由底座管理。")


def show():
    sources = sim_sources()
    if present(sources["sim.yaml"]):
        vehicle = yaml.safe_load(sources["sim.yaml"].read_text(encoding="utf-8"))
        sources["sim_camera.yaml"] = calibration_path(sources, vehicle)
    for key, path in sources.items():
        print("[仿真]", key, "->", path if present(path) else "缺少模板 "+str(path))
    folder = physical_folder()
    if folder.is_symlink():
        print("[复用]", folder, "->", folder.resolve())
    for key in site_templates():
        path = folder/key
        print("[实机]", key, "->", path if present(path) else "待初始化 "+str(path))
    if present(folder/"team.yaml"):
        team = yaml.safe_load((folder/"team.yaml").read_text(encoding="utf-8"))
        if legacy_site(folder, team):
            print("[旧档案] 请执行 bash init_local_config.sh --migrate", folder)
        for name in AIRCRAFT:
            profile = vehicle_directory(folder, team, name)
            print("[底座]", name, "->", profile, "" if profile.is_dir() else "（本机无此目录）")
            if profile.is_dir():
                for key in ("vehicle.yaml", "mavros.yaml", "control.yaml", "camera/camera.yaml", "servo/servo.yaml"):
                    print("      ", profile/key, "" if present(profile/key) else "（缺失）")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(prog="bash init_local_config.sh", allow_abbrev=False,
                                     description="初始化 config/local，只补缺失文件，保留本机参数和实测档案。")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--migrate", nargs="?", const="", metavar="SITE",
                      help="备份并转换旧实机场地，默认使用当前场地，迁移后需要重新验收")
    mode.add_argument("--show", action="store_true", help="只查看当前默认读取路径，不写入配置")
    args = parser.parse_args()
    try:
        if args.show:
            show()
        elif args.migrate is not None:
            migrate(Path(args.migrate) if args.migrate else physical_folder())
        else:
            initialize()
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        parser.exit(1, "[配置] %s\n" % exc)
