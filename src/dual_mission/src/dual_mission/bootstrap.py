"""Choose this aircraft before importing rospy or opening any hardware."""
from ipaddress import IPv4Address
import json
import os
import subprocess

from precision_vision.model import load_yaml

from .config_paths import AIRCRAFT as NAMES


def team_addresses(team):
    addresses = {}
    for name in NAMES:
        try:
            value = team[name]["ip"]
            ip = IPv4Address(str(value))
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("请填写 team.yaml 的 "+name+".ip（机载电脑局域网 IPv4）") from exc
        if (str(ip) != value or ip.is_loopback or ip.is_multicast or ip.is_unspecified
                or ip.is_reserved or ip.is_link_local):
            raise ValueError("Expected a LAN address for "+name)
        addresses[name] = value
    if addresses["uav1"] == addresses["uav2"]:
        raise ValueError("The airframes must have distinct IP addresses")
    return addresses


def local_addresses():
    links = json.loads(subprocess.check_output(["ip", "-j", "-4", "address", "show", "up"],
                                               text=True, timeout=4))
    return {a["local"] for link in links if "LOOPBACK" not in link.get("flags", [])
            for a in link.get("addr_info", [])
            if a["family"] == "inet" and a["scope"] == "global" and not a.get("tentative")}


def identify(addresses, local, requested=None):
    found = [name for name in NAMES if addresses[name] in local]
    if len(found) != 1:
        raise ValueError("本机只能匹配一个机号，当前匹配 %s，本机 IPv4 %s，配置 %s"
                         % (found, sorted(local), addresses))
    if requested and found[0] != requested:
        raise ValueError("本机为 %s，拒绝按 %s 启动" % (found[0], requested))
    return found[0]


def validation_vehicle(folder):
    """Pick the on-board camera offline. With neither IP present validate both profiles."""
    addresses = team_addresses(load_yaml(folder/"team.yaml"))
    local = local_addresses()
    if any(ip in local for ip in addresses.values()):
        return identify(addresses, local)
    return None


def configure(folder, requested=None, pilot=False, pair=False):
    if os.environ.get("DUAL_SITL_RUN") or os.environ.get("DUAL_SIM_FAULT"):
        raise RuntimeError("禁止从仿真会话进入实机入口")
    addresses = team_addresses(load_yaml(folder/"team.yaml"))
    name = identify(addresses, local_addresses(), requested)
    ip = addresses[name]
    for key in ("ROS_NAMESPACE", "ROS_HOSTNAME", "ROS_IPV6"):
        os.environ.pop(key, None)
    os.environ.update(ROS_IP=ip, ROS_MASTER_URI="http://"+ip+":11311")
    if pilot or (pair and name == "uav2"):
        os.environ["ROS_NAMESPACE"] = "/"+name
    print("[network] %s ROS_IP=%s ROS_MASTER_URI=%s" % (name, ip, os.environ["ROS_MASTER_URI"]), flush=True)
    return name
