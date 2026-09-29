#!/usr/bin/env python3
"""Validate the deliberately small v1 scenario format before Docker starts."""
import argparse
import json
import math
from pathlib import Path
import yaml

VEHICLES = {"gz_x500", "gz_x500_mono_cam", "gz_x500_mono_cam_down", "gz_x500_depth"}
WORLDS = {"edra_marker", "default", "aruco"}
CAMERAS = {
    "gz_x500": "none",
    "gz_x500_mono_cam": "mono",
    "gz_x500_mono_cam_down": "mono",
    "gz_x500_depth": "depth",
}


def load_scenario(name, vehicle=None, world=None, root=None, max_rtf=None):
    root = Path(root or Path(__file__).resolve().parents[1] / "scenarios")
    if not name.isidentifier():
        raise ValueError("scenario name must be an identifier")
    path = root / f"{name}.yaml"
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict) or data.get("schema") != 1 or data.get("name") != name:
        raise ValueError("unsupported or mismatched scenario schema/name")
    data["vehicle"] = vehicle or data.get("vehicle")
    data["world"] = world or data.get("world")
    if data["vehicle"] not in VEHICLES or data["world"] not in WORLDS:
        raise ValueError("unknown vehicle or world")
    camera = data.get("camera")
    if not isinstance(camera, dict) or camera.get("kind") != CAMERAS[data["vehicle"]]:
        raise ValueError("camera contract does not match vehicle; choose another scenario")
    if camera["kind"] != "none":
        for field in ("expected_frame", "image_topic", "info_topic", "gazebo_rgb_sensor"):
            if not isinstance(camera.get(field), str) or not camera[field]:
                raise ValueError(f"missing camera {field}")
        if camera["kind"] == "depth" and not camera.get("gazebo_depth_topic", "").startswith("/"):
            raise ValueError("missing absolute gazebo_depth_topic")
    mission = data.get("mission")
    if not isinstance(mission, dict):
        raise ValueError("missing mission")
    for field in ("takeoff_m", "tolerance_m", "hold_s", "timeout_s"):
        value = mission.get(field)
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"invalid mission {field}")
    xyz = mission.get("waypoint_enu_m")
    if not isinstance(xyz, list) or len(xyz) != 3 or any(not isinstance(n, (int, float)) or not math.isfinite(n) for n in xyz):
        raise ValueError("invalid waypoint_enu_m")
    if xyz[2] <= 0 or mission["timeout_s"] <= mission["hold_s"]:
        raise ValueError("invalid mission altitude or timeout")
    if max_rtf is not None:
        if not math.isfinite(max_rtf) or not 0.25 <= max_rtf <= 1.0:
            raise ValueError("max_rtf must be between 0.25 and 1.0")
        data["max_rtf"] = max_rtf
    return data


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("name", nargs="?", default="x500_down")
    parser.add_argument("--vehicle", choices=sorted(VEHICLES))
    parser.add_argument("--world", choices=sorted(WORLDS))
    parser.add_argument("--max-rtf", type=float, help="Gazebo real-time-factor cap (0.25 to 1.0)")
    args = parser.parse_args()
    print(json.dumps(load_scenario(args.name, args.vehicle, args.world, max_rtf=args.max_rtf), sort_keys=True))
