"""Verify the BlueRoute inputs and create a separate v8 mission profile."""

from hashlib import sha256
import os
from pathlib import Path
import stat
import sys

import yaml

from jar_mission_control.blue_fixed_route import load_blue_fixed_route


MAP_YAML_SHA256 = "d37b0e7cad3e545fc4d3249dafe4b4f0e2e29e6f48391f4a6e70495f8d54e366"
MAP_IMAGE_SHA256 = "a55aeeecc599efa938de89a9133982473183aab730d9d6148b11be7298003297"


def read_yaml(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def check_devices(config_path):
    config = read_yaml(config_path)

    def resolve(key):
        value = Path(config[key]).expanduser()
        return (config_path.parent / value).resolve(strict=True)

    serial_port, lidar_port = (resolve(key) for key in ("serial_dev", "lidar_dev"))
    if serial_port == lidar_port or any(
            not stat.S_ISCHR(port.stat().st_mode) or not os.access(port, os.R_OK | os.W_OK)
            for port in (serial_port, lidar_port)):
        raise ValueError("无法访问独立的 ESP32 和 MS200 串口")
    for key in ("camera", "mapping", "odom_params"):
        if config.get(key):
            read_yaml(resolve(key))


def write_profile(route_path, map_path, mission_path, output_path):
    map_image = map_path.parent / read_yaml(map_path)["image"]
    if any(sha256(path.read_bytes()).hexdigest() != expected for path, expected in (
            (map_path, MAP_YAML_SHA256), (map_image, MAP_IMAGE_SHA256))):
        raise ValueError("BlueRoute 地图与复标所用的地图不匹配")
    model = load_blue_fixed_route(route_path)
    if model.get("map_blocked_phases") != []:
        raise ValueError("BlueRoute 路线需要通过栅格地图检查")
    config = read_yaml(mission_path)
    mission = config["mission_control"]["ros__parameters"]
    racks = [model["initial_racks"][name] for name in "ABCD"]
    landed = [model["stations"][name]["landed_rack"] for name in "ABCD"]
    leg_x, leg_y, radius = model["assumptions"]["leg_geometry_m"]
    mission.update(
        blue_fixed_route_file=str(route_path.resolve()), blue_allow_current_rack_prefixes=True,
        map_frame="map", sim_mode=False, use_sim_time=False, online_slam=False,
        start_pose=model["start_nominal"], start_departure_xy=[0.0, 0.0],
        end_pose=model["end_measured"], end_view_pose=model["end_measured"],
        start_qr_fallback_s=0.0, reset_start_on_command=False,
        lifter_up_angle=20, lifter_down_angle=160, require_lift_feedback=True,
        require_verified_lift=False, lift_timeout_s=8.0, game_duration_s=0.0,
        rack_names=list("ABCD"), rack_codes=["RACKA_75CS", "", "", ""],
        rack_qr_prefixes=[f"RACK{name}_" for name in "ABCD"], pickup_order="A,B,C,D",
        rack_leg_x=leg_x, rack_leg_y=leg_y, rack_leg_radius=radius,
        rack_x=[pose[0] for pose in racks], rack_y=[pose[1] for pose in racks],
        rack_yaw=[pose[2] for pose in racks], rack_docking_source="lidar", lidar_mode="full",
        allow_lateral_motion=True, rack_lidar_closed_loop=True,
        rack_dock_require_live_clearance=True, rack_dock_use_odom_finish=False,
        release_in_region=True, drop_region=[0.0, .80, .30, 1.70],
        drop_x=[pose[0] for pose in landed], drop_y=[pose[1] for pose in landed],
        drop_yaw=[pose[2] for pose in landed], start_obstacle_circle=[0.0] * 3,
        exit_obstacle_circle=[0.0] * 3,
    )
    output_path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    return len(model["phases"])


def main():
    route_path, map_path, mission_path, config_path, output_path = map(Path, sys.argv[1:])
    try:
        check_devices(config_path)
        count = write_profile(route_path, map_path, mission_path, output_path)
    except (KeyError, OSError, ValueError, yaml.YAMLError) as error:
        print(f"[未启动] {error}", file=sys.stderr)
        return 1
    print(f"[配置通过] BlueRoute {count} 段，地图匹配，ESP32 与 MS200 串口存在")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
