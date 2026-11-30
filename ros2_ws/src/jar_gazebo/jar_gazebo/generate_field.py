#!/usr/bin/env python3
"""Generate all DASE7503 game-field simulation assets from field_config.yaml.

Outputs (all committed; re-run after changing field_config.yaml):
  qr_codes/<CONTENT>.png            normal QR textures (reference copies)
  models/rack_a..d/                 rack models with their QR texture
  models/qr_start|qr_end/           START/END QR board models
  worlds/game_field.sdf             the Gazebo world
  config/mission_params_sim.yaml    mission parameters for the sim
  maps/sim_field.{yaml,pgm}         deterministic wall-only navigation map

Run from anywhere (paths are package-relative):
    python3 jar_gazebo/generate_field.py
or: ros2 run jar_gazebo generate_field

Requires: pyyaml, qrcode, pillow (Ubuntu: python3-yaml python3-qrcode
python3-pil). The generated PNGs are committed, so the script only
needs to run after a field_config.yaml change.

QR mirroring: textures on faces that point in -x appear mirrored in
Gazebo (box/plane UV convention). All QR boards the robot looks at are
therefore either +x faces with the normal texture, or -x faces with a
pre-mirrored texture. If racks/END fail to decode while START works,
flip MIRROR_ON_MINUS_X and regenerate.
"""

import sys
import math
from pathlib import Path

import yaml
from PIL import Image, ImageOps

try:
    import qrcode
    from qrcode.constants import ERROR_CORRECT_M
except ImportError:
    sys.exit("generate_field.py requires the 'qrcode' package "
             "(Ubuntu: sudo apt install python3-qrcode)")

PKG_ROOT = Path(__file__).resolve().parent.parent

# See module docstring. True = pre-mirror QR textures shown on -x faces.
MIRROR_ON_MINUS_X = True

SDF_VERSION = "1.8"


# ----------------------------------------------------------------------
# QR textures
# ----------------------------------------------------------------------

def make_qr_png(text: str, path: Path, mirrored: bool = False) -> None:
    qr = qrcode.QRCode(error_correction=ERROR_CORRECT_M, border=4)
    qr.add_data(text)
    qr.make(fit=True)
    img = qr.make_image(fill_color="black", back_color="white").convert("RGB")
    if mirrored:
        img = ImageOps.mirror(img)
    path.parent.mkdir(parents=True, exist_ok=True)
    img.save(path)


def write_qr_set(cfg: dict) -> dict:
    """Write qr_codes/*.png (normal) and return {content: normal_path}."""
    qr_dir = PKG_ROOT / "qr_codes"
    qr_dir.mkdir(parents=True, exist_ok=True)
    contents = set()
    contents.add(cfg["boards"]["start"]["qr"])
    contents.add(cfg["boards"]["end"]["qr"])
    for rack in cfg["racks"].values():
        contents.add(rack["qr"])
    paths = {}
    for content in sorted(contents):
        path = qr_dir / (content + ".png")
        make_qr_png(content, path, mirrored=False)
        paths[content] = path
    return paths


# ----------------------------------------------------------------------
# Rack models (rack_a..d from the rack_base template)
# ----------------------------------------------------------------------

def model_config(name: str, description: str) -> str:
    return (
        '<?xml version="1.0"?>\n'
        "<model>\n"
        f"  <name>{name}</name>\n"
        "  <version>1.0</version>\n"
        f'  <sdf version="{SDF_VERSION}">model.sdf</sdf>\n'
        "  <author>\n"
        "    <name>JackandRos Team</name>\n"
        "    <email>group@example.com</email>\n"
        "  </author>\n"
        f"  <description>{description}</description>\n"
        "</model>\n"
    )


def write_rack_models(cfg: dict, qr_paths: dict) -> None:
    template = (PKG_ROOT / "models" / "rack_base" / "model.sdf").read_text(
        encoding="utf-8")
    for key, rack in cfg["racks"].items():
        name = "rack_" + key.lower()
        model_dir = PKG_ROOT / "models" / name
        model_dir.mkdir(parents=True, exist_ok=True)
        content = qr_paths[rack["qr"]]
        sdf = template.replace("__RACK_NAME__", name)
        sdf = sdf.replace("__QR_TEXTURE__", f"model://{name}/{name}.png")
        (model_dir / "model.sdf").write_text(sdf, encoding="utf-8")
        (model_dir / "model.config").write_text(
            model_config(name, f"Game cargo rack {key} (DASE7503) - generated "
                               "from field_config.yaml"),
            encoding="utf-8")
        make_qr_png(rack["qr"], model_dir / f"{name}.png",
                    mirrored=MIRROR_ON_MINUS_X)  # QR faces -x


# ----------------------------------------------------------------------
# QR board models (qr_start / qr_end)
# ----------------------------------------------------------------------

def board_model_sdf(model_name: str, board: dict, mirrored: bool) -> str:
    """Thin board + pole, static; model yaw rotates the board's face normal."""
    if board["face"] == "+x":
        normal = "1 0 0"
    else:
        normal = "-1 0 0"
    half = board["size"] / 2.0
    z = board["z"]
    pole_h = z - half          # pole from ground to board bottom
    return f"""<?xml version="1.0"?>
<sdf version="{SDF_VERSION}">
  <model name="{model_name}">
    <static>true</static>
    <link name="body">
      <visual name="board">
        <pose>0 0 {z} 0 0 0</pose>
        <geometry>
          <plane>
            <normal>{normal}</normal>
            <size>{board['size']} {board['size']}</size>
          </plane>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <pbr>
            <metal>
              <albedo_map>model://{model_name}/{model_name}.png</albedo_map>
            </metal>
          </pbr>
        </material>
      </visual>
      <visual name="pole">
        <pose>-0.02 0 {pole_h / 2.0} 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.008</radius>
            <length>{pole_h}</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.3 0.3 0.3 1</ambient>
          <diffuse>0.3 0.3 0.3 1</diffuse>
        </material>
      </visual>
      <collision name="pole_col">
        <pose>-0.02 0 {pole_h / 2.0} 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.008</radius>
            <length>{pole_h}</length>
          </cylinder>
        </geometry>
      </collision>
      <collision name="board_col">
        <pose>0 0 {z} 0 0 0</pose>
        <geometry><box><size>0.004 {board['size']} {board['size']}</size></box></geometry>
      </collision>
    </link>
  </model>
</sdf>
"""


def write_board_models(cfg: dict, qr_paths: dict) -> None:
    boards = cfg["boards"]
    for key in ("start", "end"):
        board = boards[key]
        name = "qr_" + key
        model_dir = PKG_ROOT / "models" / name
        model_dir.mkdir(parents=True, exist_ok=True)
        mirrored = MIRROR_ON_MINUS_X and board["face"] == "-x"
        (model_dir / "model.sdf").write_text(
            board_model_sdf(name, board, mirrored), encoding="utf-8")
        (model_dir / "model.config").write_text(
            model_config(name, f"{board['qr']} QR board (DASE7503) - generated "
                               "from field_config.yaml"),
            encoding="utf-8")
        make_qr_png(board["qr"], model_dir / f"{name}.png", mirrored=mirrored)


# ----------------------------------------------------------------------
# World
# ----------------------------------------------------------------------

def _box(name: str, size, pose, material, collision: bool = True) -> str:
    col = ""
    if collision:
        col = (f'      <collision name="{name}_col">\n'
               f"        <pose>{pose}</pose>\n"
               f"        <geometry><box><size>{size}</size></box></geometry>\n"
               "      </collision>\n")
    return (
        f'    <visual name="{name}">\n'
        f"      <pose>{pose}</pose>\n"
        f"      <geometry><box><size>{size}</size></box></geometry>\n"
        "      <material>\n"
        f"        <ambient>{material}</ambient>\n"
        f"        <diffuse>{material}</diffuse>\n"
        f"        <specular>0.1 0.1 0.1 1</specular>\n"
        "      </material>\n"
        "    </visual>\n" + col)


def render_world(cfg: dict) -> str:
    f = cfg["field"]
    sx, sy = f["size_x"], f["size_y"]
    t, h = f["wall_thickness"], f["wall_height"]
    wn = cfg["world_name"]

    # Wall boxes: inner faces at x=0, x=sx, y=0, y=sy
    walls = (
        _box("wall_north", f"{sx + 2 * t} {t} {h}",
             f"{sx / 2} {sy + t / 2} {h / 2} 0 0 0", "0.85 0.65 0.25 1") +
        _box("wall_south", f"{sx + 2 * t} {t} {h}",
             f"{sx / 2} {-t / 2} {h / 2} 0 0 0", "0.85 0.65 0.25 1") +
        _box("wall_west", f"{t} {sy + 2 * t} {h}",
             f"{-t / 2} {sy / 2} {h / 2} 0 0 0", "0.85 0.65 0.25 1") +
        _box("wall_east", f"{t} {sy + 2 * t} {h}",
             f"{sx + t / 2} {sy / 2} {h / 2} 0 0 0", "0.85 0.65 0.25 1")
    )

    # Zone markers (painted floor areas, visual only)
    zs = cfg["zones"]["start"]
    zd = cfg["zones"]["destination"]
    zs_cx = (zs["x_min"] + zs["x_max"]) / 2.0
    zs_cy = (zs["y_min"] + zs["y_max"]) / 2.0
    zd_cx = (zd["x_min"] + zd["x_max"]) / 2.0
    zd_cy = (zd["y_min"] + zd["y_max"]) / 2.0
    zones = (
        _box("zone_start", f"{zs['x_max'] - zs['x_min']} "
                           f"{zs['y_max'] - zs['y_min']} 0.002",
             f"{zs_cx} {zs_cy} 0.001 0 0 0", "0.2 0.7 0.3 1",
             collision=False) +
        _box("zone_destination", f"{zd['x_max'] - zd['x_min']} "
                                 f"{zd['y_max'] - zd['y_min']} 0.002",
             f"{zd_cx} {zd_cy} 0.001 0 0 0", "0.25 0.45 0.85 1",
             collision=False)
    )

    # Rack includes
    racks = ""
    for key, rack in cfg["racks"].items():
        racks += (
            "    <include>\n"
            f"      <name>rack_{key.lower()}</name>\n"
            f"      <pose>{rack['x']} {rack['y']} 0 0 0 0</pose>\n"
            f"      <uri>model://rack_{key.lower()}</uri>\n"
            "    </include>\n"
        )

    # QR board includes
    b_start, b_end = cfg["boards"]["start"], cfg["boards"]["end"]
    boards = (
        "    <include>\n"
        "      <name>qr_start</name>\n"
        f"      <pose>{b_start['x']} {b_start['y']} 0 0 0 {b_start.get('yaw',0.)}</pose>\n"
        "      <uri>model://qr_start</uri>\n"
        "    </include>\n"
        "    <include>\n"
        "      <name>qr_end</name>\n"
        f"      <pose>{b_end['x']} {b_end['y']} 0 0 0 {b_end.get('yaw',0.)}</pose>\n"
        "      <uri>model://qr_end</uri>\n"
        "    </include>\n"
    )

    spawn = cfg["robot_spawn"]
    robot = (
        "    <include>\n"
        "      <name>jar_robot</name>\n"
        f"      <pose>{spawn['x']} {spawn['y']} 0 0 0 {spawn['yaw']}</pose>\n"
        "      <uri>model://jar_robot</uri>\n"
        "    </include>\n"
    )

    return f"""<?xml version="1.0"?>
<sdf version="{SDF_VERSION}">
  <world name="{wn}">

    <physics name="1ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>1 1 1 1</diffuse>
      <specular>0.5 0.5 0.5 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <!-- Read-only overview for evidence, never subscribed by navigation. -->
    <model name="evaluation_camera">
      <static>true</static>
      <pose>{sx/2} {sy/2} 2.8 0 1.5707963267948966 1.5707963267948966</pose>
      <link name="link">
        <sensor name="overview" type="camera">
          <topic>overview</topic><update_rate>10</update_rate><always_on>true</always_on>
          <camera><horizontal_fov>1.2</horizontal_fov>
            <image><width>640</width><height>480</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>10</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
    <!-- Surrounding floor (visual only; the field box below carries
         the physics). -->
    <model name="outer_floor">
      <static>true</static>
      <link name="link">
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>40 40</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.25 0.25 0.25 1</ambient>
            <diffuse>0.25 0.25 0.25 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- Playing field surface (top at z=0). -->
    <model name="field">
      <static>true</static>
      <pose>{sx / 2} {sy / 2} -0.01 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>{sx} {sy} 0.02</size></box></geometry>
          <material>
            <ambient>0.75 0.75 0.75 1</ambient>
            <diffuse>0.75 0.75 0.75 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>
        </visual>
        <collision name="collision">
          <geometry><box><size>{sx} {sy} 0.02</size></box></geometry>
        </collision>
      </link>
    </model>

    <!-- Painted start/destination zone markers (visual only). -->
    <model name="zones">
      <static>true</static>
      <link name="link">
{zones}      </link>
    </model>

    <!-- Field walls (collide: -2 points per touch in the real game). -->
    <model name="walls">
      <static>true</static>
      <link name="link">
{walls}      </link>
    </model>

    <!-- Cargo racks A-D (QR face on the -x side). -->
{racks}
    <!-- QR boards of the start / destination points. -->
{boards}
    <!-- The robot spawns inside the start zone, facing into the field. -->
{robot}
  </world>
</sdf>
"""


# ----------------------------------------------------------------------
# mission_params_sim.yaml
# ----------------------------------------------------------------------

def render_mission_params(cfg: dict) -> str:
    m = cfg['mission']
    racks = list(cfg['racks'].items())
    params = dict(use_sim_time=True, sim_mode=True,
        start_pose=[cfg['robot_spawn'][k] for k in ('x','y','yaw')],
        end_pose=[m['end_pose'][k] for k in ('x','y','yaw')],
        rack_names=[k for k,r in racks],
        rack_qr_prefixes=['RACK'+k+'_' for k,r in racks],
        rack_x=[float(r['x']) for k,r in racks], rack_y=[float(r['y']) for k,r in racks],
        rack_yaw=[0.0]*len(racks), rack_codes=[r['qr'] for k,r in racks],
        drop_x=[p[0] for p in m['drop_poses']], drop_y=[p[1] for p in m['drop_poses']],
        drop_yaw=[p[2] for p in m['drop_poses']], end_view_pose=m['end_view_pose'],
        use_drop_wall_localization=True,drop_wall_offset=float(cfg['field']['size_x']),end_wall_normal_yaw=0.,
        direct_drop_navigation=True,drop_max_xy_sigma_m=.03,drop_max_yaw_sigma_rad=.08,drop_max_amcl_age_s=1.,
        schedule_turn_cost_m_per_rad=.35,
        qr_search_timeout_s=1.,
          game_duration_s=180.0, dock_distance=0.46, exit_distance=0.34,
        lifter_down_angle=0, lifter_contact_angle=74, lifter_up_angle=90,
        require_lift_feedback=True)
    return yaml.safe_dump({'mission_control': {'ros__parameters': params}}, sort_keys=False)


# ----------------------------------------------------------------------

def write_navigation_map(cfg: dict) -> None:
    """Generate a deterministic occupancy map from the known field walls.

    Movable racks are intentionally omitted; the live obstacle layer observes
    them through lidar while the static layer remains valid after deliveries.
    """
    field = cfg["field"]
    sx = float(field["size_x"])
    sy = float(field["size_y"])
    wall = float(field["wall_thickness"])
    resolution = 0.02
    margin = 0.20
    origin_x = -margin
    origin_y = -margin
    width = math.ceil((sx + 2.0 * margin) / resolution)
    height = math.ceil((sy + 2.0 * margin) / resolution)

    pixels = bytearray()
    # PGM rows run from the top of the map (largest world y) downwards.
    for image_y in range(height):
        world_y = origin_y + (height - image_y - 0.5) * resolution
        for image_x in range(width):
            world_x = origin_x + (image_x + 0.5) * resolution
            within_wall_extent = (
                -wall <= world_x <= sx + wall
                and -wall <= world_y <= sy + wall)
            on_wall = within_wall_extent and (
                world_x <= 0.0 or world_x >= sx
                or world_y <= 0.0 or world_y >= sy)
            inside_field = 0.0 < world_x < sx and 0.0 < world_y < sy
            on_board=any(math.hypot(world_x-b['x'],world_y-b['y']) < b['size']/2+.015 for b in cfg['boards'].values())
            pixels.append(0 if on_wall or on_board else (254 if inside_field else 205))

    maps_dir = PKG_ROOT / "maps"
    maps_dir.mkdir(parents=True, exist_ok=True)
    pgm_path = maps_dir / "sim_field.pgm"
    pgm_path.write_bytes(
        f"P5\n{width} {height}\n255\n".encode("ascii") + bytes(pixels))
    yaml_path = maps_dir / "sim_field.yaml"
    yaml_path.write_text(
        "image: sim_field.pgm\n"
        "mode: trinary\n"
        f"resolution: {resolution}\n"
        f"origin: [{origin_x}, {origin_y}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.25\n",
        encoding="utf-8")
    print(f"wrote {pgm_path}")
    print(f"wrote {yaml_path}")


# ----------------------------------------------------------------------

def main() -> None:
    cfg_path = PKG_ROOT / "config" / "field_config.yaml"
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))

    qr_paths = write_qr_set(cfg)
    write_rack_models(cfg, qr_paths)
    write_board_models(cfg, qr_paths)

    world_path = PKG_ROOT / "worlds" / "game_field.sdf"
    world_path.write_text(render_world(cfg), encoding="utf-8")
    print(f"wrote {world_path}")

    mission_path = PKG_ROOT / "config" / "mission_params_sim.yaml"
    mission_path.write_text(render_mission_params(cfg), encoding="utf-8")
    print(f"wrote {mission_path}")

    write_navigation_map(cfg)

    print("Done. Rebuild the workspace so the new data files are installed:")
    print("  colcon build --symlink-install")


if __name__ == "__main__":
    main()
