"""Cross-check BlueRoute START against the fixed map and independent wall fits."""

from functools import lru_cache
import math
from pathlib import Path

import cv2
import numpy as np
import yaml

from jar_mission_control.drop_wall_pose import two_wall_pose
from jar_navigation.safety import grid_collision, wrap

EAST_WALL = 3.02
NORTH_WALL = 2.00


@lru_cache(maxsize=2)
def occupancy_map(path):
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    image = cv2.imread(str(path.parent / config["image"]), cv2.IMREAD_GRAYSCALE)
    if image is None or config.get("mode", "trinary") != "trinary":
        raise ValueError("BlueRoute occupancy map is missing or invalid")
    origin = tuple(config["origin"])
    resolution = float(config["resolution"])
    height, width = image.shape
    if (len(origin) != 3 or abs(origin[2]) > 1e-6
            or abs(origin[0] + width * resolution - EAST_WALL) > .06
            or abs(origin[1] + height * resolution - NORTH_WALL) > .06):
        raise ValueError("Map dimensions or axes do not match BlueRoute")
    probability = 1.0 - image.astype(float) / 255.0
    if config.get("negate", 0):
        probability = 1.0 - probability
    grid = np.flipud(np.where(probability > config["occupied_thresh"], 100,
                             np.where(probability < config["free_thresh"], 0, -1)))
    return grid.ravel().tolist(), width, height, resolution, origin


def blue_start_sweep_clear(map_yaml, pose, speeds):
    """Keep the commanded chassis sweep clear of the fixed occupancy map."""
    static_map = occupancy_map(Path(map_yaml).resolve())
    return not grid_collision(*static_map, pose, *speeds)


def scan_points_in_base(scan, laser_in_base):
    x, y, yaw = laser_in_base
    points = []
    for i, distance in enumerate(scan.ranges):
        if math.isfinite(distance) and max(.10, scan.range_min) <= distance <= min(2.8, scan.range_max):
            angle = yaw + scan.angle_min + i * scan.angle_increment
            points.append((x + distance * math.cos(angle), y + distance * math.sin(angle)))
    return points


def validate_blue_start_pose(map_yaml, pose, scan, laser_in_base):
    """Return the independently measured pose, agreeing with fresh AMCL.

    East plus at least one of the two side walls constrain x, y and yaw.
    The prior selects a wall association and cannot replace a measured wall.
    """
    static_map = occupancy_map(Path(map_yaml).resolve())
    if grid_collision(*static_map, pose, 0., 0., 0.):
        raise ValueError("AMCL places the chassis against a wall or outside the map")
    points = scan_points_in_base(scan, laser_in_base)
    fits = []
    for north_wall in (True, False):
        try:
            measured, _ = two_wall_pose(points, pose, EAST_WALL, NORTH_WALL, north_wall)
        except ValueError:
            continue
        if math.dist(measured[:2], pose[:2]) <= .075 and abs(wrap(measured[2] - pose[2])) <= .085:
            fits.append(measured)
    if not fits:
        raise ValueError("Fresh LiDAR does not confirm the START walls and AMCL pose")
    measured = fits[0]
    if len(fits) == 2:
        other = fits[1]
        if math.dist(measured[:2], other[:2]) > .04 or abs(wrap(measured[2] - other[2])) > .045:
            raise ValueError("North and south wall fixes disagree")
        measured = ((measured[0] + other[0]) * .5, (measured[1] + other[1]) * .5,
                    wrap(measured[2] + .5 * wrap(other[2] - measured[2])))
    if grid_collision(*static_map, measured, 0., 0., 0.):
        raise ValueError("Wall-measured pose places the chassis against the map boundary")
    return measured
