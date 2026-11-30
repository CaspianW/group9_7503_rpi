import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jar_navigation"))

from teach_waypoint import apply_pose, parse_target


def parameters():
    return {
        "rack_names": ["A", "B", "C", "D"],
        "rack_x": [1.88, 1.18, 1.68, 1.08],
        "rack_y": [1.47, 0.61, 0.31, 1.62],
        "rack_yaw": [0.0, math.pi, math.pi, math.pi],
        "rack_qr_view_xy": [0.0] * 8,
        "rack_dock_view_xy": [0.0] * 8,
        "rack_dock_refine_xy": [0.0] * 8,
        "drop_stage_xy": [0.0] * 8,
        "drop_x": [2.78, 2.72, 2.36, 2.40],
        "drop_y": [0.57, 1.02, 1.21, 0.63],
        "drop_yaw": [-math.pi, -math.pi, math.pi, math.pi],
        "start_pose": [0.26, 1.06, math.pi / 4],
        "end_pose": [2.4, 0.55, 0.0],
        "end_view_pose": [1.85, 1.30, math.pi / 4],
    }


def test_direct_target_updates_full_pose():
    p = parameters()
    target = parse_target("start", p)
    old, new = apply_pose(p, target, (0.30, 1.10, 0.80), 0.08)
    assert old == [0.26, 1.06, math.pi / 4]
    assert new == [0.30, 1.10, 0.80]
    assert p["start_pose"] == new


def test_qr_target_requires_heading_toward_rack_and_updates_pair():
    p = parameters()
    target = parse_target("qr-B", p)
    x, y = 1.93, 0.69
    yaw = math.atan2(p["rack_y"][1] - y, p["rack_x"][1] - x)
    old, new = apply_pose(p, target, (x, y, yaw), 0.08)
    assert old == [0.0, 0.0]
    assert new == pytest.approx([x, y])
    assert p["rack_qr_view_xy"][2:4] == pytest.approx([x, y])


def test_actionable_pair_rejects_wrong_direction():
    p = parameters()
    target = parse_target("dock-refine-B", p)
    with pytest.raises(ValueError, match="automatic heading"):
        apply_pose(p, target, (1.5, 0.65, 0.0), 0.08)


def test_drop_target_converts_base_link_to_rack_center():
    from jar_navigation.safety import SUPPORT_X, SUPPORT_Y, base_for_rack

    p = parameters()
    target = parse_target("drop-C", p)
    rack = (2.31, 1.30, math.pi)
    base = base_for_rack(*rack)
    apply_pose(p, target, base, 0.08)
    assert (p["drop_x"][2], p["drop_y"][2], p["drop_yaw"][2]) == pytest.approx(rack)


def test_stopped_heading_uses_both_components_of_circular_mean():
    from teach_waypoint import summarize

    pose, spread = summarize([(0.3, 1.0, 0.83)] * 3)
    assert pose[2] == pytest.approx(0.83)
    assert spread == pytest.approx((0.0, 0.0, 0.0))

def test_pickup_target_updates_only_one_rack_and_its_entry_heading():
    from jar_navigation.safety import SUPPORT_X, SUPPORT_Y
    from teach_waypoint import apply_pose, parse_target

    p = parameters()
    values = [list(p[key]) for key in ("rack_x", "rack_y", "rack_yaw")]
    pose = (1.50, 1.20, -math.pi / 2)
    _, new = apply_pose(p, parse_target("pickup-A", p), pose, 0.08)
    assert new == pytest.approx((1.50 + SUPPORT_Y, 1.20 - SUPPORT_X, -math.pi / 2))
    for key, old in zip(("rack_x", "rack_y", "rack_yaw"), values):
        assert p[key][1:] == old[1:]


def test_face_on_qr_heading_matches_entry_direction_with_lateral_offset():
    from teach_waypoint import apply_pose, parse_target

    p = parameters()
    target = parse_target("qr-A", p)
    p["rack_qr_face_on"] = True
    _, new = apply_pose(p, target, (1.452, 1.356, 0.0), 0.08)
    assert new == pytest.approx([1.452, 1.356])
    with pytest.raises(ValueError, match="automatic heading"):
        apply_pose(p, target, (1.452, 1.356, 0.2), 0.08)


def test_map_guard_accepts_face_on_scan_and_rejects_bad_wall_pose():
    from teach_waypoint import parse_target, validate_test_pose

    map_path = ROOT / "ros2_ws/src/jar_navigation/maps/course_prior.yaml"
    p = parameters()
    target = parse_target("qr-A", p)
    validate_test_pose(map_path, target, (1.452, 1.356, 0.0), [.0001, .0001, .0002], p)
    with pytest.raises(ValueError, match="footprint intersects"):
        validate_test_pose(map_path, target, (.7001, 1.8723, math.radians(67.09)),
                           [.0001, .0001, .0002], p)
    with pytest.raises(ValueError, match="covariance"):
        validate_test_pose(map_path, target, (1.452, 1.356, 0.0), [.002, .0001, .0002], p)
