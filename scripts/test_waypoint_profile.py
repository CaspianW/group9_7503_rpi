#!/usr/bin/env python3
"""Generate the face-on QR approach draft from the formal mission profile."""

import argparse
import math
from pathlib import Path

import yaml


# Measured A rack pose in base_link at the site, in metres and radians.
A_RACK_IN_BASE = (0.42775491956, 0.11440401825, 0.00199204735)


def generate_draft(formal_config, new_draft):
    profile = yaml.safe_load(formal_config.read_text(encoding="utf-8"))
    params = profile["mission_control"]["ros__parameters"]
    names = params["rack_names"]
    if names != ["A", "B", "C", "D"]:
        raise ValueError("Expected the formal A, B, C, D rack order")

    view_xy = params["rack_qr_view_xy"].copy()
    lateral_offsets = params["rack_qr_view_left_m"].copy()
    view_distance = float(params["rack_qr_view_distance_m"])
    if len(view_xy) != 2 * len(names) or len(lateral_offsets) != len(names):
        raise ValueError("Expected one QR position and lateral offset per rack")
    rack_x, rack_y, rack_yaw = (params[key] for key in ("rack_x", "rack_y", "rack_yaw"))
    if any(len(values) != len(names) for values in (rack_x, rack_y, rack_yaw)):
        raise ValueError("Expected one center and entry heading per rack")

    forward, left, relative_yaw = A_RACK_IN_BASE
    measured_base_yaw = rack_yaw[0] - relative_yaw
    cos_yaw, sin_yaw = math.cos(measured_base_yaw), math.sin(measured_base_yaw)
    view_xy[:2] = [
        rack_x[0] - cos_yaw * forward + sin_yaw * left,
        rack_y[0] - sin_yaw * forward - cos_yaw * left,
    ]

    for index in range(1, len(names)):
        first = 2 * index
        x, y, yaw = rack_x[index], rack_y[index], rack_yaw[index]
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        previous_view = view_xy[first:first + 2]
        if any(previous_view):
            previous_x, previous_y = previous_view
            distance = (x - previous_x) * cos_yaw + (y - previous_y) * sin_yaw
        else:
            distance = view_distance
        if not math.isfinite(distance) or distance <= 0.0:
            raise ValueError(f"Rack {names[index]} QR view must be on the entry side")
        view_xy[first:first + 2] = [x - distance * cos_yaw, y - distance * sin_yaw]
        lateral_offsets[index] = 0.0

    params["rack_qr_face_on"] = True
    params["rack_qr_require_expected"] = True
    params["rack_qr_view_xy"] = view_xy
    params["rack_qr_view_left_m"] = lateral_offsets
    draft = yaml.safe_dump(profile, sort_keys=False, allow_unicode=True)
    with new_draft.open("x", encoding="utf-8") as output:
        output.write(
            "# Face-on QR test draft. Site validation is pending.\n"
            "# A scan position is inferred from the measured rack pose in base_link\n"
            "# using the formal A rack pose as the map anchor.\n"
            "# B-D keep their previous longitudinal stand-off on their entry axes.\n"
        )
        output.write(draft)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("formal_config", type=Path)
    parser.add_argument("new_draft", type=Path)
    args = parser.parse_args()
    try:
        generate_draft(args.formal_config, args.new_draft)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
