"""Evaluate reproducible Gazebo drift trials and render aligned occupancy grids."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from analyze_sim_drift import summarize


FIELD_X, FIELD_Y = 3.02, 2.0
MAP_SCALE = 106
MAP_ORIGIN = (42, 259)
OCCUPIED = (34, 48, 63)
FREE = (232, 238, 243)
UNKNOWN = (172, 184, 197)
REFERENCE = (195, 75, 38)


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def world_map_position(row):
    """Anchor the map on the first coincident pose, once for the whole run."""
    mx, my, heading = row['estimate']
    x, y, truth_heading = row['truth']
    angle = truth_heading - heading
    c, s = math.cos(angle), math.sin(angle)
    return x - c * mx + s * my, y - s * mx - c * my, angle


def cell_transform(grid, anchor):
    ox, oy = grid['origin']
    x, y, heading = anchor
    c, s = math.cos(heading), math.sin(heading)
    cx, cy = x + c * ox - s * oy, y + s * ox + c * oy
    angle = heading + grid['origin_yaw']
    resolution = grid['resolution']
    dx, dy = resolution * math.cos(angle), resolution * math.sin(angle)
    return lambda i, j: (cx + i * dx - j * dy, cy + i * dy + j * dx)


def score_walls(grid, world_cell):
    occupied = [world_cell(i % grid['width'] + .5, i // grid['width'] + .5)
                for i, value in enumerate(grid['data']) if value >= 65]
    # Avoid corners. Sample near the centre line of each wall's inner face.
    points = [(x / 20, y) for x in range(3, 58) for y in (0., FIELD_Y)]
    points += [(x, y / 20) for y in range(3, 38) for x in (0., FIELD_X)]
    errors = [math.sqrt(min(((x - px)**2 + (y - py)**2 for px, py in occupied), default=math.inf))
              for x, y in points]
    hits = [error for error in errors if error <= .25]
    return dict(wall_within_10_cm_pct=100 * sum(error <= .10 for error in errors) / len(points),
                wall_error_visible_rms_cm=100 * math.sqrt(sum(error**2 for error in hits) / len(hits)) if hits else None,
                wall_visible_pct=100 * len(hits) / len(points))


def read_case(root, name):
    case_dir = root / name
    if not all((case_dir / report).exists() for report in ('mission_result.json', 'physical_result.json')):
        case_dir = root / f'{name}_retry'
    experiment = read_json(case_dir / 'experiment.json')
    mission = read_json(case_dir / 'mission_result.json')
    physical = read_json(case_dir / 'physical_result.json')
    trace = [json.loads(line) for line in (case_dir / 'motion_trace.jsonl').read_text().splitlines()]
    rows = [row for row in trace if all(key in row for key in ('truth', '/odom', 'estimate'))]
    anchor = world_map_position(rows[0])
    status = Counter(row.get('/motion_status') for row in trace)
    results = dict(case=name, evidence_dir=case_dir.name, experiment=experiment,
                   samples=len(rows), mission_s=mission['elapsed_s'], delivered=len(physical['delivered']),
                   truth_distance_m=sum(math.dist(prev['truth'][:2], curr['truth'][:2])
                                        for prev, curr in zip(rows, rows[1:])),
                   passed=mission['success'] and physical['success'], failure=mission['reason'],
                   wall_contacts=physical['wall_contacts'], end_scan_count=physical['end_scan_count'],
                   motion_status={name: count for name, count in status.items() if name is not None},
                   odom=summarize(rows, '/odom'), slam=summarize(rows, 'estimate'), maps={})
    grids = {}
    for path in sorted((case_dir / 'maps').glob('*.json')):
        grid = read_json(path)
        world_cell = cell_transform(grid, anchor)
        relative_time = grid['map_stamp'] - grid['mission_start']
        results['maps'][path.stem] = dict(map_time_s=relative_time, **score_walls(grid, world_cell))
        grids[path.stem] = (grid, world_cell)
    return results, grids


def draw_map(grid_entry, result, checkpoint):
    grid, world_cell = grid_entry
    image = Image.new('RGB', (406, 282), 'white')
    draw = ImageDraw.Draw(image)

    def pixel(point):
        return MAP_ORIGIN[0] + MAP_SCALE * point[0], MAP_ORIGIN[1] - MAP_SCALE * point[1]

    for index, value in enumerate(grid['data']):
        i, j = index % grid['width'], index // grid['width']
        colour = UNKNOWN if value < 0 else (OCCUPIED if value >= 65 else FREE)
        draw.polygon([pixel(world_cell(u, v)) for u, v in ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))],
                     fill=colour)
    wall_outline = [(0., 0.), (FIELD_X, 0.), (FIELD_X, FIELD_Y), (0., FIELD_Y), (0., 0.)]
    for start, end in zip(wall_outline, wall_outline[1:]):
        x0, y0 = pixel(start)
        x1, y1 = pixel(end)
        length = math.dist((x0, y0), (x1, y1))
        for i in range(0, math.ceil(length), 10):
            fractions = (i / length, min(i + 5, length) / length)
            draw.line([(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t) for t in fractions], fill=REFERENCE, width=2)
    score = result['maps'][checkpoint]
    draw.rectangle((0, 0, image.width, 36), fill='white')
    draw.text((10, 5), f'{result["case"]}  |  {score["map_time_s"]:.1f} s  |  {result["delivered"]}/4 by finish',
              font=ImageFont.load_default(size=15), fill=OCCUPIED)
    wall_error = score['wall_error_visible_rms_cm']
    rms = 'n/a' if wall_error is None else f'{wall_error:.2f} cm'
    draw.text((10, 22), f'Wall RMS {rms}  |  {score["wall_within_10_cm_pct"]:.0f}% within 10 cm',
              font=ImageFont.load_default(size=12), fill=OCCUPIED)
    return image


def montage(path, title, panels, columns):
    rows = math.ceil(len(panels) / columns)
    image = Image.new('RGB', (columns * 406, 52 + rows * 282), '#f5f7f9')
    draw = ImageDraw.Draw(image)
    draw.text((12, 6), title, font=ImageFont.load_default(size=20), fill=OCCUPIED)
    draw.text((12, 32), 'Orange dashed: Gazebo inner walls     Dark: occupied     Light: free     Gray: unknown',
              font=ImageFont.load_default(size=13), fill=OCCUPIED)
    for index, panel in enumerate(panels):
        image.paste(panel, (index % columns * 406, 52 + index // columns * 282))
    image.save(path)


def write_csv(path, results):
    rows = []
    for result in results:
        odom, slam = result['odom'], result['slam']
        rows.append(dict(case=result['case'], seed=result['experiment']['odom_drift_seed'],
                         delivered=result['delivered'], passed=result['passed'], mission_s=result['mission_s'],
                         truth_distance_m=result['truth_distance_m'], failure=result['failure'],
                         odom_rms_cm=100 * odom['position_rms_m'], slam_rms_cm=100 * slam['position_rms_m'],
                         odom_yaw_rms_deg=odom['yaw_rms_deg'], slam_yaw_rms_deg=slam['yaw_rms_deg'],
                         wall_10s_pct=result['maps']['010s']['wall_within_10_cm_pct'],
                         wall_10s_rms_cm=result['maps']['010s']['wall_error_visible_rms_cm'],
                         wall_final_pct=result['maps']['final']['wall_within_10_cm_pct'],
                         wall_final_rms_cm=result['maps']['final']['wall_error_visible_rms_cm']))
    with path.open('w', encoding='utf-8-sig', newline='') as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('campaign_dir', type=Path)
    args = parser.parse_args()
    root = args.campaign_dir
    cases = [read_case(root, name) for name, *_ in read_json(root / 'plan.json')]
    results = [result for result, grids in cases]
    (root / 'drift_summary.json').write_text(json.dumps(results, indent=2))
    write_csv(root / 'drift_summary.csv', results)
    map_order = sorted(cases, key=lambda case: (case[0]['case'] == 'baseline', case[0]['case']))
    for key, title in (('010s', 'Online SLAM at 10 s'), ('final', 'Online SLAM at task completion or stop')):
        montage(root / f'maps_{key}.png', title,
                [draw_map(grids[key], result, key) for result, grids in map_order], 3)
    result, grids = max((case for case in cases if case[0]['case'] != 'baseline'), key=lambda case: case[0]['samples'])
    montage(root / 'maps_enhanced_sequence.png', f'Online SLAM over time | {result["case"]}',
            [draw_map(grids[key], result, key) for key in sorted(grids)], 3)


if __name__ == '__main__':
    main()
