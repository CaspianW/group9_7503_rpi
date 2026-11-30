"""Compare biased odometry and SLAM to Gazebo truth in a recorded trial."""
import argparse
import json
import math
from pathlib import Path


def summarize(rows, key):
    # One fixed SE(2) alignment at the first common sample. Aligning each
    # sample would erase the drift the experiment is meant to measure.
    x0, y0, yaw0 = rows[0][key]
    tx0, ty0, tyaw0 = rows[0]['truth']
    angle = tyaw0 - yaw0
    c, s = math.cos(angle), math.sin(angle)
    position_errors = []
    yaw_errors = []
    for row in rows:
        x, y, yaw = row[key]
        tx, ty, tyaw = row['truth']
        error_x = tx0 + c * (x - x0) - s * (y - y0) - tx
        error_y = ty0 + s * (x - x0) + c * (y - y0) - ty
        position_errors.append(math.hypot(error_x, error_y))
        yaw_errors.append(abs(math.degrees(math.remainder(yaw + angle - tyaw, math.tau))))
    return dict(
        position_rms_m=math.sqrt(sum(error**2 for error in position_errors) / len(rows)),
        position_max_m=max(position_errors),
        position_final_m=position_errors[-1],
        yaw_rms_deg=math.sqrt(sum(error**2 for error in yaw_errors) / len(rows)),
        yaw_max_deg=max(yaw_errors),
        yaw_final_deg=yaw_errors[-1],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording_dir', type=Path)
    directory = parser.parse_args().recording_dir
    rows = []
    with (directory / 'motion_trace.jsonl').open() as trace:
        for line in trace:
            row = json.loads(line)
            if all(key in row for key in ('truth', '/odom', 'estimate')):
                rows.append(row)
    if len(rows) < 2:
        raise SystemExit('Not enough matching Gazebo truth, odometry and SLAM samples')
    result = dict(samples=len(rows), from_sim_s=rows[0]['time'], to_sim_s=rows[-1]['time'],
                  odom=summarize(rows, '/odom'), slam=summarize(rows, 'estimate'))
    report = json.dumps(result, indent=2)
    (directory / 'odom_drift_metrics.json').write_text(report + '\n')
    print(report)


if __name__ == '__main__':
    main()
