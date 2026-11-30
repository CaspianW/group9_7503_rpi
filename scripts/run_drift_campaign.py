"""Run independent Gazebo robustness trials with isolated ROS and Gazebo networks."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import subprocess
import sys


def run_case(root, index, case):
    name, seed, scale, heading, scale_jitter, yaw_jitter, turn_loss, angular_scale = case
    recorder = Path(__file__).with_name('record_online_mission.py')
    command = [sys.executable, str(recorder), '--geometry-self-filter', '--evidence-only',
               '--turn-scan-drop-rate', str(turn_loss), '--odom-drift', '--odom-drift-seed', str(seed),
               '--odom-angular-scale',str(angular_scale),
               '--odom-linear-scale', str(scale), '--odom-yaw-bias-rad-per-m', str(math.radians(heading)),
               '--odom-linear-scale-jitter', str(scale_jitter),
               '--odom-yaw-jitter-rad-per-m', str(math.radians(yaw_jitter))]
    for evidence, domain in ((name, 101 + index), (f'{name}_retry', 133 + index)):
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain), GZ_PARTITION=f'jar_drift_{root.name}_{domain}',
                   JAR_SIM_DISPLAY=f':{domain + 100}')
        with (root / f'{evidence}.log').open('w') as log:
            result = subprocess.run([*command, '--output', str(root / evidence)], env=env, stdout=log,
                                    stderr=subprocess.STDOUT, check=False)
        complete = all((root / evidence / report).exists()
                       for report in ('mission_result.json', 'physical_result.json'))
        if complete:
            break
    outcome = dict(case=name, evidence_dir=evidence, returncode=result.returncode, complete=complete)
    print(json.dumps(outcome), flush=True)
    return outcome


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--jobs', type=int, choices=range(1, 5), default=1)
    parser.add_argument('--case', action='append',
                        help='Select named cases; default is baseline and moderate disturbances')
    args = parser.parse_args()
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=False)
    # Heading and speed errors have different signs across seeds. Jitter is
    # applied to both at independent, reproducible half-metre checkpoints.
    cases = [
        ('baseline', 0, 1.012, math.degrees(.018), 0.0, 0.0),
        ('moderate_11', 11, 1.040, 3.0, 0.01, 1.0),
        ('strong_11', 11, 1.080, 5.0, 0.015, 0.75),
        ('moderate_37', 37, 0.960, -3.0, 0.01, 1.0),
        ('strong_37', 37, 0.920, -5.0, 0.015, 0.75),
        ('moderate_73', 73, 1.040, -3.0, 0.01, 1.0),
        ('strong_73', 73, 1.080, -5.0, 0.015, 0.75),
    ]
    cases = [(*case, 0.45 if case[0].startswith('strong') else
              0.20 if case[0].startswith('moderate') else 0.0) for case in cases]
    cases.extend((('wheel_only_37', 37, 0.920, -5.0, 0.015, 0.75, 0.0),
                  ('turn_loss_only_37', 37, 1.0, 0.0, 0.0, 0.0, 0.45)))
    cases = [(*case, 1.0) for case in cases]
    # Distance residual from the joint distance/turn fit, degrees per metre.
    hardware_heading = 1.25 * 2.181948
    # A 25% turn-scale error accumulates 90 degrees per full revolution,
    # including in-place turns with no translation.
    cases.extend((f'turn90_{seed}', seed, scale, sign*hardware_heading, .01, .2, .20,
                  1.0+sign*.25)
                 for seed,scale,sign in ((11,1.05,1),(37,.95,-1),(73,1.05,-1)))
    if args.case:
        unknown = set(args.case) - {case[0] for case in cases}
        if unknown:
            parser.error(f'Unknown cases: {", ".join(sorted(unknown))}')
        cases = [case for case in cases if case[0] in args.case]
    else:
        cases = [case for case in cases if case[0] == 'baseline' or case[0].startswith('moderate_')]
    (root / 'plan.json').write_text(json.dumps(cases, indent=2))
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        trials = [pool.submit(run_case, root, index, case) for index, case in enumerate(cases)]
        outcomes = [trial.result() for trial in trials]
    (root / 'campaign_finished.json').write_text(json.dumps(outcomes, indent=2))


if __name__ == '__main__':
    main()
