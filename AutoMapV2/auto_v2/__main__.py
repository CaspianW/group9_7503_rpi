"""Offline CLI. Hardware execution is deliberately a separate opt-in module."""
import argparse
import json
from pathlib import Path

from .world import World
from .planner import Planner
from .simulation import SimAdapter
from .mission import Mission
from .render import render


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group()
    group.add_argument('--plan',action='store_true')
    group.add_argument('--simulate',action='store_true')
    parser.add_argument('--config',type=Path,default=Path(__file__).resolve().parents[1]/'config')
    parser.add_argument('--output',type=Path,default=Path(__file__).resolve().parents[1]/'reports/latest')
    parser.add_argument('--linear-gain',type=float,default=1.)
    parser.add_argument('--latency',type=float,default=.10)
    args=parser.parse_args(argv)
    if not .1<=args.linear_gain<=2 or not .01<=args.latency<=1.:
        parser.error('Simulation gain must be .1..2 and latency .01..1 seconds')
    args.output.mkdir(parents=True,exist_ok=True)
    world=World(args.config);legs=Planner(world).compile();result=None
    (args.output/'plan.json').write_text(json.dumps(legs,indent=2),encoding='utf-8')
    if args.simulate:
        adapter=SimAdapter(world,args.linear_gain,args.latency);result=Mission(world,adapter).run()
        (args.output/'simulation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        (args.output/'trajectory.json').write_text(json.dumps(adapter.trajectory),encoding='utf-8')
    render(world,legs,args.output,result)
    print(json.dumps(dict(static_legs=len(legs),static_distance_m=sum(v['length_m'] for v in legs),
                          simulated_success=None if result is None else result['success'],
                          simulated_reason=None if result is None else result['reason'],
                          simulated_elapsed_s=None if result is None else result['elapsed_s'],
                          report=str((args.output/'report.html').resolve()),hardware_accessed=False),ensure_ascii=False,indent=2))
    if result is not None and not result['success']:raise SystemExit(1)


if __name__=='__main__':main()
