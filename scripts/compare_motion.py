#!/usr/bin/env python3
"""Compare complete mission outcomes using identically sampled measured odometry.

A rotation episode is a near-stationary turn: speed < 0.03 m/s,
|yaw rate| >= 0.15 rad/s, accumulated turn >= 15 degrees, active >= 0.4 s.
Interruptions <= 0.4 s are merged, so 5 Hz logging jitter is not a new turn.
The measured absolute yaw change also includes turns made while translating.
Rotation time includes all samples meeting the speed/yaw-rate thresholds;
episode counting additionally applies the duration and angle thresholds.
"""
import argparse
import json
import math
from pathlib import Path


def metrics(directory):
    root=Path(directory)
    validation=json.loads((root/'validation.json').read_text())
    physical=json.loads((root/'physical_result.json').read_text())
    mission=json.loads((root/'mission_result.json').read_text())
    if not validation['success'] or not physical['success']:
        raise ValueError('Comparison requires a successful COMPLETE mission: '+str(root))
    end=next(e['time'] for e in mission['events'] if e['state']=='DONE')
    start=end-physical['elapsed_s']
    rows=[json.loads(line) for line in (root/'motion_trace.jsonl').read_text().splitlines()]
    total_yaw=distance=reverse_time=lateral_time=turn_time=0.
    episodes=[];episode=None;previous=None
    for row in rows:
        if not start<=row['time']<=end or '/odom' not in row:continue
        if previous is None:previous=row;continue
        dt=row['time']-previous['time']
        if dt<=0 or dt>.5:raise ValueError('Odometry trace has a gap or time reversal')
        x,y,a=row['/odom'];px,py,pa=previous['/odom']
        da=math.atan2(math.sin(a-pa),math.cos(a-pa));ds=math.hypot(x-px,y-py)
        mid=pa+da/2;vx=((x-px)*math.cos(mid)+(y-py)*math.sin(mid))/dt
        vy=(-(x-px)*math.sin(mid)+(y-py)*math.cos(mid))/dt
        total_yaw+=abs(da);distance+=ds
        if vx<-.02:reverse_time+=dt
        if abs(vy)>.02:lateral_time+=dt
        turning=ds/dt<.03 and abs(da)/dt>=.15
        if turning:
            turn_time+=dt
            if episode is None or previous['time']-episode['last']>.400001:
                if episode is not None:episodes.append(episode)
                episode=dict(start=previous['time'],last=row['time'],active_s=0.,angle_rad=0.)
            episode['last']=row['time'];episode['active_s']+=dt;episode['angle_rad']+=abs(da)
        previous=row
    if episode is not None:episodes.append(episode)
    episodes=[e for e in episodes if e['active_s']>=.399999 and e['angle_rad']>=math.radians(15)]
    return dict(directory=str(root),controller=validation.get('controller_mode','forward'),
        elapsed_s=physical['elapsed_s'],rotation_count=len(episodes),rotation_time_s=turn_time,
        absolute_yaw_rad=total_yaw,distance_m=distance,reverse_time_s=reverse_time,lateral_time_s=lateral_time,
        rotation_episodes=episodes,delivered=len(physical['delivered']),wall_contacts=physical['wall_contacts'],
        floor_touches=physical['floor_touches'],end_scan_count=physical['end_scan_count'],
        map_cells_sha256=physical['static_map']['cells_sha256'],profile_sha256=physical['self_filter']['sha256'])


def compare(before,after):
    b,a=metrics(before),metrics(after)
    for key in ('map_cells_sha256','profile_sha256'):
        if b[key]!=a[key]:raise ValueError('Comparison used different '+key)
    return dict(definition=__doc__,before=b,after=a,
        elapsed_reduction_percent=100*(b['elapsed_s']-a['elapsed_s'])/b['elapsed_s'],
        rotation_count_reduction=b['rotation_count']-a['rotation_count'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('before');p.add_argument('after');p.add_argument('--output',required=True)
    args=p.parse_args();result=compare(args.before,args.after)
    Path(args.output).write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
