#!/usr/bin/env python3
"""Inspect the saved mapping-stage range gates without changing calibration."""
import argparse
import math
from pathlib import Path
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Wedge

p=argparse.ArgumentParser()
p.add_argument('profile')
p.add_argument('--output',required=True)
args=p.parse_args()
profile=yaml.safe_load(Path(args.profile).read_text())
lx,ly,lz,yaw=profile['laser_mount']
fig,(ax,angles)=plt.subplots(1,2,figsize=(10,4.3))
ax.add_patch(Rectangle((-.1425,-.128),.285,.256,fill=False,color='#29465b',lw=2,label='Configured chassis envelope'))
for gate in profile['masks']:
    a=gate['angle_deg']+math.degrees(yaw)
    ax.add_patch(Wedge((lx,ly),gate['max_range'],a-.5,a+.5,
                      width=gate['max_range']-gate['min_range'],color='#dc762a'))
    angles.plot([gate['angle_deg']]*2,[gate['min_range'],gate['max_range']],color='#dc762a',lw=2)
ax.scatter([lx],[ly],marker='x',s=60,color='#127965',label='Lidar origin')
ax.set(xlim=(-.19,.19),ylim=(-.17,.17),aspect='equal',xlabel='Base x (m)',ylabel='Base y (m)',title='Learned near-return gates')
ax.legend(fontsize=8,loc='lower left')
angles.set(xlim=(0,360),ylim=(0,.37),xlabel='Laser angle (degrees)',ylabel='Masked range (m)',title='Farther returns remain available')
for a in (ax,angles):a.grid(alpha=.15)
fig.suptitle(f"Mapping calibration: {len(profile['masks'])} bins, {profile['samples']} poses, {profile['translation_span']:.3f} m translation span")
fig.tight_layout()
target=Path(args.output);target.parent.mkdir(parents=True,exist_ok=True)
fig.savefig(target,dpi=160)
print(target.resolve())
