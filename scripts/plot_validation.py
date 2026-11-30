#!/usr/bin/env python3
"""Plot retained simulator evidence; never feeds data to robot control."""
import argparse
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

p=argparse.ArgumentParser()
p.add_argument('--runs',nargs='+',required=True)
p.add_argument('--output',required=True)
args=p.parse_args()
fig,axes=plt.subplots(1,len(args.runs),figsize=(6.2*len(args.runs),4.8),squeeze=False)
for ax,folder in zip(axes[0],args.runs):
    folder=Path(folder)
    report=json.loads((folder/'validation.json').read_text())
    outcome=report['physical']
    rows=[json.loads(line) for line in (folder/'motion_trace.jsonl').read_text().splitlines()]
    truth=[r['truth'] for r in rows if 'truth' in r]
    estimate=[r['estimate'] for r in rows if 'estimate' in r]
    ax.add_patch(Rectangle((0,0),3.02,2.,fill=False,lw=2,color='#324253'))
    ax.add_patch(Rectangle((2.2,.3),.79,1.4,color='#dbeafe',label='Destination'))
    ax.plot([v[0] for v in truth],[v[1] for v in truth],color='#234e70',lw=1.4,label='Physical trajectory')
    if estimate:
        ax.plot([v[0] for v in estimate],[v[1] for v in estimate],color='#c16625',lw=.8,alpha=.65,ls='--',label='ROS map-to-base estimate')
    ax.scatter([truth[0][0]],[truth[0][1]],c='#16835d',s=45,zorder=5,label='Start')
    for name,rack in sorted(outcome['racks'].items()):
        ax.scatter([rack['x']],[rack['y']],c='#d18b22',s=38,zorder=5)
        ax.annotate(name[-1].upper(),(rack['x'],rack['y']),xytext=(5,5),textcoords='offset points',weight='bold')
    status='PASS' if outcome['success'] else 'FAIL'
    ax.set_title(f"{report['mode']} | {status} | {outcome['elapsed_s']:.2f} s",weight='bold')
    ax.set(xlim=(-.08,3.10),ylim=(-.08,2.08),xlabel='x (m)',ylabel='y (m)',aspect='equal')
    ax.grid(alpha=.15)
    ax.legend(loc='upper center',bbox_to_anchor=(.5,-.16),fontsize=8,ncol=2,frameon=False)
fig.suptitle('Four-rack mission: measured simulator outcomes',fontsize=15,weight='bold')
fig.tight_layout(rect=(0,0,1,.94))
target=Path(args.output);target.parent.mkdir(parents=True,exist_ok=True)
fig.savefig(target,dpi=170,bbox_inches='tight')
print(target.resolve())
