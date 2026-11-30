"""A* translation planning with continuous swept-footprint validation.

The surveyed file supplies landmarks and heading limits, never its old polylines.
Omnidirectional translation holds a chosen heading; rotations are checked separately.
"""
from dataclasses import dataclass
import heapq
import math
import time

from .geometry import Pose, wrap


class NoRoute(RuntimeError):
    pass


@dataclass
class Path:
    poses: list
    expanded: int=0

    @property
    def length(self):
        return sum(a.distance(b) for a,b in zip(self.poses,self.poses[1:]))


def allowed(yaw,constraint):
    if constraint is None:return True
    delta=wrap(yaw-constraint['reference_yaw_rad'])
    return constraint['min_offset_rad']-1e-8<=delta<=constraint['max_offset_rad']+1e-8


class Planner:
    def __init__(self,world,grid_step=.02,timeout=15.):
        self.world=world
        self.grid_step=grid_step
        self.timeout=timeout

    def plan(self,start,goal,obstacles,loaded=False,leg_only=None,carried=None,constraint=None,fixed=False,direction=0):
        if not allowed(start.yaw,constraint) or not allowed(goal.yaw,constraint):
            raise NoRoute('Heading outside surveyed corridor')
        kwargs=dict(loaded=loaded,leg_only=leg_only,carried=carried)
        if fixed:
            local=start.relative(goal)
            if abs(local.y)>.015 or abs(wrap(goal.yaw-start.yaw))>.06 or direction*local.x<=0:
                raise NoRoute('Fixed entry/exit requires an aligned, correctly signed motion')
            if not self.world.edge_clear(start,goal,obstacles,**kwargs):
                raise NoRoute('Fixed entry/exit corridor blocked')
            return Path([start,goal])
        headings=[]
        for yaw in (start.yaw,goal.yaw,math.pi,0.,math.pi/2,-math.pi/2):
            if allowed(yaw,constraint) and not any(abs(wrap(yaw-old))<1e-8 for old in headings):
                headings.append(yaw)
        errors=[]
        for yaw in headings:
            a,b=Pose(start.x,start.y,yaw),Pose(goal.x,goal.y,yaw)
            if not self.world.edge_clear(start,a,obstacles,**kwargs) or not self.world.edge_clear(b,goal,obstacles,**kwargs):
                continue
            try:
                middle,expanded=self._translation(a,b,obstacles,kwargs)
            except NoRoute as error:
                errors.append(str(error));continue
            poses=[start]
            for pose in [a,*middle,goal]:
                if poses[-1].distance(pose)>1e-9 or abs(wrap(poses[-1].yaw-pose.yaw))>1e-9:
                    poses.append(pose)
            if len(poses)==1:poses.append(goal)
            return Path(poses,expanded)
        raise NoRoute('No map route with safe endpoint rotations: '+'; '.join(errors))

    def _translation(self,a,b,obstacles,kwargs):
        clear=lambda x,y:self.world.edge_clear(x,y,obstacles,**kwargs)
        if clear(a,b):return [b],0
        for elbow in (Pose(a.x,b.y,a.yaw),Pose(b.x,a.y,a.yaw)):
            if clear(a,elbow) and clear(elbow,b):return [elbow,b],0
        step=self.grid_step
        initial=(0,0)
        def pose(index):return Pose(a.x+index[0]*step,a.y+index[1]*step,a.yaw)
        best={initial:0.};parent={};frontier=[(a.distance(b),0.,initial)]
        valid={initial:self.world.clear(a,obstacles,**kwargs)}
        if not valid[initial] or not self.world.clear(b,obstacles,**kwargs):
            raise NoRoute('Translation start/goal overlaps map or rack')
        expanded=0;deadline=time.monotonic()+self.timeout
        while frontier:
            _,cost,index=heapq.heappop(frontier)
            if cost>best.get(index,math.inf)+1e-9:continue
            expanded+=1
            if expanded%100==0 and time.monotonic()>deadline:raise NoRoute('A* planning deadline exceeded')
            here=pose(index)
            if here.distance(b)<=step*1.5 and clear(here,b):
                chain=[b,here]
                while index!=initial:
                    index=parent[index];chain.append(pose(index))
                chain.reverse()
                # Greedy line-of-sight compression, every shortcut swept-checked.
                result=[];i=0
                while i<len(chain)-1:
                    j=len(chain)-1
                    while j>i+1 and not clear(chain[i],chain[j]):j-=1
                    result.append(chain[j]);i=j
                return result,expanded
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                nxt=index[0]+dx,index[1]+dy
                point=pose(nxt)
                if not 0<=point.x<=self.world.size[0] or not 0<=point.y<=self.world.size[1]:continue
                candidate=cost+step*math.hypot(dx,dy)
                if candidate>=best.get(nxt,math.inf)-1e-9:continue
                if nxt not in valid:valid[nxt]=self.world.clear(point,obstacles,**kwargs)
                if not valid[nxt] or not clear(here,point):continue
                best[nxt]=candidate;parent[nxt]=index
                heapq.heappush(frontier,(candidate+point.distance(b),candidate,nxt))
        raise NoRoute('A* exhausted the traversable map')

    def leg(self,spec,start,obstacles,carried=None):
        rack,kind=spec['id'].split('.')
        return self.plan(start,Pose.of(spec['end_pose']),obstacles,
            loaded=spec['loaded'],leg_only=rack if kind in ('insert','withdraw') else None,
            carried=carried,constraint=spec['heading_constraint'],fixed=spec['fixed_heading'],
            direction=-1 if kind in ('withdraw','clear') else 1)

    def compile(self):
        """Plan all 29 legs with rack occupancy updated at pickup and release."""
        world=self.world;obstacles=dict(world.initial);current=Pose.of(world.model['start_nominal'])
        result=[]
        for spec in world.model['phases']:
            rack,kind=spec['id'].split('.')
            if kind=='carry':obstacles.pop(rack)
            if kind=='withdraw':obstacles[rack]=world.stations[rack]['landed_rack']
            path=self.leg(spec,current,obstacles)
            result.append(dict(id=spec['id'],loaded=spec['loaded'],poses=[p.values() for p in path.poses],
                               length_m=path.length,expanded=path.expanded,
                               obstacles={k:p.values() for k,p in obstacles.items()}))
            current=Pose.of(spec['end_pose'])
        return result
