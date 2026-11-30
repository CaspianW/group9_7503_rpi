"""Read the actual ROS map and check oriented footprints, racks, and legs."""
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
import yaml

from .geometry import Pose, Box, boxes_touch, interpolate


class CollisionError(RuntimeError):
    pass


class World:
    def __init__(self, folder):
        self.folder=Path(folder).resolve()
        config=yaml.safe_load((self.folder/'field.yaml').read_text(encoding='utf-8'))
        if config.get('mode','trinary')!='trinary' or abs(config['origin'][2])>1e-9:
            raise ValueError('Only the surveyed axis-aligned trinary map is supported')
        image=np.asarray(Image.open(self.folder/config['image']).convert('L'))
        probability=image.astype(float)/255 if config.get('negate',0) else 1-image.astype(float)/255
        self.grid=np.flipud(np.where(probability>config['occupied_thresh'],100,
                                    np.where(probability<config['free_thresh'],0,-1)))
        self.blocked=self.grid!=0  # Unknown cells are never assumed traversable.
        self.resolution=float(config['resolution'])
        self.origin=tuple(config['origin'][:2])
        self.height,self.width=self.grid.shape
        self.model=json.loads((self.folder/'fixed_route.json').read_text(encoding='utf-8'))
        source=json.loads((self.folder/'source_manifest.json').read_text(encoding='utf-8'))
        for rel,expected in source['files'].items():
            actual=hashlib.sha256((self.folder/Path(rel).name).read_bytes()).hexdigest()
            if actual!=expected:
                raise ValueError('Survey input changed; re-survey/review required: '+rel)
        spec=self.model['assumptions']
        self.margin=float(spec['margin_m'])
        if self.margin<.025:
            raise ValueError('The surveyed 25 mm margin must be retained')
        self.bounds=tuple(spec['chassis_bounds_base_link_m'])
        self.cargo_half=tuple(spec['loaded_half_extents_before_margin_m'])
        self.rack_half=tuple(spec['physical_rack_half_extents_m'])
        self.leg_x,self.leg_y,self.leg_radius=spec['leg_geometry_m']
        self.offset=spec['platform_offset_forward_m']
        self.size=(3.02,2.)
        self.initial={name:Pose.of(p) for name,p in self.model['phases'][0]['occupied'].items()}
        self.stations={name:{k:Pose.of(p) for k,p in values.items()}
                       for name,values in self.model['stations'].items()}

    def footprint(self,pose,loaded=False,carried=None,margin=None):
        margin=self.margin if margin is None else margin
        lx,hx,ly,hy=self.bounds
        boxes=[Box(pose.compose(Pose((lx+hx)/2,(ly+hy)/2,0)),(hx-lx)/2,(hy-ly)/2)]
        if loaded:
            boxes.append(Box(pose,*self.cargo_half))
            if carried is not None:
                boxes.append(Box(pose.compose(carried),*self.rack_half))
        return [b.inflated(margin) for b in boxes]

    def _static_hit(self,box):
        p=box.pose;c,s=math.cos(p.yaw),math.sin(p.yaw)
        ex,ey=abs(c)*box.hx+abs(s)*box.hy,abs(s)*box.hx+abs(c)*box.hy
        if p.x-ex<0 or p.y-ey<0 or p.x+ex>self.size[0] or p.y+ey>self.size[1]:
            return True
        r=self.resolution;ox,oy=self.origin
        x0=max(0,math.floor((p.x-ex-ox)/r));x1=min(self.width,math.floor((p.x+ex-ox)/r)+1)
        y0=max(0,math.floor((p.y-ey-oy)/r));y1=min(self.height,math.floor((p.y+ey-oy)/r)+1)
        rows,cols=np.nonzero(self.blocked[y0:y1,x0:x1])
        if not len(rows):return False
        dx=ox+(cols+x0+.5)*r-p.x;dy=oy+(rows+y0+.5)*r-p.y
        h=r/2
        overlap=(np.abs(dx)<=ex+h)&(np.abs(dy)<=ey+h)
        overlap&=np.abs(c*dx+s*dy)<=box.hx+h*(abs(c)+abs(s))
        overlap&=np.abs(-s*dx+c*dy)<=box.hy+h*(abs(c)+abs(s))
        return bool(np.any(overlap))

    def legs(self,pose):
        # A square conservatively encloses each cylindrical leg.
        return [Box(pose.compose(Pose(x,y,0)),self.leg_radius,self.leg_radius)
                for x in (-self.leg_x,self.leg_x) for y in (-self.leg_y,self.leg_y)]

    def reason(self,pose,obstacles,loaded=False,leg_only=None,carried=None,extra=0.):
        if not all(math.isfinite(v) for v in pose.values()):return 'nonfinite_pose'
        for box in self.footprint(pose,loaded,carried,self.margin+extra):
            if self._static_hit(box):return 'wall_or_occupied_map_cell'
            for name,other in obstacles.items():
                shapes=self.legs(other) if name==leg_only else [Box(other,*self.rack_half)]
                if any(boxes_touch(box,shape) for shape in shapes):return 'rack:'+name
        return None

    def clear(self,*args,**kwargs):
        return self.reason(*args,**kwargs) is None

    def edge_clear(self,a,b,obstacles,loaded=False,leg_only=None,carried=None):
        # Inflate to cover unsampled motion: <=2.5 mm translation plus rotational arc.
        radius=.36 if loaded else .26
        travel=a.distance(b)+radius*abs(math.remainder(b.yaw-a.yaw,math.tau))
        count=max(1,math.ceil(travel/.005))
        return all(self.clear(interpolate(a,b,i/count),obstacles,loaded,leg_only,carried,
                              extra=travel/(2*count)) for i in range(count+1))

    def require_edge(self,a,b,obstacles,**kwargs):
        if not self.edge_clear(a,b,obstacles,**kwargs):
            raise CollisionError(f'No swept clearance: {a.values()} -> {b.values()}')

    def landed_ok(self,pose,obstacles):
        box=Box(pose,*self.rack_half).inflated(self.margin)
        c,s=math.cos(pose.yaw),math.sin(pose.yaw)
        ex=abs(c)*box.hx+abs(s)*box.hy;ey=abs(s)*box.hx+abs(c)*box.hy
        return (0<=pose.x-ex and pose.x+ex<=.8 and .3<=pose.y-ey and pose.y+ey<=1.7
                and not self._static_hit(box)
                and not any(boxes_touch(box,Box(p,*self.rack_half)) for p in obstacles.values()))
