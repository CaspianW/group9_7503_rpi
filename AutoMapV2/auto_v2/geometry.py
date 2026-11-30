"""Metric SE(2) geometry shared by planning, execution, and offline tests."""
from dataclasses import dataclass
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    @classmethod
    def of(cls, values):
        if len(values) != 3 or not all(math.isfinite(v) for v in values):
            raise ValueError('A finite (x, y, yaw) pose is required')
        return cls(*map(float, values))

    def values(self):
        return [self.x, self.y, self.yaw]

    def distance(self, other):
        return math.hypot(self.x-other.x, self.y-other.y)

    def relative(self, other):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = other.x-self.x, other.y-self.y
        return Pose(c*dx+s*dy, -s*dx+c*dy, wrap(other.yaw-self.yaw))

    def compose(self, other):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose(self.x+c*other.x-s*other.y, self.y+s*other.x+c*other.y,
                    wrap(self.yaw+other.yaw))


@dataclass(frozen=True)
class Velocity:
    x: float = 0.
    y: float = 0.
    yaw: float = 0.

    @property
    def linear(self):
        return math.hypot(self.x, self.y)

    def valid(self):
        return all(math.isfinite(v) for v in (self.x, self.y, self.yaw))


@dataclass(frozen=True)
class Box:
    pose: Pose
    hx: float
    hy: float

    def inflated(self, margin):
        return Box(self.pose, self.hx+margin, self.hy+margin)


def boxes_touch(a, b):
    """Separating axis test; touching counts as collision."""
    ac, ass = math.cos(a.pose.yaw), math.sin(a.pose.yaw)
    bc, bs = math.cos(b.pose.yaw), math.sin(b.pose.yaw)
    delta = b.pose.x-a.pose.x, b.pose.y-a.pose.y
    for ux, uy in ((ac,ass),(-ass,ac),(bc,bs),(-bs,bc)):
        projection = abs(delta[0]*ux+delta[1]*uy)
        ar = a.hx*abs(ac*ux+ass*uy)+a.hy*abs(-ass*ux+ac*uy)
        br = b.hx*abs(bc*ux+bs*uy)+b.hy*abs(-bs*ux+bc*uy)
        if projection > ar+br+1e-10:
            return False
    return True


def interpolate(a, b, fraction):
    return Pose(a.x+(b.x-a.x)*fraction, a.y+(b.y-a.y)*fraction,
                wrap(a.yaw+wrap(b.yaw-a.yaw)*fraction))


def integrate(pose, velocity, duration):
    """Exact constant body-twist integration, including simultaneous turning."""
    w=velocity.yaw
    if abs(w)<1e-9:
        relative=Pose(velocity.x*duration,velocity.y*duration,w*duration)
    else:
        t=w*duration
        relative=Pose((math.sin(t)*velocity.x-(1-math.cos(t))*velocity.y)/w,
                      ((1-math.cos(t))*velocity.x+math.sin(t)*velocity.y)/w,t)
    return pose.compose(relative)


def scan_point_in_map(point,scan_odometry,current_odometry,current_map_pose):
    """Deskew physical motion in odom; apply one current map alignment.

    Mixing scan-time map alignment with current map alignment makes an AMCL
    correction look like obstacle motion, even while the chassis is stopped.
    """
    return current_map_pose.compose(current_odometry.relative(scan_odometry.compose(point)))


def segment_distance(p, a, b):
    dx,dy=b.x-a.x,b.y-a.y
    denom=dx*dx+dy*dy
    t=max(0.,min(1.,((p.x-a.x)*dx+(p.y-a.y)*dy)/denom)) if denom else 0.
    return math.hypot(p.x-a.x-t*dx,p.y-a.y-t*dy)
