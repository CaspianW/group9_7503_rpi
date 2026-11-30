"""Acceleration-limited feedback control with explicit braking and fault details."""
from dataclasses import dataclass
import math

from .geometry import Pose,Velocity,integrate,segment_distance,wrap


class MotionFault(RuntimeError):
    pass


@dataclass(frozen=True)
class Limits:
    speed:float=.08
    angular:float=.18
    acceleration:float=.15
    angular_acceleration:float=.45
    measured_speed:float=.25
    measured_angular:float=.45
    xy_tolerance:float=.008
    yaw_tolerance:float=.025
    reaction:float=.15


class Controller:
    def __init__(self,limits=None):
        self.limits=limits or Limits()
        self.previous=Velocity()

    def check_measured(self,measured):
        if not measured.valid() or measured.linear>self.limits.measured_speed or abs(measured.yaw)>self.limits.measured_angular:
            raise MotionFault(f'MEASURED_SPEED: vx={measured.x:.5f}, vy={measured.y:.5f}, '
                f'speed={measured.linear:.5f} m/s, wz={measured.yaw:.5f} rad/s; '
                f'bounds={self.limits.measured_speed:.3f} m/s,{self.limits.measured_angular:.3f} rad/s')

    @staticmethod
    def braking_speed(distance,acceleration,reaction):
        return max(0.,math.sqrt((acceleration*reaction)**2+2*acceleration*max(0.,distance))-acceleration*reaction)

    def step(self,pose,target,measured,dt):
        self.check_measured(measured)
        if not 0<dt<=.25:raise MotionFault(f'CONTROL_CLOCK_GAP: dt={dt:.3f}')
        relative=pose.relative(target);distance=pose.distance(target);angle=wrap(target.yaw-pose.yaw)
        l=self.limits
        arrived=distance<=l.xy_tolerance and abs(angle)<=l.yaw_tolerance
        if arrived:
            self.previous=Velocity();return Velocity(),True
        speed=min(l.speed,1.5*distance,self.braking_speed(distance-l.xy_tolerance*.4,l.acceleration,l.reaction))
        vx=speed*relative.x/distance if distance>l.xy_tolerance else 0.
        vy=speed*relative.y/distance if distance>l.xy_tolerance else 0.
        angular=min(l.angular,1.8*abs(angle),self.braking_speed(abs(angle)-l.yaw_tolerance*.4,l.angular_acceleration,l.reaction))
        wz=math.copysign(angular,angle) if abs(angle)>l.yaw_tolerance else 0.
        # Correct large heading errors while stopped, preventing arcing into narrow passages.
        if abs(angle)>.10:vx=vy=0.
        dx,dy=vx-self.previous.x,vy-self.previous.y
        scale=min(1.,l.acceleration*dt/max(math.hypot(dx,dy),1e-12))
        vx=self.previous.x+dx*scale;vy=self.previous.y+dy*scale
        wz=max(self.previous.yaw-l.angular_acceleration*dt,min(self.previous.yaw+l.angular_acceleration*dt,wz))
        command=Velocity(vx,vy,wz)
        # Brake against the real motion as well as the last issued command.
        if distance<=l.xy_tolerance or (measured.linear*l.reaction+measured.linear**2/(2*l.acceleration)>=max(0.,distance-l.xy_tolerance*.4)
                and measured.x*relative.x+measured.y*relative.y>0):
            command=Velocity(0.,0.,command.yaw)
        self.previous=command
        return command,False


def require_sweep(world,pose,command,measured,obstacles,**kwargs):
    """Check reaction plus braking distance for measured and commanded motion."""
    for velocity in (command,measured):
        # The conservative constant-speed horizon covers reaction + stopping travel.
        horizon=max(.20,.15+velocity.linear/(2*.15),.15+abs(velocity.yaw)/(2*.45))
        travel=(velocity.linear+(.36 if kwargs.get('loaded') else .26)*abs(velocity.yaw))*horizon
        count=max(1,math.ceil(travel/.005))
        for i in range(count+1):
            if not world.clear(integrate(pose,velocity,horizon*i/count),obstacles,
                               extra=travel/(2*count),**kwargs):
                raise MotionFault('SWEPT_COLLISION: predicted reaction/braking footprint is blocked')


class Progress:
    def __init__(self,now):self.best=math.inf;self.changed=now
    def check(self,pose,target,now):
        score=pose.distance(target)+.15*abs(wrap(target.yaw-pose.yaw))
        self.check_score(score,now)
    def check_score(self,score,now):
        if score<self.best-.002:self.best=score;self.changed=now
        if now-self.changed>5.:raise MotionFault('NO_PROGRESS: no 2 mm equivalent progress for 5 seconds')
