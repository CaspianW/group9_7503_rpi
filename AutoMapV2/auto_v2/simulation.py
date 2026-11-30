"""Deterministic kinematic test adapter. Never imports ROS or opens a serial port."""
import math

from .geometry import Pose,Velocity,integrate
from .feedback import LIFT_DOWN


class SimAdapter:
    mode='simulation'
    def __init__(self,world,linear_gain=1.,latency=.10):
        self.world=world;self.time=0.
        self.current=Pose.of(world.model['start_nominal'])
        self.actual=Velocity();self.target=Velocity()
        self.gain=linear_gain;self.latency=latency
        self.events=[];self.obstacles=dict(world.initial)
        self.loaded=False;self.leg_only=None;self.carried=None
        self.trajectory=[];self.inject_fault=None

    def now(self):return self.time
    def pose(self):return self.current
    def velocity(self):return self.actual
    def event(self,event):self.events.append(event)
    def health(self):
        if self.inject_fault:raise RuntimeError(self.inject_fault)
    def set_payload(self,loaded):self.loaded=loaded
    def set_obstacles(self,obstacles,leg_only,loaded,carried):
        self.obstacles=dict(obstacles);self.leg_only=leg_only;self.loaded=loaded;self.carried=carried
    def prepare(self,world):self.lift(LIFT_DOWN)
    def wait_entry(self):self.poll(.2)
    def localize_start(self,world):return self.current
    def require_localization(self):self.health()
    def guard_scan(self,*args):pass  # No invented physical LiDAR evidence in offline simulation.

    def poll(self,dt):
        # Substep the first-order plant for a consistent lag under varying control cadence.
        remaining=dt
        while remaining>1e-10:
            step=min(.01,remaining);remaining-=step
            alpha=1-math.exp(-step/max(.001,self.latency))
            self.actual=Velocity(self.actual.x+alpha*(self.target.x*self.gain-self.actual.x),
                                 self.actual.y+alpha*(self.target.y*self.gain-self.actual.y),
                                 self.actual.yaw+alpha*(self.target.yaw-self.actual.yaw))
            self.current=integrate(self.current,self.actual,step);self.time+=step
        self.trajectory.append(dict(t=self.time,pose=self.current.values(),loaded=self.loaded))

    def command(self,value):self.target=value
    def stop(self):self.target=Velocity()

    def lift(self,angle):
        self.stop()
        self.poll(5.2)

    def confirm_qr(self,expected,timeout):
        self.stop();self.poll(.35)
        return expected+'TEST' if expected.endswith('_') else expected

    def rack_observation(self,world,prior):
        return self.current.relative(prior),self.time
