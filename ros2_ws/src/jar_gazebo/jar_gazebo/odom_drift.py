"""Deterministic simulation-only encoder drift; never reads simulator truth."""
import math
import random


class DriftProfile:
    """Seeded, smoothly varying odometry bias at fixed distance intervals."""

    interval_m = 0.5

    def __init__(self, scale, yaw_per_meter, seed, scale_jitter, yaw_jitter):
        self.scale = scale
        self.yaw_per_meter = yaw_per_meter
        self.scale_jitter = scale_jitter
        self.yaw_jitter = yaw_jitter
        self.random = random.Random(seed)
        self.lower = self.draw()
        self.upper = self.draw()
        self.segment_start = 0.0

    def draw(self):
        return (self.scale + self.random.uniform(-self.scale_jitter, self.scale_jitter),
                self.yaw_per_meter + self.random.uniform(-self.yaw_jitter, self.yaw_jitter))

    def at(self, distance):
        while distance >= self.segment_start + self.interval_m:
            self.segment_start += self.interval_m
            self.lower, self.upper = self.upper, self.draw()
        fraction = (distance - self.segment_start) / self.interval_m
        return tuple(low + fraction * (high - low) for low, high in zip(self.lower, self.upper))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def drift_step(previous, current, biased, scale, yaw_per_meter, angular_scale=1.0):
    """Integrate successive local odometry increments into a biased frame."""
    dx,dy=current[0]-previous[0],current[1]-previous[1]
    distance=math.hypot(dx,dy)
    dtheta=wrap(current[2]-previous[2])
    biased_turn=angular_scale*dtheta+yaw_per_meter*distance
    rotation=biased[2]-previous[2]+(biased_turn-dtheta)/2
    c,s=math.cos(rotation),math.sin(rotation)
    return (biased[0]+scale*(c*dx-s*dy),biased[1]+scale*(s*dx+c*dy),
            wrap(biased[2]+biased_turn))
