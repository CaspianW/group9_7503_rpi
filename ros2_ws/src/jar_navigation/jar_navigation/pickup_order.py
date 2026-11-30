"""Small-field pickup scheduling from configured rack geometry, without ground truth."""
import itertools
import math
from .safety import base_for_rack


def overlaps(a, ah, b, bh, margin=.015):
    """Separating-axis test for oriented rectangles (pose, half extents)."""
    axes = lambda yaw: ((math.cos(yaw), math.sin(yaw)), (-math.sin(yaw), math.cos(yaw)))
    aa, ba = axes(a[2]), axes(b[2])
    for axis in aa + ba:
        distance = abs((a[0]-b[0])*axis[0]+(a[1]-b[1])*axis[1])
        radius = sum(h*abs(v[0]*axis[0]+v[1]*axis[1]) for h,v in zip(ah,aa))
        radius += sum(h*abs(v[0]*axis[0]+v[1]*axis[1]) for h,v in zip(bh,ba))
        if distance > radius + margin:
            return False
    return True


def travel_cost(start, goal, turn_cost=.35):
    """Distance plus heading-change cost in equivalent metres.

    The default 0.35 m/rad is the native 0.28 m/s / 0.8 rad/s speed ratio.
    This is a scheduling estimate, not a collision-free path or measured ETA.
    A two-coordinate start omits its unknown initial-heading cost.
    """
    distance=math.hypot(goal[0]-start[0],goal[1]-start[1])
    angle=lambda a: abs(math.atan2(math.sin(a),math.cos(a)))
    if distance<1e-9:
        return turn_cost*angle(goal[2]-start[2]) if len(start)>2 else 0.
    heading=math.atan2(goal[1]-start[1],goal[0]-start[0])
    turns=angle(goal[2]-heading)
    if len(start)>2:turns+=angle(heading-start[2])
    return distance+turn_cost*turns


def pickup_order(start, racks, drops, dock_distance=.46, exit_distance=.34, placed=(), turn_cost=.35):
    """Minimize empty and loaded travel, including estimated turn time.

    Nav2 remains responsible for the intervening path. Exhaustive scheduling is
    bounded to eight racks; the course has four. A rack is removed only in the
    candidate schedule after its pickup, so blocking dependencies are respected.
    """
    if len(racks)>8 or len(drops)<len(racks):
        raise ValueError('Pickup scheduler requires at most eight racks and enough drop slots')
    if not math.isfinite(turn_cost) or turn_cost<0:
        raise ValueError('Scheduling turn cost must be finite and nonnegative')
    best, best_cost = None, float('inf')
    for order in itertools.permutations(racks):
        obstacles = dict(racks)
        delivered = list(placed)
        cursor = start
        cost = 0.
        for slot, key in enumerate(order):
            x,y,yaw = obstacles.pop(key)
            approach = (x-dock_distance*math.cos(yaw),y-dock_distance*math.sin(yaw),yaw)
            # A swept rectangle covers the full straight camera-guided docking move.
            corridor = (x-.5*dock_distance*math.cos(yaw),y-.5*dock_distance*math.sin(yaw),yaw)
            if any(overlaps(corridor,(.1425+.5*dock_distance,.128),other,(.0735,.183))
                   for other in list(obstacles.values())+delivered):
                break
            drop = base_for_rack(*drops[slot])
            cost += travel_cost(cursor,approach,turn_cost)+travel_cost(base_for_rack(x,y,yaw),drop,turn_cost)
            delivered.append(drops[slot])
            cursor = (drop[0]+exit_distance*math.cos(drop[2]),drop[1]+exit_distance*math.sin(drop[2]),drop[2])
        else:
            if cost<best_cost:
                best, best_cost = order, cost
    if best is None:
        raise ValueError('No pickup order has clear approach and docking corridors')
    return list(best)
