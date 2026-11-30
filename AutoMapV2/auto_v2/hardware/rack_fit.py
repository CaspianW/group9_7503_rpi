"""Fit a rack pose from the laser returns of its known four-leg pattern."""

from itertools import combinations
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def advance_rack_prior(prior, previous_odom, current_odom):
    """Express the same stationary rack in the robot's new odometry frame."""
    px,py,pa=previous_odom;cx,cy,ca=current_odom
    x,y,a=prior
    wx=px+math.cos(pa)*x-math.sin(pa)*y-cx
    wy=py+math.sin(pa)*x+math.cos(pa)*y-cy
    return (math.cos(ca)*wx+math.sin(ca)*wy,
            -math.sin(ca)*wx+math.cos(ca)*wy,wrap(a+pa-ca))


def leg_candidates(scan, laser_pose, prior, radius, tolerance=0.):
    """Group consecutive hits and estimate cylinder centers from their surfaces."""
    laser_x, laser_y, laser_yaw = laser_pose
    prior_x, prior_y, _ = prior
    candidates = []
    group = []
    diameter = max(2.5 * radius, 2 * tolerance)

    def finish_group():
        if not group:
            return
        # Long clutter fragments do not have the cross-section of a rack leg.
        if max(math.dist(a, b) for a in group for b in group) > diameter:
            return
        x = sum(point[0] for point in group) / len(group)
        y = sum(point[1] for point in group) / len(group)
        distance = math.hypot(x - laser_x, y - laser_y)
        if distance > radius:
            candidates.append((x + radius * (x - laser_x) / distance,
                               y + radius * (y - laser_y) / distance))

    for index, distance in enumerate(scan.ranges):
        point = None
        if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max:
            bearing = laser_yaw + scan.angle_min + index * scan.angle_increment
            xy = (laser_x + distance * math.cos(bearing), laser_y + distance * math.sin(bearing))
            if math.dist(xy, (prior_x, prior_y)) <= .32:
                point = xy
        if point is None or (group and math.dist(point, group[-1]) > diameter):
            finish_group()
            group = []
        if point is not None:
            group.append(point)
    finish_group()
    return candidates


def fit_rack(scan, laser_pose, prior, leg_x=.057, leg_y=.153, radius=.008, *, tracking=False, tolerance=.016):
    """Return rack center and heading in base coordinates.

    Three matching legs are needed to distinguish near and far crossbars.
    The surveyed pose selects the rack and its entry side, while the return
    geometry controls the measured approach. Once acquired, a fresh transverse
    pair can update the tracked rack if only one crossbar matches the last pose.
    """
    if not math.isfinite(tolerance) or not 0 < tolerance <= .04:
        raise ValueError('Rack fit tolerance must be within (0, 0.04] metres')
    points = leg_candidates(scan, laser_pose, prior, radius, tolerance)
    prior_x, prior_y, prior_yaw = prior
    hypotheses = []
    for first, second in combinations(points, 2):
        # Each leg may have the configured residual below; opposite errors
        # can change their measured separation by twice that amount.
        if abs(math.dist(first, second) - 2 * leg_y) > 2 * tolerance:
            continue
        lateral_yaw = math.atan2(second[1] - first[1], second[0] - first[0])
        yaw = wrap(lateral_yaw - math.pi / 2)
        if abs(wrap(yaw - prior_yaw)) > math.pi / 2:
            yaw = wrap(yaw + math.pi)
        if abs(wrap(yaw - prior_yaw)) > .20:
            continue
        forward = (math.cos(yaw), math.sin(yaw))
        left = (-forward[1], forward[0])
        midpoint = tuple((a + b) / 2 for a, b in zip(first, second))
        for sign in (-1, 1):
            x = midpoint[0] + sign * leg_x * forward[0]
            y = midpoint[1] + sign * leg_x * forward[1]
            # A crossbar's two possible centres are 2*leg_x apart. When
            # tracking, use less than half that separation to choose its side.
            gate = min(.040, .8 * leg_x) if tracking else .14
            if math.dist((x, y), (prior_x, prior_y)) > gate:
                continue
            offsets = [(i * leg_x * forward[0] + j * leg_y * left[0],
                        i * leg_x * forward[1] + j * leg_y * left[1])
                       for i in (-1, 1) for j in (-1, 1)]
            estimates = []
            error = 0.
            for dx, dy in offsets:
                target = (x + dx, y + dy)
                nearest = min(points, key=lambda point: math.dist(target, point))
                residual = math.dist(nearest, target)
                if residual < tolerance:
                    estimates.append((nearest[0] - dx, nearest[1] - dy))
                    error += residual ** 2
            if len(estimates) >= (2 if tracking else 3):
                hypotheses.append((len(estimates), error, sum(p[0] for p in estimates) / len(estimates),
                                   sum(p[1] for p in estimates) / len(estimates), yaw))
    if not hypotheses:
        raise ValueError('Need at least three laser-visible rack legs matching surveyed rack geometry')
    hypotheses.sort(key=lambda pose: (-pose[0], pose[1]))
    matches, _, x, y, yaw = hypotheses[0]
    if any(other[0] == matches and math.dist((x, y), other[2:4]) > .025 for other in hypotheses[1:]):
        raise ValueError('Ambiguous rack leg geometry')
    return x, y, yaw
