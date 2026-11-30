"""Local placement pose from two independently observed surveyed walls."""

import math


def _wall_fit(points, normal, expected_distance):
    # Rotate points into the expected wall frame. An x offset and small yaw
    # error are identifiable from a sufficiently long, straight return.
    nx, ny = normal
    candidates = []
    for x, y in points:
        u, v = nx*x+ny*y, -ny*x+nx*y
        if u > .12 and abs(v) < 1.25 and abs(u-expected_distance) < .12+.15*abs(v):
            candidates.append((u, v))
    if len(candidates) < 14:
        raise ValueError('Too few wall returns')
    sample = candidates[::max(1, len(candidates)//25)]
    best = []
    best_score = (0, 0.)
    for i, (u1, v1) in enumerate(sample):
        for u2, v2 in sample[i+1:]:
            if abs(v2-v1) < .30:
                continue
            slope = (u2-u1)/(v2-v1)
            if abs(slope) > .15:
                continue
            intercept = u1-slope*v1
            if abs(intercept-expected_distance) > .10:
                continue
            inliers = [(u, v) for u, v in candidates
                       if abs(u-intercept-slope*v) < .012]
            if len(inliers) < 14:
                continue
            span = max(v for _, v in inliers)-min(v for _, v in inliers)
            if span < .35:
                continue
            score = (len(inliers), span)
            if score > best_score:
                best, best_score = inliers, score
    if not best or len(best) < .55*len(candidates):
        raise ValueError('No broad wall consensus')
    mean_u = sum(u for u, _ in best)/len(best)
    mean_v = sum(v for _, v in best)/len(best)
    slope = sum((u-mean_u)*(v-mean_v) for u, v in best)/sum((v-mean_v)**2 for _, v in best)
    intercept = mean_u-slope*mean_v
    rms = math.sqrt(sum((u-intercept-slope*v)**2 for u, v in best)/len(best))
    if rms > .007:
        raise ValueError('Wall fit residual exceeds 7 mm')
    return intercept/math.hypot(1., slope), math.atan(slope), rms


def two_wall_pose(base_points, prior, east, north, upper_slot):
    """Fit east and the slot's north/south wall in the surveyed field frame.

    Each position axis is measured against a distinct wall. The coarse SLAM
    pose restricts the association window but supplies neither position nor
    yaw to the returned solution.
    """
    x, y, yaw = prior
    c, s = math.cos(yaw), math.sin(yaw)
    points = [(c*u-s*v, s*u+c*v) for u, v in base_points if math.isfinite(u) and math.isfinite(v)]
    side = 1. if upper_slot else -1.
    boundary = north if upper_slot else 0.
    try:
        dx, ax, rx = _wall_fit(points, (1., 0.), east-x)
    except ValueError as exc:
        raise ValueError('East wall: '+str(exc)) from exc
    try:
        dy, ay, ry = _wall_fit(points, (0., side), side*(boundary-y))
    except ValueError as exc:
        raise ValueError(('North' if upper_slot else 'South')+' wall: '+str(exc)) from exc
    measured = (east-dx, boundary-side*dy, math.remainder(yaw+(ax+ay)/2, 2*math.pi))
    if abs(ax-ay) > .04 or math.dist(prior[:2], measured[:2]) > .10:
        raise ValueError('Surveyed wall association disagrees with local pose')
    return measured, max(rx, ry)
