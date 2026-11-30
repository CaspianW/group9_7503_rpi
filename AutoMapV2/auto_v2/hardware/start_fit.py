"""Fit the stationary BlueRoute START pose from raw LiDAR scans."""

import math
from statistics import median


LENGTH = 3.02
WIDTH = 2.00
MAX_YAW_OFFSET = math.radians(45.0)


def difference(first, second):
    return math.remainder(first - second, math.tau)


def close(first, second, xy, yaw):
    return math.dist(first[:2], second[:2]) <= xy and abs(difference(first[2], second[2])) <= yaw


def scan_points(scan, mount):
    lx, ly, heading = mount
    result = []
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not max(0.10, scan.range_min) <= distance <= min(3.65, scan.range_max):
            continue
        bearing = heading + scan.angle_min + index * scan.angle_increment
        x, y = lx + distance * math.cos(bearing), ly + distance * math.sin(bearing)
        if math.hypot(x, y) > 0.19:
            result.append((x, y))
    return result


def axis_offsets(observations, lower, upper):
    width = 0.015
    histogram = {}
    for value in observations:
        if lower <= value <= upper:
            index = round(value / width)
            histogram[index] = histogram.get(index, 0) + 1
    ranked = sorted(histogram, key=lambda index: -sum(histogram.get(i, 0) for i in range(index - 2, index + 3)))
    chosen = []
    for index in ranked:
        if all(abs(index - old) >= 5 for old in chosen):
            chosen.append(index)
        if len(chosen) == 3:
            break
    return [index * width for index in chosen]


def field_score(rotated, x, y):
    support = 0.0
    for u, v in rotated:
        px, py = u + x, v + y
        nearest = min(abs(px), abs(LENGTH - px), abs(py), abs(WIDTH - py))
        outside = max(-px, px - LENGTH, -py, py - WIDTH, 0.0)
        support += max(0.0, 1.0 - nearest / 0.045) - 3.0 * min(1.0, max(0.0, outside - 0.035) / 0.13)
    return support / len(rotated)


def coarse_seeds(points, target):
    tx, ty, heading = target
    x_bounds = max(2.30, tx - 0.34), min(LENGTH - 0.12, tx + 0.34)
    y_bounds = max(0.48, ty - 0.44), min(WIDTH - 0.48, ty + 0.44)
    proposals = []
    for yaw_step in range(-45, 46, 3):
        yaw = heading + math.radians(yaw_step)
        c, s = math.cos(yaw), math.sin(yaw)
        projected = [(c * a - s * b, s * a + c * b) for a, b in points]
        east = axis_offsets((LENGTH - u for u, _ in projected), *x_bounds)
        lateral = axis_offsets((WIDTH - v if v > 0.0 else -v for _, v in projected), *y_bounds)
        for x in east:
            for y in lateral:
                proposals.append((field_score(projected, x, y), (x, y, yaw)))
    proposals.sort(key=lambda record: -record[0])
    seeds = []
    for _, pose in proposals:
        if all(not close(pose, prior, 0.09, math.radians(6.0)) for prior in seeds):
            seeds.append(pose)
        if len(seeds) == 7:
            break
    return seeds


def frame_fits(points, priors, target):
    from jar_mission_control.drop_wall_pose import two_wall_pose

    fits = []
    for prior in priors:
        for north in (True, False):
            try:
                pose, residual = two_wall_pose(points, prior, LENGTH, WIDTH, north)
            except ValueError:
                continue
            if not (2.30 <= pose[0] <= LENGTH - 0.12 and 0.48 <= pose[1] <= WIDTH - 0.48):
                continue
            if not close(pose, target, 0.46, MAX_YAW_OFFSET):
                continue
            fits.append((float(residual), pose))
    unique = []
    for residual, pose in sorted(fits, key=lambda record: record[0]):
        if all(not close(pose, prior, 0.020, 0.025) for _, prior in unique):
            unique.append((residual, pose))
    return unique


def stable_candidates(frame_results, required):
    results = []
    for index, fits in enumerate(frame_results):
        for residual, anchor in fits:
            matched = [(residual, anchor)]
            for other in frame_results[index + 1:]:
                agreeing = [(value, pose) for value, pose in other
                            if all(close(pose, seen, 0.03, 0.035) for _, seen in matched)]
                if agreeing:
                    matched.append(min(agreeing, key=lambda item: item[0]))
            if len(matched) >= required:
                pose = (median(p[0] for _, p in matched), median(p[1] for _, p in matched),
                        difference(anchor[2] + median(difference(p[2], anchor[2]) for _, p in matched), 0.0))
                results.append((len(matched), median(value for value, _ in matched), pose))
    results.sort(key=lambda item: (-item[0], item[1]))
    distinct = []
    for _, _, pose in results:
        if all(not close(pose, old, 0.04, 0.045) for old in distinct):
            distinct.append(pose)
    return distinct


def rectangle_fit(points, seed, target, maximum_shift, maximum_turn):
    """Refine a coarse full-room fit without depending on an individual wall normal."""
    bounds = (
        (max(2.30, seed[0] - maximum_shift), min(LENGTH - 0.12, seed[0] + maximum_shift)),
        (max(0.48, seed[1] - maximum_shift), min(WIDTH - 0.48, seed[1] + maximum_shift)),
        (max(target[2] - MAX_YAW_OFFSET, seed[2] - maximum_turn),
         min(target[2] + MAX_YAW_OFFSET, seed[2] + maximum_turn)),
    )

    def score(pose):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        total = 0.0
        for a, b in points:
            px, py = x + c * a - s * b, y + s * a + c * b
            west, east, south, north = px, LENGTH - px, py, WIDTH - py
            nearest = min(abs(west), abs(east), abs(south), abs(north))
            outside = max(0.0, -min(west, east, south, north) - 0.035)
            total += math.exp(-0.5 * (nearest / 0.026) ** 2) - 4.0 * min(1.0, outside / 0.14)
        return total / len(points)

    pose = tuple(max(lo, min(hi, value)) for value, (lo, hi) in zip(seed, bounds))
    best = score(pose)
    for step in (0.024, 0.012, 0.006, 0.003, 0.0015, 0.00075):
        for _ in range(3):
            before = pose
            for axis, (low, high) in enumerate(bounds):
                for sign in (-1, 1):
                    trial = list(pose)
                    trial[axis] += step * sign
                    if not low <= trial[axis] <= high:
                        continue
                    value = score(trial)
                    if value > best:
                        best, pose = value, tuple(trial)
            if pose == before:
                break
    return best, pose


def broad_wall_returns(points, pose, east_span=0.35, require_three_walls=False):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    walls = [[], [], [], []]
    outliers = 0
    for a, b in points:
        px, py = x + c * a - s * b, y + s * a + c * b
        offsets = (px, LENGTH - px, py, WIDTH - py)
        index = min(range(4), key=lambda i: abs(offsets[i]))
        if abs(offsets[index]) <= 0.030:
            walls[index].append((py if index < 2 else px, offsets[index]))
        if min(offsets) < -0.065:
            outliers += 1

    def wall_visible(values, minimum_span, minimum_count=11, maximum_slope=None):
        if len(values) < minimum_count:
            return False
        values.sort()
        trim = len(values) // 12
        middle = values[trim:len(values) - trim]
        if middle[-1][0] - middle[0][0] < minimum_span:
            return False
        if maximum_slope is None:
            return True
        mean_along = sum(a for a, _ in middle) / len(middle)
        mean_offset = sum(u for _, u in middle) / len(middle)
        covariance = sum((a - mean_along) * (u - mean_offset) for a, u in middle)
        variance = sum((a - mean_along) ** 2 for a, _ in middle)
        return abs(covariance / variance) <= maximum_slope

    if sum(map(len, walls)) < 0.47 * len(points) or outliers > 0.065 * len(points):
        return False
    east_and_side = (not require_three_walls and wall_visible(walls[1], east_span)
                     and (wall_visible(walls[2], 0.35) or wall_visible(walls[3], 0.35)))
    # A partially hidden east wall still has a fully constrained solution if the
    # west wall and both opposing side walls each have independent broad support.
    west_and_both_sides = all(wall_visible(walls[i], 0.75, 20, 0.045) for i in (0, 2, 3))
    return east_and_side or west_and_both_sides


def fit_rectangle_consensus(frames, preview, seeds, target):
    if not seeds:
        raise ValueError("Cannot identify the BlueRoute START wall directions")
    refined = sorted((rectangle_fit(preview, seed, target, 0.10, 0.12) for seed in seeds), reverse=True)
    distinct = []
    for score, pose in refined:
        if broad_wall_returns(preview, pose) and all(not close(pose, previous, 0.055, 0.055) for _, previous in distinct):
            distinct.append((score, pose))
    if not distinct:
        raise ValueError("START requires broad east and north/south wall returns; pose is indeterminate")
    score, pose = distinct[0]
    if score < 0.30 or (len(distinct) > 1 and score - distinct[1][0] < 0.055):
        raise ValueError("Competing rectangular START poses; pose is indeterminate")

    measured = []
    for frame in frames:
        value, estimate = rectangle_fit(frame, pose, target, 0.035, 0.040)
        # Individual scans can sparsely sample the east-wall span already confirmed in the preview.
        if value >= 0.30 and close(estimate, pose, 0.022, 0.029) and broad_wall_returns(frame, estimate, east_span=0.28):
            measured.append(estimate)
    if len(measured) < max(3, math.ceil(0.70 * len(frames))):
        raise ValueError("Insufficient repeatable east and north/south START wall fits; pose is indeterminate")
    result = (median(p[0] for p in measured), median(p[1] for p in measured), median(p[2] for p in measured))
    if not close(result, target, 0.46, MAX_YAW_OFFSET):
        raise ValueError("Wall fit does not agree with a west-facing placement at the east START")
    return result[0], result[1], difference(result[2], 0.0)


def fit_start_observations(scans, laser_in_base, target):
    """Return map x, y and yaw supported by east and north/south wall observations."""
    if len(laser_in_base) != 3 or len(target) != 3 or not all(map(math.isfinite, (*laser_in_base, *target))):
        raise ValueError("Invalid START pose or laser mounting transform")
    frames = [scan_points(scan, laser_in_base) for scan in scans]
    frames = [frame for frame in frames if len(frame) >= 55]
    if len(frames) < 3:
        raise ValueError("START wall fit needs at least three valid stationary scans")

    # Seed from several frames, then require repeatable fits on separate scans.
    preview_frames = [frames[0], frames[len(frames) // 2], frames[-1]]
    preview = [point for frame in preview_frames for point in frame[::2]]
    seeds = coarse_seeds(preview, target)
    seed_fits = [frame_fits(frame, seeds, target) for frame in preview_frames]
    initial = stable_candidates(seed_fits, 2)
    if not initial:
        return fit_rectangle_consensus(frames, preview, seeds, target)
    if len(initial) > 2:
        raise ValueError("Multiple plausible START wall poses")

    measured = stable_candidates([frame_fits(frame, initial, target) for frame in frames],
                                 max(3, math.ceil(0.60 * len(frames))))
    if len(measured) > 1:
        raise ValueError("START wall poses are ambiguous or do not agree across scans")
    if measured:
        return measured[0]
    return fit_rectangle_consensus(frames, preview, seeds, target)


def verify_start_frame(scan, laser_in_base, prior, target):
    """Check a single moving-session frame against three independently visible walls."""
    if not close(prior, target, 0.24, math.radians(18.0)):
        raise ValueError("Current map pose is outside the BlueRoute START neighborhood")
    points = scan_points(scan, laser_in_base)
    if len(points) < 55:
        raise ValueError("Too few valid returns for the START wall check")
    seed = (*prior[:2], target[2] + difference(prior[2], target[2]))
    score, pose = rectangle_fit(points, seed, target, 0.08, 0.085)
    if (score < 0.39 or not close(pose, prior, 0.07, 0.075)
            or not broad_wall_returns(points, pose, require_three_walls=True)):
        raise ValueError("Fresh LiDAR does not confirm three broad START walls and the AMCL pose")
    return pose[0], pose[1], difference(pose[2], 0.0)
