"""Learn persistent body-frame returns during mapping; replay immutable profiles."""
import math
import statistics


def angular_bin(angle):
    return int(math.floor((math.degrees(angle) + .5) % 360))


class SelfReturnLearner:
    def __init__(self, mount=(.105, 0., .1567, 0.), envelope=(.17, .15), range_tolerance=.006, range_padding=.008):
        self.mount = tuple(mount)
        self.envelope = envelope
        if not 0.<range_tolerance<=.02 or not 0.<range_padding<=.02:raise ValueError('Self-return tolerance/padding must be in (0, 0.02] m')
        self.range_tolerance=range_tolerance;self.range_padding=range_padding
        self.samples = []
        self.visited = set()
        self.headings = set()
        self.positions = []

    def observe(self, ranges, angle_min, increment, pose):
        if len(ranges)*abs(increment)<5.5 or not any(math.isfinite(r) and r > 0. for r in ranges):
            return False  # learn with an unobstructed full scan during mapping
        x, y, yaw = pose
        cell = (round(x / .04), round(y / .04), angular_bin(yaw) // 15)
        if cell in self.visited:
            return False
        self.visited.add(cell)
        self.headings.add(cell[2])
        self.positions.append((x, y))
        lx, ly, _, la = self.mount
        bins = {}
        for i, distance in enumerate(ranges):
            if not math.isfinite(distance) or not .025 < distance < .35:
                continue
            angle = angle_min + i * increment
            bx = lx + distance * math.cos(angle + la)
            by = ly + distance * math.sin(angle + la)
            if abs(bx) <= self.envelope[0] and abs(by) <= self.envelope[1]:
                bins.setdefault(angular_bin(angle), []).append(distance)
        self.samples.append({k: statistics.median(v) for k, v in bins.items()})
        return True

    def profile(self, frame_id='laser'):
        if len(self.samples) < 40 or len(self.headings) < 18:
            raise ValueError('Need 40 distinct poses and at least 270 degrees of heading coverage')
        xs, ys = zip(*self.positions)
        if math.hypot(max(xs) - min(xs), max(ys) - min(ys)) < .15:
            raise ValueError('Translate at least 0.15 m as well as rotating before accepting self returns')
        masks = []
        for beam in range(360):
            values = [s[beam] for s in self.samples if beam in s]
            if len(values) < .85 * len(self.samples):
                continue
            median = statistics.median(values)
            inliers = [v for v in values if abs(v - median) < self.range_tolerance]
            if len(inliers) < .85 * len(self.samples):
                continue
            masks.append(dict(angle_deg=beam, min_range=max(.02, min(inliers) - self.range_padding),
                              max_range=max(inliers) + self.range_padding, observations=len(inliers)))
        return dict(version=1, frame_id=frame_id, laser_mount=list(self.mount),
                    samples=len(self.samples), heading_bins=len(self.headings),
                    range_tolerance=self.range_tolerance,range_padding=self.range_padding,
                    translation_span=math.hypot(max(xs) - min(xs), max(ys) - min(ys)),
                    masks=masks)


def validate_profile(profile, mount, frame_id='laser'):
    if not isinstance(profile,dict):raise ValueError('Self-filter profile must be a mapping')
    if profile.get('version') != 1 or profile.get('frame_id') != frame_id:
        raise ValueError('Self-filter version or laser frame differs from calibration')
    saved = profile.get('laser_mount', [])
    if not isinstance(saved,list) or len(saved) != 4 or any(not isinstance(a,(int,float)) or not math.isfinite(a) or abs(a - b) > 1e-5 for a, b in zip(saved, mount)):
        raise ValueError('Lidar mounting changed: repeat mapping-stage self calibration')
    if any(not isinstance(profile.get(key),(int,float)) or not math.isfinite(profile[key]) or profile[key]<minimum
           for key,minimum in (('samples',40),('heading_bins',18),('translation_span',.15))):
        raise ValueError('Self-filter calibration has insufficient motion evidence')
    masks=profile.get('masks')
    if not isinstance(masks,list):raise ValueError('Self-filter masks must be a list')
    seen=set()
    for mask in masks:
        if not isinstance(mask,dict) or not all(isinstance(mask.get(k),(int,float)) and math.isfinite(mask[k]) for k in ('angle_deg','min_range','max_range')):
            raise ValueError('Invalid self-filter range gate')
        if not (isinstance(mask['angle_deg'],int) and 0 <= mask['angle_deg'] < 360 and .02 <= mask['min_range'] < mask['max_range'] < .37) or mask['angle_deg'] in seen:
            raise ValueError('Invalid self-filter range gate')
        seen.add(mask['angle_deg'])
    return {m['angle_deg']: (m['min_range'], m['max_range']) for m in masks}


def apply_profile(ranges, angle_min, increment, masks):
    result = list(ranges)
    for i, value in enumerate(ranges):
        gate = masks.get(angular_bin(angle_min + i * increment))
        if gate is not None and math.isfinite(value) and gate[0] <= value <= gate[1]:
            result[i] = float('nan')
    return result
