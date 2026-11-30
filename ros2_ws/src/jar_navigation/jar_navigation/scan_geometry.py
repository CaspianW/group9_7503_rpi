"""Fixed angular bins for SLAM; missing and masked returns stay unknown."""
import copy
import math


def mask_rack_returns(scan, laser_pose, racks):
    """Exclude known movable surfaces from SLAM, not from obstacle scans."""
    out = copy.deepcopy(scan)
    values = list(scan.ranges)
    lx,ly,la = laser_pose
    for i,r in enumerate(values):
        if not math.isfinite(r):continue
        a = scan.angle_min+i*scan.angle_increment+la
        x,y = lx+r*math.cos(a),ly+r*math.sin(a)
        for rx,ry,ra in racks:
            c,s = math.cos(ra),math.sin(ra)
            dx,dy = x-rx,y-ry
            if abs(c*dx+s*dy) <= .11 and abs(-s*dx+c*dy) <= .22:
                values[i] = float('nan')
                break
    out.ranges = values
    return out


def normalize_scan(scan, bins=450):
    if (not isinstance(bins, int) or bins < 16 or not scan.ranges
            or not math.isfinite(scan.angle_min)
            or not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0
            or not 6.0 <= len(scan.ranges)*scan.angle_increment <= 6.4):
        raise ValueError('SLAM adapter requires a full angular scan with positive increment')
    out = copy.deepcopy(scan)
    step = 2*math.pi/bins
    out.angle_min = 0.0
    out.angle_increment = step
    out.angle_max = (bins-1)*step
    out.ranges = [float('nan')]*bins
    out.intensities = []
    # The vendor arrays are angularly reordered, not acquisition ordered.
    # Do not invent per-beam timing after binning. This is not motion deskew.
    out.time_increment = 0.0
    for i, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        angle = (scan.angle_min+i*scan.angle_increment) % (2*math.pi)
        index = int(math.floor(angle/step+.5)) % bins
        previous = out.ranges[index]
        if math.isnan(previous) or distance < previous:
            out.ranges[index] = distance
    return out
