"""ROS-independent geometry. Distances are metres, angles are radians."""
import math


# STEP solid 042: area centroid of upward bearing faces (tabs excluded).
SUPPORT_X = .042848375
SUPPORT_Y = .00010579114
SUPPORT_HALF_X = .0749
SUPPORT_HALF_Y = .0499
DOCK_TOL_X = .018
DOCK_TOL_Y = .012
CHASSIS_HALF_X = .1425
CHASSIS_HALF_Y = .128


def base_for_rack(x, y, yaw):
    """Rack-center map target -> base target, using STEP bearing center."""
    c,s=math.cos(yaw),math.sin(yaw)
    return x-c*SUPPORT_X+s*SUPPORT_Y, y-s*SUPPORT_X-c*SUPPORT_Y, yaw


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def translation_observed(ranges, angle_min, increment, vx, vy, laser_yaw=0., check_forward=False):
    """Require live rays along side/rear travel; masked NaNs remain unknown.

    This is an observability gate, not a clearance test. Swept scan and map
    collision checks must still pass, including the loaded footprint.
    """
    if math.hypot(vx, vy) < .005 or (not check_forward and vx >= 0. and abs(vy) < .001):
        return True
    heading = math.atan2(vy, vx)
    rays = [r for i, r in enumerate(ranges)
            if abs(wrap(angle_min+i*increment+laser_yaw-heading)) <= math.radians(35)]
    return len(rays) >= 10 and sum(not math.isnan(r) and r > 0. for r in rays) >= .6*len(rays)


def front_wall_heading(points):
    return front_wall_pose(points)[0]


def front_wall_pose(points):
    """Heading relative to a surveyed wall normal; reject legs/short edges.

    Deterministic consensus fit x = intercept + slope*y. Input is in base
    coordinates. A broad wall must dominate the front observation; rack legs
    and the QR board's slightly offset face are treated as outliers.
    """
    pts=[(x,y) for x,y in points if .15<x<.9 and abs(y)<.45]
    if len(pts)<20:raise ValueError('Insufficient front wall points')
    samples=pts[::max(1,len(pts)//20)]
    best=[]
    for i,(x1,y1) in enumerate(samples):
        for x2,y2 in samples[i+1:]:
            if abs(y2-y1)<.2:continue
            slope=(x2-x1)/(y2-y1)
            if abs(slope)>.6:continue
            intercept=x1-slope*y1
            inliers=[(x,y) for x,y in pts if abs(x-intercept-slope*y)<.008*math.sqrt(1+slope*slope)]
            if len(inliers)>len(best):best=inliers
    if len(best)<20 or len(best)<.45*len(pts) or max(y for x,y in best)-min(y for x,y in best)<.3:
        raise ValueError('No broad front wall consensus')
    mx=sum(x for x,y in best)/len(best);my=sum(y for x,y in best)/len(best)
    slope=sum((x-mx)*(y-my) for x,y in best)/sum((y-my)**2 for x,y in best)
    return math.atan(slope), (mx-slope*my)/math.sqrt(1+slope*slope)


def filter_ranges(ranges, angle_min, increment, mode, loaded=False, laser_x=.105, laser_y=0.,
                  laser_yaw=0., *, geometry_only=False, rack_leg_geometry=(.057,.153,.008),
                  chassis_bounds=None):
    if mode not in ('full', 'front120'):
        raise ValueError('lidar_mode must be full or front120')
    result = list(ranges)
    for i, r in enumerate(ranges):
        a = wrap(angle_min + i * increment + laser_yaw)
        # NaN is deliberately NOT +inf/range_max: occlusion is not free space.
        blind = mode == 'front120' and abs(a) > math.pi / 3 + 1e-6
        self_return = False
        if math.isfinite(r) and r > 0.:
            x,y=laser_x+r*math.cos(a),laser_y+r*math.sin(a)
            if geometry_only:
                if chassis_bounds is None:
                    self_return=abs(x)<CHASSIS_HALF_X and abs(y)<CHASSIS_HALF_Y
                else:
                    xmin, xmax, ymin, ymax = chassis_bounds
                    self_return=xmin <= x <= xmax and ymin <= y <= ymax
                if loaded and not self_return:
                    # The real carried rack also returns from the lower rails
                    # between its legs. Keep the same outer bounds as the leg
                    # masks, but include those occupied interior rail surfaces.
                    lx,ly,radius=rack_leg_geometry
                    turn=math.sin(math.radians(5))
                    self_return=(abs(x-SUPPORT_X)<lx+radius+DOCK_TOL_X+ly*turn
                                 and abs(y-SUPPORT_Y)<ly+radius+DOCK_TOL_Y+lx*turn)
            else:
                self_return=abs(x)<.143 and abs(y)<(.194 if loaded else .129)
            if chassis_bounds is None:
                # Attachment masks apply only to the original vehicle profile.
                self_return = self_return or (-.160 <= x <= -CHASSIS_HALF_X and abs(y) <= .120)
                self_return = self_return or (-.280 <= x <= 0. and abs(y) <= .100)
                self_return = self_return or (.110 <= x <= .130 and .128 <= y <= .140)
                self_return = self_return or (.100 <= x <= .135 and -.140 <= y <= -.128)
        if blind or self_return:
            result[i] = float('nan')
    return result


def footprint_vertices(loaded=False, chassis_bounds=None):
    """Convex hull of chassis and overhead rack, including docking tolerance.

    The rack is narrower fore/aft than the chassis. A bounding rectangle
    invents solid corners and can prevent safe rotation in the END aisle.
    Loaded rack is centered on the STEP bearing face, with docking tolerance.
    """
    xmin, xmax, ymin, ymax = chassis_bounds or (-CHASSIS_HALF_X, CHASSIS_HALF_X, -CHASSIS_HALF_Y, CHASSIS_HALF_Y)
    chassis = [(xmax, ymax), (xmin, ymax), (xmin, ymin), (xmax, ymin)]
    if not loaded:return chassis
    # Enclose every accepted +/-5 degree rack orientation, plus translation.
    rx=.0735+.183*math.sin(math.radians(5))+DOCK_TOL_X
    ry=.183+.0735*math.sin(math.radians(5))+DOCK_TOL_Y
    points=chassis
    points += [(SUPPORT_X+x,SUPPORT_Y+y) for x in (-rx,rx) for y in (-ry,ry)]
    points=sorted(set(points))
    cross=lambda o,a,b:(a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    chains=[]
    for seq in (points,list(reversed(points))):
        chain=[]
        for point in seq:
            while len(chain)>=2 and cross(chain[-2],chain[-1],point)<=0:chain.pop()
            chain.append(point)
        chains.append(chain[:-1])
    return chains[0]+chains[1]



def swept_collision(points, vx, vy, wz, loaded=False, horizon=.45, margin=.008, chassis_bounds=None):
    vertices=footprint_vertices(loaded, chassis_bounds)
    edges=[]
    for (ax,ay),(bx,by) in zip(vertices,vertices[1:]+vertices[:1]):
        dx,dy=bx-ax,by-ay
        edges.append((ax,ay,dx,dy,margin*math.hypot(dx,dy)))
    # Sample the full swept footprint, not a radial threshold at the sensor.
    for step in range(1, 10):
        t = horizon * step / 9
        yaw = wz*t
        if abs(wz) > 1e-6:
            x = (vx*math.sin(yaw)+vy*(math.cos(yaw)-1))/wz
            y = (vx*(1-math.cos(yaw))+vy*math.sin(yaw))/wz
        else:
            x,y=vx*t,vy*t
        c,s=math.cos(yaw),math.sin(yaw)
        for px,py in points:
            dx,dy=px-x,py-y
            qx,qy=c*dx+s*dy,-s*dx+c*dy
            if all(ex*(qy-ay)-ey*(qx-ax)>=-padding for ax,ay,ex,ey,padding in edges):
                return True
    return False


def rack_entry_clear(prior, leg_x, leg_y, leg_radius, vx, vy, wz, *, chassis_bounds=None):
    """Check chassis clearance against the measured rack's four legs."""
    x, y, yaw = prior
    if not all(math.isfinite(value) for value in (x, y, yaw, leg_x, leg_y, leg_radius, vx, vy, wz)):
        return False
    if min(leg_x, leg_y, leg_radius) <= 0:
        return False

    c, s = math.cos(yaw), math.sin(yaw)
    centers = [
        (x + c * dx - s * dy, y + s * dx + c * dy)
        for dx in (-leg_x, leg_x)
        for dy in (-leg_y, leg_y)
    ]
    # Expand the chassis by the leg radius and the normal clearance margin.
    margin = leg_radius + .008
    return not (
        swept_collision(centers, 0., 0., 0., margin=margin, chassis_bounds=chassis_bounds)
        or swept_collision(centers, vx, vy, wz, margin=margin, chassis_bounds=chassis_bounds)
    )


def grid_collision(data,width,height,resolution,origin,pose,vx,vy,wz,loaded=False,chassis_bounds=None):
    """Check a local costmap window, including unknown/out-of-map cells."""
    # OccupancyGrid origins may rotate: retain the sensor grid instead of
    # rasterizing its occupied cells into a second, larger set of cells.
    ox,oy=origin[:2];x,y,a=pose
    yaw=origin[2] if len(origin)>2 else 0.
    co,so=math.cos(yaw),math.sin(yaw)
    x,y=co*(x-ox)+so*(y-oy),-so*(x-ox)+co*(y-oy)
    a-=yaw;ox=oy=0.
    c,s=math.cos(a),math.sin(a);points=[]
    radius=.5+math.hypot(vx,vy)*.45
    for j in range(math.floor((y-radius-oy)/resolution),math.ceil((y+radius-oy)/resolution)):
        for i in range(math.floor((x-radius-ox)/resolution),math.ceil((x+radius-ox)/resolution)):
            value=data[j*width+i] if 0<=i<width and 0<=j<height else -1
            if value<0 or value>=100:
                dx,dy=ox+(i+.5)*resolution-x,oy+(j+.5)*resolution-y
                points.append((c*dx+s*dy,-s*dx+c*dy))
    return swept_collision(points,vx,vy,wz,loaded,margin=.008+resolution/math.sqrt(2),chassis_bounds=chassis_bounds)


def circle_overlay(data,width,height,resolution,origin,circle):
    """Conservatively rasterize a surveyed fixed object's clearance envelope."""
    result=list(data);x,y,radius=circle
    if radius<=0:return result
    ox,oy=origin
    reach=radius+resolution/math.sqrt(2)
    for j in range(max(0,math.floor((y-reach-oy)/resolution)),min(height,math.ceil((y+reach-oy)/resolution))):
        for i in range(max(0,math.floor((x-reach-ox)/resolution)),min(width,math.ceil((x+reach-ox)/resolution))):
            if math.hypot(ox+(i+.5)*resolution-x,oy+(j+.5)*resolution-y)<=reach:
                result[j*width+i]=100
    return result


def rack_overlay(data,width,height,resolution,origin,racks,legs_only=False,leg_x=.057,leg_y=.153,leg_radius=.008):
    """Overlay surveyed rack envelopes or laser-height legs in a saved map frame."""
    result=list(data);ox,oy=origin
    for rx,ry,a in racks:
        c,s=math.cos(a),math.sin(a)
        extent=.21+resolution
        for j in range(max(0,math.floor((ry-extent-oy)/resolution)),min(height,math.ceil((ry+extent-oy)/resolution))):
            for i in range(max(0,math.floor((rx-extent-ox)/resolution)),min(width,math.ceil((rx+extent-ox)/resolution))):
                dx,dy=ox+(i+.5)*resolution-rx,oy+(j+.5)*resolution-ry
                x,y=c*dx+s*dy,-s*dx+c*dy
                occupied=(abs(x)<=.0735 and abs(y)<=.183)
                if legs_only:
                    occupied=(abs(x)-leg_x)**2+(abs(y)-leg_y)**2 <= (leg_radius+resolution/math.sqrt(2))**2
                if occupied:result[j*width+i]=100
    return result


def release_exit_clear(pose, distance, circles, racks, *, loaded=False, margin=.02):
    """Check the swept exit/approach against fixed objects and other racks."""
    x,y,yaw=pose;c,s=math.cos(yaw),math.sin(yaw);points=[]
    def add(px,py):
        dx,dy=px-x,py-y
        points.append((c*dx+s*dy,-s*dx+c*dy))
    for ox,oy,radius in circles:
        for i in range(72):
            angle=2*math.pi*i/72
            add(ox+radius*math.cos(angle),oy+radius*math.sin(angle))
        add(ox,oy)
    for rx,ry,a in racks:
        ca,sa=math.cos(a),math.sin(a)
        for i in range(41):
            t=i/40
            for px,py in ((-.091+.182*t,-.196),(-.091+.182*t,.196),(-.091,-.196+.392*t),(.091,-.196+.392*t)):
                add(rx+ca*px-sa*py,ry+sa*px+ca*py)
    return not swept_collision(points,distance/.45,0.,0.,loaded,margin=margin)
