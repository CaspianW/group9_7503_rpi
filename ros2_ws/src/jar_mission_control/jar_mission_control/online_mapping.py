"""Mission coordinates and measured-space progress, independent of ROS."""
from collections import deque
import copy
import math


def align_mission(parameters, measured_start):
    """Anchor surveyed field coordinates to the stationary robot's SLAM pose."""
    p = copy.deepcopy(parameters)
    sx, sy, sa = p['start_pose']
    mx, my, ma = measured_start
    angle = ma-sa
    c, s = math.cos(angle), math.sin(angle)

    def transform(x, y, yaw):
        return (mx+c*(x-sx)-s*(y-sy), my+s*(x-sx)+c*(y-sy),
                math.atan2(math.sin(yaw+angle), math.cos(yaw+angle)))

    for key in ('start_pose', 'end_pose', 'end_view_pose'):
        p[key] = list(transform(*p[key]))
    if p.get('use_start_exit_pose'):
        p['start_exit_pose'] = list(transform(*p['start_exit_pose']))
    for key in ('rack', 'drop'):
        poses = [transform(x,y,a) for x,y,a in zip(p[key+'_x'],p[key+'_y'],p[key+'_yaw'])]
        for i, suffix in enumerate(('_x','_y','_yaw')):
            p[key+suffix] = [pose[i] for pose in poses]
    return p


def approach_waypoint(data, width, height, resolution, origin, start, goal, radius):
    """Find progress toward an unseen goal entirely inside measured free space.

    Circular clearance for candidate viewpoints only. Nav2 must still
    check its actual footprint, rack overlay and live obstacle layer. No
    unknown cell is interpreted as free and no diagonal corner is cut.
    """
    if len(data) != width*height or resolution <= 0:
        raise ValueError('Invalid online map geometry')
    ox, oy = origin
    cell = lambda p: (math.floor((p[0]-ox)/resolution), math.floor((p[1]-oy)/resolution))
    center = lambda q: (ox+(q[0]+.5)*resolution, oy+(q[1]+.5)*resolution)
    source, target = cell(start), cell(goal)
    padding = math.ceil(radius/resolution)
    radius_cells = radius/resolution+.71
    spans = [(dy,min(padding,math.floor(math.sqrt(radius_cells**2-dy**2))))
             for dy in range(-padding,padding+1) if abs(dy)<=radius_cells]
    # Row prefix sums avoid testing every footprint cell for every BFS visit.
    # Route selection must not starve ROS sensor/watchdog callbacks on the Pi.
    blocked = []
    for y in range(height):
        row = [0]
        for value in data[y*width:(y+1)*width]:
            row.append(row[-1]+int(not 0 <= value < 50))
        blocked.append(row)
    cache = {}

    def free(q):
        if q not in cache:
            cache[q] = all(0 <= q[0]-dx and q[0]+dx < width and 0 <= q[1]+dy < height
                           and blocked[q[1]+dy][q[0]+dx+1] == blocked[q[1]+dy][q[0]-dx]
                           for dy,dx in spans)
        return cache[q]

    if not free(source):
        raise ValueError('ONLINE_MAP_BLOCKED: robot footprint is not fully observed free')
    queue, reached = deque([source]), {source}
    best = source
    distance = lambda q: math.hypot(center(q)[0]-goal[0],center(q)[1]-goal[1])
    while queue:
        q = queue.popleft()
        if q == target:
            return None  # Requested goal is already reachable in measured space.
        if distance(q) < distance(best):
            best = q
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
            nxt = (q[0]+dx,q[1]+dy)
            if nxt not in reached and free(nxt):
                reached.add(nxt)
                queue.append(nxt)
    if distance(source)-distance(best) < .15 or math.dist(center(best),start[:2]) < .20:
        raise ValueError('ONLINE_MAP_BLOCKED: no observed corridor makes progress toward target')
    return center(best)
