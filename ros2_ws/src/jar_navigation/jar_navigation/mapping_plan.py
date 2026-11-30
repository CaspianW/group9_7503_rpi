"""Prior-guided survey geometry; independent of ROS and simulator ground truth.

The prior supplies surveyed free space for body-shadow protection, NOT the
output map. Actual occupied SLAM cells always override prior free space.
"""
import heapq
import math

from .safety import wrap, grid_collision


def transform(pose, frame):
    """Apply SE(2) frame (x,y,yaw) to a pose or point."""
    x, y, a = frame
    c, s = math.cos(a), math.sin(a)
    result = (x + c * pose[0] - s * pose[1], y + s * pose[0] + c * pose[1])
    return result + (wrap(pose[2] + a),) if len(pose) == 3 else result


def inverse(frame):
    x, y, a = frame
    c, s = math.cos(a), math.sin(a)
    return (-c*x-s*y, s*x-c*y, -a)


def align_frames(prior_pose, measured_pose):
    return transform(inverse(prior_pose), measured_pose)


def sample_grid(grid, point):
    """Return a measured grid cell; out-of-map remains unknown."""
    x, y = transform(point, inverse(grid['origin']))
    i, j = math.floor(x/grid['resolution']), math.floor(y/grid['resolution'])
    if 0 <= i < grid['width'] and 0 <= j < grid['height']:
        return grid['data'][j*grid['width']+i]
    return -1


def survey_velocity(pose, target, distance, linear_speed, angular_speed):
    """Turn towards a clear segment, then translate with bounded lateral trim."""
    heading = math.atan2(target[1]-pose[1], target[0]-pose[0])
    error = wrap(heading-pose[2])
    wz = max(-angular_speed, min(angular_speed, error))
    if abs(error) >= .15:
        return 0., 0., wz
    speed = min(linear_speed, .7*distance, .7*math.dist(pose[:2], target))
    return speed*math.cos(error), speed*math.sin(error), wz


class SurveyPlan:
    def __init__(self, field, resolution=.025, clearance=.025, spacing=.55):
        self.sx, self.sy = float(field['field']['size_x']), float(field['field']['size_y'])
        if not all(math.isfinite(v) and v > 0 for v in (self.sx, self.sy, resolution, spacing)):
            raise ValueError('Invalid field dimensions / survey spacing')
        if not .01 <= resolution <= .05 or not .015 <= clearance <= .10:
            raise ValueError('Mapping resolution or clearance outside supported limits')
        if not 1. <= self.sx <= 20. or not 1. <= self.sy <= 20.:
            raise ValueError('Survey supports fields from 1 to 20 metres per side')
        self.resolution = resolution
        self.width, self.height = math.ceil(self.sx/resolution), math.ceil(self.sy/resolution)
        self.radius = math.hypot(.1425, .128) + clearance
        self.boards = [(float(b['x']), float(b['y']), float(b['size'])/2+.015)
                       for b in field['boards'].values()]
        self.start = tuple(float(field['robot_spawn'][k]) for k in ('x', 'y', 'yaw'))
        if not all(math.isfinite(v) for v in self.start + tuple(v for b in self.boards for v in b)):
            raise ValueError('Non-finite prior pose')
        if any(not (0 <= x <= self.sx and 0 <= y <= self.sy and .015 < r <= .5) for x,y,r in self.boards):
            raise ValueError('Fixed board size or position is invalid')
        self.prior = [100 if self.obstacle(self.point((i, j))) else 0
                      for j in range(self.height) for i in range(self.width)]
        reach = math.ceil((self.radius + resolution/math.sqrt(2))/resolution)
        self.offsets = [(i, j) for j in range(-reach, reach+1) for i in range(-reach, reach+1)
                        if math.hypot(i, j)*resolution <= self.radius + resolution/math.sqrt(2)]
        self.update()
        if not self.free(self.start[:2]):
            raise ValueError('Start pose lacks clearance for a full body rotation; revise surveyed placement')
        margin = max(.35, self.radius + 2*resolution)
        xs = self.axis(margin, self.sx-margin, spacing)
        ys = self.axis(margin, self.sy-margin, spacing)
        self.waypoints = []
        for row, y in enumerate(ys):
            for x in xs[::(-1 if row % 2 else 1)]:
                cell = self.nearest((x, y))
                p = self.point(cell)
                if p not in self.waypoints:
                    self.waypoints.append(p)
        # Validate every leg before any physical movement.
        previous = self.start[:2]
        for p in self.waypoints + [self.start[:2]]:
            self.path(previous, p)
            previous = p

    @staticmethod
    def axis(low, high, spacing):
        n = max(1, math.ceil((high-low)/spacing))
        return [low+(high-low)*i/n for i in range(n+1)]

    def obstacle(self, p):
        x, y = p
        r = self.resolution
        return (x < r or x > self.sx-r or y < r or y > self.sy-r or
                any(math.hypot(x-bx, y-by) <= br for bx, by, br in self.boards))

    def cell(self, p):
        return math.floor(p[0]/self.resolution), math.floor(p[1]/self.resolution)

    def point(self, cell):
        return ((cell[0]+.5)*self.resolution, (cell[1]+.5)*self.resolution)

    def update(self, measured=None, prior_to_map=(0., 0., 0.)):
        self.measured, self.prior_to_map = measured, prior_to_map
        self._safety_grid = None
        self.data = list(self.prior)
        if measured is not None:
            # Project every occupied measurement conservatively. Sampling only
            # prior cell centres could entirely miss a thin occupied SLAM cell.
            map_to_prior = inverse(prior_to_map)
            res = measured['resolution']
            extent = res/math.sqrt(2)
            for k, value in enumerate(measured['data']):
                if value < 65:
                    continue
                p = transform(((k % measured['width']+.5)*res, (k//measured['width']+.5)*res), measured['origin'])
                x,y = transform(p, map_to_prior)
                lo,hi = self.cell((x-extent,y-extent)),self.cell((x+extent,y+extent))
                for j in range(max(0,lo[1]),min(self.height-1,hi[1])+1):
                    for i in range(max(0,lo[0]),min(self.width-1,hi[0])+1):
                        self.data[j*self.width+i] = 100
        self.blocked = set()
        for k, value in enumerate(self.data):
            if value >= 65:
                x, y = k % self.width, k // self.width
                self.blocked.update((x+dx, y+dy) for dx, dy in self.offsets)

    def safety_grid(self):
        """Keep measured cells on their native lattice; fill only from the prior.

        The coarse circular grid remains a route/rotation certificate. It is
        not reused for oriented body checks: that would quantize obstacles twice.
        """
        if self._safety_grid is not None:
            return self._safety_grid
        if self.measured is None:
            self._safety_grid = dict(data=self.prior, width=self.width, height=self.height,
                                    resolution=self.resolution, origin=(0., 0., 0.))
            return self._safety_grid
        measured = self.measured
        res = measured['resolution']
        origin = transform(measured['origin'], inverse(self.prior_to_map))
        corners = [transform(p, inverse(origin))
                   for p in ((0.,0.),(self.sx,0.),(0.,self.sy),(self.sx,self.sy))]
        lo = [min(0, math.floor(min(p[k] for p in corners)/res)-1) for k in (0,1)]
        hi = [max(measured[key], math.ceil(max(p[k] for p in corners)/res)+1)
              for k,key in enumerate(('width','height'))]
        width,height = hi[0]-lo[0],hi[1]-lo[1]
        shifted = transform((lo[0]*res,lo[1]*res,0.), origin)
        extent = res/math.sqrt(2)
        data = []
        for j in range(height):
            for i in range(width):
                x,y = transform(((i+.5)*res,(j+.5)*res), shifted)
                # Conservative prior cell coverage, including the field boundary.
                blocked = (x <= self.resolution+extent or x >= self.sx-self.resolution-extent
                           or y <= self.resolution+extent or y >= self.sy-self.resolution-extent
                           or any(math.hypot(x-bx,y-by) <= br+extent for bx,by,br in self.boards))
                data.append(100 if blocked else 0)
        for k,value in enumerate(measured['data']):
            if value >= 65:
                i,j = k % measured['width']-lo[0],k//measured['width']-lo[1]
                data[j*width+i] = 100
        self._safety_grid = dict(data=data,width=width,height=height,resolution=res,origin=shifted)
        return self._safety_grid

    def translation_clear(self, start, target):
        """Check a fixed-heading segment, with unchanged cell and body margins."""
        grid = self.safety_grid()
        steps = max(1, math.ceil(math.dist(start[:2],target)/(.5*grid['resolution'])))
        return all(not grid_collision(**grid,
            pose=(start[0]+(target[0]-start[0])*k/steps,
                  start[1]+(target[1]-start[1])*k/steps,start[2]),vx=0.,vy=0.,wz=0.)
                   for k in range(steps+1))

    def valid(self, c):
        return 0 <= c[0] < self.width and 0 <= c[1] < self.height and c not in self.blocked

    def free(self, p):
        return self.valid(self.cell(p))

    def nearest(self, p):
        candidates = ((i, j) for j in range(self.height) for i in range(self.width) if self.valid((i, j)))
        try:
            return min(candidates, key=lambda c: math.dist(self.point(c), p))
        except ValueError:
            raise ValueError('No traversable survey cells')

    def line_free(self, a, b):
        # Supercover traversal: finite point samples can miss an arbitrarily
        # short intersection with the corner of an inflated obstacle cell.
        i, j = self.cell(a)
        goal = self.cell(b)
        if not self.valid((i,j)) or not self.valid(goal):
            return False
        dx, dy = b[0]-a[0], b[1]-a[1]
        sx, sy = (1 if dx>0 else -1), (1 if dy>0 else -1)
        tx = (((i+1 if dx>0 else i)*self.resolution-a[0])/dx) if dx else float('inf')
        ty = (((j+1 if dy>0 else j)*self.resolution-a[1])/dy) if dy else float('inf')
        dtx = self.resolution/abs(dx) if dx else float('inf')
        dty = self.resolution/abs(dy) if dy else float('inf')
        while (i,j) != goal:
            if abs(tx-ty)<1e-12:
                if not self.valid((i+sx,j)) or not self.valid((i,j+sy)):
                    return False
                i+=sx; j+=sy; tx+=dtx; ty+=dty
            elif tx<ty:
                i+=sx; tx+=dtx
            else:
                j+=sy; ty+=dty
            if not self.valid((i,j)):
                return False
        return True

    def observation_target(self, start, desired, radius):
        """Nearest reachable observation location; does not alter exact mission goals."""
        seed = self.cell(start)
        if not self.valid(seed):
            raise ValueError('Connect start to free grid before selecting an observation')
        reached, pending = {seed}, [seed]
        while pending:
            x, y = pending.pop()
            for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)):
                cell = x+dx, y+dy
                if (cell not in reached and self.valid(cell)
                        and self.valid((x+dx,y)) and self.valid((x,y+dy))):
                    reached.add(cell)
                    pending.append(cell)
        if self.cell(desired) in reached:
            return desired
        candidates = [self.point(c) for c in reached
                      if math.dist(self.point(c), desired) <= radius]
        if not candidates:
            raise ValueError('No reachable observation near requested survey target')
        return min(candidates, key=lambda p: (math.dist(p, desired), math.dist(p, start), p))

    def start_connector(self, pose):
        """Connect a physically clear SE(2) pose to the circular-inflated grid.

        Keep yaw fixed: rotating inside the inflation band is not certified.
        Cell circumscribed-radius padding exceeds half the sample spacing,
        so static footprint checks conservatively cover the translation.
        """
        if not self.translation_clear(pose, pose[:2]):
            raise ValueError('Start footprint intersects occupied or unknown space')
        if self.free(pose[:2]):
            return pose[:2]
        candidates = sorted(
            (self.point((i, j)) for j in range(self.height) for i in range(self.width)
             if self.valid((i, j)) and math.dist(pose[:2], self.point((i, j))) <= .25),
            key=lambda p: math.dist(pose[:2], p))
        for target in candidates:
            if self.translation_clear(pose, target):
                return target
        raise ValueError('No footprint-safe connection to traversable grid')

    def terminal_connector(self, goal, tolerance):
        """Reach the original goal region at its requested yaw, without rotating there.

        Reserve a quarter of the existing position tolerance for tracking error.
        Candidate targets never enlarge the accepted goal region.
        """
        offsets = [(0.,0.)] + [(r*math.cos(a*math.pi/4),r*math.sin(a*math.pi/4))
            for r in (.5*tolerance,.75*tolerance) for a in range(8)]
        for dx,dy in offsets:
            target = (goal[0]+dx,goal[1]+dy,goal[2])
            try:
                approach = self.start_connector(target)
                return approach, target
            except ValueError:
                continue
        raise ValueError('No footprint-safe terminal connection inside the original goal tolerance')

    def path(self, a, b):
        start, goal = self.cell(a), self.cell(b)
        if not self.valid(start) or not self.valid(goal):
            raise ValueError('Survey pose blocked by prior or measured obstacle')
        if self.line_free(a, b):
            return [a, b]
        queue, costs, parents = [(0., start)], {start: 0.}, {}
        while queue:
            _, cur = heapq.heappop(queue)
            if cur == goal:
                route = [goal]
                while route[-1] != start:
                    route.append(parents[route[-1]])
                points = [a] + [self.point(c) for c in reversed(route[:-1])] + [b]
                result = [points[0]]
                k = 0
                while k < len(points)-1:
                    end = len(points)-1
                    while end > k+1 and not self.line_free(points[k], points[end]):
                        end -= 1
                    result.append(points[end]); k = end
                return result
            for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)):
                nxt = (cur[0]+dx, cur[1]+dy)
                if not self.valid(nxt) or not self.valid((cur[0]+dx, cur[1])) or not self.valid((cur[0], cur[1]+dy)):
                    continue
                cost = costs[cur]+math.hypot(dx, dy)
                if cost < costs.get(nxt, float('inf')):
                    costs[nxt], parents[nxt] = cost, cur
                    heapq.heappush(queue, (cost+math.dist(nxt, goal), nxt))
        raise ValueError('No collision-free survey route; remove the obstruction and rerun')

    def calibration_point(self):
        candidates = [self.point((i, j)) for j in range(self.height) for i in range(self.width)
                      if self.valid((i, j)) and .20 <= math.dist(self.start[:2], self.point((i, j))) <= .30]
        candidates = [p for p in candidates if self.line_free(self.start[:2], p)]
        if not candidates:
            raise ValueError('No clear calibration translation next to start')
        # Prefer the central aisle, away from the START pillar.
        return min(candidates, key=lambda p: math.dist(p, (self.sx/2, self.sy/2)))

    def coverage(self, measured, prior_to_map):
        eligible = known = free = 0
        unknown = []
        for j in range(0, self.height, 2):
            for i in range(0, self.width, 2):
                p = self.point((i, j))
                if not (.10 < p[0] < self.sx-.10 and .10 < p[1] < self.sy-.10):
                    continue
                if any(math.hypot(p[0]-x, p[1]-y) < r+.04 for x, y, r in self.boards):
                    continue
                eligible += 1
                v = sample_grid(measured, transform(p, prior_to_map))
                known += int(v >= 0)
                free += int(0 <= v <= 25)
                if v < 0:
                    unknown.append(p)
        return dict(known_fraction=known/max(1, eligible), free_fraction=free/max(1, eligible),
                    sampled_cells=eligible, unknown=unknown)
