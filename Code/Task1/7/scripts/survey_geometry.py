"""Match observed walls to the fixed floor plan and choose reachable survey poses."""
import json
import heapq
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def turn_distances(points, origin, res, blocked, limit):
    """Distance to closed obstacle/unknown cells or map edge, capped at limit."""
    height,width = blocked.shape
    distances = np.zeros(len(points))
    for i,xy in enumerate((points-origin)/res):
        x,y = xy
        edge = min(x,y,width-x,height-y)*res
        if edge <= 0:
            continue
        lo = np.maximum(0,np.floor(xy-limit/res).astype(int))
        hi = np.ceil(xy+limit/res).astype(int)+1
        rows,cols = np.nonzero(blocked[lo[1]:hi[1],lo[0]:hi[0]])
        radius = min(limit,edge)
        if len(rows):
            centres = np.column_stack((cols,rows))+lo+.5
            delta = np.maximum(np.abs(centres-xy)-.5,0)
            radius = min(radius,np.linalg.norm(delta,axis=1).min()*res)
        distances[i] = radius
    return distances


def forward_arc_clear(xy, yaw, speed, omega, half_extents, origin, res, blocked):
    """Check oriented footprints along one short command and its stopping margin."""
    if speed < 0:
        return False
    height,width = blocked.shape
    # Include cell extents and the maximum travel between samples.
    half_extents = np.broadcast_to(half_extents,(2,))
    padding = res/math.sqrt(2) + .05*(speed+math.hypot(*half_extents)*abs(omega))
    extent = half_extents+padding
    radius = math.hypot(*extent)/res
    for t in np.linspace(0, .7, 8):
        angle = yaw+omega*t
        if abs(omega) < 1e-5:
            centre = xy+speed*t*np.array([math.cos(yaw),math.sin(yaw)])
        else:
            centre = xy+(speed/omega)*np.array([math.sin(angle)-math.sin(yaw),
                                                math.cos(yaw)-math.cos(angle)])
        cell = (centre-origin)/res
        lo = np.floor(cell-radius).astype(int)
        hi = np.floor(cell+radius).astype(int)+1
        if np.any(lo<0) or hi[0]>width or hi[1]>height:
            return False
        rows,cols = np.nonzero(blocked[lo[1]:hi[1],lo[0]:hi[0]])
        offsets = (np.column_stack((cols,rows))+lo+.5-cell)*res
        local = offsets @ rotation(angle)
        if np.any(np.all(np.abs(local)<=extent,axis=1)):
            return False
    return True


def forward_turn_space(xy, yaw, remaining, speed, half_extents, origin, res, blocked):
    """A short straight command is useful only if it opens more room to turn."""
    distance = min(.07,remaining)
    if distance<.02:
        return 0.
    end = xy+distance*np.array([math.cos(yaw),math.sin(yaw)])
    before,after = turn_distances(np.array([xy,end]),origin,res,blocked,math.hypot(*half_extents)+.05)
    if after-before<.012:
        return 0.
    speed = min(speed,.045,distance/.7)
    # Check the whole proposed advance, including the stopping margin. Each
    # command is re-evaluated on the live rolling map before publication.
    if not forward_arc_clear(xy,yaw,distance/.7,0.,half_extents,origin,res,blocked):
        return 0.
    return speed


def local_waypoint(xy, dest, origin, res, blocked, half_extents):
    """Short line-of-sight waypoint on a clearance-weighted rolling-costmap path."""
    cells = (np.array([xy,dest])-origin)/res
    if np.any(cells < 0) or np.any(cells >= blocked.shape[::-1]):
        return None
    distance = cv2.distanceTransform(np.pad((~blocked).astype(np.uint8), 1),
                                     cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1] * res
    # A centre may pass through a narrow straight gap; the controller checks
    # the rotated square on every command before executing that part of the path.
    stride = max(1, round(.025/res))
    offset = stride//2
    clearance = distance[offset::stride, offset::stride]
    start, end = np.rint((cells-.5-offset)/stride).astype(int)
    height, width = clearance.shape
    limits = np.array([width, height])
    if np.any(start < 0) or np.any(start >= limits) or np.any(end < 0) or np.any(end >= limits):
        return None
    half_extents = np.broadcast_to(half_extents,(2,))
    minimum = min(half_extents)+res/math.sqrt(2)
    radius = math.hypot(*half_extents)
    preferred = radius+.035
    def visible(a, b, minimum_distance):
        count = max(2, math.ceil(np.linalg.norm(b-a)/(.5*res))+1)
        cells = np.floor((np.linspace(a,b,count)-origin)/res).astype(int)
        return np.min(distance[cells[:,1],cells[:,0]]) >= minimum_distance
    # A straight segment with clearance for every corner needs no detour.
    if visible(xy,dest,radius+res/math.sqrt(2)):
        return dest
    start, end = tuple(start), tuple(end)
    if start == end:
        return dest if visible(xy,dest,minimum) else None
    if clearance[end[1],end[0]] < minimum:
        return None
    # Price narrow stretches more heavily, even if they save a few grid cells.
    penalty = 1.+5.*np.clip((preferred-clearance)/(preferred-minimum),0.,1.)**2
    moves = [(a,b,math.hypot(a,b)) for a in (-1,0,1) for b in (-1,0,1) if a or b]
    queue = [(0.,0.,start)]
    best, parent = {start:0.}, {}
    while queue:
        _, cost, curr = heapq.heappop(queue)
        if cost != best[curr]:
            continue
        if curr == end:
            break
        for dx,dy,length in moves:
            x,y = curr[0]+dx,curr[1]+dy
            if not (0 <= x < width and 0 <= y < height) or clearance[y,x] < minimum:
                continue
            if dx and dy and min(clearance[curr[1],x],clearance[y,curr[0]]) < minimum:
                continue
            new = cost+length*penalty[y,x]
            if new < best.get((x,y), math.inf):
                best[x,y],parent[x,y] = new,curr
                heapq.heappush(queue,(new+math.hypot(end[0]-x,end[1]-y),new,(x,y)))
    if end not in best:
        return None
    path = [end]
    while path[-1] != start:
        path.append(parent[path[-1]])
    # Smooth only across cells with as much clearance as the selected segment.
    points = origin+(np.asarray(path[::-1])*stride+offset+.5)*res
    points[0],points[-1] = xy,dest
    start_y,start_x = np.floor(cells[0]).astype(int)[::-1]
    required = min(preferred,distance[start_y,start_x])
    waypoint = None
    for cell,pt in zip(reversed(path),points):
        required = min(required,clearance[cell[1],cell[0]])
        if np.linalg.norm(pt-xy) > .30:
            break
        if visible(xy,pt,max(minimum, required-stride*res/math.sqrt(2))):
            waypoint = pt
    return waypoint if waypoint is not None and np.linalg.norm(waypoint-xy) > .012 else None


def measured_door_segment(grid, position, centre, normal, depth, width, half_extents):
    """Certify a short centreline in known free space when global staging is unavailable."""
    margin = half_extents[1]+grid.res/math.sqrt(2)
    lateral = abs((position-centre)@np.array([-normal[1],normal[0]]))
    goal = centre+depth*normal
    length = np.linalg.norm(goal-position)
    if length>.65 or lateral+margin>=width/2:
        return None
    cells = grid.cells(np.linspace(position,goal,max(2,math.ceil(length/(grid.res/2))+1)))
    if (cells<0).any() or (cells>=grid.data.shape[::-1]).any():
        return None
    if np.min(grid.clearance[cells[:,1],cells[:,0]])<margin:
        return None
    return goal


def parking_lanes(grid, available, door, normal, half_extents):
    """Measured, straight paths from turn-safe aisle poses through the open jambs."""
    if not len(available):
        return []
    jambs = np.asarray(door["jambs_map_xy"])
    centre = jambs.mean(axis=0)
    tangent = np.array([-normal[1],normal[0]])
    lateral_limit = abs((jambs[1]-jambs[0]) @ tangent)/2-half_extents[1]-grid.res/2
    depth = (available-centre) @ normal
    lateral = (available-centre) @ tangent
    radius = math.hypot(*half_extents)
    exterior = (depth>=-.65)&(depth<=-.25)&(abs(lateral)<=min(.12,lateral_limit))
    stages = available[exterior]
    if not len(stages):
        return []
    cells = grid.cells(stages)
    clearance = grid.clearance[cells[:,1],cells[:,0]]
    cost = abs(depth[exterior]+.34)+abs(lateral[exterior])-.5*np.minimum(clearance,.40)
    lanes = []
    for i in np.argsort(cost):
        start = stages[i]
        if clearance[i]<radius+grid.res/2 or any(np.linalg.norm(start-a)<.14 for a,_ in lanes):
            continue
        end = start+(.16-depth[exterior][i])*normal
        samples = grid.cells(np.linspace(start,end,math.ceil(np.linalg.norm(end-start)/(grid.res/2))+1))
        if (samples<0).any() or (samples>=grid.data.shape[::-1]).any():
            continue
        if np.min(grid.clearance[samples[:,1],samples[:,0]])>=half_extents[1]+grid.res/2:
            lanes.append((start,end))
    return lanes


def ray_through_door(camera, point, jambs, margin=.035):
    """Intersect the finite camera-to-marker segment with the open door segment."""
    a,b = np.asarray(jambs)
    ray = point-camera
    mat = np.column_stack((ray,a-b))
    if abs(np.linalg.det(mat)) < 1e-7:
        return False
    along, across = np.linalg.solve(mat,a-camera)
    width = np.linalg.norm(b-a)
    return 0 < along < 1 and margin < across*width < width-margin


def image_margin(corners, width, height):
    pixels = np.asarray(corners,dtype=float)
    if pixels.shape != (4,2) or min(width,height)<2 or not np.isfinite(pixels).all():
        return -1.
    scaled = pixels/np.array([width-1,height-1])
    return float(np.minimum(scaled,1-scaled).min())


def stable_wall_hits(hits):
    points = np.asarray([point for _,point in hits])
    centre = np.median(points,axis=0)
    stamps = np.asarray([stamp for (stamp,_),d in zip(hits,np.linalg.norm(points-centre,axis=1)) if d<.20])
    for group in np.split(stamps,np.flatnonzero(np.diff(stamps)>.5e9)+1):
        if len(group)>=3 and group[-1]-group[0]>=.5e9:
            return centre,group.tolist()
    return None


def doorway_pair(views, door, normal):
    """Two independent, settled observations of one ID through the same aperture."""
    jambs = np.asarray(door["jambs_map_xy"])
    centre = jambs.mean(axis=0)
    valid = []
    for phase,xy,wall,stamps in views:
        # Per-frame camera rays, room membership and first-wall agreement
        # have already been checked. Check the median against today's gap too.
        if (phase!="door" or len(set(stamps))<3 or stamps[-1]-stamps[0]<.5e9
                or (xy-centre)@normal>=-.075 or (wall-centre)@normal<.08
                or not ray_through_door(xy,wall,jambs)):
            continue
        for old_xy,old_wall,end in valid:
            if (end<stamps[0] and np.linalg.norm(xy-old_xy)>=.10
                    and np.linalg.norm(wall-old_wall)<=.10):
                return (old_wall+wall)/2
        valid.append((xy,wall,stamps[-1]))
    return None


def framing_pose(points, position, face, camera_offset):
    """Prefer a 30–45 cm optical distance, using only pre-cleared positions."""
    distance = np.linalg.norm(points-face,axis=1)-np.linalg.norm(camera_offset)
    eligible = (distance>=.30)&(distance<=.45)
    if not eligible.any():
        return None
    score = abs(distance[eligible]-.375)+.08*np.linalg.norm(points[eligible]-position,axis=1)
    return points[eligible][np.argmin(score)]


def rear_scan_clear(ranges, first, increment, minimum, maximum, offset, yaw, half_extents, distance):
    """Require measured coverage across the rear and a clear buffered swept body."""
    ranges = np.asarray(ranges,dtype=float)
    if not len(ranges) or not 0 < abs(increment) <= math.radians(5):
        return False
    angles = first + np.arange(len(ranges))*increment + yaw
    rear = (angles % math.tau) - math.pi
    sector = abs(rear) <= math.radians(100)
    valid = np.isfinite(ranges) & (ranges >= minimum) & (ranges <= maximum) & (ranges > 0)
    samples = np.sort(rear[sector & valid])
    edge = math.radians(100)
    if not len(samples) or np.diff(np.r_[-edge,samples,edge]).max() > math.radians(5.1):
        return False
    # Invalid readings must not hide a close obstacle in the swept sector.
    if not np.all(valid[sector]):
        return False
    points = offset + np.column_stack((np.cos(angles[valid]),np.sin(angles[valid])))*ranges[valid,None]
    hx,hy = half_extents
    return not np.any((points[:,0] <= .025) & (points[:,0] >= -hx-distance-.04)
                      & (abs(points[:,1]) <= hy+.035))


def marker_vector(corners, width, height, hfov, side):
    """Planar forward/left vector to a square in a rectified, level camera."""
    half = side/2
    square = np.array([[-half,half,0],[half,half,0],[half,-half,0],[-half,-half,0]])
    f = width/(2*math.tan(hfov/2))
    k = np.array([[f,0.,(width-1)/2],[0.,f,(height-1)/2],[0.,0.,1.]])
    pixels = np.asarray(corners, dtype=np.float64).reshape(4,2)
    ok, r, t = cv2.solvePnP(square,pixels,k,None,flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok or not np.isfinite(t).all() or not .12<t[2,0]<4.:
        return None
    reproj = cv2.projectPoints(square,r,t,k,None)[0].reshape(4,2)
    if np.max(np.linalg.norm(reproj-pixels,axis=1)) > 2.5:
        # IPPE's initial plane pose can miss at oblique viewing angles.
        # Refine that same hypothesis against the same four observed corners.
        ok,r,t = cv2.solvePnP(square,pixels,k,None,r.copy(),t.copy(),True,
                              flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or not np.isfinite(t).all() or not np.isfinite(r).all() or not .12<t[2,0]<4.:
            return None
        camera_corners = square @ cv2.Rodrigues(r)[0].T + t.ravel()
        reproj = cv2.projectPoints(square,r,t,k,None)[0].reshape(4,2)
        if ((camera_corners[:,2]<=0).any() or not np.isfinite(reproj).all()
                or np.max(np.linalg.norm(reproj-pixels,axis=1))>2.5):
            return None
    return np.array([t[2,0],-t[0,0]])

class Grid:
    def __init__(self, data, origin, res):
        self.data = np.asarray(data)
        self.origin = np.asarray(origin)
        self.res = res
        self.free = (self.data >= 0) & (self.data < 35)
        self.wall = self.data >= 65
        self.clearance = cv2.distanceTransform(self.free.astype("uint8"), cv2.DIST_L2, 5) * res

    def world(self, cells):
        return self.origin + (np.asarray(cells) + 0.5) * self.res

    def cells(self, points):
        return np.floor((np.asarray(points) - self.origin) / self.res).astype(int)

    def reachable(self, robot):
        # Centre clearances for selecting poses on the SLAM grid. Nav2 still
        # checks its configured footprint against its own costmaps.
        x, y = self.cells(robot)
        height, width = self.free.shape
        if not (0 <= x < width and 0 <= y < height) or self.clearance[y, x] < .15:
            return np.empty((0, 2))
        transit = self.clearance >= .18
        if not transit[y, x]:
            # Permit escape from a marginal start along known free space.
            # Limit the relaxed clearance to the start neighbourhood.
            rows, cols = np.ogrid[:height, :width]
            nearby = (cols-x)**2 + (rows-y)**2 <= (.60/self.res)**2
            transit |= nearby & (self.clearance >= self.clearance[y, x])
        _, labels = cv2.connectedComponents(transit.astype("uint8"), connectivity=4)
        candidates = (labels == labels[y, x]) & (self.clearance >= .20)
        return self.world(np.argwhere(candidates)[:, ::-1])

    def wall_in_view(self, camera, yaw):
        direction = np.array([math.cos(yaw), math.sin(yaw)])
        for distance in np.arange(0.06, 4.0, self.res * 0.45):
            point = camera + distance * direction
            x, y = self.cells(point)
            if not (0 <= x < self.data.shape[1] and 0 <= y < self.data.shape[0]):
                break
            if self.wall[y, x]:
                return point - 0.09 * direction
            if self.data[y, x] < 0:
                break
        return None


class Alignment:
    def __init__(self, yaw, offset, scale):
        self.rot = rotation(yaw)
        self.offset = offset
        self.scale = np.broadcast_to(np.asarray(scale, dtype=float), (2,)).copy()

    def to_floor(self, points):
        return np.asarray(points) @ self.rot / self.scale + self.offset

    def to_map(self, points):
        return ((np.asarray(points) - self.offset) * self.scale) @ self.rot.T


class Floor:
    step = 0.06

    def __init__(self, config, scale):
        cfg = yaml.safe_load(Path(config).read_text())
        layout = json.loads((Path(config).parent / cfg["walls"]).read_text())
        self.rooms = {name: np.array(rect) for name, rect in cfg["rooms"].items()}
        self.measured_rooms = {}
        self.aisle = np.asarray(cfg["aisle"])
        self.scale = scale
        self.entrances = cfg.get("entrances", {})
        if scale == "auto" and self.entrances.keys() != self.rooms.keys():
            raise ValueError("Auto survey requires an entrance for each reference room")
        if scale == "auto":
            bounds = {w["name"]: w["bounds_m"] for w in layout["walls"]}
            self.wall_bounds = {name:np.asarray(rect) for name,rect in bounds.items()}
            self.inner_lo = np.array([bounds["perimeter_left"][2], bounds["perimeter_front"][3]])
            self.inner_hi = np.array([bounds["perimeter_right"][0], bounds["perimeter_rear"][1]])
        self.anchor = np.asarray(cfg["orientation_wall"])
        size = np.ceil(np.asarray(layout["arena_size_m"]) / self.step).astype(int) + 1
        mask = np.zeros(tuple(size[::-1]), np.uint8)
        for wall in layout["walls"]:
            x1, y1, x2, y2 = np.rint(np.array(wall["bounds_m"]) / self.step).astype(int)
            mask[y1:y2+1, x1:x2+1] = 1
        edges = cv2.morphologyEx(mask, cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8))
        dist = cv2.distanceTransform(1 - edges, cv2.DIST_L2, 5)
        self.field = np.exp(-0.5 * (dist / 1.3)**2).astype("float32")
        self.solid = mask.astype("float32")

    def register(self, grid, confirmed=None):
        if self.scale == "auto":
            from survey_measure import measure_alignment, verify_alignment
            fit,note = measure_alignment(self, grid)
            if fit is None and confirmed is not None and verify_alignment(self,grid,confirmed):
                return confirmed, "LiDAR reverified the registered perimeter, dividers and asymmetric wall"
            return fit,note
        occupied = grid.world(np.argwhere(grid.wall)[:, ::-1])
        if len(occupied) < 40:
            return None, "too few wall returns"
        lines = cv2.HoughLinesP(grid.wall.astype("uint8"), 1, math.pi/180, 10,
                                minLineLength=max(8, int(0.55*self.scale/grid.res)),
                                maxLineGap=3)
        if lines is None:
            return None, "waiting for straight walls"
        diffs = lines[:, 0, 2:] - lines[:, 0, :2]
        angles = np.arctan2(diffs[:, 1], diffs[:, 0])
        axis = np.angle(np.sum(np.linalg.norm(diffs, axis=1) * np.exp(4j*angles))) / 4
        free = grid.world(np.argwhere(grid.free)[::3, ::-1])
        reference = np.vstack([occupied, free])
        wall_dist = cv2.distanceTransform((~grid.wall).astype("uint8"), cv2.DIST_L2, 5)*grid.res
        best = []
        for quarter in range(4):
            candidates = []
            for delta in [-1.5, 0., 1.5]:
                yaw = axis + quarter*math.pi/2 + math.radians(delta)
                pixels = np.rint(reference @ rotation(yaw) / (self.scale*self.step)).astype(int)
                lower = pixels.min(axis=0)
                pixels -= lower
                w, h = pixels.max(axis=0) + 1
                if w*h > 90000:
                    continue
                hit = np.zeros((h, w), np.float32)
                empty = np.zeros_like(hit)
                hit[tuple(pixels[:len(occupied), ::-1].T)] = 1
                empty[tuple(pixels[len(occupied):, ::-1].T)] = 1
                field = np.pad(self.field, ((h, h), (w, w)))
                # RTAB's long free rays can extend beyond thin walls. Only known
                # wall footprints contradict a free cell. Occupied returns outside
                # the entire reference still receive zero wall agreement.
                solid = np.pad(self.solid, ((h, h), (w, w)))
                score = cv2.matchTemplate(field, hit, cv2.TM_CCORR) / hit.sum()
                score -= cv2.matchTemplate(solid, empty, cv2.TM_CCORR) / max(1, empty.sum())
                _, peak, _, xy = cv2.minMaxLoc(score)
                fit = Alignment(yaw, (np.asarray(xy)-[w,h]-lower)*self.step, self.scale)
                a, b = self.anchor.reshape(2, 2)
                cells = grid.cells(fit.to_map(np.linspace(a,b,12)))
                x, y = cells.T
                inside = (x>=0)&(y>=0)&(x<wall_dist.shape[1])&(y<wall_dist.shape[0])
                support = np.sum(wall_dist[y[inside], x[inside]] < 0.14*self.scale)/len(x)
                candidates.append((peak + 0.11*support, peak, support, fit))
            if candidates:
                best.append(max(candidates, key=lambda c: c[0]))
        best.sort(key=lambda c: -c[0])
        if len(best) < 2:
            return None, "map extent incompatible with floor"
        weight, peak, support, fit = best[0]
        margin = weight - best[1][0]
        note = f"wall fit={peak:.2f}, L-wall support={support:.2f}, orientation margin={margin:.3f}"
        if peak < 0.70 or support < 0.70 or margin < 0.045:
            return None, note
        return fit, note

    def interior(self, name, points, inset=0.):
        rect = self.measured_rooms.get(name, self.rooms[name])
        return np.all((points > rect[:2]+inset) & (points < rect[2:]-inset), axis=-1)

    def room_goal(self, name, fit, grid, available, previous=()):
        rect = self.measured_rooms.get(name,self.rooms[name])
        # Allow for Nav2 arrival tolerance and scan-to-layout alignment error at
        # an open door. A narrow real bay still needs a strip of usable goals.
        inset = np.minimum(0.30/fit.scale, 0.32*(rect[2:]-rect[:2]))
        points = available[self.interior(name, fit.to_floor(available), inset)]
        if not len(points) and name in self.measured_rooms:
            # In an L-shaped bay the clear turning pocket may be off-centre.
            # Keep the live reachable/clearance filter and the room-membership
            # margin used for a camera sweep, instead of dropping this room.
            inset = np.minimum(.14/fit.scale, .18*(rect[2:]-rect[:2]))
            points = available[self.interior(name, fit.to_floor(available), inset)]
        if not len(points):
            return None
        centre = fit.to_map((rect[:2]+rect[2:])/2)
        cells = grid.cells(points)
        clearance = grid.clearance[tuple(cells[:, ::-1].T)]
        score = np.minimum(clearance, 0.65) - 0.55*np.linalg.norm(points-centre, axis=1)
        for p in previous:
            score += np.minimum(np.linalg.norm(points-p, axis=1), 0.65)
        return points[score.argmax()]

    def parking_goal(self, name, fit, grid, available, door, position, half_extents):
        """Prefer a deep stop along the entry line over a turn beside a jamb."""
        rect = self.measured_rooms.get(name,self.rooms[name])
        margin = np.minimum(.16/fit.scale,.22*(rect[2:]-rect[:2]))
        points = available[self.interior(name,fit.to_floor(available),margin)]
        if not len(points):
            return None
        centre = np.mean(door["jambs_map_xy"],axis=0)
        normal = fit.rot[:,door["axis"]]*door["inward"]
        tangent = np.array([-normal[1],normal[0]])
        depth = (points-centre)@normal
        middle_depth = (fit.to_map((rect[2:]+rect[:2])/2)-centre)@normal
        deep = depth>=max(max(half_extents)+grid.res,min(.30,.75*middle_depth))
        if not deep.any():
            return None
        points,depth = points[deep],depth[deep]
        lateral_change = abs((points-position)@tangent)
        score = 2.5*lateral_change+abs(depth-middle_depth)
        for goal in points[np.argsort(score)]:
            travel = goal-position
            length = np.linalg.norm(travel)
            direction = travel/length if length>.01 else normal
            # Check a strip covering both ends of the body and its lateral
            # half-width. Turns still require the full live oriented footprint.
            start = position-half_extents[0]*direction
            end = goal+half_extents[0]*direction
            n = math.ceil(np.linalg.norm(end-start)/(.5*grid.res))+1
            cells = grid.cells(np.linspace(start,end,max(2,n)))
            if (cells<0).any() or (cells>=grid.data.shape[::-1]).any():
                continue
            if grid.clearance[cells[:,1],cells[:,0]].min()>=half_extents[1]+grid.res/math.sqrt(2):
                return goal
        return None

    def aisle_goal(self, fit, grid, available, position):
        # Leave a side bay through its opening before turning towards another
        # room. Picking from the same live reachable component respects new obstacles.
        local = fit.to_floor(available)
        points = available[np.all((local > self.aisle[:2]) & (local < self.aisle[2:]), axis=1)]
        if not len(points):
            return None
        clearance = grid.clearance[tuple(grid.cells(points)[:, ::-1].T)]
        return points[np.argmin(np.linalg.norm(points-position,axis=1)-np.minimum(clearance,.55))]


def coverage_goal(grid, available, visited, position=None):
    if not len(available):
        return None
    distances = np.min([np.linalg.norm(available-p, axis=1) for p in visited], axis=0)
    worthwhile = distances >= (.15 if len(visited) == 1 else .28)
    if not np.any(worthwhile):
        return None
    available, distances = available[worthwhile], distances[worthwhile]
    # Reobserve and align the room mouths before committing to a deep bay.
    current = visited[-1] if position is None else position
    nearby = np.linalg.norm(available-current, axis=1) <= .75
    if np.any(nearby):
        available, distances = available[nearby], distances[nearby]
    cells = grid.cells(available)
    clearance = grid.clearance[tuple(cells[:, ::-1].T)]
    return available[np.argmax(distances + np.minimum(clearance, 0.55))]
