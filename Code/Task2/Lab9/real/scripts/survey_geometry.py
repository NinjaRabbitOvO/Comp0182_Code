"""Match observed walls to the fixed floor plan and choose reachable survey poses."""
import json
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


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
        safe = (self.clearance >= 0.21).astype("uint8")
        cells = np.argwhere(safe)[:, ::-1]
        if not len(cells):
            return np.empty((0, 2))
        cell = self.cells(robot)
        nearest = cells[np.argmin(np.linalg.norm(cells - cell, axis=1))]
        if np.linalg.norm(nearest - cell) * self.res > 0.3:
            return np.empty((0, 2))
        _, labels = cv2.connectedComponents(safe, connectivity=4)
        return self.world(np.argwhere((labels == labels[tuple(nearest[::-1])]) &
                                      (self.clearance >= 0.24))[:, ::-1])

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

    def register(self, grid):
        if self.scale == "auto":
            from survey_measure import measure_alignment
            return measure_alignment(self, grid)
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
        if not len(points):
            return None
        centre = fit.to_map((rect[:2]+rect[2:])/2)
        cells = grid.cells(points)
        clearance = grid.clearance[tuple(cells[:, ::-1].T)]
        score = np.minimum(clearance, 0.65) - 0.55*np.linalg.norm(points-centre, axis=1)
        for p in previous:
            score += np.minimum(np.linalg.norm(points-p, axis=1), 0.65)
        return points[score.argmax()]

    def aisle_goal(self, fit, grid, available, position):
        # Leave a side bay through its opening before turning towards another
        # room. Picking from the same live reachable component respects new obstacles.
        local = fit.to_floor(available)
        points = available[np.all((local > self.aisle[:2]) & (local < self.aisle[2:]), axis=1)]
        if not len(points):
            return None
        clearance = grid.clearance[tuple(grid.cells(points)[:, ::-1].T)]
        return points[np.argmin(np.linalg.norm(points-position,axis=1)-np.minimum(clearance,.55))]


def coverage_goal(grid, available, visited):
    if not len(available):
        return None
    distances = np.min([np.linalg.norm(available-p, axis=1) for p in visited], axis=0)
    if np.max(distances) < 0.48:
        return None
    cells = grid.cells(available)
    clearance = grid.clearance[tuple(cells[:, ::-1].T)]
    return available[np.argmax(distances + np.minimum(clearance, 0.55))]
