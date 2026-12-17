"""Plan and replay a stationary field snapshot offline, with no ROS clients."""

import argparse
import hashlib
import json
import math
from pathlib import Path

import cv2
import yaml

from exercises.cbs import cbs_plan
from exercises.space_time_astar import space_time_a_star
from exercises.supplied.grid import Grid, planar_origin
from exercises.supplied.paths import minimum_distance, position_at, validate_path
from scripts.schedule_io import footprint_radius, validate_clearance
from scripts.schedule_motion import Preview, clearance, execute, peer
from scripts.sim_inputs import read_arena

FIELD = Path(__file__).resolve().parents[1] / "maps/field-320x300"


def square_wall_gap(point, yaw, radius, walls):
    """Separating-axis lower bound for the Nav2 square versus each wall rectangle."""
    c, s = math.cos(yaw), math.sin(yaw)
    h = radius / math.sqrt(2)
    extent = h * (abs(c) + abs(s))
    gaps = []
    for left, bottom, right, top in walls:
        hx, hy = (right-left)/2, (top-bottom)/2
        dx, dy = point[0]-(left+right)/2, point[1]-(bottom+top)/2
        gaps.append(max(abs(dx)-hx-extent, abs(dy)-hy-extent,
                        abs(c*dx+s*dy)-h-hx*abs(c)-hy*abs(s),
                        abs(-s*dx+c*dy)-h-hx*abs(s)-hy*abs(c)))
    return min(gaps)


def wall_distance(start, end, walls):
    """Lower bound using the swept segment's bounding box; exact for axial moves."""
    left, right = sorted((start[0], end[0]))
    bottom, top = sorted((start[1], end[1]))
    return min(math.hypot(max(x0-right, left-x1, 0), max(y0-top, bottom-y1, 0))
               for x0, y0, x1, y1 in walls)


def field_geometry(snapshot):
    meta = yaml.safe_load((FIELD / "field.yaml").read_text())
    for file, key in [(meta["image"], "pgm_sha256"), ("field.world", "world_sha256")]:
        if hashlib.sha256((FIELD / file).read_bytes()).hexdigest() != snapshot["map"][key]:
            raise ValueError(f"{file} differs from the captured field")
    geometry = json.loads((FIELD / "geometry.json").read_text())
    size = geometry["arena_size_m"]
    origin, walls = read_arena(FIELD / "field.world")
    if origin != (0, 0, 0) or len(walls) != len(geometry["walls"]) or any(
        math.dist(a, b["bounds_m"]) > 1e-6 for a, b in zip(walls, geometry["walls"])
    ):
        raise ValueError("Gazebo collision walls disagree with field geometry")
    image = cv2.imread(str(FIELD / meta["image"]), cv2.IMREAD_GRAYSCALE)
    recorded = snapshot["map"]
    if (snapshot["frame"] != "map" or image.shape != (recorded["height"], recorded["width"])
            or meta["origin"] != recorded["origin"] or meta["resolution"] != recorded["resolution_m"]
            or meta["origin"][2] != 0 or meta["mode"] != "trinary" or meta["negate"]):
        raise ValueError("Field map metadata differs from the stationary snapshot")
    ox, oy, _ = meta["origin"]
    resolution = meta["resolution"]
    for row, pixels in enumerate(image[::-1]):
        y = oy + (row + .5) * resolution
        for col, px in enumerate(pixels):
            x = ox + (col + .5) * resolution
            wall = any(l < x < r and b < y < t for l, b, r, t in walls)
            inside = 0 < x < size[0] and 0 < y < size[1]
            occupancy = 1 - int(px)/255
            if (wall != (occupancy > meta["occupied_thresh"])
                    or (inside and not wall) != (occupancy < meta["free_thresh"])):
                raise ValueError(f"Gazebo/PGM mismatch at raster cell {col}, {row}")
    return walls, size


def planning_grid(walls, size, radius, step):
    # Anchor on the middle of the crossing; pad the grid to span both outer walls.
    gx = size[0]/2 - (math.ceil(size[0]/2/step) + .5)*step
    gy = size[1]/2 - (math.ceil(size[1]/2/step) + .5)*step
    width, height = math.ceil((size[0]-gx)/step), math.ceil((size[1]-gy)/step)
    costs = []
    for row in range(height):
        for col in range(width):
            p = gx + (col+.5)*step, gy + (row+.5)*step
            distance = wall_distance(p, p, walls)
            free = 0 < p[0] < size[0] and 0 < p[1] < size[1] and distance >= radius
            costs.append(0 if free else 254)
    return Grid(width, height, tuple(costs), step, planar_origin(gx, gy), "map")


class SerialReplay(Preview):
    def __init__(self, starts, walls, radius, guard):
        super().__init__(starts)
        self.walls, self.radius, self.guard = walls, radius, guard
        self.rows = []

    def move(self, name, start, goal, expected):
        other = peer(name)
        gap = clearance(start, goal, self.positions[other])
        wall = wall_distance(start, goal, self.walls)
        if wall < self.radius or gap < self.guard:
            raise ValueError(f"Unsafe {name} segment {start} -> {goal}: wall={wall}, peer={gap}")
        super().move(name, start, goal, expected)
        self.rows.append(dict(index=len(self.rows)+1, phase=self.phase, move=name, hold=other,
                              start=start, end=goal, parked=self.positions[other],
                              gap_m=gap, wall_m=wall))


def plan(snapshot, *, goals=None, tracking_margin=0.0):
    radius = footprint_radius()
    guard = 2*radius + .02
    if not math.isfinite(tracking_margin) or tracking_margin < 0:
        raise ValueError("Tracking margin must be finite and non-negative")
    planning_gap = guard + tracking_margin
    walls, size = field_geometry(snapshot)
    starts = {key: tuple(snapshot["robots"][key]["map_tf"][:2]) for key in ("A", "B")}
    if goals is None:
        goals = {key: starts[peer(key)] for key in starts}
    # The 0.25 m lattice resolves R7/R2. The 0.225 m lattice also places
    # columns exactly on the centre lines of the two 0.45 m side doors.
    # A 0.135 m lattice also resolves the two side doors and gives the
    # tracking-margin plan two separate lanes in the central crossing.
    for step_m in ((.135, .225, .25) if tracking_margin else (.25, .225)):
        grid = planning_grid(walls, size, radius, step_m)
        cells = {key: grid.map_to_cell(p) for key, p in starts.items()}
        targets = {key: grid.map_to_cell(p) for key, p in goals.items()}
        if all(grid.passable(c) for c in (*cells.values(), *targets.values())):
            break
    else:
        raise ValueError("No traversable field cells for the observed poses and destinations")
    paths = cbs_plan(nav2_cost_map=grid.as_costmap(), starts=cells, goals=targets,
                     low_level=space_time_a_star, min_separation_m=planning_gap)
    if not paths:
        raise ValueError("No CBS swap on the field planning grid")
    for k, route in paths.items():
        validate_path(grid, cells[k], targets[k], route, allow_wait=True)
    validate_clearance(paths, grid.resolution, planning_gap/2)
    positions = {k: [grid.cell_to_map(c) for c in route] for k, route in paths.items()}
    steps = max(len(p) for p in positions.values()) - 1
    def simulate(routes, connectors):
        replay = SerialReplay(starts, walls, radius, planning_gap)
        def stage(label, target):
            replay.phase = label
            p = replay.positions
            if minimum_distance(p["A"], target["A"], p["B"], target["B"]) < planning_gap:
                raise ValueError(f"{label}: metric adjustment violates CBS clearance")
            execute({k: [p[k], target[k]] for k in starts}, replay, planning_gap, log=lambda _: None)
        if connectors:
            stage("入格", {k: path[0] for k, path in routes.items()})
        for step in range(1, steps+1):
            stage(f"CBS {step}", {k: position_at(p, step) for k, p in routes.items()})
        if connectors:
            stage("对准目标", goals)
        return replay

    # Join the measured endpoints directly to the adjacent waypoint if safe.
    # Keep leading/trailing CBS waits at the same exact measured position.
    exact = {k: p.copy() for k, p in positions.items()}
    for k, route in paths.items():
        for i, cell in enumerate(route):
            if cell != cells[k]:
                break
            exact[k][i] = starts[k]
        for i in reversed(range(len(route))):
            if route[i] != targets[k]:
                break
            exact[k][i] = goals[k]
    try:
        replay = simulate(exact, False)
        joins = "direct_checked_segments"
    except (ValueError, RuntimeError):
        replay = simulate(positions, True)
        joins = "checked_cell_centre_connectors"
    if replay.positions != goals:
        raise ValueError("Serial replay did not reach both exact swap targets")
    return dict(source="Stationary Gazebo snapshot, map -> base_footprint TF",
                starts=starts, goals=goals, start_rooms=snapshot.get("start_rooms", {}),
                field_size_m=size, walls=walls,
                radius_m=radius, guard_m=guard, planning_gap_m=planning_gap, cell_m=grid.resolution,
                grid_origin=[grid.origin.position.x, grid.origin.position.y],
                cbs_steps=steps, cells=paths, cell_centres_m=positions, endpoint_join=joins,
                releases=replay.rows,
                min_peer_m=replay.minimum, min_wall_m=min(r["wall_m"] for r in replay.rows))


def passage_schedule(data):
    """Serialize straight CBS route sections. A has priority while its next section is free."""
    from itertools import groupby
    from collections import deque
    pending = {}
    for name, cells in data["cells"].items():
        if any(a == b for a, b in zip(cells, cells[1:])):
            raise ValueError("Passage demonstration expects CBS routes without internal waits")
        moves = [r for r in data["releases"] if r["move"] == name]
        if len(moves) != len(cells)-1:
            raise ValueError("Passage demonstration requires direct checked endpoint joins")
        directions = [(b[0]-a[0], b[1]-a[1]) for a,b in zip(cells,cells[1:])]
        pending[name] = deque(list(group)[-1][1]["end"]
                              for _, group in groupby(zip(directions,moves),key=lambda pair:pair[0]))
    replay = SerialReplay(data["starts"], data["walls"], data["radius_m"], data["planning_gap_m"])
    while any(pending.values()):
        for name in ("A","B"):
            if not pending[name]:
                continue
            start, parked = replay.positions[name], replay.positions[peer(name)]
            goal = pending[name][0]
            if clearance(start, goal, parked) >= replay.guard:
                replay.phase = "CBS route section"
                replay.move(name, start, pending[name].popleft(), replay.positions)
                break
        else:
            raise ValueError("Cannot serialize these CBS sections with the required clearance")
    for b, a in zip(replay.rows, replay.rows[1:]):
        if b["move"] == "B" and a["move"] == "A":
            blocked = clearance(a["start"], a["end"], b["start"])
            if blocked < data["guard_m"]:
                data.update(gate={"delay_release":b["index"], "entry_release":a["index"],
                                  "wait_at":a["start"], "blocked_gap_m":blocked,
                                  "cleared_gap_m":a["gap_m"]}, releases=replay.rows,
                            min_peer_m=replay.minimum, min_wall_m=min(r["wall_m"] for r in replay.rows))
                return data
    raise ValueError("No geometrically blocked A entry in this schedule")


def plan_files(snapshot_path, goals_from=None, tracking_margin=0., passage=False):
    snapshot = json.loads(snapshot_path.read_text())
    goals = None
    if goals_from:
        original = json.loads(goals_from.read_text())
        if original["map"] != snapshot["map"] or original["frame"] != snapshot["frame"]:
            raise ValueError("Original destinations and current poses must share the same field map")
        goals = {k: tuple(original["robots"][peer(k)]["map_tf"][:2]) for k in ("A","B")}
    data = plan(snapshot, goals=goals, tracking_margin=tracking_margin)
    return passage_schedule(data) if passage else data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("--goals-from", type=Path)
    parser.add_argument("--tracking-margin", type=float, default=0.)
    parser.add_argument("--passage", action="store_true")
    args = parser.parse_args()
    data = plan_files(args.snapshot, args.goals_from, args.tracking_margin, args.passage)
    out = args.snapshot.parent
    (out / "plan.json").write_text(json.dumps(data, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    template = Path(__file__).with_name("field_swap_view.html").read_text(encoding="utf-8")
    (out / "replay.html").write_text(template.replace("__PLAN_JSON__", json.dumps(data)),
                                     encoding="utf-8")
    print(f"{data['cbs_steps']} CBS steps, {len(data['releases'])} serial releases; "
          f"min centres {data['min_peer_m']:.4f} m; min centre/wall {data['min_wall_m']:.4f} m.")
