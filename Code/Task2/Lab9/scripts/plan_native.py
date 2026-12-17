#!/usr/bin/env python3
"""Plan on a surveyed Nav2 costmap, or run the concurrent swap on a shared arena map."""

import argparse
import csv
import json
import math
import os
import re
import sys
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.utilities import remove_ros_args
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def read_inputs(node, goals):
    from scripts.ros_planning_inputs import read_planning_inputs

    # Subscribe afresh so the planning phase cannot reuse a survey-time pose.
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    try:
        return read_planning_inputs(node, buffer, goals)
    finally:
        listener.unregister()


def plan_and_validate(*, nav2_cost_map, starts, goals, radius):
    from exercises.cbs import cbs_plan
    from exercises.space_time_astar import space_time_a_star
    from exercises.supplied.grid import Grid
    from exercises.supplied.paths import validate_path
    from scripts.schedule_io import validate_clearance

    paths = cbs_plan(
        nav2_cost_map=nav2_cost_map, starts=starts, goals=goals,
        low_level=space_time_a_star, min_separation_m=2 * radius,
    )
    if paths is None:
        return None
    if set(paths) != set(starts):
        raise ValueError("Native schedule must contain a path for every robot")
    grid = Grid.from_costmap(nav2_cost_map)
    for name, path in paths.items():
        validate_path(grid, starts[name], goals[name], path, allow_wait=True)
    validate_clearance(paths, grid.resolution, radius)
    return paths


def shared_swap(node, topic, goals, names, radius, cell_size):
    """Bind the existing CBS planner to the published arena map and measured starts."""
    import numpy as np
    from scripts.planning_case import case_from_free
    from scripts.ros_planning_inputs import read_shared_map
    from scripts.execute_concurrent_schedule import point_gap

    msg = read_shared_map(node, topic)
    meta = msg.info
    q = meta.origin.orientation
    if msg.header.frame_id != "map" or (q.x, q.y, q.z) != (0, 0, 0) or abs(q.w) != 1:
        raise ValueError("Expected an axis-aligned shared occupancy grid in map")
    origin = (meta.origin.position.x, meta.origin.position.y)
    resolution = meta.resolution
    free = np.asarray(msg.data).reshape(meta.height, meta.width) == 0
    inputs = read_inputs(node, goals)
    points = {}
    for key, name in names.items():
        _, pose, goal = inputs[name]
        age = (node.get_clock().now().nanoseconds - Time.from_msg(pose.header.stamp).nanoseconds) / 1e9
        if not -0.2 <= age <= 2:
            raise ValueError(f"{name}: start TF age {age:.2f}s; check clocks and localisation")
        points[key] = {role: (p.pose.position.x, p.pose.position.y)
                       for role, p in (("start", pose), ("goal", goal))}
    for robot, other in (("A", "B"), ("B", "A")):
        if math.dist(points[robot]["start"], points[other]["goal"]) > 0.10:
            raise ValueError(f"{names[robot]} is not at the opposite robot's swap goal (within 0.10 m)")
    case = case_from_free(free, origin, resolution, cell_size, map_endpoints=points)
    paths = plan_and_validate(nav2_cost_map=case.costmap(),
                              starts={k: r.start for k, r in case.robots.items()},
                              goals={k: r.goal for k, r in case.robots.items()}, radius=radius + 0.01)
    if paths is None:
        raise ValueError("No CBS swap on this map and cell size")
    metric = {k: [case.grid.cell_to_map(cell) for cell in path] for k, path in paths.items()}
    # Keep both robots on the same step index when a start needs centring.
    if any(math.dist(metric[k][0], p["start"]) > 0.001 for k, p in points.items()):
        for k in metric:
            metric[k].insert(0, points[k]["start"] if math.dist(metric[k][0], points[k]["start"]) > 0.001
                             else metric[k][0])
    for k, route in metric.items():
        if math.dist(route[-1], points[k]["goal"]) > 0.001:
            route.append(points[k]["goal"])
        # Check swept footprint against blocked/unknown pixels and the map edge,
        # including the short connections between measured poses and cell centres.
        margin = radius + resolution / math.sqrt(2)
        for a, b in zip(route, route[1:]):
            limits = []
            for axis, extent in enumerate((meta.width, meta.height)):
                low, high = sorted((a[axis] - origin[axis], b[axis] - origin[axis]))
                if low <= radius or high >= extent * resolution - radius:
                    raise ValueError(f"{k}: segment reaches the map boundary")
                limits.append((max(0, math.floor((low-margin)/resolution)),
                               min(extent, math.ceil((high+margin)/resolution))))
            (x0, x1), (y0, y1) = limits
            for dy, dx in zip(*np.where(~free[y0:y1, x0:x1])):
                pixel = (origin[0] + (x0+dx+0.5)*resolution, origin[1] + (y0+dy+0.5)*resolution)
                if point_gap(pixel, a, b) <= margin:
                    raise ValueError(f"{k}: footprint near occupied/unknown map at segment {a} -> {b}")
    print(f"Map {topic}: {meta.width}x{meta.height}, resolution={resolution}, origin={origin}; "
          f"cell={cell_size}, robot namespaces={names}, measured endpoints={points}", flush=True)
    print("Map-frame CBS routes (metres): " + json.dumps(metric), flush=True)
    return metric


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, help="survey robot namespace")
    parser.add_argument(
        "--goal", action="append", nargs=3, required=True,
        metavar=("ROBOT", "X", "Y"), help="goal in map metres, once per robot",
    )
    parser.add_argument("--nav-tuning", required=True, type=Path, help="active nav_tuning.yaml")
    parser.add_argument("--planning-factor", type=int, choices=(1, 2), default=1)
    parser.add_argument("--map-topic", help="plan a two-robot swap on the shared nav_msgs/OccupancyGrid")
    parser.add_argument("--cell-size", type=float, default=0.5, help="shared-map planning cell size in metres")
    parser.add_argument("--runtime", choices=("sim", "real"), help="clock and discovery environment")
    parser.add_argument("--execute", action="store_true", help="execute the validated swap with the existing concurrent driver")
    parser.add_argument("--trace", type=Path, help="new CSV for runtime feedback")
    parser.add_argument("--delay", nargs=3, metavar=("A_OR_B", "STEP", "SECONDS"))
    args = parser.parse_args(remove_ros_args()[1:])
    goals = {}
    for name, x, y in args.goal:
        if name in goals:
            parser.error(f"duplicate goal for {name}")
        x, y = float(x), float(y)
        if not (math.isfinite(x) and math.isfinite(y)):
            parser.error(f"{name} goal must have finite map coordinates")
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.pose.position.x, goal.pose.position.y = x, y
        goal.pose.orientation.w = 1.0
        goals[name] = goal
    if args.source not in goals:
        parser.error("--source must name a robot with a --goal")
    if (args.execute or args.trace or args.delay or args.runtime) and not args.map_topic:
        parser.error("swap options require --map-topic")
    if args.map_topic:
        domain = os.getenv("ROS_DOMAIN_ID", "")
        if not args.runtime or len(goals) != 2 or not all(re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", n) for n in goals):
            parser.error("a swap requires --runtime and two distinct robot namespaces")
        sim = args.runtime == "sim"
        if (not domain.isascii() or not domain.isdecimal() or int(domain) > 232
                or os.getenv("USE_SIM_TIME") != ("true" if sim else "false")
                or os.getenv("ROS_LOCALHOST_ONLY") != ("1" if sim else "0")):
            parser.error("runtime and sourced ROS clock/domain/discovery settings must match")
        if args.trace and not args.execute:
            parser.error("--trace requires --execute")
        if args.execute and not args.trace:
            parser.error("--execute requires a new --trace file")
    tuning = yaml.safe_load(args.nav_tuning.read_text())
    if (not math.isfinite(tuning["body_radius_m"]) or tuning["body_radius_m"] <= 0 or
            not math.isfinite(tuning["body_clearance_m"]) or tuning["body_clearance_m"] < 0):
        parser.error("invalid body radius or clearance")
    radius = math.sqrt(2) * (tuning["body_radius_m"] + tuning["body_clearance_m"])

    rclpy.init()
    node = rclpy.create_node("native_costmap_planner", parameter_overrides=[
        Parameter("use_sim_time", value=os.getenv("USE_SIM_TIME") == "true")])
    try:
        if args.map_topic:
            names = {"A": args.source, "B": next(name for name in goals if name != args.source)}
            paths = shared_swap(node, args.map_topic, goals, names, radius, args.cell_size)
        else:
            paths = surveyed_plan(node, goals, args, tuning, radius)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if paths is None:
        raise SystemExit("No feasible plan")
    if not args.map_topic:
        for name, path in paths.items():
            print(f"{name}: {path}")
        return
    from scripts.execute_concurrent_schedule import Preview, execute, run_live
    delay = None
    if args.delay:
        key, step, seconds = args.delay
        step, seconds = int(step), float(seconds)
        if (key not in paths or not 0 < step < len(paths[key]) or paths[key][step] == paths[key][step-1]
                or not math.isfinite(seconds) or seconds <= 0):
            parser.error("delay requires a moving agent at the selected step and a positive duration")
        delay = key, step, seconds
    guard = 2 * radius + 0.02
    execute(paths, Preview(paths), guard, delay)
    print(f"SWAP PREVIEW PASS: clearance guard {guard:.3f} m", flush=True)
    if args.execute:
        if not sim:
            input("Confirm the displayed routes and arena clearance with the demonstrator, "
                  "then press Enter to dispatch (Ctrl+C to exit): ")
        with args.trace.open("x", newline="", encoding="utf-8") as trace:
            run_live(paths, radius, guard, delay, csv.writer(trace), names=names,
                     use_sim_time=sim, tolerance=0.05)


def surveyed_plan(node, goals, args, tuning, radius):
    from exercises.supplied.costmap import plan_from_inputs

    survey, _, _ = read_inputs(node, {args.source: goals[args.source]})[args.source]
    input(f"Survey retained from {args.source}. "
          "Press Enter when all robots are localised and Nav2 is ready. ")
    inputs = read_inputs(node, goals)
    _, current, goal = inputs[args.source]
    inputs[args.source] = (survey, current, goal)
    return plan_from_inputs(
        inputs, source_robot=args.source, planning_factor=args.planning_factor,
        body_radius_m=tuning["body_radius_m"], body_clearance_m=tuning["body_clearance_m"],
        planner=plan_and_validate, radius=radius,
    )


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from exercises.supplied.planner_api import SearchLimitReached

    try:
        main()
    except (OSError, ValueError, NotImplementedError, SearchLimitReached) as error:
        raise SystemExit(str(error)) from error
