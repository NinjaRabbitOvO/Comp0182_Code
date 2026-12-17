"""Execute the verified A/B schedule in Gazebo, or preview the serial moves offline."""

import argparse
import csv
from contextlib import nullcontext
import math
import os
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scripts.planning_case import load_case
from scripts.schedule_io import footprint_radius, read_schedule
from scripts.schedule_motion import Preview, execute, peer


def run_live(paths, radius, required, delay, trace=None, *, field=None, trajectory=None):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from dispatch import NavigationSession
    from nav_msgs.msg import Path as NavPath
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from sim_inputs import NAMES
    import yaml

    class GazeboDriver(NavigationSession):
        def __init__(self):
            super().__init__("lab8_schedule_executor", paths, radius)
            self.minimum = math.inf
            self.held = {}
            self.moves = 0
            self.clock_sample = (0, time.monotonic())
            self.active = ""
            self.trace = csv.writer(trace) if trace is not None else None
            if self.trace:
                self.trace.writerow(("wall_ns", "sim_ns", "completed_moves", "active", "held",
                                     "target_x", "target_y", "x", "y", "error_m", "odom_ns",
                                     "speed_mps", "turn_radps", "separation_m", "violation"))
            tuning = Path(__file__).resolve().parents[1] / "config/nav_tuning.yaml"
            self.tolerance = yaml.safe_load(tuning.read_text())["goal_position_tolerance_m"] + 0.015
            self.stop_turn = 0.05
            self.settle_ns = 0
            if field:
                limits = yaml.safe_load(tuning.with_name("field_serial.yaml").read_text())
                self.tolerance = limits["stopped_arrival_tolerance_m"]
                self.stop_turn = limits["stopped_turn_radps"]
                self.settle_ns = round(limits["settle_duration_s"] * 1e9)
                if not 0 < limits["nav_goal_tolerance_m"] <= self.tolerance:
                    raise ValueError("Field Nav2 goal tolerance must be within the stopped-arrival radius")
                self.last_sample = -1
                self.samples = csv.writer(trajectory)
                self.samples.writerow(("sim_s", "releases_done", "active", "ax", "ay", "bx", "by",
                                       "gap_m", "wall_a_m", "wall_b_m"))
                qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self.path_topics = {k: self.create_publisher(NavPath, f"/{n}/task1_path", qos)
                                    for k, n in NAMES.items()}

        def stopped(self, name):
            _, speed, _, turn = self.odometry[name]
            return speed <= 0.015 and turn <= self.stop_turn

        def check_motion(self):
            points = self.positions()
            if points is None or not self.fresh_odometry():
                raise RuntimeError("Lost map TF or odometry")
            now = self.get_clock().now().nanoseconds
            prev, changed = self.clock_sample
            wall = time.monotonic()
            if now < prev or (now == prev and wall - changed > 2):
                raise RuntimeError("Simulation clock stopped or moved backwards")
            if now != prev:
                self.clock_sample = (now, wall)
            gap = math.dist(points["A"], points["B"])
            self.minimum = min(self.minimum, gap)
            if field:
                from scripts.field_swap_plan import wall_distance
                walls = [wall_distance(p, p, field["walls"]) for p in (points["A"], points["B"])]
                if now - self.last_sample >= 40_000_000:
                    self.samples.writerow((now/1e9, self.moves, self.active, *points["A"],
                                           *points["B"], gap, *walls))
                    self.last_sample = now
                if min(walls) < radius + (0.005 if "gate" in field else 0.0):
                    if "gate" not in field:
                        raise RuntimeError(f"Map TF centre/wall clearance {min(walls):.4f} m below {radius:.4f} m")
                    from scripts.field_swap_plan import square_wall_gap
                    for k,p in points.items():
                        gap_to_wall = square_wall_gap(p, self.map_yaws[k], radius, field["walls"])
                        if not math.isfinite(gap_to_wall) or gap_to_wall < 0.005:
                            raise RuntimeError(f"{k} oriented footprint/wall gap {gap_to_wall:.4f} m below 0.005 m")
            if gap < required:
                raise RuntimeError(f"Centre separation {gap:.3f} m below guard {required:.3f} m")
            for name, target in self.held.items():
                error = math.dist(points[name], target)
                _, speed, odom_ns, turn = self.odometry[name]
                violation = not self.stopped(name) or error > self.tolerance
                if self.trace:
                    self.trace.writerow((time.time_ns(), now, self.moves, self.active, name,
                                         *target, *points[name], error, odom_ns, speed, turn,
                                         gap, int(violation)))
                if violation:
                    raise RuntimeError(
                        f"{name} moved while holding: speed={speed:.6f} m/s (limit 0.015), "
                        f"turn={turn:.6f} rad/s (limit {self.stop_turn}), error={error:.6f} m "
                        f"(limit {self.tolerance:.3f}), sim_ns={now}, odom_ns={odom_ns}"
                    )
            return points

        def settle(self, expected):
            # Require fresh odometry for both robots after the action result.
            stamp = self.get_clock().now().nanoseconds
            first_still = {}
            def arrived():
                points = self.check_motion()
                ready = True
                for name, goal in expected.items():
                    sample = self.odometry[name][2]
                    if (sample <= stamp or not self.stopped(name)
                            or math.dist(points[name], goal) > self.tolerance):
                        first_still.pop(name, None)
                        ready = False
                    elif sample - first_still.setdefault(name, sample) < self.settle_ns:
                        ready = False
                return ready
            try:
                self.wait(arrived, 8, "fresh stopped feedback at both targets", monitor=True)
            except RuntimeError:
                points = self.positions()
                for name, target in expected.items():
                    self.get_logger().error(
                        f"{name} target={target}, TF={points and points[name]}, "
                        f"odometry (received, speed, stamp, turn)={self.odometry.get(name)}"
                    )
                raise
            self.held = expected.copy()
            return self.check_motion()

        def hold(self, seconds, expected):
            self.held = expected.copy()
            begin = self.get_clock().now().nanoseconds
            self.get_logger().info(f"Delay begin sim_ns={begin}")
            end = begin + seconds * 1e9
            self.wait(lambda: self.get_clock().now().nanoseconds >= end,
                      seconds + 5, "injected delay", monitor=True, sim_time=True)
            self.get_logger().info(f"Delay end sim_ns={self.get_clock().now().nanoseconds}")

        def move(self, name, start, goal, expected):
            other = peer(name)
            self.held = {other: expected[other]}
            self.active = name
            try:
                checker = "field_final_goal_checker" if field and goal == paths[name][-1] else "goal_checker"
                self.phase({name: [start, goal]}, goal_checker=checker)
            finally:
                self.active = ""
            self.moves += 1

        def confirm_stop(self):
            stamp = self.get_clock().now().nanoseconds
            self.wait(lambda: self.fresh_odometry() and all(
                self.odometry[name][2] > stamp and self.stopped(name) for name in paths
            ), 5, "fresh stationary odometry after cancellation")

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = GazeboDriver()
    started = time.monotonic()
    try:
        node.preflight()
        if field:
            node.check_endpoints("start", node.tolerance)
            for name, topic in node.path_topics.items():
                topic.publish(node.path(paths[name]))
        def log_release(message):
            if field:
                message += f" sim_ns={node.get_clock().now().nanoseconds}"
            node.get_logger().info(message)
        execute(paths, node, required, delay, log_release)
        print(f"GAZEBO PASS: both goals confirmed; {node.moves} moves; "
              f"minimum observed separation {node.minimum:.3f} m; "
              f"wall time {time.monotonic() - started:.1f} s", flush=True)
    except (Exception, KeyboardInterrupt):
        cancelled = node.cancel_goals()
        node.confirm_stop()
        if not cancelled:
            raise RuntimeError("Cancellation unconfirmed; stop this navigation session")
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--schedule", default="results/schedule.json")
    parser.add_argument("--field-snapshot", type=Path, help="use an observed field swap in map metres")
    parser.add_argument("--field-plan", type=Path, help="execute the saved, validated CBS field plan")
    parser.add_argument("--passage", action="store_true", help="serialize and check complete straight CBS sections")
    parser.add_argument("--goals-from", type=Path, help="retain the swapped destinations of the original field snapshot")
    parser.add_argument("--tracking-margin", type=float, default=0., help="additional CBS spacing in metres")
    parser.add_argument("--trajectory", type=Path, help="new dual-pose CSV for the field run")
    parser.add_argument("--resume-after", type=int, metavar="RELEASE")
    parser.add_argument("--stopped-snapshot", type=Path, help="fresh stopped feedback for a field resumption")
    parser.add_argument("--preview", action="store_true", help="run ideal straight moves offline")
    parser.add_argument("--trace", type=Path, help="write live hold-check samples to a new CSV")
    parser.add_argument("--delay", nargs=3, metavar=("ROBOT", "STEP", "SIM_SECONDS"),
                        help="hold before the named robot's 1-based move at this logical step")
    args = parser.parse_args()
    if args.field_plan and not args.field_snapshot:
        parser.error("--field-plan needs its --field-snapshot")
    field = None
    if args.field_snapshot:
        import json
        from scripts.field_swap_plan import plan_files, wall_distance
        from scripts.schedule_motion import clearance
        field = plan_files(args.field_snapshot, args.goals_from, args.tracking_margin, args.passage)
        if args.field_plan:
            saved = json.loads(args.field_plan.read_text(encoding="utf-8"))
            if saved != json.loads(json.dumps(field)):
                parser.error("Saved field plan does not match the CBS plan for this snapshot and margin")
            field = saved
        if not args.preview and not args.trajectory:
            parser.error("--field-snapshot requires --trajectory for live runs")
        paths = {k: [p] for k, p in field["starts"].items()}
        releases = field["releases"]
        if args.resume_after is not None or args.stopped_snapshot:
            if not (args.stopped_snapshot and args.resume_after is not None
                    and 0 <= args.resume_after < len(releases)):
                parser.error("Resumption needs a stopped snapshot and a valid completed release count")
            stopped = json.loads(args.stopped_snapshot.read_text())
            original = json.loads(args.field_snapshot.read_text())
            if stopped["frame"] != original["frame"] or stopped["map"] != original["map"]:
                parser.error("Stopped snapshot and original plan must share the same map")
            expected = field["starts"].copy()
            for release in releases[:args.resume_after]:
                expected[release["move"]] = release["end"]
            for k in paths:
                start = tuple(stopped["robots"][k]["map_tf"][:2])
                if math.dist(start, expected[k]) > 0.03:
                    parser.error(f"{k} outside the checkpoint's 0.03 m recovery range")
                paths[k] = [start]
            releases = releases[args.resume_after:]
        for release in releases:
            k, other, goal = release["move"], release["hold"], release["end"]
            if (clearance(paths[k][-1], goal, paths[other][-1]) < field["guard_m"]
                    or wall_distance(paths[k][-1], goal, field["walls"]) < field["radius_m"]):
                parser.error(f"Unsafe observed approach to release {release['index']}")
            for k, route in paths.items():
                route.append(release["end"] if k == release["move"] else route[-1])
    else:
        case = load_case()
        cells = read_schedule(args.schedule, case)
        paths = {name: [case.grid.cell_to_map(cell) for cell in route] for name, route in cells.items()}
    delay = None
    if args.delay:
        name, raw_step, raw_seconds = args.delay
        step, seconds = int(raw_step), float(raw_seconds)
        if (name not in paths or not 0 < step < len(paths[name])
                or paths[name][step] == paths[name][step-1]
                or not math.isfinite(seconds) or seconds <= 0):
            parser.error("--delay needs a scheduled movement and a positive finite duration")
        delay = (name, step, seconds)
    radius = footprint_radius()
    required = 2 * radius + 0.02  # Dispatch and stop before the planned footprint limit.
    if args.preview:
        if args.trace:
            parser.error("--trace requires live feedback")
        driver = Preview({name: path[0] for name, path in paths.items()})
        execute(paths, driver, required, delay)
        print(f"PREVIEW PASS: {driver.moves} moves; minimum geometric separation "
              f"{driver.minimum:.3f} m; injected delay {driver.delay_seconds:g} s")
    else:
        domain = os.environ.get("ROS_DOMAIN_ID", "")
        if (not domain.isascii() or not domain.isdecimal() or int(domain) > 232
                or os.environ.get("USE_SIM_TIME") != "true"
                or os.environ.get("ROS_LOCALHOST_ONLY") != "1"):
            parser.error("source the course simulation .env first")
        with (args.trace.open("x", newline="", encoding="utf-8") if args.trace
              else nullcontext()) as trace, (args.trajectory.open("x", newline="", buffering=1)
              if args.trajectory else nullcontext()) as trajectory:
            run_live(paths, radius, required, delay, trace, field=field, trajectory=trajectory)


if __name__ == "__main__":
    main()
