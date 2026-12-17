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


def run_live(paths, radius, required, delay, trace=None):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from dispatch import NavigationSession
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

        def stopped(self, name):
            _, speed, _, turn = self.odometry[name]
            return speed <= 0.015 and turn <= 0.05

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
                        f"turn={turn:.6f} rad/s (limit 0.05), error={error:.6f} m "
                        f"(limit {self.tolerance:.3f}), sim_ns={now}, odom_ns={odom_ns}"
                    )
            return points

        def settle(self, expected):
            # Require fresh odometry for both robots after the action result.
            stamp = self.get_clock().now().nanoseconds
            def arrived():
                points = self.check_motion()
                return all(self.odometry[name][2] > stamp and self.stopped(name)
                           and math.dist(points[name], goal) <= self.tolerance
                           for name, goal in expected.items())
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
            end = self.get_clock().now().nanoseconds + seconds * 1e9
            self.wait(lambda: self.get_clock().now().nanoseconds >= end,
                      seconds + 5, "injected delay", monitor=True, sim_time=True)

        def move(self, name, start, goal, expected):
            other = peer(name)
            self.held = {other: expected[other]}
            self.active = name
            try:
                self.phase({name: [start, goal]})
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
        execute(paths, node, required, delay, node.get_logger().info)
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
    parser.add_argument("--preview", action="store_true", help="run ideal straight moves offline")
    parser.add_argument("--trace", type=Path, help="write live hold-check samples to a new CSV")
    parser.add_argument("--delay", nargs=3, metavar=("ROBOT", "STEP", "SIM_SECONDS"),
                        help="hold before the named robot's 1-based move at this logical step")
    args = parser.parse_args()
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
              else nullcontext()) as trace:
            run_live(paths, radius, required, delay, trace)


if __name__ == "__main__":
    main()
