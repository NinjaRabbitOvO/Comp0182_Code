"""Execute a two-robot CBS schedule in Gazebo, sharing a step when its swept paths are clear."""

import argparse
import csv
import math
import os
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from exercises.supplied.paths import minimum_distance, position_at
from scripts.planning_case import load_case
from scripts.schedule_io import footprint_radius, read_schedule
from scripts.schedule_motion import move_order


# Reserve room for tracking error before admitting two independent actions.
PAIR_RESERVE = 0.14


def point_gap(point, start, end):
    return minimum_distance(point, point, start, end)


def swept_gap(a, b, c, d):
    """Minimum distance between closed segments, allowing arbitrary relative speeds."""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    if side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0:
        return 0.0
    return min(point_gap(a, c, d), point_gap(b, c, d),
               point_gap(c, a, b), point_gap(d, a, b))


def groups_for_step(actual, targets, movers, required):
    if len(movers) == 2:
        gap = swept_gap(actual["A"], targets["A"], actual["B"], targets["B"])
        if gap >= required + PAIR_RESERVE:
            return [("A", "B")]
    if not movers:
        return []
    return [(name,) for name in move_order(actual, targets, movers, required)]


def execute(paths, driver, required, delay=None, log=print):
    expected = {name: route[0] for name, route in paths.items()}
    actual = driver.settle(expected)
    for step in range(1, max(map(len, paths.values()))):
        targets = {name: position_at(route, step) for name, route in paths.items()}
        movers = [name for name in paths if expected[name] != targets[name]]
        for name in paths:
            if name not in movers:
                log(f"step {step}: {name} holds at {expected[name]}")
        groups = groups_for_step(actual, targets, movers, required)
        for group in groups:
            if delay and step == delay[1] and delay[0] in group:
                log(f"step {step}: delay {delay[0]} for {delay[2]:g} ROS s; hold at {expected}")
                driver.hold(step, delay[2], expected)
            actual = driver.settle(expected)
            ends = {name: targets[name] if name in group else actual[name] for name in paths}
            gap = swept_gap(actual["A"], ends["A"], actual["B"], ends["B"])
            limit = required + (PAIR_RESERVE if len(group) == 2 else 0)
            if gap < limit:
                raise RuntimeError(f"step {step}: measured segment gap {gap:.3f} < {limit:.3f} m")
            segments = {name: (actual[name], ends[name]) for name in group}
            held = {name: expected[name] for name in paths if name not in group}
            names = "+".join(group)
            log(f"step {step}: release {names}, swept gap {gap:.3f} m")
            driver.move(step, segments, held)
            expected.update({name: targets[name] for name in group})
            actual = driver.settle(expected)
            log(f"step {step}: {names} arrival confirmed")
        if not groups:
            actual = driver.settle(expected)


class Preview:
    def __init__(self, paths):
        self.points = {name: route[0] for name, route in paths.items()}

    def settle(self, expected):
        assert self.points == expected
        return self.points.copy()

    def hold(self, step, seconds, expected):
        self.settle(expected)

    def move(self, step, segments, held):
        self.points.update({name: end for name, (_, end) in segments.items()})


def run_live(paths, radius, guard, delay, trace, *, names=None, use_sim_time=True, tolerance=None):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import yaml
    from dispatch import NavigationSession

    class ConcurrentSession(NavigationSession):
        def __init__(self):
            super().__init__("lab8_concurrent_executor", paths, radius, names=names, use_sim_time=use_sim_time)
            tuning = Path(__file__).resolve().parents[1] / "config/nav_tuning.yaml"
            self.tolerance = (yaml.safe_load(tuning.read_text())["goal_position_tolerance_m"] + 0.015
                              if tolerance is None else tolerance)
            self.held = {}
            self.segments = {}
            self.step = self.moves = self.paired = 0
            self.mode = "start"
            self.minimum = math.inf
            self.clock_sample = (0, time.monotonic())
            self.last_row = None
            if trace:
                trace.writerow(("sim_ns" if use_sim_time else "ros_ns", "step", "mode", "active", "held", "gap_m",
                                "ax", "ay", "bx", "by", "a_odom_ns", "a_mps", "a_radps",
                                "b_odom_ns", "b_mps", "b_radps"))

        def stopped(self, name):
            _, speed, _, turn = self.odometry[name]
            return speed <= 0.015 and turn <= 0.05

        def check_motion(self):
            points = self.positions()
            now = self.get_clock().now().nanoseconds
            prev, changed = self.clock_sample
            wall = time.monotonic()
            if points is None or not self.fresh_odometry():
                raise RuntimeError("Lost map TF or odometry")
            if now < prev or (now == prev and wall - changed > 2):
                raise RuntimeError("ROS clock stopped or moved backwards")
            if now != prev:
                self.clock_sample = now, wall
            gap = math.dist(points["A"], points["B"])
            self.minimum = min(self.minimum, gap)
            state = (self.step, self.mode, "+".join(self.segments), "+".join(self.held))
            if trace and (self.last_row is None or state != self.last_row[1]
                          or now - self.last_row[0] >= 50_000_000):
                odom = [value for name in ("A", "B") for value in
                        (self.odometry[name][2], self.odometry[name][1], self.odometry[name][3])]
                trace.writerow((now, *state, gap, *points["A"], *points["B"], *odom))
                self.last_row = now, state
            if gap < guard:
                raise RuntimeError(f"Centre separation {gap:.4f} m below {guard:.4f} m")
            for name, target in self.held.items():
                error = math.dist(points[name], target)
                if not self.stopped(name) or error > self.tolerance:
                    _, speed, _, turn = self.odometry[name]
                    raise RuntimeError(f"{name} moved while holding: {speed=:.6f} m/s, "
                                       f"{turn=:.6f} rad/s, {error=:.6f} m")
            if len(self.segments) == 2:
                # Triangle inequality: whatever their progress, the centres are
                # at least the swept gap minus their combined tracking deviations apart.
                error = sum(point_gap(points[n], *segment) for n, segment in self.segments.items())
                if self.pair_gap - error < guard:
                    raise RuntimeError(f"Paired paths: {self.pair_gap:.4f} m swept gap minus "
                                       f"{error:.4f} m tracking error below {guard:.4f} m")
            return points

        def settle(self, expected):
            self.mode = "settle"
            stamp = self.get_clock().now().nanoseconds

            def arrived():
                points = self.check_motion()
                return all(self.odometry[n][2] > stamp and self.stopped(n)
                           and math.dist(points[n], p) <= self.tolerance for n, p in expected.items())

            self.wait(arrived, 8, "fresh stationary feedback at both targets")
            self.segments = {}
            self.held = expected.copy()
            return self.check_motion()

        def hold(self, step, seconds, expected):
            self.mode, self.step, self.held = "delay", step, expected.copy()
            end = self.get_clock().now().nanoseconds + round(seconds * 1e9)
            self.wait(lambda: self.get_clock().now().nanoseconds >= end,
                      seconds + 5, "injected delay", monitor=True, sim_time=True)

        def move(self, step, segments, held):
            self.mode, self.step = "move", step
            self.segments, self.held = segments, held
            if len(segments) == 2:
                self.pair_gap = swept_gap(*segments["A"], *segments["B"])
            self.phase(segments)
            self.moves += len(segments)
            self.paired += len(segments) == 2

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = ConcurrentSession()
    started = time.monotonic()
    try:
        node.preflight()
        execute(paths, node, guard, delay, node.get_logger().info)
        label = "GAZEBO" if use_sim_time else "ARENA"
        print(f"{label} PASS: both goals confirmed; {node.moves} moves; {node.paired} paired steps; "
              f"minimum observed separation {node.minimum:.3f} m; "
              f"wall time {time.monotonic() - started:.1f} s", flush=True)
    except (Exception, KeyboardInterrupt):
        cancelled = node.cancel_goals()
        stamp = node.get_clock().now().nanoseconds
        node.wait(lambda: node.fresh_odometry() and all(
            node.odometry[n][2] > stamp and node.stopped(n) for n in paths),
            5, "fresh stationary feedback after cancellation")
        if not cancelled:
            raise RuntimeError("Cancellation unconfirmed")
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--schedule", default="results/schedule.json")
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--trace", type=Path)
    parser.add_argument("--delay", nargs=3, metavar=("ROBOT", "STEP", "SIM_SECONDS"))
    args = parser.parse_args()
    case = load_case()
    cells = read_schedule(args.schedule, case)
    if set(cells) != {"A", "B"}:
        parser.error("this executor requires robots A and B")
    paths = {name: [case.grid.cell_to_map(cell) for cell in route] for name, route in cells.items()}
    delay = None
    if args.delay:
        name, raw_step, raw_seconds = args.delay
        try:
            step, seconds = int(raw_step), float(raw_seconds)
        except ValueError:
            parser.error("invalid delay step or duration")
        if (name not in paths or not 0 < step < len(paths[name])
                or paths[name][step] == paths[name][step - 1]
                or not math.isfinite(seconds) or seconds <= 0):
            parser.error("delay requires a scheduled movement and a positive duration")
        delay = name, step, seconds
    radius = footprint_radius()
    guard = 2 * radius + 0.02
    if args.preview:
        if args.trace:
            parser.error("--trace needs live feedback")
        execute(paths, Preview(paths), guard, delay)
        return
    domain = os.getenv("ROS_DOMAIN_ID", "")
    if (not domain.isascii() or not domain.isdecimal() or int(domain) > 232
            or os.getenv("USE_SIM_TIME") != "true" or os.getenv("ROS_LOCALHOST_ONLY") != "1"):
        parser.error("source the course simulation .env first")
    if args.trace:
        with args.trace.open("x", newline="", encoding="utf-8") as stream:
            run_live(paths, radius, guard, delay, csv.writer(stream))
    else:
        run_live(paths, radius, guard, delay, None)


if __name__ == "__main__":
    main()
