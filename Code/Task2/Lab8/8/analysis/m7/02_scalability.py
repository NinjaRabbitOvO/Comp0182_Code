
"""M7.2 - CBS scalability and workload analysis."""

from __future__ import annotations

import csv
import importlib
import itertools
import json
import math
import multiprocessing as mp
import statistics
import sys
import time
import traceback

from collections import Counter
from datetime import datetime
from pathlib import Path


# =====================================================
# 1. Environment and shared utilities
# =====================================================

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "results" / "m7"

OUTPUT.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

stress = importlib.import_module("01_stress_matrix")

from exercises.cbs import CBS
from exercises.space_time_astar import space_time_a_star
from exercises.supplied.grid import Grid
from exercises.supplied.planner_api import SearchLimitReached


# =====================================================
# 2. Experiment configuration
# =====================================================

WIDTH = 9
HEIGHT = 9

RESOLUTION = 0.5

MIN_SEPARATION = math.sqrt(0.18)

AGENT_COUNTS = tuple(range(2, 9))

REPEATS = 10
MAX_EXPANSIONS = 10000
HARD_TIMEOUT = 10.0

CSV_PATH = OUTPUT / "02_scalability_samples.csv"
JSON_PATH = OUTPUT / "02_scalability_results.json"

SUMMARY_CSV = OUTPUT / "02_scalability_summary.csv"
SUMMARY_JSON = OUTPUT / "02_scalability_summary.json"


STARTS = {
    "A": (0, 4),
    "B": (8, 4),
    "C": (4, 0),
    "D": (4, 8),
    "E": (0, 0),
    "F": (8, 8),
    "G": (8, 0),
    "H": (0, 8),
}

GOALS = {
    "A": (8, 4),
    "B": (0, 4),
    "C": (4, 8),
    "D": (4, 0),
    "E": (8, 8),
    "F": (0, 0),
    "G": (0, 8),
    "H": (8, 0),
}


# =====================================================
# 3. Non-invasive low-level instrumentation
# =====================================================

class AStarMonitor:

    def __init__(self):

        self.calls = 0
        self.failed_calls = 0
        self.total_ms = 0.0

    def __call__(self, **kwargs):

        self.calls += 1

        started = time.perf_counter()

        try:

            path = space_time_a_star(**kwargs)

            if not path:
                self.failed_calls += 1

            return path

        finally:

            self.total_ms += (
                time.perf_counter() - started
            ) * 1000.0


# =====================================================
# 4. Non-invasive high-level instrumentation
# =====================================================

class InstrumentedCBS(CBS):

    def __post_init__(self):

        super().__post_init__()

        self.root_calls = 0

        self.replan_calls = 0

        self.valid_children = 0
        self.infeasible_children = 0

        self.replan_total_ms = 0.0

    def root_node(self):

        self.root_calls += 1

        return super().root_node()

    def replan_child(self, parent, alternative):

        self.replan_calls += 1

        started = time.perf_counter()

        try:

            child = super().replan_child(
                parent,
                alternative,
            )

            if child is None:

                self.infeasible_children += 1

            else:

                self.valid_children += 1

            return child

        finally:

            self.replan_total_ms += (
                time.perf_counter() - started
            ) * 1000.0


# =====================================================
# 5. Scenario construction
# =====================================================

def build_scenario(num_agents):

    names = sorted(STARTS)[:num_agents]

    starts = {
        name: STARTS[name]
        for name in names
    }

    goals = {
        name: GOALS[name]
        for name in names
    }

    grid = Grid(
        width=WIDTH,
        height=HEIGHT,
        costs=tuple(
            0 for _ in range(WIDTH * HEIGHT)
        ),
        resolution=RESOLUTION,
        allow_diagonals=False,
    )

    return grid, starts, goals


def lower_bound_cost(starts, goals):

    return sum(
        abs(starts[name][0] - goals[name][0])
        + abs(starts[name][1] - goals[name][1])
        for name in starts
    )


# =====================================================
# 6. Worker process
# =====================================================

def worker(connection, num_agents):

    result = {}

    monitor = AStarMonitor()

    solver = None
    planning_ms = None

    worker_started = time.perf_counter()

    try:

        grid, starts, goals = build_scenario(
            num_agents
        )

        costmap = grid.as_costmap()

        lower_bound = lower_bound_cost(
            starts,
            goals,
        )

        result["soc_lower_bound"] = lower_bound

        solver = InstrumentedCBS(
            nav2_cost_map=costmap,
            starts=starts,
            goals=goals,
            low_level=monitor,
            max_expansions=MAX_EXPANSIONS,
            min_separation_m=MIN_SEPARATION,
        )

        plan_started = time.perf_counter()

        try:

            paths = solver.plan()

        finally:

            planning_ms = (
                time.perf_counter() - plan_started
            ) * 1000.0

        if paths is None:

            result["status"] = "NO_SOLUTION"

        else:

            metrics = stress.evaluate_paths(
                grid,
                paths,
                starts,
                goals,
                MIN_SEPARATION,
            )

            result.update(metrics)

            result["paths"] = paths

            result["soc_overhead_pct"] = (
                (metrics["soc"] - lower_bound)
                / lower_bound
                * 100.0
            )

            result["soc_per_robot"] = (
                metrics["soc"] / num_agents
            )

            result["status"] = (
                "SOLVED"
                if metrics["safe"]
                else "UNSAFE"
            )

            if metrics["soc"] < lower_bound:

                result["status"] = "ERROR"

                result["detail"] = (
                    "SOC below theoretical lower bound"
                )

    except SearchLimitReached as error:

        result["status"] = "SEARCH_LIMIT"
        result["detail"] = str(error)

    except Exception as error:

        result["status"] = "ERROR"
        result["detail"] = str(error)

        result["traceback"] = (
            traceback.format_exc()
        )

    finally:

        result["planning_ms"] = planning_ms

        result["astar_calls"] = monitor.calls

        result["astar_failed_calls"] = (
            monitor.failed_calls
        )

        result["astar_total_ms"] = (
            monitor.total_ms
        )

        result["astar_mean_ms"] = (
            monitor.total_ms / monitor.calls
            if monitor.calls > 0
            else None
        )

        result["astar_time_ratio_pct"] = (
            monitor.total_ms / planning_ms * 100.0
            if planning_ms is not None
            and planning_ms > 0
            else None
        )

        if solver is not None:

            result.update({
                "root_calls": solver.root_calls,
                "replan_calls": solver.replan_calls,
                "valid_children": solver.valid_children,
                "infeasible_children":
                    solver.infeasible_children,
                "replan_total_ms":
                    solver.replan_total_ms,
            })

        result["worker_ms"] = (
            time.perf_counter() - worker_started
        ) * 1000.0

        try:

            connection.send(result)

        finally:

            connection.close()


# =====================================================
# 7. Hard timeout controller
# =====================================================

def run_case(num_agents):

    context = mp.get_context("spawn")

    receiver, sender = context.Pipe(
        duplex=False
    )

    process = context.Process(
        target=worker,
        args=(sender, num_agents),
    )

    started = time.perf_counter()

    process.start()

    sender.close()

    try:

        if receiver.poll(HARD_TIMEOUT):

            try:

                result = receiver.recv()

            except EOFError:

                result = {
                    "status": "ERROR",
                    "detail":
                        "Worker exited without result",
                }

        else:

            result = {
                "status": "TIMEOUT",
                "detail":
                    f"Exceeded {HARD_TIMEOUT} s",
            }

    finally:

        receiver.close()

        process.join(timeout=0.2)

        if process.is_alive():

            process.terminate()

            process.join(timeout=1.0)

        if process.is_alive():

            process.kill()

            process.join()

    result["wall_ms"] = (
        time.perf_counter() - started
    ) * 1000.0

    return result


# =====================================================
# 8. Statistical utilities
# =====================================================

def percentile(values, p):

    if not values:
        return None

    values = sorted(values)

    index = (
        len(values) - 1
    ) * p / 100.0

    lower = math.floor(index)
    upper = math.ceil(index)

    if lower == upper:

        return values[lower]

    fraction = index - lower

    return (
        values[lower] * (1.0 - fraction)
        + values[upper] * fraction
    )


def statistics_for(values):

    values = [
        value for value in values
        if value is not None
    ]

    if not values:

        return {
            "samples": 0,
            "mean": None,
            "median": None,
            "std": None,
            "min": None,
            "max": None,
            "p95": None,
        }

    return {
        "samples": len(values),
        "mean": statistics.mean(values),
        "median": statistics.median(values),
        "std": (
            statistics.stdev(values)
            if len(values) > 1
            else None
        ),
        "min": min(values),
        "max": max(values),
        "p95": percentile(values, 95),
    }


def mean_metric(rows, key):

    values = [
        row[key]
        for row in rows
        if row.get(key) is not None
    ]

    return (
        statistics.mean(values)
        if values
        else None
    )


# =====================================================
# 9. Export utilities
# =====================================================

def write_json(path, data):

    temporary = path.with_suffix(".tmp")

    temporary.write_text(
        json.dumps(
            data,
            indent=2,
            allow_nan=False,
        ),
        encoding="utf-8",
    )

    temporary.replace(path)


def write_csv(path, rows):

    if not rows:
        return

    excluded = {
        "paths",
        "traceback",
    }

    fields = list(
        dict.fromkeys(
            key
            for row in rows
            for key in row
            if key not in excluded
        )
    )

    temporary = path.with_suffix(".tmp")

    with temporary.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=fields,
            extrasaction="ignore",
        )

        writer.writeheader()
        writer.writerows(rows)

    temporary.replace(path)


def save_samples(results):

    write_csv(CSV_PATH, results)
    write_json(JSON_PATH, results)


# =====================================================
# 10. Per-configuration summary
# =====================================================

def summarize(results):

    summaries = []

    for num_agents in AGENT_COUNTS:

        rows = [
            row for row in results
            if row["robots"] == num_agents
        ]

        if not rows:
            continue

        solved = [
            row for row in rows
            if row["status"] == "SOLVED"
        ]

        counts = Counter(
            row["status"]
            for row in rows
        )

        solved_times = statistics_for([
            row.get("planning_ms")
            for row in solved
        ])

        limited = [
            row for row in rows
            if row["status"] == "SEARCH_LIMIT"
        ]

        limited_times = statistics_for([
            row.get("planning_ms")
            for row in limited
        ])

        # Keep successful and unsuccessful
        # planning times separate.

        summary = {
            "robots": num_agents,

            "robot_pairs":
                num_agents * (num_agents - 1) // 2,

            "runs": len(rows),

            "solved": counts["SOLVED"],

            "search_limit": counts["SEARCH_LIMIT"],

            "timeout": counts["TIMEOUT"],

            "no_solution": counts["NO_SOLUTION"],

            "unsafe": counts["UNSAFE"],

            "errors": counts["ERROR"],

            "solved_rate_pct":
                100.0 * len(solved) / len(rows),

            "soc_lower_bound":
                lower_bound_cost(
                    *build_scenario(num_agents)[1:]
                ),

            "mean_soc":
                mean_metric(solved, "soc"),

            "mean_soc_overhead_pct":
                mean_metric(
                    solved,
                    "soc_overhead_pct",
                ),

            "mean_soc_per_robot":
                mean_metric(
                    solved,
                    "soc_per_robot",
                ),

            "mean_makespan":
                mean_metric(solved, "makespan"),

            "mean_waits":
                mean_metric(solved, "total_waits"),

            "mean_minimum_separation_m":
                mean_metric(
                    solved,
                    "minimum_separation_m",
                ),

            "mean_astar_calls_solved":
                mean_metric(solved, "astar_calls"),

            "mean_astar_calls_limited":
                mean_metric(limited, "astar_calls"),

            "mean_replan_calls_solved":
                mean_metric(solved, "replan_calls"),

            "mean_replan_calls_limited":
                mean_metric(limited, "replan_calls"),

            "mean_astar_time_ratio_pct":
                mean_metric(
                    solved,
                    "astar_time_ratio_pct",
                ),
        }

        for key, value in solved_times.items():

            summary[
                f"solved_runtime_{key}"
            ] = value

        for key, value in limited_times.items():

            summary[
                f"limited_runtime_{key}"
            ] = value

        # Repeated deterministic inputs should
        # normally reproduce the same schedule.

        unique_paths = {
            json.dumps(
                row["paths"],
                sort_keys=True,
            )
            for row in solved
        }

        summary["unique_solved_schedules"] = (
            len(unique_paths)
        )

        summaries.append(summary)

    return summaries


# =====================================================
# 11. Formatting
# =====================================================

def fmt(value, digits=3):

    if value is None:
        return "N/A"

    return f"{value:.{digits}f}"


# =====================================================
# 12. Main experiment
# =====================================================

def main():

    print("=" * 60)
    print("M7 CBS SCALABILITY ANALYSIS V1.0")
    print("=" * 60)

    print(f"Time: {datetime.now().isoformat()}")
    print(f"Root: {ROOT}")

    print("\n===== PROTECTED FILE CHECK =====")

    stress.verify_protected_files()

    print("\n===== EXPERIMENT CONFIGURATION =====")

    print(f"Grid: {WIDTH} x {HEIGHT}")
    print(f"Resolution: {RESOLUTION} m")

    print(
        f"Required separation: "
        f"{MIN_SEPARATION:.6f} m"
    )

    print(f"Agent counts: {AGENT_COUNTS}")
    print(f"Repeats: {REPEATS}")
    print(f"Search budget: {MAX_EXPANSIONS}")
    print(f"Hard timeout: {HARD_TIMEOUT} s")

    total_cases = (
        len(AGENT_COUNTS) * REPEATS
    )

    print(f"Total cases: {total_cases}")

    results = []

    experiment_started = time.perf_counter()

    # Interleave robot counts between repetitions
    # to reduce systematic timing-order effects.

    matrix = itertools.product(
        range(1, REPEATS + 1),
        AGENT_COUNTS,
    )

    print("\n===== SCALABILITY EXECUTION =====")

    for index, item in enumerate(matrix, 1):

        repeat, num_agents = item

        result = {
            "test_id": f"T{index:03d}",
            "robots": num_agents,
            "repeat": repeat,

            "robot_pairs":
                num_agents * (num_agents - 1) // 2,

            "required_separation_m":
                MIN_SEPARATION,

            "max_expansions":
                MAX_EXPANSIONS,
        }

        result.update(
            run_case(num_agents)
        )

        results.append(result)

        save_samples(results)

        print(
            f"[{index:02d}/{total_cases}] "
            f"N={num_agents} | "
            f"Run={repeat:02d} | "
            f"{result['status']:12s} | "
            f"Time={fmt(result.get('planning_ms'))} ms | "
            f"A*={result.get('astar_calls', 'N/A')} | "
            f"Replan={result.get('replan_calls', 'N/A')} | "
            f"SOC={result.get('soc', 'N/A')}",
            flush=True,
        )

    # =================================================
    # 13. Statistical summary
    # =================================================

    summaries = summarize(results)

    print("\n===== SCALABILITY SUMMARY =====")

    for row in summaries:

        print(
            f"\n--- {row['robots']} Robots ---"
        )

        print(
            f"Solved: "
            f"{row['solved']}/{row['runs']}"
        )

        print(
            f"Solved rate: "
            f"{row['solved_rate_pct']:.2f}%"
        )

        print(
            f"Search limit: "
            f"{row['search_limit']}"
        )

        print(
            f"Timeout: {row['timeout']}"
        )

        print(
            f"Mean runtime (solved): "
            f"{fmt(row['solved_runtime_mean'])} ms"
        )

        print(
            f"Median runtime (solved): "
            f"{fmt(row['solved_runtime_median'])} ms"
        )

        print(
            f"P95 runtime (solved): "
            f"{fmt(row['solved_runtime_p95'])} ms"
        )

        print(
            f"Mean runtime (limited): "
            f"{fmt(row['limited_runtime_mean'])} ms"
        )

        print(
            f"Mean A* calls (solved): "
            f"{fmt(row['mean_astar_calls_solved'], 1)}"
        )

        print(
            f"Mean A* calls (limited): "
            f"{fmt(row['mean_astar_calls_limited'], 1)}"
        )

        print(
            f"Mean replan calls (solved): "
            f"{fmt(row['mean_replan_calls_solved'], 1)}"
        )

        print(
            f"Mean SOC: "
            f"{fmt(row['mean_soc'])}"
        )

        print(
            f"SOC overhead: "
            f"{fmt(row['mean_soc_overhead_pct'])}%"
        )

        print(
            f"Mean makespan: "
            f"{fmt(row['mean_makespan'])}"
        )

        print(
            f"Minimum separation (mean): "
            f"{fmt(row['mean_minimum_separation_m'])} m"
        )

        print(
            f"A* time ratio: "
            f"{fmt(row['mean_astar_time_ratio_pct'])}%"
        )

        print(
            f"Unique solved schedules: "
            f"{row['unique_solved_schedules']}"
        )

    # =================================================
    # 14. Final verification
    # =================================================

    print("\n===== FINAL INTEGRITY CHECK =====")

    stress.verify_protected_files()

    counts = Counter(
        row["status"]
        for row in results
    )

    errors = counts["ERROR"]
    unsafe = counts["UNSAFE"]

    unexpected_no_solution = (
        counts["NO_SOLUTION"]
    )

    elapsed = (
        time.perf_counter()
        - experiment_started
    )

    baseline_rows = [
        row for row in results
        if row["robots"] == 2
    ]

    baseline_pass = (
        len(baseline_rows) == REPEATS
        and all(
            row["status"] == "SOLVED"
            for row in baseline_rows
        )
    )

    passed = (
        len(results) == total_cases
        and errors == 0
        and unsafe == 0
        and unexpected_no_solution == 0
        and baseline_pass
    )

    final = {
        "version": "1.0",

        "timestamp":
            datetime.now().isoformat(),

        "configuration": {
            "width": WIDTH,
            "height": HEIGHT,
            "resolution_m": RESOLUTION,
            "required_separation_m":
                MIN_SEPARATION,
            "agent_counts": AGENT_COUNTS,
            "repeats": REPEATS,
            "max_expansions": MAX_EXPANSIONS,
            "hard_timeout_s": HARD_TIMEOUT,
        },

        "completed_cases": len(results),
        "total_cases": total_cases,

        "status_counts": dict(counts),

        "baseline_pass": baseline_pass,

        "elapsed_s": elapsed,

        "groups": summaries,

        "status": (
            "PASS"
            if passed
            else "REVIEW_REQUIRED"
        ),
    }

    write_csv(SUMMARY_CSV, summaries)
    write_json(SUMMARY_JSON, final)

    print("\n===== FINAL RESULT =====")

    print(
        f"Completed: "
        f"{len(results)}/{total_cases}"
    )

    for status in (
        "SOLVED",
        "SEARCH_LIMIT",
        "TIMEOUT",
        "NO_SOLUTION",
        "UNSAFE",
        "ERROR",
    ):

        print(
            f"{status:16s}: {counts[status]}"
        )

    print(
        f"Two-robot baseline: "
        f"{'PASS' if baseline_pass else 'FAIL'}"
    )

    print(f"Elapsed: {elapsed:.3f} s")

    print(f"Samples CSV: {CSV_PATH}")
    print(f"Results JSON: {JSON_PATH}")
    print(f"Summary CSV: {SUMMARY_CSV}")
    print(f"Summary JSON: {SUMMARY_JSON}")

    print(
        "\nM7 SCALABILITY ANALYSIS: "
        + final["status"]
    )

    return 0 if passed else 1


if __name__ == "__main__":

    mp.freeze_support()

    sys.exit(main())
