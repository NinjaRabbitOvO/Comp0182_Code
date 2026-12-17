
"""M7.3 - Safety clearance sensitivity analysis."""

from __future__ import annotations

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
# 1. Environment and shared modules
# =====================================================

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "results" / "m7"

OUTPUT.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

stress = importlib.import_module("01_stress_matrix")
scale = importlib.import_module("02_scalability")

from exercises.supplied.grid import checked_grid
from exercises.supplied.planner_api import SearchLimitReached
from scripts.planning_case import load_case


# =====================================================
# 2. Experiment configuration
# =====================================================

RESOLUTION = 0.5
OFFICIAL_CLEARANCE = math.sqrt(0.18)

EPSILON = 0.001

REPEATS = 3
MAX_EXPANSIONS = 10000
HARD_TIMEOUT = 10.0

THRESHOLD_1 = RESOLUTION / math.sqrt(2)
THRESHOLD_2 = RESOLUTION
THRESHOLD_3 = RESOLUTION * math.sqrt(2)

CLEARANCES = (
    0.0,
    0.1,
    0.2,
    0.3,

    THRESHOLD_1 - EPSILON,
    THRESHOLD_1,
    THRESHOLD_1 + EPSILON,

    OFFICIAL_CLEARANCE,
    0.45,

    THRESHOLD_2 - EPSILON,
    THRESHOLD_2,
    THRESHOLD_2 + EPSILON,

    0.55,
    0.6,

    THRESHOLD_3 - EPSILON,
    THRESHOLD_3,
    THRESHOLD_3 + EPSILON,

    0.75,
    0.8,
    1.0,
)

SCENARIOS = {
    "C01": {
        "name": "Official Arena",
        "robots": 2,
    },

    "C02": {
        "name": "Open Swap",
        "robots": 2,
    },

    "C03": {
        "name": "Open Crossing",
        "robots": 3,
    },

    "C04": {
        "name": "Four-way Crossing",
        "robots": 4,
    },
}

CSV_PATH = OUTPUT / "03_clearance_samples.csv"
JSON_PATH = OUTPUT / "03_clearance_results.json"

SUMMARY_CSV = OUTPUT / "03_clearance_summary.csv"
SUMMARY_JSON = OUTPUT / "03_clearance_summary.json"

BOUNDARY_CSV = OUTPUT / "03_clearance_boundaries.csv"


# =====================================================
# 3. Scenario construction
# =====================================================

def build_scenario(scenario_id):

    if scenario_id == "C01":

        case = load_case()

        costmap = case.costmap()

        grid = checked_grid(costmap)

        starts = {
            name: robot.start
            for name, robot in case.robots.items()
        }

        goals = {
            name: robot.goal
            for name, robot in case.robots.items()
        }

        return grid, costmap, starts, goals

    num_agents = SCENARIOS[scenario_id]["robots"]

    grid, starts, goals = scale.build_scenario(
        num_agents
    )

    return (
        grid,
        grid.as_costmap(),
        starts,
        goals,
    )


# =====================================================
# 4. Endpoint geometry
# =====================================================

def minimum_pair_distance(points, resolution):

    distances = []

    for a, b in itertools.combinations(
        points.values(), 2
    ):

        distance = math.hypot(
            a[0] - b[0],
            a[1] - b[1],
        ) * resolution

        distances.append(distance)

    return min(distances) if distances else None


def endpoint_check(grid, starts, goals, clearance):

    start_distance = minimum_pair_distance(
        starts,
        grid.resolution,
    )

    goal_distance = minimum_pair_distance(
        goals,
        grid.resolution,
    )

    distances = [
        d for d in (
            start_distance,
            goal_distance,
        )
        if d is not None
    ]

    endpoint_minimum = min(distances)

    feasible = (
        endpoint_minimum > 0.0
        and endpoint_minimum >= clearance - 1e-10
    )

    return {
        "start_minimum_separation_m":
            start_distance,

        "goal_minimum_separation_m":
            goal_distance,

        "endpoint_minimum_separation_m":
            endpoint_minimum,

        "endpoint_feasible":
            feasible,
    }


# =====================================================
# 5. Independent shortest-path cost lower bound
# =====================================================

def calculate_lower_bound(costmap, starts, goals):

    total = 0

    for name in sorted(starts):

        path = scale.space_time_a_star(
            nav2_cost_map=costmap,
            start_point=starts[name],
            goal_point=goals[name],
        )

        if not path:
            return None

        total += len(path) - 1

    return total


# =====================================================
# 6. Worker process
# =====================================================

def worker(connection, scenario_id, clearance):

    result = {}

    monitor = scale.AStarMonitor()

    solver = None
    planning_ms = None

    worker_started = time.perf_counter()

    try:

        grid, costmap, starts, goals = (
            build_scenario(scenario_id)
        )

        result.update(
            endpoint_check(
                grid,
                starts,
                goals,
                clearance,
            )
        )

        lower_bound = calculate_lower_bound(
            costmap,
            starts,
            goals,
        )

        result["soc_lower_bound"] = lower_bound

        # Impossible endpoints can be identified
        # without consuming a CBS search budget.

        if not result["endpoint_feasible"]:

            result["status"] = "ENDPOINT_INFEASIBLE"

            result["detail"] = (
                "Initial or final positions violate "
                "the requested clearance"
            )

            return

        if lower_bound is None:

            result["status"] = "NO_SOLUTION"

            result["detail"] = (
                "Independent path does not exist"
            )

            return

        solver = scale.InstrumentedCBS(
            nav2_cost_map=costmap,
            starts=starts,
            goals=goals,
            low_level=monitor,
            max_expansions=MAX_EXPANSIONS,
            min_separation_m=clearance,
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

            return

        metrics = stress.evaluate_paths(
            grid,
            paths,
            starts,
            goals,
            clearance,
        )

        result.update(metrics)

        result["paths"] = paths

        result["soc_overhead_pct"] = (
            (metrics["soc"] - lower_bound)
            / lower_bound
            * 100.0
            if lower_bound > 0
            else None
        )

        result["status"] = (
            "SOLVED"
            if metrics["safe"]
            else "UNSAFE"
        )

        if metrics["soc"] < lower_bound:

            result["status"] = "ERROR"

            result["detail"] = (
                "SOC below independent lower bound"
            )

        if metrics["minimum_separation_m"] < (
            clearance - 1e-10
        ):

            result["status"] = "UNSAFE"

            result["detail"] = (
                "Returned schedule violates clearance"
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

        result["astar_time_ratio_pct"] = (
            monitor.total_ms / planning_ms * 100.0
            if planning_ms is not None
            and planning_ms > 0
            else None
        )

        if solver is not None:

            result.update({
                "root_calls": solver.root_calls,

                "replan_calls":
                    solver.replan_calls,

                "valid_children":
                    solver.valid_children,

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

def run_case(scenario_id, clearance):

    context = mp.get_context("spawn")

    receiver, sender = context.Pipe(
        duplex=False
    )

    process = context.Process(
        target=worker,
        args=(
            sender,
            scenario_id,
            clearance,
        ),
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
# 8. Summary statistics
# =====================================================

def summarize(results):

    summaries = []

    for scenario_id in SCENARIOS:

        for clearance in CLEARANCES:

            rows = [
                row for row in results

                if row["scenario"] == scenario_id

                and row["required_separation_m"]
                    == clearance
            ]

            if not rows:
                continue

            solved = [
                row for row in rows
                if row["status"] == "SOLVED"
            ]

            limited = [
                row for row in rows
                if row["status"] == "SEARCH_LIMIT"
            ]

            counts = Counter(
                row["status"]
                for row in rows
            )

            runtime = scale.statistics_for([
                row.get("planning_ms")
                for row in solved
            ])

            limited_runtime = (
                scale.statistics_for([
                    row.get("planning_ms")
                    for row in limited
                ])
            )

            unique_paths = {
                json.dumps(
                    row["paths"],
                    sort_keys=True,
                )
                for row in solved
            }

            summary = {
                "scenario": scenario_id,

                "scenario_name":
                    SCENARIOS[scenario_id]["name"],

                "robots":
                    SCENARIOS[scenario_id]["robots"],

                "required_separation_m":
                    clearance,

                "clearance_resolution_ratio":
                    clearance / RESOLUTION,

                "runs": len(rows),

                "solved": counts["SOLVED"],

                "search_limit":
                    counts["SEARCH_LIMIT"],

                "timeout": counts["TIMEOUT"],

                "no_solution":
                    counts["NO_SOLUTION"],

                "endpoint_infeasible":
                    counts["ENDPOINT_INFEASIBLE"],

                "unsafe": counts["UNSAFE"],

                "errors": counts["ERROR"],

                "solved_rate_pct":
                    100.0 * len(solved) / len(rows),

                "mean_soc":
                    scale.mean_metric(solved, "soc"),

                "mean_soc_overhead_pct":
                    scale.mean_metric(
                        solved,
                        "soc_overhead_pct",
                    ),

                "mean_makespan":
                    scale.mean_metric(
                        solved,
                        "makespan",
                    ),

                "mean_total_moves":
                    scale.mean_metric(
                        solved,
                        "total_moves",
                    ),

                "mean_total_waits":
                    scale.mean_metric(
                        solved,
                        "total_waits",
                    ),

                "mean_distance_m":
                    scale.mean_metric(
                        solved,
                        "total_distance_m",
                    ),

                "mean_minimum_separation_m":
                    scale.mean_metric(
                        solved,
                        "minimum_separation_m",
                    ),

                "mean_safety_margin_m":
                    scale.mean_metric(
                        solved,
                        "safety_margin_m",
                    ),

                "mean_astar_calls_solved":
                    scale.mean_metric(
                        solved,
                        "astar_calls",
                    ),

                "mean_astar_calls_limited":
                    scale.mean_metric(
                        limited,
                        "astar_calls",
                    ),

                "mean_replan_calls_solved":
                    scale.mean_metric(
                        solved,
                        "replan_calls",
                    ),

                "mean_replan_calls_limited":
                    scale.mean_metric(
                        limited,
                        "replan_calls",
                    ),

                "mean_astar_time_ratio_pct":
                    scale.mean_metric(
                        solved,
                        "astar_time_ratio_pct",
                    ),

                "unique_solved_schedules":
                    len(unique_paths),
            }

            for key, value in runtime.items():

                summary[
                    f"solved_runtime_{key}"
                ] = value

            for key, value in limited_runtime.items():

                summary[
                    f"limited_runtime_{key}"
                ] = value

            summaries.append(summary)

    return summaries


# =====================================================
# 9. Geometric threshold analysis
# =====================================================

def safe_ratio(after, before):

    if (
        after is None
        or before is None
        or before == 0
    ):
        return None

    return after / before


def analyze_boundaries(summaries):

    thresholds = {
        "G01": THRESHOLD_1,
        "G02": THRESHOLD_2,
        "G03": THRESHOLD_3,
    }

    lookup = {
        (
            row["scenario"],
            row["required_separation_m"],
        ): row

        for row in summaries
    }

    boundaries = []

    for scenario_id in SCENARIOS:

        for threshold_id, threshold in (
            thresholds.items()
        ):

            below = lookup.get((
                scenario_id,
                threshold - EPSILON,
            ))

            exact = lookup.get((
                scenario_id,
                threshold,
            ))

            above = lookup.get((
                scenario_id,
                threshold + EPSILON,
            ))

            if not all((below, exact, above)):
                continue

            row = {
                "scenario": scenario_id,

                "threshold_id": threshold_id,

                "threshold_m": threshold,

                "below_m":
                    threshold - EPSILON,

                "exact_m":
                    threshold,

                "above_m":
                    threshold + EPSILON,

                "below_solved_rate_pct":
                    below["solved_rate_pct"],

                "exact_solved_rate_pct":
                    exact["solved_rate_pct"],

                "above_solved_rate_pct":
                    above["solved_rate_pct"],

                "below_mean_runtime_ms":
                    below["solved_runtime_mean"],

                "exact_mean_runtime_ms":
                    exact["solved_runtime_mean"],

                "above_mean_runtime_ms":
                    above["solved_runtime_mean"],

                "runtime_ratio_above_below":
                    safe_ratio(
                        above["solved_runtime_mean"],
                        below["solved_runtime_mean"],
                    ),

                "astar_ratio_above_below":
                    safe_ratio(
                        above["mean_astar_calls_solved"],
                        below["mean_astar_calls_solved"],
                    ),

                "below_soc":
                    below["mean_soc"],

                "exact_soc":
                    exact["mean_soc"],

                "above_soc":
                    above["mean_soc"],

                "below_search_limit":
                    below["search_limit"],

                "above_search_limit":
                    above["search_limit"],

                "below_timeout":
                    below["timeout"],

                "above_timeout":
                    above["timeout"],
            }

            boundaries.append(row)

    return boundaries


# =====================================================
# 10. Cross-parameter consistency audit
# =====================================================

def audit_consistency(summaries):

    violations = []

    for scenario_id in SCENARIOS:

        rows = sorted(
            [
                row for row in summaries
                if row["scenario"] == scenario_id
            ],
            key=lambda row:
                row["required_separation_m"],
        )

        # A stronger clearance cannot reduce the
        # true optimal SOC for the same problem.
        #
        # This audit compares fully solved groups.
        # Unresolved groups are not assigned a cost.

        previous = None

        for row in rows:

            if row["solved"] != row["runs"]:
                continue

            if row["mean_soc"] is None:
                continue

            if previous is not None:

                if row["mean_soc"] < (
                    previous["mean_soc"] - 1e-9
                ):

                    violations.append({
                        "scenario": scenario_id,

                        "previous_clearance_m":
                            previous[
                                "required_separation_m"
                            ],

                        "current_clearance_m":
                            row[
                                "required_separation_m"
                            ],

                        "previous_soc":
                            previous["mean_soc"],

                        "current_soc":
                            row["mean_soc"],
                    })

            previous = row

    return violations


# =====================================================
# 11. Main experiment
# =====================================================

def main():

    print("=" * 60)
    print("M7 SAFETY CLEARANCE SWEEP V1.0")
    print("=" * 60)

    print(f"Time: {datetime.now().isoformat()}")
    print(f"Root: {ROOT}")

    print("\n===== PROTECTED FILE CHECK =====")

    stress.verify_protected_files()

    total_cases = (
        len(SCENARIOS)
        * len(CLEARANCES)
        * REPEATS
    )

    print("\n===== EXPERIMENT CONFIGURATION =====")

    print(f"Scenarios: {len(SCENARIOS)}")
    print(f"Clearances: {len(CLEARANCES)}")
    print(f"Repeats: {REPEATS}")
    print(f"Total cases: {total_cases}")
    print(f"Search budget: {MAX_EXPANSIONS}")
    print(f"Hard timeout: {HARD_TIMEOUT} s")

    print("\n===== CLEARANCE PARAMETERS =====")

    for index, clearance in enumerate(
        CLEARANCES, 1
    ):

        print(
            f"D{index:02d}: "
            f"{clearance:.9f} m"
        )

    print("\n===== SCENARIO PREFLIGHT =====")

    for scenario_id in SCENARIOS:

        grid, costmap, starts, goals = (
            build_scenario(scenario_id)
        )

        if not math.isclose(
            grid.resolution,
            RESOLUTION,
        ):

            raise ValueError(
                "Unexpected grid resolution"
            )

        print(
            f"PASS: {scenario_id} | "
            f"{SCENARIOS[scenario_id]['name']} | "
            f"{grid.width} x {grid.height} | "
            f"N={len(starts)}"
        )

    results = []

    started = time.perf_counter()

    matrix = itertools.product(
        range(1, REPEATS + 1),
        CLEARANCES,
        SCENARIOS,
    )

    print("\n===== CLEARANCE SWEEP EXECUTION =====")

    for index, item in enumerate(matrix, 1):

        repeat, clearance, scenario_id = item

        result = {
            "test_id": f"T{index:03d}",

            "scenario": scenario_id,

            "scenario_name":
                SCENARIOS[scenario_id]["name"],

            "robots":
                SCENARIOS[scenario_id]["robots"],

            "repeat": repeat,

            "required_separation_m":
                clearance,

            "max_expansions":
                MAX_EXPANSIONS,
        }

        result.update(
            run_case(
                scenario_id,
                clearance,
            )
        )

        results.append(result)

        # Incremental export preserves completed
        # samples if the experiment is interrupted.

        scale.write_csv(CSV_PATH, results)
        scale.write_json(JSON_PATH, results)

        print(
            f"[{index:03d}/{total_cases}] "
            f"{scenario_id} | "
            f"Run={repeat} | "
            f"D={clearance:.6f} m | "
            f"{result['status']:19s} | "
            f"Time="
            f"{scale.fmt(result.get('planning_ms'))} ms | "
            f"A*={result.get('astar_calls', 'N/A')} | "
            f"SOC={result.get('soc', 'N/A')}",
            flush=True,
        )

    # =================================================
    # 12. Summary export
    # =================================================

    summaries = summarize(results)

    boundaries = analyze_boundaries(summaries)

    violations = audit_consistency(summaries)

    scale.write_csv(
        SUMMARY_CSV,
        summaries,
    )

    scale.write_csv(
        BOUNDARY_CSV,
        boundaries,
    )

    print("\n===== SCENARIO SUMMARY =====")

    for scenario_id in SCENARIOS:

        rows = [
            row for row in results
            if row["scenario"] == scenario_id
        ]

        counts = Counter(
            row["status"]
            for row in rows
        )

        print(
            f"\n{scenario_id} | "
            f"{SCENARIOS[scenario_id]['name']}"
        )

        print(f"Completed: {len(rows)}")

        for status, count in sorted(
            counts.items()
        ):

            print(f"  {status}: {count}")

        fully_solved = [
            row["required_separation_m"]

            for row in summaries

            if row["scenario"] == scenario_id
            and row["solved"] == row["runs"]
        ]

        maximum = (
            max(fully_solved)
            if fully_solved
            else None
        )

        print(
            "Highest fully solved clearance: "
            f"{scale.fmt(maximum, 9)} m"
        )

    # =================================================
    # 13. Threshold comparison
    # =================================================

    print("\n===== GEOMETRIC BOUNDARY ANALYSIS =====")

    for row in boundaries:

        print(
            f"{row['scenario']} | "
            f"{row['threshold_id']} | "
            f"D={row['threshold_m']:.6f} m"
        )

        print(
            "  Solved rate "
            "(below / exact / above): "
            f"{row['below_solved_rate_pct']:.1f}% / "
            f"{row['exact_solved_rate_pct']:.1f}% / "
            f"{row['above_solved_rate_pct']:.1f}%"
        )

        print(
            "  Runtime ratio: "
            f"{scale.fmt(row['runtime_ratio_above_below'])}"
        )

        print(
            "  A* call ratio: "
            f"{scale.fmt(row['astar_ratio_above_below'])}"
        )

        print(
            "  SOC: "
            f"{scale.fmt(row['below_soc'])} / "
            f"{scale.fmt(row['exact_soc'])} / "
            f"{scale.fmt(row['above_soc'])}"
        )

    # =================================================
    # 14. Official baseline verification
    # =================================================

    official_rows = [
        row for row in results

        if row["scenario"] == "C01"

        and row["required_separation_m"]
            == OFFICIAL_CLEARANCE
    ]

    official_pass = (
        len(official_rows) == REPEATS

        and all(
            row["status"] == "SOLVED"

            and row.get("soc") == 22

            and row.get("makespan") == 12

            and row.get("safe") is True

            for row in official_rows
        )
    )

    print("\n===== CONSISTENCY AUDIT =====")

    print(
        "Official baseline: "
        + ("PASS" if official_pass else "FAIL")
    )

    print(
        "SOC monotonicity violations: "
        f"{len(violations)}"
    )

    for violation in violations:

        print(violation)

    print("\n===== FINAL INTEGRITY CHECK =====")

    stress.verify_protected_files()

    # =================================================
    # 15. Final acceptance
    # =================================================

    counts = Counter(
        row["status"]
        for row in results
    )

    elapsed = time.perf_counter() - started

    expected_groups = (
        len(SCENARIOS) * len(CLEARANCES)
    )

    expected_boundaries = (
        len(SCENARIOS) * 3
    )

    passed = (
        len(results) == total_cases

        and len(summaries) == expected_groups

        and len(boundaries) == expected_boundaries

        and counts["ERROR"] == 0

        and counts["UNSAFE"] == 0

        and not violations

        and official_pass
    )

    final = {
        "version": "1.0",

        "timestamp":
            datetime.now().isoformat(),

        "configuration": {
            "scenarios": SCENARIOS,

            "clearances_m": CLEARANCES,

            "resolution_m": RESOLUTION,

            "official_clearance_m":
                OFFICIAL_CLEARANCE,

            "thresholds_m": [
                THRESHOLD_1,
                THRESHOLD_2,
                THRESHOLD_3,
            ],

            "epsilon_m": EPSILON,

            "repeats": REPEATS,

            "max_expansions": MAX_EXPANSIONS,

            "hard_timeout_s": HARD_TIMEOUT,
        },

        "completed_cases": len(results),

        "total_cases": total_cases,

        "status_counts": dict(counts),

        "official_baseline_pass":
            official_pass,

        "soc_monotonicity_violations":
            violations,

        "elapsed_s": elapsed,

        "groups": summaries,

        "boundaries": boundaries,

        "status": (
            "PASS"
            if passed
            else "REVIEW_REQUIRED"
        ),
    }

    scale.write_json(
        SUMMARY_JSON,
        final,
    )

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
        "ENDPOINT_INFEASIBLE",
        "UNSAFE",
        "ERROR",
    ):

        print(
            f"{status:22s}: {counts[status]}"
        )

    print(
        f"Summary groups: "
        f"{len(summaries)}/{expected_groups}"
    )

    print(
        f"Boundary comparisons: "
        f"{len(boundaries)}/{expected_boundaries}"
    )

    print(f"Elapsed: {elapsed:.3f} s")

    print(f"Samples CSV: {CSV_PATH}")
    print(f"Results JSON: {JSON_PATH}")
    print(f"Summary CSV: {SUMMARY_CSV}")
    print(f"Summary JSON: {SUMMARY_JSON}")
    print(f"Boundary CSV: {BOUNDARY_CSV}")

    print(
        "\nM7 CLEARANCE SWEEP: "
        + final["status"]
    )

    return 0 if passed else 1


if __name__ == "__main__":

    mp.freeze_support()

    sys.exit(main())
