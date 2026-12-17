
"""M7.1 - Automated CBS stress test matrix."""

from __future__ import annotations

import csv
import hashlib
import itertools
import json
import math
import multiprocessing as mp
import sys
import time
import traceback

from collections import Counter
from datetime import datetime
from pathlib import Path


# =====================================================
# 1. Configuration
# =====================================================

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "results" / "m7"

OUTPUT.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT))

from exercises.cbs import CBS
from exercises.space_time_astar import space_time_a_star
from exercises.conflicts import detect_conflict

from exercises.supplied.grid import Grid
from exercises.supplied.paths import (
    validate_path,
    position_at,
    minimum_distance,
)
from exercises.supplied.planner_api import SearchLimitReached


RESOLUTION = 0.5

SEPARATIONS = [
    0.0,
    math.sqrt(0.18),
    0.60,
]

SEARCH_BUDGETS = [
    50,
    200,
    1000,
]

HARD_TIMEOUT = 10.0

WIDTH = 7
HEIGHT = 7

CSV_PATH = OUTPUT / "01_stress_results.csv"
JSON_PATH = OUTPUT / "01_stress_results.json"
SUMMARY_PATH = OUTPUT / "01_stress_summary.json"


# =====================================================
# 2. Protected file verification
# =====================================================

def verify_protected_files():

    manifest = OUTPUT / "00_protected_files.sha256"

    if not manifest.is_file():
        raise FileNotFoundError(
            "Run M7.0 preflight first"
        )

    for line in manifest.read_text().splitlines():

        expected, relative_path = line.split("  ", 1)

        path = ROOT / relative_path

        actual = hashlib.sha256(
            path.read_bytes()
        ).hexdigest()

        if actual != expected:
            raise RuntimeError(
                f"Protected file changed: {relative_path}"
            )

        print(f"PASS: {relative_path}")


# =====================================================
# 3. Synthetic map construction
# =====================================================

def build_grid(map_type):

    costs = []

    for y in range(HEIGHT):
        for x in range(WIDTH):

            if map_type == "open":
                free = True

            elif map_type == "cross":
                free = x == 3 or y == 3

            elif map_type == "obstacle":
                free = not (
                    x == 3 and 1 <= y <= 5
                )

            elif map_type == "corridor":
                free = y == 3

            else:
                raise ValueError(
                    f"Unknown map type: {map_type}"
                )

            costs.append(0 if free else 254)

    return Grid(
        width=WIDTH,
        height=HEIGHT,
        costs=tuple(costs),
        resolution=RESOLUTION,
        allow_diagonals=False,
    )


# =====================================================
# 4. Scenario definitions
# =====================================================

def build_scenarios():

    swap_starts = {
        "A": (0, 3),
        "B": (6, 3),
    }

    swap_goals = {
        "A": (6, 3),
        "B": (0, 3),
    }

    crossing_starts = {
        "A": (0, 3),
        "B": (6, 3),
        "C": (3, 0),
        "D": (3, 6),
    }

    crossing_goals = {
        "A": (6, 3),
        "B": (0, 3),
        "C": (3, 6),
        "D": (3, 0),
    }

    return [
        {
            "id": "S01",
            "name": "Open Swap",
            "map": "open",
            "starts": swap_starts,
            "goals": swap_goals,
            "expected": "FEASIBLE",
        },
        {
            "id": "S02",
            "name": "Open Crossing",
            "map": "open",
            "starts": {
                k: crossing_starts[k]
                for k in ("A", "B", "C")
            },
            "goals": {
                k: crossing_goals[k]
                for k in ("A", "B", "C")
            },
            "expected": "FEASIBLE",
        },
        {
            "id": "S03",
            "name": "Four-way Crossing",
            "map": "open",
            "starts": crossing_starts,
            "goals": crossing_goals,
            "expected": "FEASIBLE",
        },
        {
            "id": "S04",
            "name": "Cross Corridor",
            "map": "cross",
            "starts": crossing_starts,
            "goals": crossing_goals,
            "expected": "UNKNOWN",
        },
        {
            "id": "S05",
            "name": "Obstacle Detour",
            "map": "obstacle",
            "starts": swap_starts,
            "goals": swap_goals,
            "expected": "FEASIBLE",
        },
        {
            "id": "S06",
            "name": "Single Corridor",
            "map": "corridor",
            "starts": swap_starts,
            "goals": swap_goals,
            "expected": "INFEASIBLE",
        },
    ]


# =====================================================
# 5. Independent solution verification
# =====================================================

def evaluate_paths(
    grid,
    paths,
    starts,
    goals,
    separation,
):

    if set(paths) != set(starts):
        raise ValueError("Incorrect agent set")

    total_moves = 0
    total_waits = 0
    total_distance = 0.0

    for name, path in paths.items():

        validate_path(
            grid,
            starts[name],
            goals[name],
            path,
            allow_wait=True,
        )

        for p0, p1 in zip(path, path[1:]):

            if p0 == p1:
                total_waits += 1

            else:
                total_moves += 1

                total_distance += (
                    math.dist(p0, p1)
                    * grid.resolution
                )

    soc = sum(
        len(path) - 1
        for path in paths.values()
    )

    makespan = max(
        len(path) - 1
        for path in paths.values()
    )

    conflict = detect_conflict(
        paths,
        step_m=grid.resolution,
        min_separation_m=separation,
    )

    minimum_sep = math.inf
    unsafe_intervals = 0

    pairs = list(
        itertools.combinations(sorted(paths), 2)
    )

    for step in range(makespan + 1):

        previous = max(0, step - 1)

        for a, b in pairs:

            a0 = position_at(paths[a], previous)
            a1 = position_at(paths[a], step)

            b0 = position_at(paths[b], previous)
            b1 = position_at(paths[b], step)

            distance = minimum_distance(
                a0, a1, b0, b1
            ) * grid.resolution

            minimum_sep = min(
                minimum_sep,
                distance,
            )

            if (
                distance <= 1e-10
                or distance < separation - 1e-10
            ):
                unsafe_intervals += 1

    safe = (
        conflict is None
        and unsafe_intervals == 0
    )

    return {
        "soc": soc,
        "makespan": makespan,
        "total_moves": total_moves,
        "total_waits": total_waits,
        "total_distance_m": total_distance,
        "minimum_separation_m": minimum_sep,
        "safety_margin_m": minimum_sep - separation,
        "unsafe_intervals": unsafe_intervals,
        "conflict": (
            repr(conflict)
            if conflict is not None
            else None
        ),
        "safe": safe,
    }


# =====================================================
# 6. Isolated test worker
# =====================================================

def test_worker(
    connection,
    scenario,
    separation,
    budget,
):

    started = time.perf_counter()

    result = {}

    try:

        grid = build_grid(scenario["map"])

        costmap = grid.as_costmap()

        solver = CBS(
            nav2_cost_map=costmap,
            starts=scenario["starts"],
            goals=scenario["goals"],
            low_level=space_time_a_star,
            max_expansions=budget,
            min_separation_m=separation,
        )

        plan_start = time.perf_counter()

        try:
            paths = solver.plan()

        finally:
            result["planning_ms"] = (
                time.perf_counter() - plan_start
            ) * 1000.0

        if paths is None:

            result["status"] = "NO_SOLUTION"

        else:

            metrics = evaluate_paths(
                grid,
                paths,
                scenario["starts"],
                scenario["goals"],
                separation,
            )

            result.update(metrics)

            result["status"] = (
                "SOLVED"
                if metrics["safe"]
                else "UNSAFE"
            )

            result["paths"] = paths

    except SearchLimitReached as error:

        result["status"] = "SEARCH_LIMIT"
        result["detail"] = str(error)

    except Exception as error:

        result["status"] = "ERROR"
        result["detail"] = str(error)
        result["traceback"] = traceback.format_exc()

    finally:

        result["worker_ms"] = (
            time.perf_counter() - started
        ) * 1000.0

        try:
            connection.send(result)
        finally:
            connection.close()


# =====================================================
# 7. Hard timeout controller
# =====================================================

def run_case(
    scenario,
    separation,
    budget,
):

    context = mp.get_context("spawn")

    receiver, sender = context.Pipe(
        duplex=False
    )

    process = context.Process(
        target=test_worker,
        args=(
            sender,
            scenario,
            separation,
            budget,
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
                    "detail": "Worker exited without result",
                }

        else:

            result = {
                "status": "TIMEOUT",
                "detail": (
                    f"Exceeded {HARD_TIMEOUT} seconds"
                ),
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
# 8. Outcome classification
# =====================================================

def classify_result(expected, status):

    if status in ("ERROR", "UNSAFE"):
        return "FAIL"

    if status in ("TIMEOUT", "SEARCH_LIMIT"):
        return "INCONCLUSIVE"

    if expected == "INFEASIBLE":

        return (
            "PASS"
            if status == "NO_SOLUTION"
            else "FAIL"
        )

    if expected == "FEASIBLE":

        return (
            "PASS"
            if status == "SOLVED"
            else "FAIL"
        )

    return "OBSERVED"


# =====================================================
# 9. Incremental result export
# =====================================================

FIELDS = [
    "test_id",
    "scenario_id",
    "scenario_name",
    "map_type",
    "robots",
    "required_separation_m",
    "max_expansions",
    "expected",
    "status",
    "verdict",
    "planning_ms",
    "worker_ms",
    "wall_ms",
    "soc",
    "makespan",
    "total_moves",
    "total_waits",
    "total_distance_m",
    "minimum_separation_m",
    "safety_margin_m",
    "unsafe_intervals",
    "safe",
    "conflict",
    "detail",
]


def save_results(results):

    csv_temp = CSV_PATH.with_suffix(".tmp")

    with csv_temp.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=FIELDS,
            extrasaction="ignore",
        )

        writer.writeheader()
        writer.writerows(results)

    csv_temp.replace(CSV_PATH)

    json_temp = JSON_PATH.with_suffix(".tmp")

    json_temp.write_text(
        json.dumps(
            results,
            indent=2,
            allow_nan=False,
        ),
        encoding="utf-8",
    )

    json_temp.replace(JSON_PATH)


# =====================================================
# 10. Main stress test matrix
# =====================================================

def main():

    print("=" * 60)
    print("M7 AUTOMATED STRESS MATRIX V1.0")
    print("=" * 60)

    print(f"Time: {datetime.now().isoformat()}")
    print(f"Root: {ROOT}")

    print("\n===== PROTECTED FILE CHECK =====")

    verify_protected_files()

    scenarios = build_scenarios()

    matrix = list(
        itertools.product(
            scenarios,
            SEPARATIONS,
            SEARCH_BUDGETS,
        )
    )

    results = []

    print("\n===== TEST CONFIGURATION =====")

    print(f"Scenarios: {len(scenarios)}")
    print(f"Separations: {SEPARATIONS}")
    print(f"Search budgets: {SEARCH_BUDGETS}")
    print(f"Total cases: {len(matrix)}")
    print(f"Hard timeout: {HARD_TIMEOUT} s")

    print("\n===== STRESS TEST EXECUTION =====")

    matrix_started = time.perf_counter()

    for index, item in enumerate(matrix, 1):

        scenario, separation, budget = item

        test_id = f"T{index:03d}"

        result = {
            "test_id": test_id,
            "scenario_id": scenario["id"],
            "scenario_name": scenario["name"],
            "map_type": scenario["map"],
            "robots": len(scenario["starts"]),
            "required_separation_m": separation,
            "max_expansions": budget,
            "expected": scenario["expected"],
        }

        result.update(
            run_case(
                scenario,
                separation,
                budget,
            )
        )

        result["verdict"] = classify_result(
            result["expected"],
            result["status"],
        )

        results.append(result)

        save_results(results)

        runtime = result.get("planning_ms")

        runtime_text = (
            f"{runtime:.3f} ms"
            if runtime is not None
            else "N/A"
        )

        print(
            f"[{index:02d}/{len(matrix)}] "
            f"{test_id} | "
            f"{scenario['id']} | "
            f"N={result['robots']} | "
            f"D={separation:.3f} m | "
            f"B={budget:4d} | "
            f"{result['status']:12s} | "
            f"{runtime_text} | "
            f"{result['verdict']}",
            flush=True,
        )

    # =================================================
    # 11. Final summary
    # =================================================

    status_counts = Counter(
        row["status"]
        for row in results
    )

    verdict_counts = Counter(
        row["verdict"]
        for row in results
    )

    elapsed = (
        time.perf_counter() - matrix_started
    )

    solved = status_counts["SOLVED"]

    solved_rate = (
        100.0 * solved / len(results)
    )

    unsafe = status_counts["UNSAFE"]
    errors = status_counts["ERROR"]

    summary = {
        "version": "1.0",
        "timestamp": datetime.now().isoformat(),
        "total_cases": len(matrix),
        "completed_cases": len(results),
        "resolution_m": RESOLUTION,
        "hard_timeout_s": HARD_TIMEOUT,
        "separations_m": SEPARATIONS,
        "search_budgets": SEARCH_BUDGETS,
        "status_counts": dict(status_counts),
        "verdict_counts": dict(verdict_counts),
        "overall_solved_rate_pct": solved_rate,
        "elapsed_s": elapsed,
        "status": (
            "PASS"
            if verdict_counts["FAIL"] == 0
            else "REVIEW_REQUIRED"
        ),
    }

    print("\n===== STATUS SUMMARY =====")

    for status in (
        "SOLVED",
        "NO_SOLUTION",
        "SEARCH_LIMIT",
        "TIMEOUT",
        "UNSAFE",
        "ERROR",
    ):
        print(
            f"{status:16s}: "
            f"{status_counts[status]}"
        )

    print("\n===== VERDICT SUMMARY =====")

    for verdict in (
        "PASS",
        "OBSERVED",
        "INCONCLUSIVE",
        "FAIL",
    ):
        print(
            f"{verdict:16s}: "
            f"{verdict_counts[verdict]}"
        )

    print("\n===== SCENARIO SUMMARY =====")

    for scenario in scenarios:

        rows = [
            row for row in results
            if row["scenario_id"] == scenario["id"]
        ]

        counts = Counter(
            row["status"] for row in rows
        )

        print(
            f"{scenario['id']} | "
            f"{scenario['name']} | "
            f"{dict(counts)}"
        )

    print("\n===== FINAL INTEGRITY CHECK =====")

    verify_protected_files()

    SUMMARY_PATH.write_text(
        json.dumps(summary, indent=2),
        encoding="utf-8",
    )

    print("\n===== FINAL RESULT =====")

    print(f"Completed: {len(results)}/{len(matrix)}")
    print(f"Solved rate: {solved_rate:.2f}%")
    print(f"Unsafe solutions: {unsafe}")
    print(f"Errors: {errors}")
    print(f"Elapsed: {elapsed:.3f} s")

    print(f"CSV: {CSV_PATH}")
    print(f"JSON: {JSON_PATH}")
    print(f"Summary: {SUMMARY_PATH}")

    print(
        "\nM7 STRESS MATRIX: "
        + summary["status"]
    )

    return (
        0 if summary["status"] == "PASS"
        else 1
    )


if __name__ == "__main__":

    mp.freeze_support()

    sys.exit(main())
