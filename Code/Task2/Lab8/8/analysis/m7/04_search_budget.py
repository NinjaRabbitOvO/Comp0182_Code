
"""M7.4 - CBS search budget sensitivity and recovery study."""

from __future__ import annotations

import csv
import importlib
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


ROOT = Path(__file__).resolve().parents[2]
M7_DIR = Path(__file__).resolve().parent
OUT = ROOT / "results" / "m7"
OUT.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(M7_DIR))

stress = importlib.import_module("01_stress_matrix")
scale = importlib.import_module("02_scalability")
clearance = importlib.import_module("03_clearance_sweep")

from exercises.supplied.planner_api import SearchLimitReached


# ============================================================
# 1. Configuration
# ============================================================

BUDGETS = (
    50, 200, 500, 1000, 2000,
    5000, 10000, 20000, 50000,
)

REPEATS = 3
HARD_TIMEOUT_S = 30.0

CASES = (
    ("B01", "C01", math.sqrt(0.18)),
    ("B02", "C02", 0.500),
    ("B03", "C02", 0.501),
    ("B04", "C03", 0.501),
    ("B05", "C03", 0.5 * math.sqrt(2)),
    ("B06", "C03", 0.5 * math.sqrt(2) + 0.001),
    ("B07", "C03", 1.000),
    ("B08", "C04", 0.500),
    ("B09", "C04", 0.501),
    ("B10", "C04", 0.5 * math.sqrt(2)),
)

CSV_PATH = OUT / "04_budget_samples.csv"
JSON_PATH = OUT / "04_budget_results.json"
SUMMARY_CSV = OUT / "04_budget_summary.csv"
SUMMARY_JSON = OUT / "04_budget_summary.json"
THRESHOLD_CSV = OUT / "04_budget_thresholds.csv"
RECOVERY_CSV = OUT / "04_budget_recovery.csv"

STATUS = {
    "SOLVED",
    "SEARCH_LIMIT",
    "TIMEOUT",
    "NO_SOLUTION",
    "ENDPOINT_INFEASIBLE",
    "UNSAFE",
    "ERROR",
}


# ============================================================
# 2. Scenario and M7.3 source verification
# ============================================================

def find_m73_reference(scenario, distance):
    """Match an existing M7.3 group by numerical clearance."""

    records = json.loads(
        (OUT / "03_clearance_summary.json").read_text(
            encoding="utf-8"
        )
    )["groups"]

    matches = [
        r for r in records
        if r["scenario"] == scenario
        and math.isclose(
            r["required_separation_m"],
            distance,
            abs_tol=1e-11,
            rel_tol=0.0,
        )
    ]

    if len(matches) != 1:
        raise ValueError(
            f"M7.3 reference not unique: {scenario}, {distance}"
        )

    return matches[0]


def preflight():
    stress.verify_protected_files()

    if len(CASES) != 10:
        raise ValueError("Expected ten representative cases")

    if len({case[0] for case in CASES}) != len(CASES):
        raise ValueError("Duplicate case identifiers")

    if len(set(BUDGETS)) != len(BUDGETS):
        raise ValueError("Duplicate search budget")

    if any(b <= 0 for b in BUDGETS):
        raise ValueError("Search budgets must be positive")

    if REPEATS <= 0 or HARD_TIMEOUT_S <= 0:
        raise ValueError("Invalid repeat count or timeout")

    print("\n===== SOURCE DATA CHECK =====")

    for case_id, scenario, distance in CASES:
        reference = find_m73_reference(scenario, distance)

        print(
            f"{case_id} | {scenario} | "
            f"d={distance:.9f} | "
            f"M7.3 solved={reference['solved']}/"
            f"{reference['runs']}"
        )

    print("M7.4 SOURCE PREFLIGHT: PASS")


# ============================================================
# 3. Instrumented planning worker
# ============================================================

def worker(conn, scenario_id, distance, budget):
    result = {}
    monitor = scale.AStarMonitor()
    solver = None
    planning_ms = None
    began = time.perf_counter()

    try:
        grid, costmap, starts, goals = (
            clearance.build_scenario(scenario_id)
        )

        endpoint = clearance.endpoint_check(
            grid, starts, goals, distance
        )
        result.update(endpoint)

        lower_bound = clearance.calculate_lower_bound(
            costmap, starts, goals
        )
        result["soc_lower_bound"] = lower_bound

        if not endpoint["endpoint_feasible"]:
            result["status"] = "ENDPOINT_INFEASIBLE"

        elif lower_bound is None:
            result["status"] = "NO_SOLUTION"

        else:
            solver = scale.InstrumentedCBS(
                nav2_cost_map=costmap,
                starts=starts,
                goals=goals,
                low_level=monitor,
                max_expansions=budget,
                min_separation_m=distance,
            )

            t0 = time.perf_counter()
            try:
                paths = solver.plan()
            finally:
                planning_ms = (
                    time.perf_counter() - t0
                ) * 1000.0

            if paths is None:
                result["status"] = "NO_SOLUTION"

            else:
                metrics = stress.evaluate_paths(
                    grid,
                    paths,
                    starts,
                    goals,
                    distance,
                )

                result.update(metrics)
                result["paths"] = paths

                result["soc_overhead_pct"] = (
                    (metrics["soc"] - lower_bound)
                    / lower_bound * 100.0
                    if lower_bound
                    else None
                )

                result["status"] = (
                    "SOLVED" if metrics["safe"] else "UNSAFE"
                )

                if (
                    lower_bound is not None
                    and metrics["soc"] < lower_bound
                ):
                    result["status"] = "ERROR"
                    result["detail"] = (
                        "SOC smaller than admissible lower bound"
                    )

    except SearchLimitReached as exc:
        result["status"] = "SEARCH_LIMIT"
        result["detail"] = str(exc)

    except Exception as exc:
        result["status"] = "ERROR"
        result["detail"] = str(exc)
        result["traceback"] = traceback.format_exc()

    finally:
        result["planning_ms"] = planning_ms
        result["astar_calls"] = monitor.calls
        result["astar_failed_calls"] = monitor.failed_calls
        result["astar_total_ms"] = monitor.total_ms

        result["astar_time_ratio_pct"] = (
            monitor.total_ms / planning_ms * 100.0
            if planning_ms is not None and planning_ms > 0
            else None
        )

        if solver is not None:
            result.update({
                "root_calls": solver.root_calls,
                "replan_calls": solver.replan_calls,
                "valid_children": solver.valid_children,
                "infeasible_children":
                    solver.infeasible_children,
                "replan_total_ms": solver.replan_total_ms,
            })

        result["worker_ms"] = (
            time.perf_counter() - began
        ) * 1000.0

        try:
            conn.send(result)
        finally:
            conn.close()


# ============================================================
# 4. Isolated execution with hard timeout
# ============================================================

def run_case(scenario_id, distance, budget):
    ctx = mp.get_context("spawn")
    recv_conn, send_conn = ctx.Pipe(duplex=False)

    proc = ctx.Process(
        target=worker,
        args=(send_conn, scenario_id, distance, budget),
    )

    t0 = time.perf_counter()
    proc.start()
    send_conn.close()

    try:
        if recv_conn.poll(HARD_TIMEOUT_S):
            try:
                result = recv_conn.recv()
            except EOFError:
                result = {
                    "status": "ERROR",
                    "detail": "Worker produced no result",
                }
        else:
            result = {
                "status": "TIMEOUT",
                "detail": (
                    f"Hard timeout after {HARD_TIMEOUT_S} seconds"
                ),
            }
    finally:
        recv_conn.close()
        proc.join(timeout=0.2)

        if proc.is_alive():
            proc.terminate()
            proc.join(timeout=1.0)

        if proc.is_alive():
            proc.kill()
            proc.join()

    result["wall_ms"] = (
        time.perf_counter() - t0
    ) * 1000.0

    if proc.exitcode not in (0, None) and (
        result["status"] != "TIMEOUT"
    ):
        result["status"] = "ERROR"
        result["detail"] = (
            f"Worker exitcode={proc.exitcode}"
        )

    return result


# ============================================================
# 5. Independent result auditing
# ============================================================

def audit_sample(record):
    status = record["status"]

    if status not in STATUS:
        raise ValueError(f"Unknown worker status: {status}")

    if status != "SOLVED":
        return

    if not record.get("safe"):
        raise ValueError("SOLVED schedule is not safe")

    if record["unsafe_intervals"] != 0:
        raise ValueError("Unsafe intervals in SOLVED schedule")

    if record["conflict"] is not None:
        raise ValueError("Conflict in SOLVED schedule")

    if (
        record["minimum_separation_m"]
        < record["required_separation_m"] - 1e-10
    ):
        raise ValueError("Clearance violation")

    if record["soc"] < record["soc_lower_bound"]:
        raise ValueError("SOC lower bound violation")

    if (
        record["total_moves"] + record["total_waits"]
        != record["soc"]
    ):
        raise ValueError("Moves/waits mismatch")

    expected_astar = (
        record["robots"] + record["replan_calls"]
    )

    if record["astar_calls"] != expected_astar:
        raise ValueError("A* instrumentation mismatch")

    if record["replan_calls"] != (
        record["valid_children"]
        + record["infeasible_children"]
    ):
        raise ValueError("CBS child accounting mismatch")


# ============================================================
# 6. Incremental atomic export
# ============================================================

def write_json(path, obj):
    temp = path.with_suffix(".tmp")
    temp.write_text(
        json.dumps(obj, indent=2, allow_nan=False),
        encoding="utf-8",
    )
    temp.replace(path)


def write_csv(path, rows, *, drop_paths=True):
    if not rows:
        return

    excluded = {"paths", "traceback"} if drop_paths else set()

    fields = list(dict.fromkeys(
        key
        for row in rows
        for key in row
        if key not in excluded
    ))

    temp = path.with_suffix(".tmp")
    with temp.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(
            file,
            fieldnames=fields,
            extrasaction="ignore",
        )
        writer.writeheader()
        writer.writerows(rows)
    temp.replace(path)


def save_samples(records):
    write_csv(CSV_PATH, records)
    write_json(JSON_PATH, records)


# ============================================================
# 7. Statistical summary
# ============================================================

def mean_metric(rows, key):
    values = [
        row[key] for row in rows
        if row.get(key) is not None
    ]
    return statistics.mean(values) if values else None


def summarize(records):
    groups = []
    thresholds = []
    recoveries = []

    for case_id, scenario, distance in CASES:
        reference = find_m73_reference(scenario, distance)

        case_rows = [
            row for row in records
            if row["case_id"] == case_id
        ]

        first_fully_solved_budget = None
        first_any_solved_budget = None

        for budget in BUDGETS:
            rows = [
                row for row in case_rows
                if row["budget"] == budget
            ]

            if not rows:
                continue

            counts = Counter(
                row["status"] for row in rows
            )

            solved = [
                row for row in rows
                if row["status"] == "SOLVED"
            ]

            limited = [
                row for row in rows
                if row["status"] == "SEARCH_LIMIT"
            ]

            timings = scale.statistics_for([
                row.get("planning_ms") for row in solved
            ])

            limited_timings = scale.statistics_for([
                row.get("planning_ms") for row in limited
            ])

            schedules = {
                json.dumps(row["paths"], sort_keys=True)
                for row in solved
            }

            group = {
                "case_id": case_id,
                "scenario": scenario,
                "robots": clearance.SCENARIOS[
                    scenario
                ]["robots"],
                "clearance_m": distance,
                "budget": budget,
                "runs": len(rows),
                "solved": counts["SOLVED"],
                "search_limit": counts["SEARCH_LIMIT"],
                "timeout": counts["TIMEOUT"],
                "no_solution": counts["NO_SOLUTION"],
                "unsafe": counts["UNSAFE"],
                "errors": counts["ERROR"],
                "solved_rate_pct":
                    100.0 * len(solved) / len(rows),
                "mean_soc": mean_metric(solved, "soc"),
                "mean_makespan":
                    mean_metric(solved, "makespan"),
                "mean_astar_calls":
                    mean_metric(solved, "astar_calls"),
                "mean_replan_calls":
                    mean_metric(solved, "replan_calls"),
                "unique_schedules": len(schedules),
                "solved_runtime_mean_ms":
                    timings["mean"],
                "solved_runtime_median_ms":
                    timings["median"],
                "solved_runtime_p95_ms":
                    timings["p95"],
                "limited_runtime_mean_ms":
                    limited_timings["mean"],
                "reference_m73_solved":
                    reference["solved"],
                "reference_m73_runs":
                    reference["runs"],
            }

            groups.append(group)

            if solved and first_any_solved_budget is None:
                first_any_solved_budget = budget

            if (
                len(solved) == REPEATS
                and len(rows) == REPEATS
                and first_fully_solved_budget is None
            ):
                first_fully_solved_budget = budget

        thresholds.append({
            "case_id": case_id,
            "scenario": scenario,
            "clearance_m": distance,
            "first_any_solved_budget":
                first_any_solved_budget,
            "first_fully_solved_budget":
                first_fully_solved_budget,
            "largest_tested_budget": max(BUDGETS),
            "reference_10000_solved":
                reference["solved"],
            "reference_10000_runs":
                reference["runs"],
        })

        at_10000 = next(
            (
                row for row in groups
                if row["case_id"] == case_id
                and row["budget"] == 10000
            ),
            None,
        )

        at_50000 = next(
            (
                row for row in groups
                if row["case_id"] == case_id
                and row["budget"] == 50000
            ),
            None,
        )

        recoveries.append({
            "case_id": case_id,
            "scenario": scenario,
            "clearance_m": distance,
            "m73_solved_at_10000":
                reference["solved"],
            "m74_solved_at_10000":
                at_10000["solved"] if at_10000 else None,
            "m74_solved_at_50000":
                at_50000["solved"] if at_50000 else None,
            "recovered_all_at_50000": (
                at_50000["solved"] == REPEATS
                if at_50000 else False
            ),
            "first_fully_solved_budget":
                first_fully_solved_budget,
        })

    return groups, thresholds, recoveries


# ============================================================
# 8. Repeatability and monotonicity checks
# ============================================================

def audit_groups(groups):
    issues = []

    for case_id, _, _ in CASES:
        rows = [
            g for g in groups if g["case_id"] == case_id
        ]

        rows.sort(key=lambda g: g["budget"])

        previous = None

        for row in rows:
            if previous is not None:
                # For fixed deterministic search and inputs,
                # increasing the budget should not destroy
                # a previously obtained successful solution.
                if (
                    previous["solved"] == REPEATS
                    and row["solved"] < REPEATS
                ):
                    issues.append({
                        "case_id": case_id,
                        "reason": "Success lost at larger budget",
                        "before_budget": previous["budget"],
                        "after_budget": row["budget"],
                    })

            previous = row

            if row["solved"] == REPEATS:
                if row["unique_schedules"] != 1:
                    issues.append({
                        "case_id": case_id,
                        "reason": "Non-repeatable solved schedule",
                        "budget": row["budget"],
                    })

    return issues


# ============================================================
# 9. Main
# ============================================================

def main():
    print("=" * 65)
    print("M7 SEARCH BUDGET ANALYSIS V1.0")
    print("=" * 65)
    print(f"Date: {datetime.now().isoformat()}")
    print(f"Root: {ROOT}")

    print("\n===== PREFLIGHT =====")
    preflight()

    matrix = [
        (case_id, scenario, distance, budget, repeat)
        for repeat in range(1, REPEATS + 1)
        for case_id, scenario, distance in CASES
        for budget in BUDGETS
    ]

    if JSON_PATH.is_file():
        previous_records = json.loads(
            JSON_PATH.read_text(encoding="utf-8")
        )
        if not isinstance(previous_records, list):
            raise ValueError("Invalid existing result JSON")
    else:
        previous_records = []

    expected = {
        f"{cid}_B{budget}_R{repeat}"
        for cid, _, _, budget, repeat in matrix
    }

    existing = {}
    for row in previous_records:
        test_id = row["test_id"]
        if test_id not in expected or test_id in existing:
            raise ValueError(
                f"Unknown or duplicate saved test ID: {test_id}"
            )
        existing[test_id] = row

    records = list(previous_records)

    print("\n===== CONFIGURATION =====")
    print(f"Cases: {len(CASES)}")
    print(f"Budgets: {BUDGETS}")
    print(f"Repeats: {REPEATS}")
    print(f"Hard timeout: {HARD_TIMEOUT_S} s")
    print(f"Total planned: {len(matrix)}")
    print(f"Previously saved: {len(existing)}")

    started = time.perf_counter()

    for index, (
        case_id, scenario, distance, budget, repeat
    ) in enumerate(matrix, 1):

        test_id = f"{case_id}_B{budget}_R{repeat}"

        if test_id in existing:
            print(
                f"[{index:03d}/{len(matrix)}] "
                f"{test_id} | RESUMED",
                flush=True,
            )
            continue

        row = {
            "test_id": test_id,
            "case_id": case_id,
            "scenario": scenario,
            "robots":
                clearance.SCENARIOS[scenario]["robots"],
            "required_separation_m": distance,
            "budget": budget,
            "repeat": repeat,
        }

        row.update(
            run_case(scenario, distance, budget)
        )

        try:
            audit_sample(row)
        except Exception as exc:
            row["status"] = "ERROR"
            row["detail"] = f"Independent audit: {exc}"

        records.append(row)
        save_samples(records)

        elapsed = row.get("planning_ms")
        time_text = (
            f"{elapsed:.3f} ms"
            if elapsed is not None
            else "N/A"
        )

        print(
            f"[{index:03d}/{len(matrix)}] "
            f"{test_id} | "
            f"d={distance:.6f} | "
            f"{row['status']:<12s} | "
            f"t={time_text} | "
            f"A*={row.get('astar_calls', 'N/A')} | "
            f"SOC={row.get('soc', 'N/A')}",
            flush=True,
        )

    print("\n===== FINAL SUMMARY =====")

    groups, thresholds, recoveries = summarize(records)
    issues = audit_groups(groups)

    counts = Counter(r["status"] for r in records)

    for key in (
        "SOLVED", "SEARCH_LIMIT", "TIMEOUT",
        "NO_SOLUTION", "ENDPOINT_INFEASIBLE",
        "UNSAFE", "ERROR",
    ):
        print(f"{key:22s}: {counts[key]}")

    print("\n===== FIRST SUCCESSFUL BUDGET =====")
    for row in thresholds:
        print(
            f"{row['case_id']} | "
            f"any={row['first_any_solved_budget']} | "
            f"all={row['first_fully_solved_budget']}"
        )

    print("\n===== SEARCH LIMIT RECOVERY =====")
    for row in recoveries:
        print(
            f"{row['case_id']} | "
            f"M7.3={row['m73_solved_at_10000']}/3 | "
            f"M7.4@10000={row['m74_solved_at_10000']}/3 | "
            f"M7.4@50000={row['m74_solved_at_50000']}/3"
        )

    print("\n===== CONSISTENCY AUDIT =====")
    print(f"Issues: {len(issues)}")
    for issue in issues:
        print(issue)

    print("\n===== FINAL INTEGRITY CHECK =====")
    stress.verify_protected_files()

    completed = len(records)
    total = len(matrix)
    elapsed_s = time.perf_counter() - started

    passed = (
        completed == total
        and len(groups) == len(CASES) * len(BUDGETS)
        and len(thresholds) == len(CASES)
        and not issues
        and counts["ERROR"] == 0
        and counts["UNSAFE"] == 0
    )

    final = {
        "version": "1.0",
        "timestamp": datetime.now().isoformat(),
        "configuration": {
            "cases": CASES,
            "budgets": BUDGETS,
            "repeats": REPEATS,
            "hard_timeout_s": HARD_TIMEOUT_S,
        },
        "completed": completed,
        "planned": total,
        "status_counts": dict(counts),
        "issues": issues,
        "groups": groups,
        "thresholds": thresholds,
        "recoveries": recoveries,
        "elapsed_s": elapsed_s,
        "status": (
            "PASS" if passed else "REVIEW_REQUIRED"
        ),
    }

    write_csv(SUMMARY_CSV, groups)
    write_csv(THRESHOLD_CSV, thresholds)
    write_csv(RECOVERY_CSV, recoveries)
    write_json(SUMMARY_JSON, final)

    print("\n===== FINAL RESULT =====")
    print(f"Completed: {completed}/{total}")
    print(f"Summary groups: {len(groups)}/90")
    print(f"Threshold records: {len(thresholds)}/10")
    print(f"Recovery records: {len(recoveries)}/10")
    print(f"Elapsed: {elapsed_s:.3f} s")
    print(f"CSV: {CSV_PATH}")
    print(f"JSON: {JSON_PATH}")
    print(f"Summary: {SUMMARY_JSON}")
    print(f"Thresholds: {THRESHOLD_CSV}")
    print(f"Recovery: {RECOVERY_CSV}")

    print(
        "\nM7 SEARCH BUDGET ANALYSIS: "
        + final["status"]
    )

    return 0 if passed else 1


if __name__ == "__main__":
    mp.freeze_support()
    sys.exit(main())
