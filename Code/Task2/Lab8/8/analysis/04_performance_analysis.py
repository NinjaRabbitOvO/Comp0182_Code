
"""Lab 8 - Independent A* versus CBS benchmark."""

from pathlib import Path
from datetime import datetime
from itertools import combinations

import csv
import json
import math
import statistics
import sys
import time


# =====================================================
# 1. Configuration
# =====================================================

ROOT = Path(__file__).resolve().parents[1]

OUTPUT = ROOT / "results" / "verification"

OUTPUT.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT))

from scripts.planning_case import load_case

from scripts.schedule_io import (
    read_schedule,
    footprint_radius,
)

from exercises.space_time_astar import space_time_a_star

from exercises.cbs import CBS

from exercises.supplied.paths import (
    position_at,
    minimum_distance,
    footprints_overlap,
)

from exercises.conflicts import (
    vertex_conflict,
    edge_conflict,
    cross_conflict,
    detect_conflict,
)


WARMUP = 10
REPEATS = 100
MAX_EXPANSIONS = 10000


# =====================================================
# 2. Initialise planning environment
# =====================================================

print("=" * 60)
print("LAB 8 PERFORMANCE BENCHMARK V1.0")
print("=" * 60)

print(f"Time: {datetime.now().isoformat()}")
print(f"Root: {ROOT}")

case = load_case()

grid = case.grid

step_m = grid.resolution

required_separation = 2 * footprint_radius()

starts = {
    name: robot.start
    for name, robot in case.robots.items()
}

goals = {
    name: robot.goal
    for name, robot in case.robots.items()
}

# Support the planning-case costmap interface.
# Generate the costmap using the official Lab 8 API.
costmap = case.costmap()

# Verify the costmap interface before benchmarking.
if not hasattr(costmap, "metadata"):
    raise TypeError("Costmap metadata is missing")

if not hasattr(costmap, "data"):
    raise TypeError("Costmap data is missing")

print("PASS: Costmap interface validation")

print(
    f"Costmap size: "
    f"{costmap.metadata.size_x} x "
    f"{costmap.metadata.size_y}"
)

print(f"Costmap data cells: {len(costmap.data)}")

print(f"Robots: {len(starts)}")
print(f"Grid resolution: {step_m:.6f} m")
print(f"Required separation: {required_separation:.6f} m")
print(f"Warm-up runs: {WARMUP}")
print(f"Benchmark runs: {REPEATS}")


# =====================================================
# 3. Planner interfaces
# =====================================================

def make_solver():

    return CBS(
        nav2_cost_map=costmap,
        starts=starts,
        goals=goals,
        low_level=space_time_a_star,
        max_expansions=MAX_EXPANSIONS,
        min_separation_m=required_separation,
    )


def independent_plan():

    solver = make_solver()

    root = solver.root_node()

    if root is None:
        return None

    return root.paths


def coordinated_plan():

    solver = make_solver()

    return solver.plan()


PLANNERS = {
    "Independent A*": independent_plan,
    "CBS": coordinated_plan,
}


# =====================================================
# 4. Generate reference paths
# =====================================================

print("\n===== REFERENCE PLANNING =====")

reference_paths = {}

for name, planner in PLANNERS.items():

    paths = planner()

    if not paths:

        raise RuntimeError(
            f"{name} failed to generate paths"
        )

    reference_paths[name] = paths

    print(f"PASS: {name}")

    for agent, path in sorted(paths.items()):

        print(
            f"  Robot {agent}: "
            f"{len(path) - 1} steps"
        )


# Cross-check against the previously saved CBS schedule.

saved_paths = read_schedule(
    str(ROOT / "results" / "schedule.json"),
    case,
)

same_schedule = (
    saved_paths == reference_paths["CBS"]
)

print(
    "Saved schedule reproduced: "
    + ("YES" if same_schedule else "NO")
)


# =====================================================
# 5. Path and safety metrics
# =====================================================

def analyse_paths(method, paths):

    total_moves = 0
    total_waits = 0
    total_distance = 0.0

    total_cost = sum(
        len(path) - 1
        for path in paths.values()
    )

    makespan = max(
        len(path) - 1
        for path in paths.values()
    )

    robot_records = []

    for agent, path in sorted(paths.items()):

        moves = 0
        waits = 0
        distance = 0.0

        for source, target in zip(
            path, path[1:]
        ):

            if source == target:

                waits += 1

            else:

                moves += 1

                distance += (
                    math.dist(source, target)
                    * step_m
                )

        total_moves += moves
        total_waits += waits
        total_distance += distance

        robot_records.append({
            "method": method,
            "robot": agent,
            "steps": len(path) - 1,
            "moves": moves,
            "waits": waits,
            "distance_m": distance,
        })

    counts = {
        "vertex": 0,
        "edge": 0,
        "cross": 0,
        "clearance": 0,
    }

    unsafe_intervals = 0

    min_separation = math.inf

    min_step = None

    timeline = []

    pairs = list(
        combinations(sorted(paths), 2)
    )

    for step in range(makespan + 1):

        previous = max(0, step - 1)

        for agent_a, agent_b in pairs:

            a0 = position_at(
                paths[agent_a], previous
            )

            a1 = position_at(
                paths[agent_a], step
            )

            b0 = position_at(
                paths[agent_b], previous
            )

            b1 = position_at(
                paths[agent_b], step
            )

            distance = (
                minimum_distance(
                    a0, a1, b0, b1
                )
                * step_m
            )

            vertex = vertex_conflict(a1, b1)

            edge = (
                step > 0
                and edge_conflict(
                    a0, a1, b0, b1
                )
            )

            cross = (
                step > 0
                and cross_conflict(
                    a0, a1, b0, b1
                )
            )

            clearance = footprints_overlap(
                distance,
                required_separation,
            )

            counts["vertex"] += int(vertex)
            counts["edge"] += int(edge)
            counts["cross"] += int(cross)
            counts["clearance"] += int(clearance)

            unsafe = any([
                vertex,
                edge,
                cross,
                clearance,
            ])

            unsafe_intervals += int(unsafe)

            if distance < min_separation:

                min_separation = distance
                min_step = step

            timeline.append({
                "method": method,
                "step": step,
                "agent_a": agent_a,
                "agent_b": agent_b,
                "minimum_distance_m": distance,
                "required_separation_m": required_separation,
                "safety_margin_m": (
                    distance - required_separation
                ),
                "vertex_conflict": int(vertex),
                "edge_conflict": int(edge),
                "cross_conflict": int(cross),
                "clearance_conflict": int(clearance),
                "unsafe": int(unsafe),
            })

    first_conflict = detect_conflict(
        paths,
        step_m=step_m,
        min_separation_m=required_separation,
    )

    safe = (
        unsafe_intervals == 0
        and first_conflict is None
    )

    summary = {
        "method": method,
        "total_cost": total_cost,
        "makespan": makespan,
        "total_moves": total_moves,
        "total_waits": total_waits,
        "total_distance_m": total_distance,
        "minimum_separation_m": (
            min_separation if pairs else None
        ),
        "minimum_safety_margin_m": (
            min_separation - required_separation
            if pairs else None
        ),
        "minimum_separation_step": min_step,
        "vertex_conflicts": counts["vertex"],
        "edge_conflicts": counts["edge"],
        "cross_conflicts": counts["cross"],
        "clearance_conflicts": counts["clearance"],
        "unsafe_pair_intervals": unsafe_intervals,
        "first_conflict": (
            str(first_conflict)
            if first_conflict is not None
            else None
        ),
        "safety_status": "PASS" if safe else "FAIL",
    }

    return summary, robot_records, timeline


# =====================================================
# 6. Analyse both planning methods
# =====================================================

print("\n===== PATH PERFORMANCE =====")

summaries = []

all_robot_records = []

all_timeline = []

for method, paths in reference_paths.items():

    summary, robots, timeline = analyse_paths(
        method,
        paths,
    )

    summaries.append(summary)

    all_robot_records.extend(robots)

    all_timeline.extend(timeline)

    print(f"\n--- {method} ---")

    for key, value in summary.items():

        if key != "method":
            print(f"{key}: {value}")


# =====================================================
# 7. Warm-up
# =====================================================

print("\n===== WARM-UP =====")

for _ in range(WARMUP):

    for method, planner in PLANNERS.items():

        paths = planner()

        if paths != reference_paths[method]:

            raise RuntimeError(
                f"Inconsistent warm-up result: {method}"
            )

print("PASS: Warm-up completed")


# =====================================================
# 8. Runtime benchmark
# =====================================================

print("\n===== RUNTIME BENCHMARK =====")

runtime_records = []

for run in range(1, REPEATS + 1):

    # Alternate execution order to reduce ordering bias.

    methods = list(PLANNERS)

    if run % 2 == 0:
        methods.reverse()

    for method in methods:

        planner = PLANNERS[method]

        start_ns = time.perf_counter_ns()

        paths = planner()

        end_ns = time.perf_counter_ns()

        elapsed_ms = (
            end_ns - start_ns
        ) / 1_000_000

        # Verify the result outside the timed section.

        if paths != reference_paths[method]:

            raise RuntimeError(
                f"Inconsistent result: "
                f"{method}, run {run}"
            )

        runtime_records.append({
            "method": method,
            "run": run,
            "runtime_ms": elapsed_ms,
            "status": "PASS",
        })

    if run % 20 == 0:

        print(
            f"Completed: {run}/{REPEATS}"
        )


# =====================================================
# 9. Runtime statistics
# =====================================================

runtime_summary = []

print("\n===== RUNTIME STATISTICS =====")

for method in PLANNERS:

    samples = [
        record["runtime_ms"]
        for record in runtime_records
        if record["method"] == method
    ]

    ordered = sorted(samples)

    # Nearest-rank percentile.
    p95_index = math.ceil(
        0.95 * len(ordered)
    ) - 1

    record = {
        "method": method,
        "samples": len(samples),
        "mean_ms": statistics.mean(samples),
        "median_ms": statistics.median(samples),
        "std_ms": statistics.stdev(samples),
        "min_ms": min(samples),
        "max_ms": max(samples),
        "p95_ms": ordered[p95_index],
    }

    runtime_summary.append(record)

    print(f"\n--- {method} ---")

    for key, value in record.items():

        if isinstance(value, float):
            print(f"{key}: {value:.6f}")

        else:
            print(f"{key}: {value}")


# =====================================================
# 10. Comparative metrics
# =====================================================

baseline = summaries[0]
cbs = summaries[1]

baseline_runtime = runtime_summary[0]
cbs_runtime = runtime_summary[1]


def percent_change(before, after):

    if before == 0:
        return None

    return (
        (after - before)
        / before
        * 100
    )


comparison = {
    "soc_change_pct": percent_change(
        baseline["total_cost"],
        cbs["total_cost"],
    ),

    "makespan_change_pct": percent_change(
        baseline["makespan"],
        cbs["makespan"],
    ),

    "distance_change_pct": percent_change(
        baseline["total_distance_m"],
        cbs["total_distance_m"],
    ),

    "additional_waits": (
        cbs["total_waits"]
        - baseline["total_waits"]
    ),

    "separation_improvement_m": (
        cbs["minimum_separation_m"]
        - baseline["minimum_separation_m"]
    ),

    "unsafe_interval_reduction_pct": (
        100 * (
            baseline["unsafe_pair_intervals"]
            - cbs["unsafe_pair_intervals"]
        ) / baseline["unsafe_pair_intervals"]
        if baseline["unsafe_pair_intervals"] > 0
        else None
    ),

    "mean_runtime_ratio": (
        cbs_runtime["mean_ms"]
        / baseline_runtime["mean_ms"]
    ),

    "median_runtime_ratio": (
        cbs_runtime["median_ms"]
        / baseline_runtime["median_ms"]
    ),

    "saved_schedule_reproduced": same_schedule,
}

print("\n===== COMPARATIVE RESULTS =====")

for key, value in comparison.items():

    if isinstance(value, float):

        print(f"{key}: {value:.6f}")

    else:

        print(f"{key}: {value}")


# =====================================================
# 11. Export data
# =====================================================

def save_csv(filename, records):

    destination = OUTPUT / filename

    if not records:
        return

    with destination.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(records[0].keys()),
        )

        writer.writeheader()
        writer.writerows(records)

    print(f"Saved: {destination.name}")


print("\n===== EXPORT RESULTS =====")

save_csv(
    "04_method_comparison.csv",
    summaries,
)

save_csv(
    "04_robot_comparison.csv",
    all_robot_records,
)

save_csv(
    "04_safety_comparison.csv",
    all_timeline,
)

save_csv(
    "04_runtime_samples.csv",
    runtime_records,
)

save_csv(
    "04_runtime_summary.csv",
    runtime_summary,
)

summary_file = (
    OUTPUT / "04_performance_summary.json"
)

summary_file.write_text(
    json.dumps({
        "timestamp": datetime.now().isoformat(),
        "warmup": WARMUP,
        "repeats": REPEATS,
        "required_separation_m": required_separation,
        "path_metrics": summaries,
        "runtime_metrics": runtime_summary,
        "comparison": comparison,
        "paths": reference_paths,
    }, indent=2),
    encoding="utf-8",
)

print(f"Saved: {summary_file.name}")


# =====================================================
# 12. Final acceptance
# =====================================================

success = (
    cbs["safety_status"] == "PASS"
    and same_schedule
    and len(runtime_records) == (
        REPEATS * len(PLANNERS)
    )
)

print("\n===== FINAL BENCHMARK RESULT =====")

print(
    "Independent A* safety: "
    + baseline["safety_status"]
)

print(
    "CBS safety: "
    + cbs["safety_status"]
)

print(
    f"Runtime samples: "
    f"{len(runtime_records)}"
)

print(
    "PERFORMANCE BENCHMARK: "
    + ("PASS" if success else "FAIL")
)

sys.exit(0 if success else 1)
