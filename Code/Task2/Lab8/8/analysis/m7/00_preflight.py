
"""M7.0 - Stress testing environment and API verification."""

from __future__ import annotations

import hashlib
import inspect
import json
import platform
import sys
import traceback

from datetime import datetime
from pathlib import Path


# =====================================================
# 1. Environment configuration
# =====================================================

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "results" / "m7"

OUTPUT.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT))

from exercises.cbs import CBS
from exercises.space_time_astar import space_time_a_star
from exercises.conflicts import detect_conflict

from exercises.supplied.grid import Grid, checked_grid
from exercises.supplied.paths import validate_path
from exercises.supplied.planner_api import SearchLimitReached

from scripts.planning_case import load_case
from scripts.schedule_io import read_schedule


checks = []
interfaces = {}
hashes = {}


def check(name, condition, detail=""):
    status = "PASS" if condition else "FAIL"

    checks.append({
        "name": name,
        "status": status,
        "detail": str(detail),
    })

    print(f"{status}: {name}")

    if detail:
        print(f"  {detail}")


def sha256_file(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


print("=" * 60)
print("M7 STRESS TEST PREFLIGHT V1.0")
print("=" * 60)

print(f"Time: {datetime.now().isoformat()}")
print(f"Root: {ROOT}")
print(f"Python: {platform.python_version()}")
print(f"Platform: {platform.platform()}")


# =====================================================
# 2. Core file integrity
# =====================================================

print("\n===== CORE FILE INTEGRITY =====")

protected_files = [
    "exercises/space_time_astar.py",
    "exercises/conflicts.py",
    "exercises/cbs.py",
    "results/schedule.json",
    "results/verification/04_performance_summary.json",
]

for relative_path in protected_files:

    path = ROOT / relative_path

    check(
        f"File exists: {relative_path}",
        path.is_file(),
    )

    if path.is_file():
        hashes[relative_path] = sha256_file(path)


# =====================================================
# 3. API signature inspection
# =====================================================

print("\n===== API SIGNATURES =====")

api_objects = {
    "Grid": Grid,
    "Grid.as_costmap": Grid.as_costmap,
    "checked_grid": checked_grid,
    "CBS": CBS,
    "CBS.plan": CBS.plan,
    "CBS.root_node": CBS.root_node,
    "CBS.replan_child": CBS.replan_child,
    "space_time_a_star": space_time_a_star,
    "detect_conflict": detect_conflict,
    "validate_path": validate_path,
    "load_case": load_case,
    "read_schedule": read_schedule,
}

for name, obj in api_objects.items():

    signature = str(inspect.signature(obj))

    interfaces[name] = signature

    print(f"{name}{signature}")

check("API signature inspection", True)


# =====================================================
# 4. Official planning case
# =====================================================

print("\n===== OFFICIAL PLANNING CASE =====")

case = None
grid = None
costmap = None

try:
    case = load_case()

    costmap = case.costmap()
    grid = checked_grid(costmap)

    check(
        "Official costmap metadata",
        hasattr(costmap, "metadata"),
    )

    check(
        "Official costmap data",
        hasattr(costmap, "data"),
    )

    check(
        "Costmap dimensions",
        len(costmap.data) == grid.width * grid.height,
        f"{grid.width} x {grid.height}",
    )

    check(
        "Official grid resolution",
        abs(grid.resolution - 0.5) < 1e-9,
        f"{grid.resolution} m",
    )

    print(f"Free cells: {grid.free_count}")
    print(f"Robots: {len(case.robots)}")

except Exception as error:

    check("Official planning case", False, error)
    traceback.print_exc()


# =====================================================
# 5. Grid-to-costmap round trip
# =====================================================

print("\n===== COSTMAP ROUND-TRIP CHECK =====")

if grid is not None:

    try:
        converted_costmap = grid.as_costmap()
        converted_grid = checked_grid(converted_costmap)

        check(
            "Round-trip dimensions",
            converted_grid.width == grid.width
            and converted_grid.height == grid.height,
        )

        check(
            "Round-trip resolution",
            abs(
                converted_grid.resolution
                - grid.resolution
            ) < 1e-9,
        )

        check(
            "Round-trip free cells",
            converted_grid.free_count == grid.free_count,
        )

        check(
            "Round-trip costmap data",
            list(converted_costmap.data)
            == list(costmap.data),
        )

    except Exception as error:

        check("Grid-to-costmap conversion", False, error)
        traceback.print_exc()


# =====================================================
# 6. Baseline schedule reproduction
# =====================================================

print("\n===== BASELINE REPRODUCTION =====")

baseline = {}

if case is not None and grid is not None:

    try:
        starts = {
            name: robot.start
            for name, robot in case.robots.items()
        }

        goals = {
            name: robot.goal
            for name, robot in case.robots.items()
        }

        required_separation = 0.4242640687119285

        solver = CBS(
            nav2_cost_map=costmap,
            starts=starts,
            goals=goals,
            low_level=space_time_a_star,
            max_expansions=10000,
            min_separation_m=required_separation,
        )

        paths = solver.plan()

        check(
            "CBS solution exists",
            paths is not None,
        )

        if paths is not None:

            conflict = detect_conflict(
                paths,
                step_m=grid.resolution,
                min_separation_m=required_separation,
            )

            check(
                "CBS solution is conflict-free",
                conflict is None,
                conflict,
            )

            soc = sum(
                len(path) - 1
                for path in paths.values()
            )

            makespan = max(
                len(path) - 1
                for path in paths.values()
            )

            check(
                "Baseline SOC",
                soc == 22,
                soc,
            )

            check(
                "Baseline makespan",
                makespan == 12,
                makespan,
            )

            saved_paths = read_schedule(
                str(ROOT / "results" / "schedule.json"),
                case,
            )

            reproduced = paths == saved_paths

            check(
                "Saved schedule reproduced",
                reproduced,
            )

            baseline = {
                "soc": soc,
                "makespan": makespan,
                "required_separation_m": required_separation,
                "conflict_free": conflict is None,
                "saved_schedule_reproduced": reproduced,
            }

    except SearchLimitReached as error:

        check("Baseline search budget", False, error)

    except Exception as error:

        check("Baseline reproduction", False, error)
        traceback.print_exc()


# =====================================================
# 7. Export preflight results
# =====================================================

passed = sum(
    item["status"] == "PASS"
    for item in checks
)

failed = sum(
    item["status"] == "FAIL"
    for item in checks
)

summary = {
    "version": "1.0",
    "timestamp": datetime.now().isoformat(),
    "python": platform.python_version(),
    "platform": platform.platform(),
    "checks": checks,
    "interfaces": interfaces,
    "protected_file_hashes": hashes,
    "baseline": baseline,
    "passed": passed,
    "failed": failed,
    "status": "PASS" if failed == 0 else "FAIL",
}

summary_path = OUTPUT / "00_preflight_summary.json"

summary_path.write_text(
    json.dumps(summary, indent=2),
    encoding="utf-8",
)

hash_path = OUTPUT / "00_protected_files.sha256"

hash_path.write_text(
    "".join(
        f"{digest}  {name}\n"
        for name, digest in hashes.items()
    ),
    encoding="utf-8",
)


# =====================================================
# 8. Final result
# =====================================================

print("\n===== PREFLIGHT SUMMARY =====")

print(f"Total checks: {len(checks)}")
print(f"Passed: {passed}")
print(f"Failed: {failed}")

print(f"JSON: {summary_path}")
print(f"Hashes: {hash_path}")

if failed == 0:
    print("\nM7 PREFLIGHT: PASS")
else:
    print("\nM7 PREFLIGHT: REVIEW REQUIRED")

sys.exit(0 if failed == 0 else 1)
