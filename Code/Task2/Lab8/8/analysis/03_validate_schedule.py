"""Lab 8 - Independent schedule safety verification."""

from pathlib import Path
from datetime import datetime
from itertools import combinations

import csv
import json
import math
import sys


# =====================================================
# 1. Configuration
# =====================================================

ROOT = Path(__file__).resolve().parents[1]

RESULTS = ROOT / "results"
OUTPUT = RESULTS / "verification"

OUTPUT.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT))

from scripts.planning_case import load_case

from scripts.schedule_io import (
    read_schedule,
    footprint_radius,
)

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


# =====================================================
# 2. Initialise validation
# =====================================================

print("=" * 60)
print("LAB 8 SCHEDULE VALIDATION V1.0")
print("=" * 60)

print(f"Time: {datetime.now().isoformat()}")
print(f"Root: {ROOT}")

schedule_file = RESULTS / "schedule.json"

case = load_case()

grid = case.grid

step_m = grid.resolution

required_separation = 2 * footprint_radius()

print(f"Grid resolution: {step_m:.6f} m")
print(
    f"Required separation: "
    f"{required_separation:.6f} m"
)


# =====================================================
# 3. Official schedule validation
# =====================================================

print("\n===== OFFICIAL VALIDATION =====")

try:

    paths = read_schedule(
        str(schedule_file),
        case,
    )

    print("PASS: Official schedule validation")

except Exception as error:

    print(f"FAIL: {error}")

    sys.exit(1)


# =====================================================
# 4. Robot-level path statistics
# =====================================================

print("\n===== ROBOT PATH STATISTICS =====")

robot_records = []

for name, path in sorted(paths.items()):

    steps = len(path) - 1

    waits = 0
    moves = 0
    distance_m = 0.0

    for source, target in zip(
        path,
        path[1:],
    ):

        if source == target:

            waits += 1

        else:

            moves += 1

            distance_m += (
                math.dist(source, target)
                * step_m
            )

    record = {
        "robot": name,
        "start": str(path[0]),
        "goal": str(path[-1]),
        "steps": steps,
        "moves": moves,
        "waits": waits,
        "distance_m": round(distance_m, 6),
    }

    robot_records.append(record)

    print(f"\nRobot: {name}")
    print(f"  Start: {path[0]}")
    print(f"  Goal: {path[-1]}")
    print(f"  Steps: {steps}")
    print(f"  Moves: {moves}")
    print(f"  Waits: {waits}")
    print(f"  Distance: {distance_m:.6f} m")

    print(
        "  Path: "
        + " -> ".join(str(cell) for cell in path)
    )


# =====================================================
# 5. Global path statistics
# =====================================================

total_cost = sum(
    record["steps"]
    for record in robot_records
)

total_moves = sum(
    record["moves"]
    for record in robot_records
)

total_waits = sum(
    record["waits"]
    for record in robot_records
)

total_distance = sum(
    record["distance_m"]
    for record in robot_records
)

makespan = max(
    record["steps"]
    for record in robot_records
)


# =====================================================
# 6. Continuous safety analysis
# =====================================================

print("\n===== CONTINUOUS SAFETY ANALYSIS =====")

agent_pairs = list(
    combinations(sorted(paths), 2)
)

safety_records = []

minimum_separation = math.inf

minimum_step = None

minimum_pair = None

vertex_count = 0
edge_count = 0
cross_count = 0
clearance_count = 0

for step in range(makespan + 1):

    for agent_a, agent_b in agent_pairs:

        # Positions at the current time step
        a1 = position_at(
            paths[agent_a],
            step,
        )

        b1 = position_at(
            paths[agent_b],
            step,
        )

        # Positions at the previous time step
        previous_step = max(0, step - 1)

        a0 = position_at(
            paths[agent_a],
            previous_step,
        )

        b0 = position_at(
            paths[agent_b],
            previous_step,
        )

        # ---------------------------------------------
        # Discrete centre-to-centre separation
        # ---------------------------------------------

        endpoint_distance = (
            math.dist(a1, b1)
            * step_m
        )

        # ---------------------------------------------
        # Minimum distance during simultaneous motion
        # ---------------------------------------------

        continuous_distance = (
            minimum_distance(
                a0,
                a1,
                b0,
                b1,
            )
            * step_m
        )

        # ---------------------------------------------
        # Detect all conflict categories
        # ---------------------------------------------

        has_vertex = vertex_conflict(
            a1,
            b1,
        )

        has_edge = (
            step > 0
            and edge_conflict(
                a0,
                a1,
                b0,
                b1,
            )
        )

        has_cross = (
            step > 0
            and cross_conflict(
                a0,
                a1,
                b0,
                b1,
            )
        )

        has_clearance = footprints_overlap(
            continuous_distance,
            required_separation,
        )

        vertex_count += int(has_vertex)
        edge_count += int(has_edge)
        cross_count += int(has_cross)
        clearance_count += int(has_clearance)

        # ---------------------------------------------
        # Record the global minimum separation
        # ---------------------------------------------

        if continuous_distance < minimum_separation:

            minimum_separation = continuous_distance

            minimum_step = step

            minimum_pair = (
                agent_a,
                agent_b,
            )

        safety_margin = (
            continuous_distance
            - required_separation
        )

        safe = not any([
            has_vertex,
            has_edge,
            has_cross,
            has_clearance,
        ])

        record = {
            "step": step,
            "agent_a": agent_a,
            "agent_b": agent_b,
            "a_start": str(a0),
            "a_end": str(a1),
            "b_start": str(b0),
            "b_end": str(b1),
            "endpoint_distance_m": round(
                endpoint_distance, 9
            ),
            "continuous_distance_m": round(
                continuous_distance, 9
            ),
            "required_separation_m": round(
                required_separation, 9
            ),
            "safety_margin_m": round(
                safety_margin, 9
            ),
            "vertex_conflict": int(has_vertex),
            "edge_conflict": int(has_edge),
            "cross_conflict": int(has_cross),
            "clearance_conflict": int(has_clearance),
            "status": "PASS" if safe else "FAIL",
        }

        safety_records.append(record)

        print(
            f"Step {step:02d} | "
            f"{agent_a} / {agent_b} | "
            f"Distance: {continuous_distance:.6f} m | "
            f"Margin: {safety_margin:+.6f} m | "
            f"{record['status']}"
        )


# =====================================================
# 7. Cross-check with implemented conflict detector
# =====================================================

print("\n===== CONFLICT DETECTOR CROSS-CHECK =====")

conflict = detect_conflict(
    paths,
    step_m=step_m,
    min_separation_m=required_separation,
)

detector_passed = conflict is None

if detector_passed:

    print("PASS: No remaining conflict")

else:

    print(f"FAIL: {conflict}")


# =====================================================
# 8. Final safety decision
# =====================================================

total_conflicts = (
    vertex_count
    + edge_count
    + cross_count
    + clearance_count
)

has_pairs = bool(agent_pairs)

minimum_margin = (
    minimum_separation - required_separation
    if has_pairs
    else None
)

safe_schedule = (
    total_conflicts == 0
    and detector_passed
    and all(
        record["status"] == "PASS"
        for record in safety_records
    )
)

summary = {
    "timestamp": datetime.now().isoformat(),
    "robots": len(paths),
    "grid_resolution_m": step_m,
    "required_separation_m": required_separation,
    "total_cost": total_cost,
    "makespan": makespan,
    "total_moves": total_moves,
    "total_waits": total_waits,
    "total_distance_m": round(total_distance, 6),
    "minimum_separation_m": (
        minimum_separation
        if has_pairs
        else None
    ),
    "minimum_safety_margin_m": minimum_margin,
    "minimum_separation_step": minimum_step,
    "minimum_separation_pair": minimum_pair,
    "vertex_conflicts": vertex_count,
    "edge_conflicts": edge_count,
    "cross_conflicts": cross_count,
    "clearance_conflicts": clearance_count,
    "official_validation": "PASS",
    "conflict_detector": (
        "PASS" if detector_passed else "FAIL"
    ),
    "status": (
        "PASS" if safe_schedule else "FAIL"
    ),
}


# =====================================================
# 9. Export experiment data
# =====================================================

robot_csv = OUTPUT / "03_robot_statistics.csv"

with robot_csv.open(
    "w",
    newline="",
    encoding="utf-8",
) as file:

    writer = csv.DictWriter(
        file,
        fieldnames=list(robot_records[0].keys()),
    )

    writer.writeheader()

    writer.writerows(robot_records)


safety_csv = OUTPUT / "03_safety_timeline.csv"

with safety_csv.open(
    "w",
    newline="",
    encoding="utf-8",
) as file:

    if safety_records:

        writer = csv.DictWriter(
            file,
            fieldnames=list(safety_records[0].keys()),
        )

        writer.writeheader()

        writer.writerows(safety_records)


summary_json = OUTPUT / "03_validation_summary.json"

summary_json.write_text(
    json.dumps(summary, indent=2),
    encoding="utf-8",
)


# =====================================================
# 10. Final report
# =====================================================

print("\n===== FINAL VALIDATION SUMMARY =====")

print(f"Robots: {len(paths)}")
print(f"Total cost (SOC): {total_cost}")
print(f"Makespan: {makespan}")
print(f"Total moves: {total_moves}")
print(f"Total waits: {total_waits}")
print(f"Total distance: {total_distance:.6f} m")

print(
    f"Required separation: "
    f"{required_separation:.6f} m"
)

if has_pairs:

    print(
        f"Minimum separation: "
        f"{minimum_separation:.6f} m"
    )

    print(
        f"Minimum safety margin: "
        f"{minimum_margin:+.6f} m"
    )

    print(f"Minimum separation step: {minimum_step}")

    print(f"Minimum separation pair: {minimum_pair}")

else:

    print("Minimum separation: N/A")

print(f"Vertex conflicts: {vertex_count}")
print(f"Edge conflicts: {edge_count}")
print(f"Cross conflicts: {cross_count}")
print(f"Clearance conflicts: {clearance_count}")

print("\n===== OUTPUT FILES =====")

print(robot_csv)
print(safety_csv)
print(summary_json)

print(
    "\nSCHEDULE SAFETY VALIDATION: "
    + ("PASS" if safe_schedule else "FAIL")
)

sys.exit(0 if safe_schedule else 1)
