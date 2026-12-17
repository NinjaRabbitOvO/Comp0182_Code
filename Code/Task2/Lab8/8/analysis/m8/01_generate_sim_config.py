"""
M8.1 - Automatic CBS Simulation Configuration Generator
"""

import csv
import json
import math
import sys
from pathlib import Path

import yaml


# =====================================================
# 1. Project configuration
# =====================================================

ROOT = Path(__file__).resolve().parents[2]

sys.path.insert(0, str(ROOT))

from scripts.planning_case import load_case
from scripts.schedule_io import read_schedule


VERSION = "1.0"

SCHEDULE_FILE = ROOT / "results/schedule.json"

CONFIG_FILE = ROOT / "config/extension_robots.yaml"

OUTPUT_DIR = ROOT / "results/m8"

VERIFY_DIR = OUTPUT_DIR / "verification"

WORLD_JSON = OUTPUT_DIR / "01_world_schedule.json"

WORLD_CSV = OUTPUT_DIR / "01_world_schedule.csv"

SUMMARY_FILE = VERIFY_DIR / "01_sim_config_summary.json"

REQUIRED_SEPARATION = math.sqrt(2.0) * 0.30

ROBOT_NAMES = {
    "A": "tb_lab8_a",
    "B": "tb_lab8_b",
}


# =====================================================
# 2. Utility functions
# =====================================================

def require(condition, message):

    if not condition:
        raise RuntimeError(message)


def initial_yaw(points):

    x0, y0 = points[0]

    for x, y in points[1:]:

        dx = x - x0
        dy = y - y0

        if math.hypot(dx, dy) > 1e-9:

            return math.atan2(dy, dx)

    return 0.0


def clean_point(point):

    return [
        round(float(point[0]), 9),
        round(float(point[1]), 9),
    ]


# =====================================================
# 3. Main configuration generator
# =====================================================

def main():

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True
    )

    VERIFY_DIR.mkdir(
        parents=True,
        exist_ok=True
    )

    print("=" * 65)
    print("M8 SIMULATION CONFIGURATION GENERATOR")
    print(f"Version: {VERSION}")
    print("=" * 65)

    # -------------------------------------------------
    # Load original CBS schedule
    # -------------------------------------------------

    case = load_case()

    paths = read_schedule(
        str(SCHEDULE_FILE),
        case
    )

    require(
        set(paths) == set(ROBOT_NAMES),
        "Unexpected robot identifiers"
    )

    require(
        all(paths.values()),
        "Empty robot path"
    )

    grid = case.grid

    makespan = max(
        len(path) - 1
        for path in paths.values()
    )

    soc = sum(
        len(path) - 1
        for path in paths.values()
    )

    require(
        soc == 22,
        f"Unexpected SOC: {soc}"
    )

    require(
        makespan == 12,
        f"Unexpected makespan: {makespan}"
    )

    print()
    print("===== INPUT VALIDATION =====")
    print(f"Robots: {len(paths)}")
    print(f"Grid: {grid.width} x {grid.height}")
    print(f"Resolution: {grid.resolution} m")
    print(f"SOC: {soc}")
    print(f"Makespan: {makespan}")
    print("Input validation: PASS")

    robots = []

    world_paths = {}

    robot_summary = {}

    total_moves = 0

    total_waits = 0

    # -------------------------------------------------
    # Convert paths to map coordinates
    # -------------------------------------------------

    print()
    print("===== ROBOT CONFIGURATION =====")

    for agent, path in sorted(paths.items()):

        require(
            all(grid.passable(cell) for cell in path),
            f"{agent}: blocked cell in path"
        )

        points = [
            clean_point(grid.cell_to_map(cell))
            for cell in path
        ]

        yaw = initial_yaw(points)

        moves = sum(
            a != b
            for a, b in zip(path, path[1:])
        )

        waits = sum(
            a == b
            for a, b in zip(path, path[1:])
        )

        total_moves += moves

        total_waits += waits

        robot = {
            "robot_name": ROBOT_NAMES[agent],
            "x": points[0][0],
            "y": points[0][1],
            "yaw": round(yaw, 9),
        }

        robots.append(robot)

        world_paths[agent] = points

        robot_summary[agent] = {
            "robot_name": ROBOT_NAMES[agent],
            "start_cell": list(path[0]),
            "goal_cell": list(path[-1]),
            "start_map": points[0],
            "goal_map": points[-1],
            "yaw_rad": yaw,
            "yaw_deg": math.degrees(yaw),
            "moves": moves,
            "waits": waits,
            "arrival_step": len(path) - 1,
        }

        print()
        print(f"Robot {agent}")
        print(f"  Name: {ROBOT_NAMES[agent]}")
        print(f"  Start: {points[0]}")
        print(f"  Goal: {points[-1]}")
        print(f"  Yaw (rad): {yaw:.9f}")
        print(f"  Yaw (deg): {math.degrees(yaw):.3f}")
        print(f"  Moves: {moves}")
        print(f"  Waits: {waits}")

    require(
        total_moves == 20,
        "Unexpected total moves"
    )

    require(
        total_waits == 2,
        "Unexpected total waits"
    )

    # -------------------------------------------------
    # Validate initial and final separation
    # -------------------------------------------------

    start_separation = math.dist(
        world_paths["A"][0],
        world_paths["B"][0]
    )

    goal_separation = math.dist(
        world_paths["A"][-1],
        world_paths["B"][-1]
    )

    require(
        start_separation >= REQUIRED_SEPARATION,
        "Unsafe initial separation"
    )

    require(
        goal_separation >= REQUIRED_SEPARATION,
        "Unsafe final separation"
    )

    print()
    print("===== ENDPOINT SAFETY =====")
    print(
        f"Required separation: "
        f"{REQUIRED_SEPARATION:.9f} m"
    )
    print(
        f"Initial separation: "
        f"{start_separation:.9f} m"
    )
    print(
        f"Final separation: "
        f"{goal_separation:.9f} m"
    )
    print("Endpoint safety: PASS")

    # -------------------------------------------------
    # Generate Gazebo configuration
    # -------------------------------------------------

    CONFIG_FILE.parent.mkdir(
        parents=True,
        exist_ok=True
    )

    yaml_content = (
        "# Automatically generated from CBS schedule.\n"
        "# Position: metres. Yaw: radians.\n"
        "# Generated by M8.1 configuration generator.\n\n"
        + yaml.safe_dump(
            robots,
            sort_keys=False,
            default_flow_style=False
        )
    )

    if CONFIG_FILE.exists():

        existing = yaml.safe_load(
            CONFIG_FILE.read_text()
        )

        require(
            existing == robots,
            "Existing configuration differs; "
            "back it up before regeneration"
        )

    else:

        CONFIG_FILE.write_text(
            yaml_content,
            encoding="utf-8"
        )

    # -------------------------------------------------
    # Independently read back YAML
    # -------------------------------------------------

    loaded_robots = yaml.safe_load(
        CONFIG_FILE.read_text()
    )

    require(
        loaded_robots == robots,
        "YAML read-back mismatch"
    )

    require(
        len(loaded_robots) == 2,
        "Unexpected robot count"
    )

    require(
        len({
            r["robot_name"]
            for r in loaded_robots
        }) == 2,
        "Duplicate robot names"
    )

    print()
    print("===== YAML VALIDATION =====")
    print(CONFIG_FILE)
    print("YAML read-back: PASS")

    # -------------------------------------------------
    # Export map-coordinate schedule
    # -------------------------------------------------

    rows = []

    for agent, path in sorted(paths.items()):

        points = world_paths[agent]

        for step in range(makespan + 1):

            index = min(
                step,
                len(path) - 1
            )

            cell = path[index]

            x, y = points[index]

            if step == 0:

                action = "START"

            elif step >= len(path):

                action = "PARKED"

            elif path[step] == path[step - 1]:

                action = "WAIT"

            else:

                action = "MOVE"

            rows.append({
                "agent": agent,
                "robot_name": ROBOT_NAMES[agent],
                "step": step,
                "cell_x": cell[0],
                "cell_y": cell[1],
                "map_x_m": x,
                "map_y_m": y,
                "action": action,
            })

    require(
        len(rows) == 26,
        "Unexpected schedule row count"
    )

    world_data = {
        "version": VERSION,
        "coordinate_frame": "map",
        "position_unit": "m",
        "time_unit": "logical_step",
        "resolution_m": grid.resolution,
        "required_separation_m": REQUIRED_SEPARATION,
        "soc": soc,
        "makespan": makespan,
        "robots": robot_summary,
        "world_paths": world_paths,
        "timeline": rows,
    }

    WORLD_JSON.write_text(
        json.dumps(
            world_data,
            indent=2,
            allow_nan=False
        ),
        encoding="utf-8"
    )

    with WORLD_CSV.open(
        "w",
        newline="",
        encoding="utf-8"
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(rows[0].keys())
        )

        writer.writeheader()

        writer.writerows(rows)

    # -------------------------------------------------
    # Export verification summary
    # -------------------------------------------------

    summary = {
        "version": VERSION,
        "status": "PASS",
        "robot_count": len(robots),
        "total_moves": total_moves,
        "total_waits": total_waits,
        "soc": soc,
        "makespan": makespan,
        "required_separation_m": REQUIRED_SEPARATION,
        "initial_separation_m": start_separation,
        "final_separation_m": goal_separation,
        "timeline_rows": len(rows),
        "robots": robot_summary,
        "yaml_readback": True,
        "output_files": [
            str(CONFIG_FILE.relative_to(ROOT)),
            str(WORLD_JSON.relative_to(ROOT)),
            str(WORLD_CSV.relative_to(ROOT)),
        ],
    }

    SUMMARY_FILE.write_text(
        json.dumps(
            summary,
            indent=2,
            allow_nan=False
        ),
        encoding="utf-8"
    )

    print()
    print("===== OUTPUT FILE CHECK =====")

    for file in (
        CONFIG_FILE,
        WORLD_JSON,
        WORLD_CSV,
        SUMMARY_FILE
    ):

        require(
            file.is_file()
            and file.stat().st_size > 0,
            f"Missing output: {file}"
        )

        print(
            f"PASS: {file.relative_to(ROOT)} "
            f"| {file.stat().st_size} bytes"
        )

    print()
    print("===== FINAL VALIDATION =====")
    print(f"Robots: {len(robots)}")
    print(f"Timeline rows: {len(rows)}")
    print(f"Total moves: {total_moves}")
    print(f"Total waits: {total_waits}")
    print(f"SOC: {soc}")
    print(f"Makespan: {makespan}")
    print()
    print("M8 SIMULATION CONFIGURATION: PASS")


if __name__ == "__main__":

    main()
