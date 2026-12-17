"""Lab 8 - Environment and implementation verification."""

from pathlib import Path
from datetime import datetime

import ast
import importlib
import json
import platform
import shutil
import subprocess
import sys


# =====================================================
# 1. Configuration
# =====================================================

ROOT = Path(__file__).resolve().parents[1]

RESULTS = ROOT / "results" / "verification"

RESULTS.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT))

records = []


# =====================================================
# 2. Reporting interface
# =====================================================

def report(name, passed, detail=""):

    status = "PASS" if passed else "FAIL"

    records.append({
        "name": name,
        "status": status,
        "detail": str(detail),
    })

    print(f"{status}: {name}")

    if detail:
        print(f"      {detail}")


# =====================================================
# 3. Environment information
# =====================================================

print("=" * 60)
print("LAB 8 ENVIRONMENT VERIFICATION V1.0")
print("=" * 60)

print(f"Time: {datetime.now().isoformat()}")
print(f"Root: {ROOT}")
print(f"Python: {sys.version.split()[0]}")
print(f"Platform: {platform.platform()}")


# =====================================================
# 4. Required files
# =====================================================

print("\n===== REQUIRED FILES =====")

required_files = [
    "Makefile",
    "README.md",
    "config/endpoints.yaml",
    "config/nav_tuning.yaml",
    "maps/arena.yaml",
    "exercises/space_time_astar.py",
    "exercises/conflicts.py",
    "exercises/cbs.py",
    "exercises/supplied/grid.py",
    "exercises/supplied/paths.py",
    "exercises/supplied/constraints.py",
    "exercises/supplied/planner_api.py",
    "scripts/planning_case.py",
    "scripts/schedule_io.py",
    "scripts/plan_view.py",
    "scripts/plan_view.html",
    "tests/test_space_time.py",
    "tests/test_conflicts.py",
    "tests/test_cbs.py",
]

for filename in required_files:

    report(
        filename,
        (ROOT / filename).is_file(),
    )


# =====================================================
# 5. Required tools and dependencies
# =====================================================

print("\n===== DEPENDENCIES =====")

report(
    "GNU Make",
    shutil.which("make") is not None,
)

for module_name in ["yaml", "cv2"]:

    try:

        module = importlib.import_module(module_name)

        version = getattr(
            module,
            "__version__",
            "available",
        )

        report(module_name, True, version)

    except Exception as error:

        report(module_name, False, error)


# =====================================================
# 6. Python syntax verification
# =====================================================

print("\n===== PYTHON SYNTAX =====")

exercise_files = [
    "exercises/space_time_astar.py",
    "exercises/conflicts.py",
    "exercises/cbs.py",
]

for filename in exercise_files:

    try:

        result = subprocess.run(
            [
                sys.executable,
                "-m",
                "py_compile",
                str(ROOT / filename),
            ],
            capture_output=True,
            text=True,
            cwd=ROOT,
        )

        report(
            filename,
            result.returncode == 0,
            result.stderr.strip(),
        )

    except Exception as error:

        report(filename, False, error)


# =====================================================
# 7. Required algorithm functions
# =====================================================

print("\n===== IMPLEMENTATION CHECK =====")

required_functions = {
    "exercises/space_time_astar.py": [
        "space_time_a_star",
    ],

    "exercises/conflicts.py": [
        "vertex_conflict",
        "edge_conflict",
        "cross_conflict",
        "clearance_conflict",
        "detect_conflict",
        "conflict_to_constraint",
    ],

    "exercises/cbs.py": [
        "CBS.root_node",
        "CBS.replan_child",
        "CBS.plan",
    ],
}


def contains_placeholder(node):

    body = list(node.body)

    # Remove the leading docstring.
    if (
        body
        and isinstance(body[0], ast.Expr)
        and isinstance(body[0].value, ast.Constant)
        and isinstance(body[0].value.value, str)
    ):
        body = body[1:]

    if not body:
        return True

    if all(isinstance(item, ast.Pass) for item in body):
        return True

    for item in ast.walk(node):

        if isinstance(item, ast.Raise):

            error = item.exc

            if isinstance(error, ast.Call):
                error = error.func

            if (
                isinstance(error, ast.Name)
                and error.id == "NotImplementedError"
            ):
                return True

        if (
            isinstance(item, ast.Expr)
            and isinstance(item.value, ast.Constant)
            and item.value.value is Ellipsis
        ):
            return True

    return False


for filename, names in required_functions.items():

    try:

        tree = ast.parse(
            (ROOT / filename).read_text(
                encoding="utf-8"
            )
        )

        functions = {}

        for node in tree.body:

            if isinstance(node, ast.FunctionDef):

                functions[node.name] = node

            elif isinstance(node, ast.ClassDef):

                for method in node.body:

                    if isinstance(method, ast.FunctionDef):

                        name = f"{node.name}.{method.name}"

                        functions[name] = method

        for name in names:

            node = functions.get(name)

            if node is None:

                report(
                    name,
                    False,
                    "Function not found",
                )

            elif contains_placeholder(node):

                report(
                    name,
                    False,
                    "Unfinished implementation detected",
                )

            else:

                report(
                    name,
                    True,
                    "Implementation present",
                )

    except Exception as error:

        report(filename, False, error)


# =====================================================
# 8. Planning case verification
# =====================================================

print("\n===== PLANNING CASE =====")

try:

    from scripts.planning_case import load_case
    from scripts.schedule_io import footprint_radius

    case = load_case()

    report("Load planning case", True)

    print(f"Grid width: {case.grid.width}")
    print(f"Grid height: {case.grid.height}")
    print(f"Free cells: {case.grid.free_count}")
    print(f"Resolution: {case.grid.resolution:.3f} m")

    print(
        f"Required separation: "
        f"{2 * footprint_radius():.6f} m"
    )

    for name, robot in sorted(case.robots.items()):

        print(
            f"Robot {name}: "
            f"{robot.start} -> {robot.goal}"
        )

        report(
            f"Robot {name} endpoints",
            case.grid.passable(robot.start)
            and case.grid.passable(robot.goal),
        )

except Exception as error:

    report("Load planning case", False, error)


# =====================================================
# 9. Final summary
# =====================================================

passed = sum(
    item["status"] == "PASS"
    for item in records
)

failed = len(records) - passed

summary = {
    "timestamp": datetime.now().isoformat(),
    "python": sys.version,
    "total": len(records),
    "passed": passed,
    "failed": failed,
    "checks": records,
}

output = RESULTS / "00_environment.json"

output.write_text(
    json.dumps(summary, indent=2),
    encoding="utf-8",
)

print("\n===== FINAL SUMMARY =====")

print(f"Total checks: {len(records)}")
print(f"Passed: {passed}")
print(f"Failed: {failed}")
print(f"Result file: {output}")

if failed == 0:

    print("\nENVIRONMENT VERIFICATION: PASS")

else:

    print("\nENVIRONMENT VERIFICATION: FAIL")

sys.exit(0 if failed == 0 else 1)
