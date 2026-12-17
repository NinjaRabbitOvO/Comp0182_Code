"""Lab 8 - Automated planning and replay generation."""

from pathlib import Path
from datetime import datetime

import csv
import json
import shutil
import subprocess
import sys
import time


# =====================================================
# 1. Configuration
# =====================================================

ROOT = Path(__file__).resolve().parents[1]

RESULTS = ROOT / "results"

VERIFICATION = RESULTS / "verification"

REPLAYS = RESULTS / "replays"

VERIFICATION.mkdir(parents=True, exist_ok=True)
REPLAYS.mkdir(parents=True, exist_ok=True)


# =====================================================
# 2. Planning task matrix
# =====================================================

TASKS = [

    {
        "id": "P01",
        "name": "Independent Planning",
        "command": ["make", "baseline"],
        "outputs": ["independent.html"],
    },

    {
        "id": "P02",
        "name": "Conflict Detection",
        "command": [
            "make", "branches", "PART=detect"
        ],
        "outputs": ["independent_branches.html"],
    },

    {
        "id": "P03",
        "name": "Conflict Splitting",
        "command": [
            "make", "branches", "PART=split"
        ],
        "outputs": ["independent_branches.html"],
    },

    {
        "id": "P04",
        "name": "Local Replanning",
        "command": ["make", "branches"],
        "outputs": ["independent_branches.html"],
    },

    {
        "id": "P05",
        "name": "Full CBS Planning",
        "command": ["make", "plan"],
        "outputs": [
            "schedule.json",
            "schedule.html",
        ],
    },
]


# =====================================================
# 3. Execute a planning task
# =====================================================

def run_task(task):

    task_id = task["id"]

    print("\n" + "=" * 60)
    print(f"{task_id}: {task['name']}")
    print("Command:", " ".join(task["command"]))

    # Remove previous expected outputs so stale files
    # cannot be mistaken for newly generated results.
    for filename in task["outputs"]:

        source = RESULTS / filename

        if source.exists():
            source.unlink()

    start = time.perf_counter()

    try:

        process = subprocess.run(
            task["command"],
            cwd=ROOT,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=600,
        )

        output = process.stdout or ""
        returncode = process.returncode

    except subprocess.TimeoutExpired as error:

        output = error.stdout or ""

        if isinstance(output, bytes):
            output = output.decode(errors="replace")

        output += "\nERROR: Planning timeout\n"
        returncode = 124

    except OSError as error:

        output = str(error)
        returncode = 127

    elapsed = time.perf_counter() - start

    print(output)

    log_file = VERIFICATION / f"{task_id}_planning.log"

    log_file.write_text(
        output,
        encoding="utf-8",
    )

    # -------------------------------------------------
    # 4. Verify generated files
    # -------------------------------------------------

    generated = []
    missing = []

    for filename in task["outputs"]:

        source = RESULTS / filename

        if (
            not source.is_file()
            or source.stat().st_size == 0
        ):

            missing.append(filename)
            continue

        destination = REPLAYS / f"{task_id}_{filename}"

        shutil.copy2(source, destination)

        generated.append(
            str(destination.relative_to(ROOT))
        )

        print(
            f"Generated: {destination.name} "
            f"({destination.stat().st_size} bytes)"
        )

    passed = (
        returncode == 0
        and not missing
    )

    status = "PASS" if passed else "FAIL"

    print(f"Status: {status}")
    print(f"Elapsed: {elapsed:.6f} s")

    if missing:
        print(f"Missing outputs: {missing}")

    return {
        "task_id": task_id,
        "name": task["name"],
        "status": status,
        "elapsed_s": round(elapsed, 6),
        "returncode": returncode,
        "generated": generated,
        "missing": missing,
        "log_file": str(log_file.relative_to(ROOT)),
    }


# =====================================================
# 5. Execute planning matrix
# =====================================================

print("=" * 60)
print("LAB 8 PLANNING GENERATION V1.0")
print("=" * 60)

print(f"Time: {datetime.now().isoformat()}")
print(f"Root: {ROOT}")

records = []

for task in TASKS:

    record = run_task(task)

    records.append(record)

    # Stop when an earlier stage fails.
    if record["status"] != "PASS":

        print("\nPlanning pipeline stopped.")
        break


# =====================================================
# 6. Export planning results
# =====================================================

json_file = VERIFICATION / "02_planning_summary.json"

json_file.write_text(
    json.dumps(records, indent=2),
    encoding="utf-8",
)

csv_file = VERIFICATION / "02_planning_summary.csv"

with csv_file.open(
    "w",
    newline="",
    encoding="utf-8",
) as file:

    writer = csv.DictWriter(
        file,
        fieldnames=[
            "task_id",
            "name",
            "status",
            "elapsed_s",
            "returncode",
            "generated",
            "missing",
            "log_file",
        ],
    )

    writer.writeheader()

    for record in records:

        row = record.copy()

        row["generated"] = "; ".join(
            record["generated"]
        )

        row["missing"] = "; ".join(
            record["missing"]
        )

        writer.writerow(row)


# =====================================================
# 7. Final summary
# =====================================================

print("\n===== PLANNING SUMMARY =====")

for record in records:

    print(
        f"{record['task_id']} | "
        f"{record['name']:<22} | "
        f"{record['status']:<4} | "
        f"{record['elapsed_s']:.6f} s"
    )

passed = sum(
    record["status"] == "PASS"
    for record in records
)

failed = sum(
    record["status"] == "FAIL"
    for record in records
)

pending = len(TASKS) - len(records)

print("\n===== FINAL RESULT =====")

print(f"Total tasks: {len(TASKS)}")
print(f"Passed: {passed}")
print(f"Failed: {failed}")
print(f"Pending: {pending}")

print(f"CSV: {csv_file}")
print(f"JSON: {json_file}")
print(f"Replays: {REPLAYS}")

success = (
    passed == len(TASKS)
    and failed == 0
)

if success:

    print("\nPLANNING GENERATION: PASS")

else:

    print("\nPLANNING GENERATION: FAIL")

sys.exit(0 if success else 1)
