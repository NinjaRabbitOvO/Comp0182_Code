"""Lab 8 - Automated regression testing."""

from pathlib import Path
from datetime import datetime

import csv
import json
import os
import re
import subprocess
import sys
import time


# =====================================================
# 1. Configuration
# =====================================================

ROOT = Path(__file__).resolve().parents[1]

RESULTS = ROOT / "results" / "verification"

RESULTS.mkdir(parents=True, exist_ok=True)

ENV = os.environ.copy()

ENV["TEST_CLEARANCE"] = "1"

ENV["TASK2_PLANNER"] = "exercises"


# =====================================================
# 2. Test matrix
# =====================================================

TESTS = [

    (
        "T01",
        "Space-Time A*",
        ["make", "check", "PART=space_time"],
    ),

    (
        "T02",
        "Conflict Detection",
        ["make", "check", "PART=detect"],
    ),

    (
        "T03",
        "Conflict Splitting",
        ["make", "check", "PART=split"],
    ),

    (
        "T04",
        "Local Replanning",
        [
            sys.executable,
            "-m",
            "unittest",
            "tests.test_cbs.ReplanTests",
            "-v",
        ],
    ),

    (
        "T05",
        "CBS Search",
        ["make", "check", "PART=cbs"],
    ),

    (
        "T06",
        "Full Regression",
        ["make", "check"],
    ),
]


# =====================================================
# 3. Execute a test group
# =====================================================

def run_test(test_id, name, command):

    print("\n" + "=" * 60)

    print(f"{test_id}: {name}")

    print("Command:", " ".join(command))

    start = time.perf_counter()

    try:

        process = subprocess.run(
            command,
            cwd=ROOT,
            env=ENV,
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

        output += "\nERROR: Test timeout\n"

        returncode = 124

    except OSError as error:

        output = str(error)

        returncode = 127

    elapsed = time.perf_counter() - start

    # Extract the number of executed test methods.
    match = re.search(
        r"Ran\s+(\d+)\s+tests?",
        output,
    )

    test_count = (
        int(match.group(1))
        if match
        else 0
    )

    skipped_match = re.search(
        r"skipped=(\d+)",
        output,
    )

    skipped = (
        int(skipped_match.group(1))
        if skipped_match
        else 0
    )

    passed = (
        returncode == 0
        and test_count > 0
        and re.search(
            r"^OK(?:\s|\(|$)",
            output,
            re.MULTILINE,
        ) is not None
    )

    status = "PASS" if passed else "FAIL"

    log_file = RESULTS / f"{test_id}_test.log"

    log_file.write_text(
        output,
        encoding="utf-8",
    )

    print(output)

    print(f"Status: {status}")
    print(f"Tests: {test_count}")
    print(f"Skipped: {skipped}")
    print(f"Elapsed: {elapsed:.3f} s")

    return {
        "test_id": test_id,
        "name": name,
        "status": status,
        "tests": test_count,
        "skipped": skipped,
        "elapsed_s": round(elapsed, 6),
        "returncode": returncode,
        "log_file": str(log_file.relative_to(ROOT)),
    }


# =====================================================
# 4. Execute test matrix
# =====================================================

print("=" * 60)
print("LAB 8 AUTOMATED REGRESSION V1.0")
print("=" * 60)

print(f"Time: {datetime.now().isoformat()}")
print(f"Root: {ROOT}")
print("Footprint tests: ENABLED")

records = []

for test_id, name, command in TESTS:

    record = run_test(
        test_id,
        name,
        command,
    )

    records.append(record)


# =====================================================
# 5. Export results
# =====================================================

csv_file = RESULTS / "01_test_summary.csv"

with csv_file.open(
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

json_file = RESULTS / "01_test_summary.json"

json_file.write_text(
    json.dumps(records, indent=2),
    encoding="utf-8",
)


# =====================================================
# 6. Final report
# =====================================================

print("\n===== REGRESSION SUMMARY =====")

for record in records:

    print(
        f"{record['test_id']} | "
        f"{record['name']:<22} | "
        f"{record['status']:<4} | "
        f"{record['tests']:>3} tests | "
        f"{record['elapsed_s']:.3f} s"
    )

passed = sum(
    record["status"] == "PASS"
    for record in records
)

failed = len(records) - passed

print("\n===== FINAL RESULT =====")

print(f"Test groups: {len(records)}")
print(f"Passed groups: {passed}")
print(f"Failed groups: {failed}")

print(f"CSV: {csv_file}")
print(f"JSON: {json_file}")

if failed == 0:

    print("\nFULL REGRESSION: PASS")

else:

    print("\nFULL REGRESSION: FAIL")

sys.exit(0 if failed == 0 else 1)
