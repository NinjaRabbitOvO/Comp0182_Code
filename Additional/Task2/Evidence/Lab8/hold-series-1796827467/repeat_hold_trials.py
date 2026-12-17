"""Record independent delayed Gazebo trials, stopping at the first A hold fault."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import time


def main():
    batch = Path("results") / f"hold-series-{int(time.time())}"
    batch.mkdir()
    print(batch, flush=True)
    trials = []
    motion_runs = 0
    startup_failures = 0
    while motion_runs < 5 and startup_failures < 3:
        attempt = len(trials) + 1
        runner_log = batch / f"attempt-{attempt:02d}.log"
        with runner_log.open("w") as out:
            proc = subprocess.Popen(
                [sys.executable, "-u", "run_gazebo_check.py", "delayed", "--record", "--rviz"],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
            first = proc.stdout.readline()
            out.write(first)
            out.flush()
            run = Path(first.strip())
            print(f"Attempt {attempt}: {run}", flush=True)
            for line in proc.stdout:
                out.write(line)
                out.flush()
            rc = proc.wait()
        log_file = run / "execution.log"
        log = log_file.read_text(errors="replace") if log_file.exists() else ""
        moved = "release " in log
        trace = run / "hold_checks.csv"
        hit = "RuntimeError: A moved while holding" in log
        if trace.is_file():
            with trace.open() as stream:
                hit |= any(r["held"] == "A" and r["violation"] == "1" for r in csv.DictReader(stream))
        if moved:
            motion_runs += 1
            startup_failures = 0
        else:
            startup_failures += 1
        if hit:
            status = "A_HOLD_FAULT"
        elif rc == 0 and "GAZEBO PASS" in log:
            status = "PASS"
        elif moved:
            status = "OTHER_EXECUTION_FAILURE"
        else:
            status = "PRE_MOTION_FAILURE"
        result = dict(attempt=attempt, run=str(run), status=status, returncode=rc,
                      motion_run=motion_runs if moved else None)
        trials.append(result)
        (batch / "index.json").write_text(json.dumps(trials, indent=2)+"\n")
        print(result, flush=True)
        if trace.is_file() and (run / "bag/metadata.yaml").is_file():
            with (batch / f"analysis-{attempt:02d}.log").open("w") as out:
                subprocess.run([sys.executable, "analyse_recording.py", str(run)], stdout=out,
                               stderr=subprocess.STDOUT, check=True)
        if hit or motion_runs >= 5 or startup_failures >= 3:
            break
        # Give lifecycle service discovery time to forget the preceding simulation.
        time.sleep(15)


if __name__ == "__main__":
    main()
