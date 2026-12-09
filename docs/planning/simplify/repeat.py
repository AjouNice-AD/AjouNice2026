#!/usr/bin/env python3
"""Run the current installed candidate until it passes 029 twice consecutively."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

from run import ROOT, write_json


RUNS = ROOT / "planner_logs/analysis/planning_simplify_runs"


def error_signature(error):
    message = error["message"]
    if message.startswith("Invalid MPT QP bounds at row "):
        message = "Invalid MPT QP bounds"
    return error["node"], message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("label")
    parser.add_argument("--install", required=True, type=Path)
    parser.add_argument("--baseline", required=True, type=Path, action="append")
    parser.add_argument("--evidence", required=True, type=Path)
    parser.add_argument("--attempts", type=int, default=6)
    parser.add_argument("--clean-build", action="store_true")
    parser.add_argument("--extra-topic", action="append", default=[])
    args = parser.parse_args()
    if args.attempts < 2:
        parser.error("--attempts must allow two consecutive passes")
    if args.evidence.exists():
        parser.error("--evidence must be a new path")

    baseline_errors = {
        error_signature(error)
        for baseline in args.baseline
        for error in json.loads((baseline / "summary.json").read_text())["ros_errors"]
    }
    args.evidence.parent.mkdir(parents=True, exist_ok=True)
    results = {"baseline_runs": [str(p) for p in args.baseline], "runs": [], "status": "RUNNING"}
    consecutive = 0
    for attempt in range(1, args.attempts + 1):
        label = f"{args.label}_{attempt:02d}"
        existing = set(RUNS.glob(f"*_{label}"))
        command = [
            sys.executable, str(Path(__file__).with_name("run.py")), label,
            "--install", str(args.install.resolve()), "--execute",
        ]
        if attempt == 1 and args.clean_build:
            command.append("--clean-build")
        for topic in args.extra_topic:
            command.extend(("--extra-topic", topic))
        completed = subprocess.run(command, cwd=ROOT)
        created = sorted(set(RUNS.glob(f"*_{label}")) - existing)
        record = {"run": str(created[0]) if len(created) == 1 else None,
                  "exit_code": completed.returncode}
        results["runs"].append(record)
        summary = created[0] / "summary.json" if len(created) == 1 else None
        if summary is None or not summary.is_file():
            results["status"] = "INFRASTRUCTURE_REVIEW"
            break

        data = json.loads(summary.read_text())
        record.update(data)
        record["new_ros_errors"] = [
            error for error in data.get("ros_errors", [])
            if error_signature(error) not in baseline_errors
        ]
        if (data["status"] == "INCOMPLETE" or data.get("missing_topics") or data.get("fatal_count")):
            results["status"] = "INFRASTRUCTURE_REVIEW"
            break
        if data["status"] == "PASS" and completed.returncode == 0 and not record["new_ros_errors"]:
            consecutive += 1
            if consecutive == 2:
                results["status"] = "CONSECUTIVE_PASSES"
                break
        else:
            consecutive = 0
        write_json(args.evidence, results)
    if results["status"] == "RUNNING":
        results["status"] = "REVIEW"
    write_json(args.evidence, results)
    print(f"{results['status']} {args.evidence}", flush=True)
    return 0 if results["status"] == "CONSECUTIVE_PASSES" else 1


if __name__ == "__main__":
    sys.exit(main())
