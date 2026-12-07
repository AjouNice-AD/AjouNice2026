#!/usr/bin/env python3
"""Prepare or execute one isolated 029 comparison run and inspect its evidence."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import subprocess
import uuid

import yaml

ROOT = Path(__file__).resolve().parents[3]
VALIDATOR = ROOT / "base_ws/src/planning_addons/planning_scenario_validator/config"
HISTORY = ROOT / "planner_logs/validation/full_course_competition_lap_261031_201910 (풀코스 최종본)"
CASE = HISTORY / "scenarios/full_source_mix_029.json"
CASE_HASH = "1d4b924039ccc0e5e9fcd172c9f14e74e56e83dbc7423b37688ee283bb02b3d1"
ROUTES = ROOT / "base_ws/src/planning_addons/competition_route_requester/config/kcity_v101_competition_route.yaml"
REQUEST_STATUS = "/competition_route_requester/request_status"
ROUTE = "/planning/mission_planning/route"
SCENARIO = "/planning/scenario_planning"
REQUIRED = (
    REQUEST_STATUS, ROUTE, "/Ego_topic", "/CollisionData", "/localization/kinematic_state",
    SCENARIO + "/velocity_smoother/trajectory", "/planning/trajectory",
    "/planning/validation_status", "/perception/object_recognition/objects",
    "/ctrl_cmd", "/rosout", "/diagnostics",
)
OPTIONAL = (
    SCENARIO + "/max_velocity_candidates", SCENARIO + "/clear_velocity_limit",
    SCENARIO + "/max_velocity", SCENARIO + "/current_max_velocity",
    "/planning/lane_change/executing",
)
FINISH = {"x": -58.25, "y": -535.82, "yaw_deg": -151.41730424680105, "half_width_m": 4.0}


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True).strip()


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n")


def prepare(label, install, extra, omit):
    if git("branch", "--show-current") != "planning/simplify":
        raise SystemExit("Use this runner on planning/simplify")
    if not re.fullmatch(r"[A-Za-z0-9_\-]+", label):
        raise SystemExit("Use only letters, numbers, underscores and hyphens in a run label")
    if hashlib.sha256(CASE.read_bytes()).hexdigest() != CASE_HASH:
        raise SystemExit(f"Unexpected scenario hash for {CASE}")
    if set(omit) & set(REQUIRED):
        raise SystemExit("Required evidence topics must remain enabled")
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%f")
    run = ROOT / "planner_logs/analysis/planning_simplify_runs" / f"{timestamp}_{label}"
    run.mkdir(parents=True, exist_ok=False)
    config = yaml.safe_load((VALIDATOR / "missions/full_course/base/sample_only.yaml").read_text())
    routes = yaml.safe_load(ROUTES.read_text())
    goal = routes["poses"]["goal_200210"]
    config["campaign_name"] = "full_course_029"
    config["scenarios"].update(directory=str(CASE.parent), include=[CASE.name], repeat=1)
    config["default_case"].update(goal={k: goal[k] for k in ("x", "y", "z", "yaw_deg")},
                                  waypoints=[], arrival_mode="pass_through")
    config["stack"].update(competition_route_requester=True, traffic_light_profile="legacy")
    config["morai"]["scenario_install_dir"] = str(install.resolve())
    validation = config.setdefault("validation", {})
    validation["finish_line"] = FINISH
    validation["localization_safety"] = {"enabled": True, "require_valid_gps": True}
    basic = json.loads((VALIDATOR / "internal/topic_profiles/basic.json").read_text())
    config["recording"].update(selected_topics=[
        topic for topic in dict.fromkeys(basic + list(REQUIRED) + list(OPTIONAL) + extra)
        if topic not in omit
    ])
    config["recording"]["video"]["enabled"] = False
    config["output_root"] = str(run / "validator")
    config["resume"] = False
    path = run / "config.yaml"
    path.write_text(yaml.safe_dump(config, sort_keys=False, allow_unicode=True))
    write_json(run / "input.json", {
        "git_sha": git("rev-parse", "HEAD"),
        "worktree": git("status", "--short"),
        "case_sha256": CASE_HASH,
        "route_uuids": {key: routes[key]["uuid"] for key in ("route_a", "route_b")},
        "required_topics": REQUIRED,
    })
    (run / "tracked.patch").write_text(git("diff", "--binary", "HEAD") + "\n")
    return run, path


def ordered(values, expected):
    position = 0
    for value in values:
        if value == expected[position]:
            position += 1
            if position == len(expected):
                return True
    return False


def clean_build(run):
    import rosgraph

    if rosgraph.is_master_online():
        raise SystemExit("Finish the active ROS session before replacing build/install outputs")
    with (run / "build.log").open("w") as log:
        checked = subprocess.run(
            ["/usr/bin/python3", "scripts/map/prepare_kcity_v101.py", "--check"],
            cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        if checked.returncode:
            return checked.returncode
        previous = run / "previous_planning_outputs"
        previous.mkdir()
        for name in ("build_isolated", "devel_isolated", "install_isolated"):
            path = ROOT / "planning_ws" / name
            if path.exists():
                path.rename(previous / name)
        completed = subprocess.run(["bash", "scripts/workspace/build_all.sh", "--clean"],
                                   cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    if completed.returncode:
        return completed.returncode
    with (run / "install_audit.json").open("w") as log:
        completed = subprocess.run(
            ["bash", "-c", "source scripts/workspace/source_aw149.sh && "
             "/usr/bin/python3 planning_ws/tools/audit_install.py"],
            cwd=ROOT, stdout=log)
    return completed.returncode


def audit(run):
    import rosbag

    bags = list((run / "validator").rglob("*.bag"))
    if len(bags) != 1:
        return {"status": "INCOMPLETE", "finished_bags": len(bags)}
    bag_path = bags[0]
    case_dir = bag_path.parent
    events_path = case_dir / "events.jsonl"
    result_path = bag_path.with_suffix(".json")
    if not events_path.is_file() or not result_path.is_file():
        return {"status": "INCOMPLETE", "bag": str(bag_path), "reason": "Missing events or result"}
    events = [json.loads(line) for line in events_path.read_text().splitlines()]
    finish = next((event for event in events if event["event"] == "FINISH_LINE_CROSSED"), None)
    finish_stamp = datetime.fromisoformat(finish["time"]).timestamp() if finish else float("inf")
    result = json.loads(result_path.read_text())
    reference = json.loads((run / "input.json").read_text())
    configured = reference["route_uuids"]
    verified, route_ids, error_messages = [], [], Counter()
    first_error = {}
    fatal_count = 0
    with rosbag.Bag(str(bag_path), skip_index=True) as bag:
        counts = {topic: info.message_count for topic, info in bag.get_type_and_topic_info().topics.items()}
        start = bag.get_start_time()
        for topic, message, stamp in bag.read_messages(topics=[REQUEST_STATUS, ROUTE, "/rosout"]):
            if topic == ROUTE:
                if stamp.to_sec() <= finish_stamp:
                    route_ids.append(str(uuid.UUID(bytes=bytes(message.uuid.uuid))))
            elif topic == REQUEST_STATUS:
                event = json.loads(message.data)
                if (stamp.to_sec() <= finish_stamp and event.get("phase") == "VERIFIED"
                        and event.get("verified_active") == event.get("route_key") and not event.get("uncertain")):
                    verified.append(event.get("verified_active"))
            elif message.level >= 8:
                fatal_count += int(message.level >= 16)
                key = (message.name, message.msg)
                error_messages[key] += 1
                first_error.setdefault(key, round(stamp.to_sec() - start, 3))
    route_ok = ordered(verified, ["route_a", "route_b"]) and ordered(
        route_ids, [configured["route_a"], configured["route_b"]])
    missing = [key for key in reference["required_topics"] if not counts.get(key)]
    collision_count = result["metrics"].get("collision_count")
    passed = (result["status"] == "PASS" and route_ok and bool(finish)
              and collision_count == 0 and not missing and not fatal_count)
    return {
        "status": "PASS" if passed else "REVIEW",
        "validator_status": result["status"], "reason": result["reason"],
        "bag": str(bag_path), "route_a_to_b_verified": route_ok, "finish": finish,
        "collision_count": collision_count, "missing_topics": missing, "fatal_count": fatal_count,
        "ros_errors": [{"node": node, "message": msg, "count": count,
                        "first_bag_sec": first_error[(node, msg)]}
                       for (node, msg), count in error_messages.most_common()],
    }


def compare(baselines, candidates):
    def records(paths):
        result = []
        for path in dict.fromkeys(p.resolve() for p in paths):
            summary = path / "audit.json"
            if not summary.is_file():
                summary = path / "summary.json"
            result.append((str(path), json.loads(summary.read_text())))
        return result

    def messages(rows):
        return {(error["node"], error["message"]) for _path, row in rows
                for error in row.get("ros_errors", [])}

    def consecutive_passes(rows):
        return len(rows) >= 2 and all(row["status"] == "PASS" for _path, row in rows[-2:])

    baseline = records(baselines)
    candidate = records(candidates)
    baseline_messages, candidate_messages = messages(baseline), messages(candidate)
    new = sorted(candidate_messages - baseline_messages)
    result = {
        "baseline_runs": [{"path": path, "status": row["status"]} for path, row in baseline],
        "candidate_runs": [{"path": path, "status": row["status"]} for path, row in candidate],
        "new_ros_errors": [{"node": node, "message": msg} for node, msg in new],
        "status": "READY_FOR_REVIEW"
        if consecutive_passes(baseline) and consecutive_passes(candidate) and not new else "REVIEW",
    }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("label", nargs="?")
    parser.add_argument("--install", type=Path, help="MORAI K-City Scenario directory")
    parser.add_argument("--audit", type=Path, help="Recheck an existing run without starting ROS")
    parser.add_argument("--baseline", type=Path, action="append", default=[])
    parser.add_argument("--candidate", type=Path, action="append", default=[])
    parser.add_argument("--extra-topic", action="append", default=[])
    parser.add_argument("--omit-topic", action="append", default=[])
    parser.add_argument("--execute", action="store_true", help="Run the connected local simulator")
    parser.add_argument("--clean-build", action="store_true", help="Rebuild and audit Planning and base before running")
    args = parser.parse_args()
    if args.baseline or args.candidate:
        if not args.baseline or not args.candidate:
            parser.error("provide both --baseline and --candidate run paths in execution order")
        result = compare(args.baseline, args.candidate)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if result["status"] == "READY_FOR_REVIEW" else 1
    if args.audit:
        summary = audit(args.audit.resolve())
        write_json(args.audit / "audit.json", summary)
        print(f"{summary['status']}: {args.audit / 'audit.json'}")
        return 0 if summary["status"] == "PASS" else 1
    if not args.label or not args.install:
        parser.error("label and --install are required for a new run")
    run, config = prepare(args.label, args.install, args.extra_topic, args.omit_topic)
    print(f"Run artifacts: {run}", flush=True)
    if args.clean_build:
        build_status = clean_build(run)
        write_json(run / "build_status.json", {"exit_code": build_status})
        if build_status:
            return build_status
    command = [str(ROOT / "planning_validator"), str(config)]
    checked = subprocess.run(command + ["--check"], cwd=ROOT)
    if checked.returncode or not args.execute:
        return checked.returncode
    with (run / "runner.log").open("w") as log:
        completed = subprocess.run(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    summary = audit(run)
    summary["runner_exit_code"] = completed.returncode
    write_json(run / "summary.json", summary)
    print(f"{summary['status']}: {run / 'summary.json'}")
    return 0 if not completed.returncode and summary["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
