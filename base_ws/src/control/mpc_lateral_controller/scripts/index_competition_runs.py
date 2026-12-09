#!/usr/bin/env python3
"""Register sealed full-stack competition rosbag files without copying them."""

import argparse
from collections import Counter, defaultdict
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import sys
from tempfile import NamedTemporaryFile


MODEL_TOPICS = (
    "/Ego_topic",
    "/Competition_topic",
    "/competition/raw_twist",
    "/sensor/gps",
    "/sensor/imu",
    "/localization/kinematic_state",
    "/localization/control_kinematic_state",
    "/planning/trajectory",
    "/ctrl_cmd",
    "/control/command/steering",
    "/control/autoware/controller_valid",
    "/CollisionData",
    "/VehicleCollisionData",
    "/vehicle/status/gear",
    "/vehicle/status/control_mode",
    "/tf",
    "/tf_static",
)
HISTORICAL_MODEL_USE = {
    "wave_clean_01": "exploratory_fit",
    "wave_clean_03": "exploratory_fit",
    "wave_clean_05": "exploratory_within_scenario_validation",
}
FULL_COURSE_SCENARIO = re.compile(r"full_source_mix_\d+")
ROUTE_STATUS_TOPIC = "/competition_route_requester/request_status"


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}


def fingerprint(path):
    before = path.stat()
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(8 * 1024 * 1024), b""):
            digest.update(chunk)
    after = path.stat()
    if (before.st_size, before.st_mtime_ns, before.st_ino) != (
        after.st_size, after.st_mtime_ns, after.st_ino
    ):
        raise ValueError(f"file changed while reading: {path}")
    return {"path": str(path), "sha256": digest.hexdigest(), "bytes": after.st_size}


def bag_metadata(path):
    import rosbag

    with rosbag.Bag(str(path), "r", skip_index=True) as bag:
        topics = {
            topic: {"type": item.msg_type, "messages": item.message_count}
            for topic, item in sorted(bag.get_type_and_topic_info().topics.items())
        }
        selected_publishers = defaultdict(set)
        for connection in bag._get_connections(topics=["/ctrl_cmd", "/control/command/steering"]):
            caller = connection.header.get("callerid")
            if isinstance(caller, bytes):
                caller = caller.decode(errors="replace")
            if caller:
                selected_publishers[connection.topic].add(caller)
        return {
            "time_start_epoch_sec": bag.get_start_time(),
            "time_end_epoch_sec": bag.get_end_time(),
            "topics": topics,
            "missing_model_topics": [topic for topic in MODEL_TOPICS if topic not in topics],
            "command_publishers": {topic: sorted(names) for topic, names in selected_publishers.items()},
        }


def controller_identity(controller_argv, metadata):
    if controller_argv:
        tokens = {Path(token).name for token in controller_argv}
        if "pp_pi_autoware.launch" in tokens:
            return "pure_pursuit", "runtime_receipt"
        if "mpc_pi.launch" in tokens:
            return "lateral_mpc", "runtime_receipt"
        return None, None

    steering = "/control/command/steering"
    steering_publishers = metadata["command_publishers"].get(steering, [])
    steering_messages = metadata["topics"].get(steering, {}).get("messages", 0)
    if steering_messages and steering_publishers == ["/purepursuit_autoware"]:
        return "pure_pursuit", "bag_steering_publisher"
    return None, None


def verified_route_transition(bag_path, initial_route, terminal_time):
    import rosbag

    initial = initial_route.get("requester") or {}
    if (
        initial.get("phase") != "VERIFIED"
        or initial.get("route_key") != "route_a"
        or initial.get("verified_active") != "route_a"
        or type(initial.get("generation")) is not int
        or not isinstance(initial.get("stamp"), (float, int))
    ):
        return []
    end_epoch_sec = datetime.fromisoformat(terminal_time.replace("Z", "+00:00")).timestamp()
    route_a = None
    with rosbag.Bag(str(bag_path), "r", skip_index=True) as bag:
        for _, message, stamp in bag.read_messages(topics=[ROUTE_STATUS_TOPIC]):
            bag_time = stamp.to_sec()
            if bag_time > end_epoch_sec:
                break
            try:
                status = json.loads(message.data)
            except (AttributeError, ValueError):
                continue
            if not isinstance(status, dict) or status.get("phase") != "VERIFIED" or status.get("uncertain"):
                continue
            route = status.get("route_key")
            generation = status.get("generation")
            if status.get("verified_active") != route or type(generation) is not int:
                continue
            observed = {"bag_time_epoch_sec": bag_time, "requester": status}
            if route == "route_a" and generation == initial["generation"] and status.get("stamp") == initial["stamp"]:
                route_a = observed
            elif route == "route_b" and route_a and generation > initial["generation"]:
                return [route_a, observed]
    return []


def index_attempt(bag_path, run_dir, label):
    attempt = bag_path.parent
    result = read_json(bag_path.with_suffix(".json"))
    if result.get("files", {}).get("bag") != bag_path.name or not result.get("finished_at"):
        raise ValueError("missing terminal result that names this bag")
    summary = read_json(run_dir / "summary.json")
    if Path(summary.get("bag") or "") != bag_path:
        summary = {}
    run_input = read_json(run_dir / "input.json")
    runtime = read_json(attempt / "runtime_receipt.json")
    scenario = read_json(attempt / "scenario.json")
    safety = read_json(attempt / "safety_receipt.json")
    recording = read_json(attempt / "recording_audit.json")
    initial_route = read_json(attempt / "competition_route_verified.json")
    candidate_map = scenario.get("mapInfo", {}).get("mapName")
    scenario_id = Path(result["scenario"]).stem
    if not candidate_map or not scenario_id:
        raise ValueError("missing scenario or map identity")
    controller = next(
        (entry["command"] for entry in runtime.get("commands", []) if entry["name"] == "controller"),
        None,
    )
    metadata = bag_metadata(bag_path)
    controller_kind, controller_source = controller_identity(controller, metadata)
    scenario_group = f"competition:{candidate_map}:{scenario_id}"
    course = "full_course" if FULL_COURSE_SCENARIO.fullmatch(scenario_id) else None
    split_group = f"competition:{candidate_map}:{course}" if course else scenario_group
    metrics = result.get("metrics") or {}
    collision_count = metrics.get("collision_count")
    events_path = attempt / "events.jsonl"
    completion_events = []
    if events_path.is_file():
        with events_path.open(encoding="utf-8") as source:
            for line in source:
                if line.strip():
                    event = json.loads(line)
                    if event.get("event") in ("FINISH_LINE_CROSSED", "RUN_FINISHED"):
                        completion_events.append(event)
    validator_pass = (
        result.get("status") == "PASS"
        and result.get("reason") == "SUCCESS"
        and collision_count == 0
    )
    finish = next((event for event in completion_events if event["event"] == "FINISH_LINE_CROSSED"), None)
    route_verified = summary.get("route_a_to_b_verified")
    route_evidence_source = "runner_summary" if route_verified is not None else None
    route_events = []
    if (route_verified is None and controller_kind in ("pure_pursuit", "lateral_mpc")
            and ROUTE_STATUS_TOPIC in metadata["topics"]):
        end_event = finish or next(
            (event for event in completion_events if event["event"] == "RUN_FINISHED"), {}
        )
        route_events = verified_route_transition(bag_path, initial_route, end_event.get("time") or result["finished_at"])
        if route_events:
            route_verified = True
            route_evidence_source = ROUTE_STATUS_TOPIC
    qualification = "diagnostic_only"
    if validator_pass:
        qualification = "validator_success"
        if route_verified is True and finish and (not summary or summary.get("collision_count") == 0):
            qualification = "course_complete"
    evidence_paths = {
        "planbag_result": bag_path.with_suffix(".json"),
        "runner_input": run_dir / "input.json",
        "runner_summary": run_dir / "summary.json",
        "experiment_config": run_dir / "config.yaml",
        "experiment_patch": run_dir / "tracked.patch",
        "runtime": attempt / "runtime_receipt.json",
        "scenario_input": attempt / "input.json",
        "staged_scenario": Path(result["scenario"]),
        "realized_scenario": attempt / "scenario.json",
        "events": attempt / "events.jsonl",
        "route_verified": attempt / "competition_route_verified.json",
        "safety": attempt / "safety_receipt.json",
        "recording_audit": attempt / "recording_audit.json",
        "model_runtime": attempt / "actual_model_receipt.json",
        "loaded_ros_parameters": attempt / "ros_parameters_after_control.yaml",
    }
    receipts = {
        name: fingerprint(path) for name, path in evidence_paths.items() if path.is_file()
    }
    return {
        "run_label": label,
        "run_directory": str(run_dir),
        "bag": {**fingerprint(bag_path), **metadata},
        "receipts": receipts,
        "map": candidate_map,
        "scenario_id": scenario_id,
        "scenario_sha256": result.get("scenario_sha256"),
        "realized_scenario_sha256": result.get("realized_scenario_sha256"),
        "repeat_index": result.get("repeat_index"),
        "attempt_index": result.get("attempt"),
        "runtime_git_sha": runtime.get("git_sha"),
        "runtime_stage": runtime.get("stage"),
        "controller_argv": controller,
        "controller_kind": controller_kind,
        "controller_evidence_source": controller_source,
        "driven_with_pp": controller_kind == "pure_pursuit" if controller_kind else None,
        "target_route_uuids": run_input.get("route_uuids"),
        "initial_verified_route": initial_route,
        "competition_course": course,
        "split_group": split_group,
        "scenario_group": scenario_group,
        "split": "development_only",
        "historical_model_use": HISTORICAL_MODEL_USE.get(label),
        "qualification": qualification,
        "course_receipt": {
            "terminal_status": result.get("status"),
            "terminal_reason": result.get("reason"),
            "started_at": result.get("started_at"),
            "finished_at": result.get("finished_at"),
            "runner_summary_status": summary.get("status"),
            "runner_summary_matches_bag": bool(summary),
            "route_a_to_b_verified": route_verified,
            "route_a_to_b_evidence_source": route_evidence_source,
            "route_a_to_b_events": route_events,
            "completion_events": completion_events,
            "collision_count": collision_count,
            "safety_shutdown_status": (safety.get("shutdown") or {}).get("status"),
            "recording_complete_for_drive": recording.get("complete_for_drive"),
            "recording_complete_for_analysis": recording.get("complete_for_analysis"),
            "drive_observation_available": metrics.get("drive_observation_available"),
            "elapsed_sec": metrics.get("elapsed_sec"),
            "minimum_goal_distance_m": metrics.get("minimum_goal_distance_m"),
            "maximum_speed_mps": metrics.get("maximum_speed_mps"),
        },
    }


def source_attempts(source_root):
    nested = {path.parent for path in source_root.glob("*/summary.json")}
    nested.update(path.parents[4] for path in source_root.glob("*/validator/*/*/*/*.bag"))
    direct = {
        path.parent for path in source_root.glob("*/*.bag")
    }
    for terminal in ("success", "failure", "error", "manual"):
        direct.update(path.parent for path in (source_root / terminal).rglob("*.bag"))
    for run_directory in sorted(nested | direct):
        bags = sorted(run_directory.glob("validator/*/*/*/*.bag"))
        bags.extend(sorted(run_directory.glob("*.bag")))
        yield run_directory, bags


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--source-root", type=Path, required=True, action="append",
        help="Archive root or individual validator campaign directory containing terminal runs.",
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--expected-label", action="append", default=[])
    args = parser.parse_args()
    roots = [path.resolve(strict=True) for path in args.source_root]
    output = args.output.resolve()
    if any(root == output or root in output.parents for root in roots):
        parser.error("--output must live outside the recorded source tree")

    os.nice(10)
    by_digest = {}
    by_label = defaultdict(list)
    unindexed = []
    archives = []
    for root in roots:
        seen_scenarios = set()
        runs = list(source_attempts(root))
        for run_dir, bags in runs:
            label = run_dir.name
            if run_dir.parent == root and (run_dir / "validator").is_dir():
                label = run_dir.name.split("_", 2)[-1]
            if not bags:
                unindexed.append({"run_directory": str(run_dir), "reason": "no sealed bag"})
            for path in bags:
                try:
                    attempt = index_attempt(path, run_dir, label)
                except Exception as error:
                    unindexed.append({"path": str(path), "reason": f"{type(error).__name__}: {error}"})
                    continue
                digest = attempt["bag"]["sha256"]
                seen_scenarios.add(attempt["scenario_id"])
                if digest in by_digest:
                    by_digest[digest].setdefault("duplicate_sources", []).append({
                        "run_directory": str(run_dir),
                        "bag_path": str(path),
                        "receipts": attempt["receipts"],
                    })
                else:
                    by_digest[digest] = attempt
                by_label[label].append(digest)
        declared = {p.stem: fingerprint(p) for p in sorted(root.glob("scenarios/*.json"))}
        archives.append({
            "root": str(root),
            "discovered_source_run_directories": len(runs),
            "scenario_configs": declared,
            "indexed_scenarios": sorted(seen_scenarios),
            "missing_declared_scenarios": sorted(declared.keys() - seen_scenarios),
            "additional_scenarios": sorted(seen_scenarios - declared.keys()) if declared else [],
            "campaign_receipts": {
                path.name: fingerprint(path)
                for path in (root / name for name in (
                    "campaign_config.yaml", "campaign_state.json", "execution.json",
                    "config_snapshot.yaml", "summary.csv", "topic_profile.json",
                ))
                if path.is_file()
            },
        })

    expected = {
        label: sorted(set(by_label[label])) for label in sorted(set(args.expected_label))
    }
    split_groups = defaultdict(list)
    scenario_groups = defaultdict(list)
    for digest, attempt in by_digest.items():
        split_groups[attempt["split_group"]].append(digest)
        scenario_groups[attempt["scenario_group"]].append(digest)
    manifest = {
        "schema_version": 2,
        "provenance": "sealed_competition_runs",
        "source_archives": archives,
        "split_policy": {
            "split_group": "Keep all full-course runs on the same map in one partition.",
            "scenario_group": "Identify runs with the same scenario ID on the same map.",
            "assignment": "All registered sources are development data.",
        },
        "split_groups": dict(split_groups),
        "scenario_groups": dict(scenario_groups),
        "coverage": {
            "discovered_source_run_directories": sum(
                archive["discovered_source_run_directories"] for archive in archives
            ),
            "unique_sealed_bags": len(by_digest),
            "indexed_labels": sorted(label for label, digests in by_label.items() if digests),
            "expected_labels": expected,
            "missing_expected_labels": [label for label, digests in expected.items() if not digests],
            "qualification_counts": dict(Counter(run["qualification"] for run in by_digest.values())),
            "terminal_reason_counts": dict(Counter(
                run["course_receipt"]["terminal_reason"] or "UNKNOWN" for run in by_digest.values()
            )),
        },
        "unindexed_sources": unindexed,
        "runs": list(by_digest.values()),
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode="w", encoding="utf-8", dir=output.parent, delete=False) as temp:
        temporary_path = Path(temp.name)
        try:
            json.dump(manifest, temp, ensure_ascii=False, indent=2, sort_keys=True)
            temp.write("\n")
            temp.close()
            temporary_path.replace(output)
        finally:
            temporary_path.unlink(missing_ok=True)
    print(json.dumps(manifest["coverage"], sort_keys=True))
    if (
        not by_digest or unindexed or manifest["coverage"]["missing_expected_labels"]
        or any(archive["missing_declared_scenarios"] for archive in archives)
    ):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
