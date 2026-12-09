#!/usr/bin/env python3
"""Maintain the offline MORAI identification plan and its acquired evidence."""

import argparse
from collections import Counter, defaultdict
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile


VEHICLE = "2023_Hyundai_Ioniq5"
SPEED_EDGES = (0, 15, 35, 60, 90, 110, 125, 140)
REPEATS = (1, 2, 3)
WHEELS = ("FL", "FR", "RL", "RR")
SPLITS = ("fit", "tune", "holdout")
OUTCOMES = ("accepted", "pilot", "failed", "infeasible")
MANEUVERS = (
    ("steering", ("step", "sweep"), False),
    ("straight", ("accelerate", "coast", "brake-normal", "brake-strong"), False),
    ("steady-corner", tuple(f"{d}-{l}" for d in ("left", "right")
                            for l in ("low", "medium", "high")), True),
    ("combined-corner", tuple(f"{d}-{m}" for d in ("left", "right")
                              for m in ("drive", "coast", "brake")), False),
)
TARGETED_MANEUVERS = (
    ("straight-extremes", ("full-acceleration", "full-braking"), False),
    ("pedal-ramp", ("slow-acceleration", "slow-braking"), False),
    ("lane-change", ("left", "right"), False),
    ("double-lane-change", ("left", "right"), False),
    ("moose", ("left", "right"), False),
    ("lane-change-under-braking", ("left", "right"), False),
)


def make_manifest(suite="identification"):
    cases = []
    if suite == "identification":
        for terrain in ("level", "grade", "bank"):
            for point in range(1, 11):
                site = f"cg-{terrain}-{point:02}"
                for repeat in REPEATS:
                    cases.append({
                        "id": f"{site}-r{repeat}",
                        "group": site,
                        "kind": "static",
                        "terrain": terrain,
                        "split": "fit" if point <= 8 else "holdout",
                        "repeat": repeat,
                    })
    maneuvers = MANEUVERS if suite == "identification" else TARGETED_MANEUVERS
    for low, high in zip(SPEED_EDGES, SPEED_EDGES[1:]):
        for family, conditions, steady in maneuvers:
            for condition in conditions:
                group = f"dyn-{low:03}-{high:03}-{family}-{condition}"
                for repeat in REPEATS:
                    cases.append({
                        "id": f"{group}-r{repeat}",
                        "group": group,
                        "kind": "dynamic",
                        "family": family,
                        "condition": condition,
                        "speed_band_kph": [low, high],
                        "speed_upper_inclusive": high == SPEED_EDGES[-1],
                        "steady_state": steady,
                        "repeat": repeat,
                    })
    return {"schema_version": 1, "vehicle": VEHICLE, "suite": suite, "cases": cases}


def dump(data):
    return json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2) + "\n"


def json_object(path):
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"{path}: JSON object required")
    return value


def write_json(path, data):
    with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as file:
        temporary_path = Path(file.name)
        try:
            file.write(dump(data))
            file.flush()
            os.fsync(file.fileno())
            os.link(temporary_path, path)
        finally:
            temporary_path.unlink()
    directory_fd = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)


def artifact_receipts(source, paths):
    if not isinstance(paths, list):
        raise ValueError("artifacts must be a list of existing sealed file paths")
    result = []
    for path in paths:
        if not isinstance(path, str) or not path.strip():
            raise ValueError("artifact paths must be nonempty strings")
        resolved = (source.parent / path).resolve(strict=True)
        if not resolved.is_file() or resolved.suffix in (".active", ".partial", ".tmp"):
            raise ValueError(f"{resolved}: expected a sealed artifact file")
        before = resolved.stat()
        if before.st_size <= 0:
            raise ValueError(f"{resolved}: empty artifact")
        digest = hashlib.sha256()
        with resolved.open("rb") as file:
            for block in iter(lambda: file.read(1 << 20), b""):
                digest.update(block)
        after = resolved.stat()
        if (before.st_ino, before.st_size, before.st_mtime_ns) != (
            after.st_ino, after.st_size, after.st_mtime_ns,
        ):
            raise ValueError(f"{resolved}: changed during hashing")
        result.append({"path": str(resolved), "sha256": digest.hexdigest(), "bytes": before.st_size})
    if len({item["path"] for item in result}) != len(result):
        raise ValueError("the same artifact file was listed more than once")
    return result


def require_text(data, key):
    value = data.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"missing {key}")
    return value


def number(value, key, minimum=None):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
        raise ValueError(f"{key} must be a finite number")
    if minimum is not None and value < minimum:
        raise ValueError(f"{key} must be at least {minimum}")
    return value


def vector(data, key):
    value = data.get(key)
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{key} must have three coordinates")
    return tuple(number(coordinate, key) for coordinate in value)


def validate_static(attempt, case, accepted):
    if attempt.get("split") != case["split"] or attempt.get("terrain") != case["terrain"]:
        raise ValueError("CG split and terrain must match the planned site")
    site = require_text(attempt, "site_id")
    position = vector(attempt, "site_position_m")
    vector(attempt, "body_rpy_rad")
    normal = vector(attempt, "contact_plane_normal")
    if normal[2] <= 0 or not math.isclose(math.hypot(*normal), 1.0, abs_tol=1e-3):
        raise ValueError("contact_plane_normal must be a unit normal pointed upward")
    loads = attempt.get("wheel_load_n")
    if not isinstance(loads, dict) or set(loads) != set(WHEELS):
        raise ValueError("wheel_load_n must contain all four measured wheels")
    if not all(number(loads[wheel], wheel) > 0 for wheel in WHEELS):
        raise ValueError("all four wheels must be in contact")
    for prior in accepted:
        if prior["kind"] != "static":
            continue
        same_map = prior["map"] == attempt["map"]
        same_site = same_map and prior["site_id"] == site
        same_position = same_map and tuple(prior["site_position_m"]) == position
        if prior["group"] == case["group"] and not (same_site and same_position):
            raise ValueError("each CG group must repeat the same mapped site")
        if prior["group"] != case["group"] and (same_site or same_position):
            raise ValueError("different CG groups must use independent sites")


def validate_dynamic(attempt, case, accepted):
    split = attempt.get("split")
    if split not in SPLITS:
        raise ValueError("select fit, tune, or holdout before accepting evidence")
    route = require_text(attempt, "route_id")
    waveform = require_text(attempt, "waveform_id")
    if (attempt.get("family"), attempt.get("condition")) != (case["family"], case["condition"]):
        raise ValueError("the recorded maneuver must match the planned case")
    min_speed = number(attempt.get("min_speed_kph"), "min_speed_kph", 0)
    speed = number(attempt.get("representative_speed_kph"), "representative_speed_kph", 0)
    max_speed = number(attempt.get("max_speed_kph"), "max_speed_kph", 0)
    if not min_speed <= speed <= max_speed:
        raise ValueError("representative speed must be inside measured bounds")
    low, high = case["speed_band_kph"]
    if not (low <= speed < high or speed == high and case["speed_upper_inclusive"]):
        raise ValueError("representative speed outside the planned speed band")
    if not case["steady_state"] and attempt.get("complete_trace") is not True:
        raise ValueError("accepted transient evidence requires a complete trace")
    dwell = number(attempt.get("sustained_near_140_s", 0), "sustained_near_140_s", 0)
    if dwell > attempt["qualified_duration_s"]:
        raise ValueError("the 140 km/h dwell exceeds the qualified interval")
    for prior in accepted:
        if prior["kind"] != "dynamic" or prior["split"] == split:
            continue
        if (prior["map"] == attempt["map"] and prior["route_id"] == route
                or prior["waveform_id"] == waveform):
            raise ValueError("route and waveform IDs cannot cross data splits")


def read_attempts(root):
    return [json_object(path) for path in sorted((root / "attempts").glob("*.json"))]


def record(root, case, source):
    data = json_object(source)
    require_text(data, "run_id")
    outcome = data.get("outcome")
    if outcome not in OUTCOMES:
        raise ValueError(f"outcome must be one of {', '.join(OUTCOMES)}")
    require_text(data, "map")
    if data.get("vehicle") != VEHICLE:
        raise ValueError(f"vehicle must be {VEHICLE}")
    if data.get("case_id", case["id"]) != case["id"]:
        raise ValueError("evidence case_id conflicts with the selected case")
    if outcome != "accepted":
        require_text(data, "reason")
    artifacts = artifact_receipts(source, data.pop("artifacts", []))
    if outcome == "accepted" and not artifacts:
        raise ValueError("accepted evidence must reference at least one sealed raw artifact")
    with (root / ".lock").open("a") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
        existing = read_attempts(root)
        if any(item["run_id"] == data["run_id"] for item in existing):
            raise ValueError("run_id already recorded, use a new run ID for an independent attempt")
        accepted = [item for item in existing if item["outcome"] == "accepted"]
        if outcome == "accepted":
            hashes = {item["sha256"] for item in artifacts}
            prior_hashes = {asset["sha256"] for item in accepted for asset in item["artifacts"]}
            if not hashes - prior_hashes:
                raise ValueError("accepted evidence must include an independent raw artifact")
            if any(item["case_id"] == case["id"] for item in accepted):
                raise ValueError("this case already has accepted evidence")
            if number(data.get("qualified_duration_s"), "qualified_duration_s") <= 0:
                raise ValueError("the qualified interval must have a positive duration")
            validate = validate_static if case["kind"] == "static" else validate_dynamic
            validate(data, case, accepted)
        evidence = {
            **data, "case_id": case["id"], "group": case["group"],
            "kind": case["kind"], "artifacts": artifacts,
        }
        path = root / "attempts" / f"{len(existing) + 1:06}-{case['id']}.json"
        write_json(path, evidence)
    return path


def case_outcomes(cases, attempts):
    states = {case["id"]: "pending" for case in cases}
    for attempt in attempts:
        case_id = attempt["case_id"]
        if states[case_id] != "accepted":
            states[case_id] = attempt["outcome"]
    return states


def status(cases, attempts):
    states = case_outcomes(cases, attempts)
    stats = {kind: dict(Counter(states[c["id"]] for c in cases if c["kind"] == kind))
             for kind in ("static", "dynamic")}
    groups = defaultdict(list)
    for attempt in attempts:
        if attempt["outcome"] == "accepted":
            groups[attempt["group"]].append(attempt)
    complete_sites = sum(len(group) == len(REPEATS) and group[0]["kind"] == "static"
                         for group in groups.values())
    qualified_cells = []
    for group in {c["group"]: c for c in cases if c["kind"] == "dynamic"}.values():
        measured = groups[group["group"]]
        duration = sum(run["qualified_duration_s"] for run in measured)
        if len(measured) == len(REPEATS) and (not group["steady_state"] or duration >= 15.0):
            qualified_cells.append(group["group"])
    at_140 = [run["run_id"] for group in groups.values() for run in group
              if run["kind"] == "dynamic" and run["max_speed_kph"] >= 140.0
              and run.get("sustained_near_140_s", 0) >= 5.0]
    return {
        "cases_by_latest_outcome": stats,
        "attempts_by_outcome": dict(Counter(a["outcome"] for a in attempts)),
        "complete_cg_sites": complete_sites,
        "qualified_dynamic_cells": sorted(qualified_cells),
        "measured_140_kph_runs": at_140,
    }


def evidence_template(case):
    data = {"case_id": case["id"], "run_id": None, "outcome": "pilot", "reason": None,
            "vehicle": VEHICLE, "map": None, "artifacts": []}
    if case["kind"] == "static":
        data.update(split=case["split"], terrain=case["terrain"], site_id=None,
                    site_position_m=None, contact_plane_normal=None, body_rpy_rad=None,
                    wheel_load_n=dict.fromkeys(WHEELS), qualified_duration_s=None)
    else:
        data.update(split=None, route_id=None, waveform_id=None, family=case["family"],
                    condition=case["condition"], min_speed_kph=None, max_speed_kph=None,
                    representative_speed_kph=None, complete_trace=None, qualified_duration_s=None,
                    sustained_near_140_s=0)
    return data


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog=("Relative artifact paths resolve against the evidence JSON. For CG, site_position_m "
                "is the fixed map anchor reused across independent stops, without the variation of "
                "each measured pose. The supplied outcomes reflect the acquisition review."),
    )
    parser.add_argument("--campaign", type=Path, required=True, metavar="DIR")
    commands = parser.add_subparsers(dest="command", required=True)
    init = commands.add_parser("init", help="create the immutable plan and an empty attempts directory")
    init.add_argument("--suite", choices=("identification", "targeted-maneuvers"), default="identification")
    commands.add_parser("status", help="report acquired cases, unsupported slots, and 140 km/h evidence")
    list_parser = commands.add_parser("list", help="show cases in stable plan order and their latest outcome")
    list_parser.add_argument("--kind", choices=("static", "dynamic"))
    list_parser.add_argument("--outcome", choices=("pending", *OUTCOMES))
    list_parser.add_argument("--prefix")
    commands.add_parser("template", help="print an empty evidence JSON for one planned case").add_argument("case")
    record_parser = commands.add_parser("record", help="append a checked, immutable attempt")
    record_parser.add_argument("case")
    record_parser.add_argument("evidence", type=Path)
    args = parser.parse_args()
    try:
        root = args.campaign.resolve()
        path = root / "manifest.json"
        if args.command == "init":
            root.mkdir(parents=True, exist_ok=True)
            with (root / ".lock").open("a") as lock:
                fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
                if not path.exists():
                    (root / "attempts").mkdir(exist_ok=True)
                    write_json(path, make_manifest(args.suite))
                elif json_object(path).get("suite", "identification") != args.suite:
                    raise ValueError("campaign already exists for a different suite")
            print(path)
            return
        manifest = json_object(path)
        if manifest["schema_version"] != 1 or manifest["vehicle"] != VEHICLE:
            raise ValueError("unsupported manifest schema or vehicle")
        cases = manifest["cases"]
        if args.command in ("template", "record"):
            case = next((c for c in cases if c["id"] == args.case), None)
            if case is None:
                raise ValueError(f"unknown case {args.case}")
            if args.command == "record":
                print(record(root, case, args.evidence.resolve()))
            else:
                print(dump(evidence_template(case)), end="")
            return
        attempts = read_attempts(root)
        if args.command == "status":
            print(dump(status(cases, attempts)), end="")
            return
        states = case_outcomes(cases, attempts)
        for case in cases:
            outcome = states[case["id"]]
            if args.kind and args.kind != case["kind"] or args.outcome and args.outcome != outcome:
                continue
            if not args.prefix or case["id"].startswith(args.prefix):
                print(f"{case['id']}\t{outcome}")
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f"error: {error}\n")


if __name__ == "__main__":
    main()
