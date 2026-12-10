#!/usr/bin/env python3
"""Validate a MORAI Phase 1 registration and freeze the offline campaign plan."""

import argparse
from collections import Counter, defaultdict
import csv
import hashlib
from itertools import product
import json
import math
from pathlib import Path
import re


VEHICLE = "2023_Hyundai_Ioniq5"
FAMILIES = ("A", "B", "C", "D")
REPEATS = {"fit": 3, "model_holdout": 2, "reserve": 1}
SPEEDS_KPH = range(10, 141, 5)
AX_HALF_STEPS = range(-18, 9)
AY_HALF_STEPS = range(-16, 17)
REPO_ROOT = Path(__file__).resolve().parents[5]


def require(condition, message):
    if not condition:
        raise ValueError(message)


def text(item, key):
    value = item.get(key)
    require(isinstance(value, str) and bool(value.strip()), f"{key} must be nonempty text")
    return value


def number(value, label):
    require(type(value) in (int, float) and math.isfinite(value), f"{label} must be finite")
    return float(value)


def pose(item, key):
    value = item.get(key)
    require(isinstance(value, list) and len(value) == 4, f"{key} must give x/y/z/yaw_deg")
    for element in value:
        number(element, key)


def records(data, key):
    result = {}
    require(isinstance(data.get(key), list) and data[key], f"{key} must be a nonempty list")
    for item in data[key]:
        require(isinstance(item, dict), f"{key} must contain objects")
        identifier = text(item, "id")
        require(re.fullmatch(r"[a-zA-Z0-9_.-]+", identifier), f"invalid ID {identifier!r}")
        require(identifier not in result, f"duplicate {key} ID {identifier}")
        result[identifier] = item
    return result


def artifact(repo_root, location):
    require(isinstance(location, str) and location and not Path(location).is_absolute(),
            "artifact must be a relative file path")
    source = (repo_root / location).resolve()
    require(repo_root in source.parents and source.is_file(), f"missing repo file {location}")
    digest = hashlib.sha256()
    with source.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return {"path": location, "sha256": digest.hexdigest()}


def validate_route(route, receipt):
    for key in ("map_name", "direction"):
        text(route, key)
    status = text(route, "status")
    require(status in ("verified", "pending", "infeasible"), f"unknown route status {status}")
    if status != "verified":
        text(route, "reason")
        return []
    text(route, "frame")
    require(type(route.get("map_id")) is int, "verified route requires native integer map_id")
    pose(route, "start_pose")
    pose(route, "end_pose")
    length = number(route.get("paved_length_m"), "paved_length_m")
    available = number(route.get("available_stop_m"), "available_stop_m")
    require(0 < available <= length, "available stop distance must be inside paved length")
    evidence = route.get("evidence")
    require(isinstance(evidence, list) and evidence, "verified route requires paved evidence")
    return [receipt(source) for source in evidence]


def validate_target(target, family):
    require(isinstance(target, dict), "target must be an object")
    ranges = {"speed_kph": (10, 140), "ax_mps2": (-9, 4), "ay_mps2": (-8, 8)}
    for axis, (lower, upper) in ranges.items():
        value = target.get(axis)
        if family == "D" and value is None:
            continue
        require(lower <= number(value, axis) <= upper, f"target {axis} exceeds Phase 1 demands")
    ax, ay = target.get("ax_mps2"), target.get("ay_mps2")
    radius = target.get("radius_m")
    if radius is not None:
        require(number(radius, "radius_m") > 0, "radius_m must be positive")
    if family == "A":
        require(ay == 0 and radius is None, "straight tests require ay=0 and a null radius")
    if family in ("B", "C"):
        require(radius is not None and ay != 0, "steady entry requires radius and signed ay")
    if family == "B":
        require(ax == 0, "steady turns require nominal ax=0")


def validate_condition(condition, routes, receipt):
    family = text(condition, "family")
    require(family in FAMILIES, f"unknown family {family}")
    route_id = text(condition, "route_id")
    require(route_id in routes, f"unknown route {route_id}")
    text(condition, "direction")
    scope = text(condition, "scope")
    status = text(condition, "status")
    require(scope in ("required", "reference"), f"unknown scope {scope}")
    require(status in ("ready", "pending", "infeasible"), f"unknown condition status {status}")
    if "target" in condition or status == "ready":
        validate_target(condition.get("target"), family)
    if status != "ready":
        text(condition, "reason")
        return {}
    require(condition["target"].get("speed_kph") is not None, "ready condition requires entry speed")
    route = routes[route_id]
    require(route["status"] == "verified", f"ready condition references unverified route {route_id}")
    stop = number(condition.get("stop_distance_m"), "stop_distance_m")
    require(0 < stop <= route["available_stop_m"], f"stop distance exceeds proven reserve on {route_id}")
    window = number(condition.get("required_window_s"), "required_window_s")
    require(window > 0, "required_window_s must be positive")
    if family == "B" and scope == "required":
        require(window >= 3, "required steady-turn window must be at least 3 seconds")
    for key in ("fixed_input", "swept_input", "profile_id"):
        text(condition, key)
    signals = condition.get("signals")
    require(isinstance(signals, list) and signals, "ready condition requires recording signals")
    require(all(isinstance(signal, str) and signal.strip() for signal in signals),
            "recording signals must be nonempty text")
    args = condition.get("collector_args", [])
    require(isinstance(args, list) and all(isinstance(arg, str) for arg in args),
            "collector_args must be a list of argument strings")
    repeats = condition.get("repeats", REPEATS)
    require(isinstance(repeats, dict) and set(repeats) == set(REPEATS),
            "repeats must specify fit, model_holdout and reserve")
    require(all(type(count) is int and count >= 0 for count in repeats.values())
            and sum(repeats.values()) > 0, "repeats must be nonnegative integers with a positive total")
    if scope == "required":
        require(all(repeats[key] >= REPEATS[key] for key in REPEATS),
                "required ready conditions need fit=3, model_holdout=2 and reserve=1 or more")
    return {
        "collector": receipt(text(condition, "collector_path")),
        "profile": receipt(text(condition, "profile_path")),
    }


def cell_id(speed, ax_half_step, ay_half_step):
    return f"V{speed:03}-AX{ax_half_step:+03}-AY{ay_half_step:+03}"


def exact_demand_ids(target):
    speed, ax, ay = (target.get(name) for name in ("speed_kph", "ax_mps2", "ay_mps2"))
    if None in (speed, ax, ay):
        return
    if speed in SPEEDS_KPH and 2 * ax in AX_HALF_STEPS and 2 * ay in AY_HALF_STEPS:
        yield cell_id(int(speed), int(2 * ax), int(2 * ay))


def condition_intent(condition):
    target = condition.get("target")
    if target is not None:
        yield from exact_demand_ids(target)
    # A continuous speed sweep can intend several bins. Each registration
    # specifies a small Cartesian subset of the design grid, never observations.
    sweep = condition.get("coverage_intent")
    if sweep is None:
        return
    require(isinstance(sweep, dict), "coverage_intent must be an object")
    axes = [sweep.get(name) for name in ("speed_kph", "ax_mps2", "ay_mps2")]
    require(all(isinstance(axis, list) and axis for axis in axes),
            "coverage_intent requires nonempty speed_kph, ax_mps2 and ay_mps2 lists")
    for axis, (multiplier, grid) in zip(axes, ((1, SPEEDS_KPH), (2, AX_HALF_STEPS), (2, AY_HALF_STEPS))):
        require(all(number(value, "coverage_intent axis") * multiplier in grid for value in axis),
                "coverage_intent must use grid values")
    for speed, ax, ay in product(*axes):
        yield cell_id(int(speed), int(2 * ax), int(2 * ay))


def build_plan(registration, repo_root):
    require(isinstance(registration, dict) and registration.get("schema_version") == 1,
            "expected Phase 1 registration schema version 1")
    require(registration.get("vehicle") == VEHICLE, f"registered vehicle must be {VEHICLE}")
    routes = records(registration, "routes")
    conditions = records(registration, "conditions")
    require({condition.get("family") for condition in conditions.values()} == set(FAMILIES),
            "register all four test families")
    receipts = {}

    def receipt(location):
        require(isinstance(location, str), "artifact path must be text")
        if location not in receipts:
            receipts[location] = artifact(repo_root, location)
        return receipts[location]

    route_receipts = {}
    for identifier, route in sorted(routes.items()):
        try:
            route_receipts[identifier] = validate_route(route, receipt)
        except ValueError as exc:
            raise ValueError(f"route {identifier}: {exc}") from exc

    intent = defaultdict(list)
    runnable = []
    family_status = {family: Counter() for family in FAMILIES}
    pending_required = []
    infeasible_required = []
    for identifier, condition in sorted(conditions.items()):
        try:
            assets = validate_condition(condition, routes, receipt)
            demand_ids = set(condition_intent(condition))
        except ValueError as exc:
            raise ValueError(f"condition {identifier}: {exc}") from exc
        family = condition["family"]
        scope, status = condition["scope"], condition["status"]
        family_status[family][f"{scope}_{status}"] += 1
        route_id = condition["route_id"]
        for demand_id in demand_ids:
            intent[demand_id].append(identifier)
        if scope == "required" and status != "ready":
            gap = {"condition_id": identifier, "family": family, "route_id": route_id,
                   "route_status": routes[route_id]["status"], "reason": condition["reason"]}
            if status == "pending":
                pending_required.append(gap)
            else:
                infeasible_required.append(gap)
        if status == "ready" and scope == "required":
            for split in REPEATS:
                for ordinal in range(1, condition.get("repeats", REPEATS)[split] + 1):
                    runnable.append({
                        "run_id": f"{identifier}.{split}.r{ordinal:02}",
                        "condition_id": identifier,
                        "family": family,
                        "route_id": route_id,
                        "scope": scope,
                        "split": split,
                        "split_group": condition.get("split_group", identifier),
                        "repetition": ordinal,
                        "expected_assets": assets,
                        "status": "planned",
                    })

    families_without_required_ready = [family for family in FAMILIES
                                       if not family_status[family]["required_ready"]]
    campaign = {
        "schema_version": 1,
        "vehicle": VEHICLE,
        "routes": [dict(route, evidence_receipts=route_receipts[identifier])
                   for identifier, route in sorted(routes.items())],
        "conditions": [conditions[key] for key in sorted(conditions)],
        "runs": runnable,
    }
    report = {
        "design_cells": len(SPEEDS_KPH) * len(AX_HALF_STEPS) * len(AY_HALF_STEPS),
        "design_cells_with_registered_intent": len(intent),
        "observed_cell_count": None,
        "planned_runs": len(runnable),
        "families": {family: dict(sorted(counts.items())) for family, counts in family_status.items()},
        "families_without_required_ready": families_without_required_ready,
        "required_condition_gaps": pending_required,
        "required_infeasible_conditions": infeasible_required,
        "all_required_families_bound": not families_without_required_ready and not pending_required,
    }
    return campaign, report, intent


def write_outputs(output_dir, campaign, report, intent):
    output_dir.mkdir()
    for filename, data in (("campaign.json", campaign), ("report.json", report)):
        (output_dir / filename).write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n",
                                          encoding="utf-8")
    with (output_dir / "demand_cells.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("cell_id", "speed_kph", "ax_mps2", "ay_mps2", "condition_targets"))
        for speed, ax, ay in product(SPEEDS_KPH, AX_HALF_STEPS, AY_HALF_STEPS):
            identifier = cell_id(speed, ax, ay)
            writer.writerow((identifier, speed, ax / 2, ay / 2, "|".join(intent.get(identifier, []))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("registration", type=Path)
    parser.add_argument("--output-dir", required=True, type=Path, help="new directory for the plan")
    parser.add_argument("--repo-root", type=Path, default=REPO_ROOT)
    args = parser.parse_args()
    try:
        registration = args.registration.read_bytes()
        campaign, report, intent = build_plan(json.loads(registration), args.repo_root.resolve())
        campaign["registration_sha256"] = hashlib.sha256(registration).hexdigest()
        write_outputs(args.output_dir, campaign, report, intent)
    except (OSError, ValueError) as exc:
        parser.exit(2, f"{parser.prog}: {exc}\n")
    summary = {key: value for key, value in report.items()
               if key not in ("required_condition_gaps", "required_infeasible_conditions")}
    summary["pending_conditions"] = len(report["required_condition_gaps"])
    summary["infeasible_conditions"] = len(report["required_infeasible_conditions"])
    summary["report"] = str(args.output_dir / "report.json")
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
