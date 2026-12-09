#!/usr/bin/env python3
"""Check fixed-reference campaign evidence against the MPC evaluation gates."""

import argparse
import hashlib
import json
import math
from pathlib import Path
from statistics import median


THRESHOLDS = {
    "lateral_rms_m": 0.20, "lateral_p95_m": 0.35, "lateral_max_m": 0.60, "heading_p95_deg": 3.0,
    "median_speed_mismatch_kph": 2.0, "common_station_coverage": 0.80, "common_station_samples": 30,
    "moving_corner_samples": 20, "minimum_active_valid_ticks": 100, "deadline_ms": 20.0,
    "release_to_publish_p99_ms": 15.0, "quality_regression_fraction": 0.10,
    "quality_min_joint_coverage_ratio": 0.98,
    "pp_improvement_pct": 15.0, "kinematic_improvement_pct": 10.0,
}
QUALITY_FIELDS = {
    "actual_steering_rate_radps": "p95_abs", "command_steering_rate_radps": "p95_abs",
    "lateral_jerk_mps3": "p95_abs", "speed_tracking_error_mps": "rms",
}
REQUIRED_LIMITS = ("actual_steering_angle_limit_rad", "command_steering_angle_limit_rad",
                   "command_steering_rate_limit_radps")
OPTIONAL_LIMITS = ("actual_steering_rate_limit_radps",)
QUALITY_SETTINGS = ("period_s", "max_interpolation_gap_s", "derivative_span_s", "minimum_corner_speed_mps")
RAW_COMMAND = "/mpc_ab/raw_ctrl_cmd"


def lookup(obj, *path):
    for key in path:
        if not isinstance(obj, dict):
            return None
        obj = obj.get(key)
    return obj


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


class Gates:
    def __init__(self):
        self.failed = []
        self.missing = []

    def check(self, label, condition):
        if condition is None:
            self.missing.append(label)
        elif not condition:
            self.failed.append(label)

    def measure(self, label, value, test):
        self.check(label, test(value) if number(value) else None)

    def equal(self, label, one, other):
        self.check(label, one == other if one is not None and other is not None else None)

    def report(self):
        return {"status": "failed" if self.failed else "missing" if self.missing else "eligible",
                "failed": self.failed, "missing": self.missing}


def read_object(path, gates, label):
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
        if isinstance(doc, dict):
            return doc
    except (OSError, ValueError):
        pass
    gates.check(f"{label}: {path}", None)
    return {}


def trial_receipt(path, pair, role, required, gates):
    receipt_path = path.parent / "trial.json"
    if not required and not receipt_path.exists():
        return None
    receipt = read_object(receipt_path, gates, f"{role}.supervised trial receipt")
    gates.equal(f"{role}.receipt reference", pair.get("reference_sha256"), receipt.get("reference_sha256"))
    if not receipt:
        return None
    gates.equal(f"{role}.receipt bag path", str((path.parent / "drive.bag").resolve()), pair.get(f"{role}_bag"))
    gates.equal(f"{role}.receipt status", receipt.get("status"), "SUCCESS")
    for phase, expected in (("start", "at_start"), ("drive", "goal"), ("stop", "stopped"), ("park", "stopped")):
        gates.equal(f"{role}.receipt verified {phase}", lookup(receipt, phase, "status"), expected)
    gates.equal(f"{role}.receipt verified Park gear", lookup(receipt, "park", "park_verified"), True)
    gates.equal(f"{role}.receipt terminal brake and Ego", lookup(receipt, "bag", "recorded_terminal_brake_and_ego"), True)
    return {"path": str(receipt_path.resolve()), "status": receipt.get("status"), "model": receipt.get("model"),
            "git_sha": receipt.get("git_sha"), "reference_sha256": receipt.get("reference_sha256"),
            "start_status": lookup(receipt, "start", "status"), "stop_status": lookup(receipt, "stop", "status"),
            "park_status": lookup(receipt, "park", "status"), "park_gear_verified": lookup(receipt, "park", "park_verified"),
            "recorded_terminal_brake_and_ego": lookup(receipt, "bag", "recorded_terminal_brake_and_ego")}


def trial_info(pair, role, gates, require_receipt):
    directory = lookup(pair, f"{role}_scored_directory")
    bag = lookup(pair, f"{role}_bag")
    gates.check(f"{role}.bag provenance", True if isinstance(bag, str) and bag else None)
    if not isinstance(directory, str) or not directory:
        gates.check(f"{role}.scored directory", None)
        return {}, None
    path = Path(directory)
    receipt = trial_receipt(path, pair, role, require_receipt, gates)
    summary = read_object(path / "summary.json", gates, f"{role}.score")
    footprint = read_object(path.parent / "footprint.json", gates, f"{role}.footprint")
    quality = read_object(path / "control_quality.json", gates, f"{role}.control quality")
    csv_path = path / "gt_tracking.csv"
    try:
        csv_hash = hashlib.sha256(csv_path.read_bytes()).hexdigest()
    except OSError:
        csv_hash = None
    gates.equal(f"{role}.footprint tracking checksum", csv_hash, lookup(footprint, "provenance", "tracking", "sha256"))
    gates.equal(f"{role}.quality tracking path", str(csv_path.resolve()), quality.get("tracking_csv"))
    for report, name in ((summary, "score"), (quality, "quality")):
        gates.equal(f"{role}.{name} bag", bag, report.get("bag"))
    gates.equal(f"{role}.score reference", pair.get("reference_sha256"), summary.get("reference_sha256"))
    gates.equal(f"{role}.footprint reference", pair.get("reference_sha256"),
                lookup(footprint, "provenance", "reference", "sha256"))
    gates.equal(f"{role}.score corner", pair.get("corner"), summary.get("corner"))

    completed = summary.get("reached_stationary_goal")
    gates.check(f"{role}.reached_stationary_goal", completed if isinstance(completed, bool) else None)
    gates.check(f"{role}.collision_status_observed", True if summary.get("collision_status_observed") is True else None)
    gates.equal(f"{role}.collision", summary.get("collision"), False)
    gates.measure(f"{role}.implausible pose steps", summary.get("implausible_pose_steps"), lambda n: n == 0)
    gates.measure(f"{role}.corner samples", summary.get("corner_samples"), lambda n: n >= THRESHOLDS["moving_corner_samples"])
    observed = footprint.get("tracking_footprint")
    gates.equal(f"{role}.reference corridor complete", footprint.get("reference_complete"), True)
    gates.equal(f"{role}.reference footprint inside", lookup(footprint, "reference_footprint", "footprint_outside_samples"), 0)
    gates.equal(f"{role}.footprint sample count", lookup(observed, "samples"), summary.get("ego_samples"))
    footprint_outside = lookup(observed, "footprint_outside_samples")
    gates.measure(f"{role}.footprint outside evidence", footprint_outside, lambda n: 0 <= n)
    if role == "mpc":
        gates.equal("mpc.footprint outside", footprint_outside, 0)

    gates.check(f"{role}.quality source status", True if quality.get("status") == "scored" else None)
    quality_samples = {}
    for window in ("scored_run", "moving_corner"):
        grid = lookup(quality, "windows", window, "grid_samples")
        joint = lookup(quality, "windows", window, "joint_coverage_samples")
        ratio = joint / grid if number(grid) and grid > 0 and number(joint) and 0 <= joint <= grid else None
        quality_samples[window] = {"grid_samples": grid, "joint_coverage_samples": joint, "joint_coverage_ratio": ratio}
        enough = number(ratio) and ratio >= THRESHOLDS["quality_min_joint_coverage_ratio"]
        gates.check(f"{role}.quality {window} coverage", True if enough else None)
    metrics = {}
    for key, stat in QUALITY_FIELDS.items():
        entry = lookup(quality, "windows", "moving_corner", key)
        value, samples = lookup(entry, stat), lookup(entry, "samples")
        gates.check(f"{role}.quality {key}", True if number(value) and value >= 0 and number(samples) and samples > 0 else None)
        metrics[key] = {"value": value, "samples": samples}
    steering_scope = quality.get("candidate_steering_limit_scope")
    supervised_limits = require_receipt or receipt is not None or lookup(steering_scope, "topic") == RAW_COMMAND
    scored_window = lookup(quality, "windows", "scored_run")
    keys = (*REQUIRED_LIMITS, *OPTIONAL_LIMITS)
    final_limits = {key: lookup(scored_window, key) for key in keys}
    raw_limits = lookup(scored_window, "candidate_steering_limits")
    raw_coverage = lookup(scored_window, "candidate_command_coverage")
    publish_limits = quality.get("mpc_publish_steering_limits")
    steering_limits = final_limits.copy()
    limit_source = "final_ctrl_cmd" if role == "mpc" else None
    if role == "mpc":
        if supervised_limits or lookup(publish_limits, "publisher_verified") is True:
            limit_source = "mpc_node_publish"
            terminal_verified = lookup(steering_scope, "stationary_terminal_handoff_verified")
            if supervised_limits:
                gates.check("mpc.verified active steering window", True if terminal_verified is True else None)
                for key in ("actual_steering_angle_limit_rad", "actual_steering_rate_limit_radps"):
                    steering_limits[key] = lookup(raw_limits, key)
            verified = lookup(publish_limits, "publisher_verified")
            gates.check("mpc.steering producer provenance", True if verified is True else None)
            for key in ("unpaired_active_validity_ticks", "unpaired_active_steering_messages", "non_nominal_valid_pair_gaps"):
                gates.check(f"mpc.steering producer coverage {key}", True if lookup(publish_limits, key) == 0 else None)
            steering_limits["command_steering_angle_limit_rad"] = lookup(publish_limits, "angle_limit_rad")
            steering_limits["command_steering_rate_limit_radps"] = lookup(publish_limits, "rate_limit_radps")
        for key in keys:
            entry = steering_limits[key]
            if key in REQUIRED_LIMITS or entry is not None:
                checked = lookup(entry, "checked_samples")
                limit, violations = lookup(entry, "limit"), lookup(entry, "violations")
                gates.check(f"mpc.{key} checks", True if number(checked) and checked > 0 and number(limit) and limit > 0 else None)
                gates.equal(f"mpc.{key} violations", violations, 0)

    tracking = {"lateral_rms_m": lookup(summary, "lateral_error_m", "rms"),
                "lateral_p95_m": lookup(summary, "lateral_error_m", "p95"),
                "lateral_max_m": lookup(summary, "lateral_error_m", "max"),
                "heading_p95_deg": lookup(summary, "heading_error_deg", "p95")}
    if role == "mpc":
        for key, value in tracking.items():
            gates.measure(f"mpc.{key}", value, lambda n: 0 <= n <= THRESHOLDS[key])
    details = {
        "bag": bag, "tracking_csv_sha256": csv_hash, "tracking": tracking, "supervised_receipt": receipt,
        "ego_samples": summary.get("ego_samples"), "corner_samples": summary.get("corner_samples"),
        "reached_stationary_goal": summary.get("reached_stationary_goal"),
        "collision_status_observed": summary.get("collision_status_observed"), "collision": summary.get("collision"),
        "footprint_samples": lookup(observed, "samples"), "footprint_outside_samples": footprint_outside,
        "footprint_max_sample_gap_s": footprint.get("tracking_max_sample_gap_s"),
        "corridor_lanelet_ids": footprint.get("corridor_lanelet_ids"),
        "corridor_hashes": {key: lookup(footprint, "provenance", key, "sha256") for key in ("map", "projector", "vehicle")},
        "quality": metrics, "quality_samples": quality_samples, "steering_limits": steering_limits,
        "steering_limit_scope": steering_scope, "steering_limit_source": limit_source,
        "mpc_publish_steering_limits": publish_limits,
        "downstream_raw_pi_steering_limits": raw_limits, "downstream_raw_pi_coverage": raw_coverage,
        "downstream_final_ctrl_cmd_limits": final_limits,
        "quality_settings": {key: quality.get(key) for key in QUALITY_SETTINGS},
    }
    return details, (bag, csv_hash)


def active_timing(pair, gates):
    timing = pair.get("mpc_active_drive_timing")
    for key in ("malformed", "invalid_ticks", "deadline_misses"):
        gates.measure(f"timing.{key}", lookup(timing, key), lambda n: n == 0)
    valid, total = lookup(timing, "valid_ticks"), lookup(timing, "active_ticks")
    gates.check("timing.active valid coverage", valid == total if number(valid) and number(total) and total > 0 else None)
    gates.check("timing.valid support", True if number(valid) and valid >= THRESHOLDS["minimum_active_valid_ticks"] else None)
    for key, bound in (("release_to_publish_p99_ms", THRESHOLDS["release_to_publish_p99_ms"]),
                       ("release_to_publish_max_ms", THRESHOLDS["deadline_ms"])):
        gates.measure(f"timing.{key}", lookup(timing, key), lambda n: 0 <= n <= bound)
    return timing


def inspect_pair(pair, report_path, used, gates, require_receipt):
    pp, pp_identity = trial_info(pair, "pp", gates, require_receipt)
    mpc, mpc_identity = trial_info(pair, "mpc", gates, require_receipt)
    for identity in (pp_identity, mpc_identity):
        if identity:
            for key, value in enumerate(identity):
                if value:
                    source = (key, value)
                    gates.check("reused bag or tracking samples", source not in used)
                    used.add(source)
    for key in ("grid_step_m", "max_gap_m", "max_gap_s"):
        gates.measure(f"station configuration {key}", lookup(pair, "station_settings", key), lambda n: n > 0)
    gates.equal("corridor_lanelet_ids", pp.get("corridor_lanelet_ids"), mpc.get("corridor_lanelet_ids"))
    for key in ("map", "projector", "vehicle"):
        gates.equal(f"same corridor {key}", lookup(pp, "corridor_hashes", key), lookup(mpc, "corridor_hashes", key))
    for key in QUALITY_SETTINGS:
        gates.equal(f"same quality {key}", lookup(pp, "quality_settings", key), lookup(mpc, "quality_settings", key))
    for key, bound in (("common_coverage", THRESHOLDS["common_station_coverage"]),
                       ("common_points", THRESHOLDS["common_station_samples"])):
        value = pair.get(key)
        gates.check(key, True if number(value) and value >= bound else None)
    mismatch = pair.get("median_abs_speed_mismatch_kph")
    gates.measure("speed match", mismatch, lambda n: 0 <= n <= THRESHOLDS["median_speed_mismatch_kph"])
    timing = active_timing(pair, gates)
    common = pair.get("tracking_on_common_stations")
    rms = {role: lookup(common, role, "lateral_abs_m", "rms") for role in ("pp", "mpc")}
    improvement = pair.get("lateral_rms_improvement_pct")
    delta = rms["pp"] - rms["mpc"] if all(map(number, rms.values())) else None
    if number(improvement) and delta is not None and rms["pp"] > 1e-9:
        gates.check("paired improvement consistency", math.isclose(improvement, delta * 100.0 / rms["pp"], abs_tol=1e-6))
    if pair.get("eligible") is False and not gates.failed and not gates.missing:
        gates.check("paired report eligibility", False)
    return {"paired_report": str(report_path), "baseline": pp, "candidate": mpc, "timing": timing,
            "station_settings": pair["station_settings"],
            "common_points": pair.get("common_points"), "roi_grid_points": pair.get("roi_grid_points"),
            "common_coverage": pair.get("common_coverage"), "median_abs_speed_mismatch_kph": mismatch,
            "tracking_on_common_stations": common, "lateral_rms_improvement_pct": improvement,
            "absolute_rms_improvement_m": delta,
            "baseline_common_lateral_rms_m": rms["pp"], "paired_gates_failed": pair.get("gates_failed")}, gates


def spread(values):
    return max(values) - min(values) if len(values) >= 2 else None


def case_report(entries, spec, baseline):
    gates = Gates()
    gates.check("all planned repetitions recorded", True if len(entries) >= spec["min_pairs"] else None)
    for section, keys in (("station_settings", ("grid_step_m", "max_gap_m", "max_gap_s")),
                          ("quality_settings", QUALITY_SETTINGS)):
        for key in keys:
            values = [lookup(entry if section == "station_settings" else entry["candidate"], section, key)
                      for entry, _ in entries]
            gates.check(f"same {key} across repeats", len(set(values)) == 1 if values and None not in values else None)
    baselines = [entry["baseline_common_lateral_rms_m"] for entry, _ in entries
                 if number(entry["baseline_common_lateral_rms_m"])]
    improvements = [entry["lateral_rms_improvement_pct"] for entry, _ in entries
                    if number(entry["lateral_rms_improvement_pct"])]
    deltas = [entry["absolute_rms_improvement_m"] for entry, _ in entries if number(entry["absolute_rms_improvement_m"])]
    repeat_spread = spread(baselines)
    improvement = median(improvements) if improvements else None
    if spec["require_improvement"]:
        gates.measure("median lateral RMS improvement", improvement, lambda n: n >= THRESHOLDS[f"{baseline}_improvement_pct"])
        gates.check("improvement over baseline repeat spread",
                    median(deltas) > repeat_spread if repeat_spread is not None and deltas else None)
        gates.check("improvement support for all pairs",
                    True if len(improvements) == len(entries) and entries else None)

    rows = []
    for entry, pair_gates in entries:
        quality_deltas = {}
        for key in QUALITY_FIELDS:
            pp = lookup(entry, "baseline", "quality", key, "value")
            candidate = lookup(entry, "candidate", "quality", key, "value")
            points = [lookup(row, "baseline", "quality", key, "value") for row, _ in entries]
            noise = spread([value for value in points if number(value)])
            allowed = None
            delta = None
            if number(pp) and number(candidate):
                delta = candidate - pp
                if noise is not None:
                    allowed = noise if pp <= noise else THRESHOLDS["quality_regression_fraction"] * pp
            pair_gates.check(f"quality regression {key}", delta <= allowed + 1e-9 if allowed is not None else None)
            quality_deltas[key] = {"baseline": pp, "candidate": candidate, "delta": delta,
                                   "allowed_delta": allowed, "baseline_repeat_spread": noise}
        rows.append({**entry, "quality_deltas": quality_deltas, **pair_gates.report()})
    worst = {}
    for key in ("lateral_rms_m", "lateral_p95_m", "lateral_max_m", "heading_p95_deg"):
        values = [lookup(row, "candidate", "tracking", key) for row in rows]
        worst[key] = max((value for value in values if number(value)), default=None)
    for outcome in ("failed", "missing"):
        if any(row["status"] == outcome for row in rows):
            gates.check("pair evidence", False if outcome == "failed" else None)
    counts = {}
    for role in ("baseline", "candidate"):
        counts[role] = {
            "completed": sum(lookup(row, role, "reached_stationary_goal") is True for row in rows),
            "collision_monitor_observed": sum(lookup(row, role, "collision_status_observed") is True for row in rows),
            "collisions": sum(lookup(row, role, "collision") is True for row in rows),
            "footprint_scored": sum(number(lookup(row, role, "footprint_outside_samples")) for row in rows),
            "footprint_escapes": sum((lookup(row, role, "footprint_outside_samples") or 0) > 0 for row in rows),
        }
    for field in ("active_ticks", "valid_ticks", "invalid_ticks", "deadline_misses"):
        values = [lookup(row, "timing", field) for row in rows]
        counts["candidate"][field] = {"total": sum(n for n in values if number(n)),
                                       "reported_trials": sum(map(number, values))}
    return {**gates.report(), "corner": spec["corner"], "reference_sha256": spec["reference_sha256"],
            "require_improvement": spec["require_improvement"], "expected_pairs": spec["min_pairs"], "observed_pairs": len(rows),
            "eligible_pairs": sum(row["status"] == "eligible" for row in rows),
            "counts": counts,
            "median_lateral_rms_improvement_pct": improvement, "improvement_pairs": len(improvements),
            "baseline_lateral_rms_repeat_spread_m": repeat_spread, "worst_candidate_tracking": worst, "pairs": rows}


def configured_cases(manifest):
    cases = {}
    for name, entry in manifest["cases"].items():
        key = (entry["corner"], entry["reference_sha256"])
        minimum = entry.get("min_pairs", 3)
        improvement = entry.get("require_improvement", True)
        if (not all(isinstance(value, str) and value for value in key) or key in cases
                or type(minimum) is not int or minimum < 2 or not isinstance(improvement, bool)):
            raise ValueError(f"invalid or duplicate frozen case {name}")
        cases[key] = {"id": name, "corner": key[0], "reference_sha256": key[1],
                      "min_pairs": minimum, "require_improvement": improvement}
    if not cases:
        raise ValueError("manifest requires at least one planned case")
    return cases


def campaign(manifest_path):
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    cases = configured_cases(manifest)
    require_receipts = manifest.get("require_supervised_receipts", False)
    if not isinstance(require_receipts, bool):
        raise ValueError("require_supervised_receipts must be a boolean")
    candidates = {}
    for name, entry in manifest["candidates"].items():
        baseline = entry.get("baseline", "pp")
        paths = entry["paired_reports"]
        if baseline not in ("pp", "kinematic") or not isinstance(paths, list):
            raise ValueError(f"invalid candidate {name}")
        results = {key: [] for key in cases}
        used, gates = set(), Gates()
        for filename in paths:
            path = (manifest_path.parent / filename).resolve()
            doc = read_object(path, gates, "paired report")
            paired_rows = doc.get("pairs")
            if not isinstance(paired_rows, list) or not paired_rows:
                gates.check(f"paired rows: {path}", None)
                continue
            for original in paired_rows:
                key = (original.get("corner"), original.get("reference_sha256"))
                if key not in cases:
                    gates.check(f"unplanned reference in {path}: {key}", False)
                    continue
                pair = {**original, "station_settings": doc.get("thresholds")}
                results[key].append(inspect_pair(pair, path, used, Gates(), require_receipts))
        reports = {spec["id"]: case_report(results[key], spec, baseline) for key, spec in cases.items()}
        for case_id, report in reports.items():
            gates.check(case_id, {"eligible": True, "failed": False, "missing": None}[report["status"]])
        candidates[name] = {**gates.report(), "baseline": baseline, "cases": reports}
    if not candidates:
        raise ValueError("manifest requires at least one candidate")
    return {"campaign_id": manifest["campaign_id"], "scope": "fixed-reference nominal closed-loop evidence",
            "require_supervised_receipts": require_receipts,
            "quality_repeatability_rule": "Use baseline range for the absolute quality tolerance when it equals or exceeds the paired baseline value.",
            "deployment_approved": False, "thresholds": THRESHOLDS, "candidates": candidates}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--output", type=Path, help="write a new JSON report")
    parser.add_argument("--require-eligible", action="store_true", help="exit 1 if no candidate meets all gates")
    args = parser.parse_args()
    try:
        report = campaign(args.manifest)
        payload = json.dumps(report, indent=2, allow_nan=False) + "\n"
        if args.output:
            with args.output.open("x", encoding="utf-8") as stream:
                stream.write(payload)
        else:
            print(payload, end="")
    except (KeyError, OSError, TypeError, ValueError) as exc:
        parser.error(str(exc))
    return int(args.require_eligible and not any(item["status"] == "eligible" for item in report["candidates"].values()))


if __name__ == "__main__":
    raise SystemExit(main())
