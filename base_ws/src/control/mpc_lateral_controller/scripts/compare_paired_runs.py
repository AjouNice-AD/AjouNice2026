#!/usr/bin/env python3
"""Compare fixed-reference PP/MPC trials at the same moving corner stations."""

import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from morai_ab import bundled_reference


FIELDS = (
    "elapsed_s", "matched_gt_station_m", "ego_vx_mps", "lateral_error_m", "heading_error_rad",
)
TIMING_TOPIC = "/mpc_lateral_controller/debug/timing"
MIN_TIMING_VALID_TICKS = 100


def load_trial(directory):
    with (directory / "summary.json").open() as source:
        summary = json.load(source)
    csv_path = directory / "gt_tracking.csv"
    with csv_path.open(newline="") as source:
        rows = list(csv.DictReader(source))
    if not rows or len(rows) != summary["ego_samples"]:
        raise ValueError(f"missing rows or inconsistent ego sample count in {directory}")
    data = np.asarray([[float(row[field]) for field in FIELDS] for row in rows])
    if not np.isfinite(data).all() or data[0, 0] < 0 or np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError(f"invalid GT data or non-increasing timestamps in {directory}")
    corner_flags = [row["scored_corner"] for row in rows]
    if set(corner_flags) - {"True", "False"}:
        raise ValueError(f"invalid scored_corner value in {directory}")
    moving_corner = (np.asarray(corner_flags) == "True") & (data[:, 2] >= 1.0)
    if np.count_nonzero(moving_corner) != summary["corner_samples"]:
        raise ValueError(f"inconsistent corner sample count in {directory}")
    return {
        "summary": summary, "data": data, "moving_corner": moving_corner,
        "directory": str(directory.resolve()),
        "bag": Path(summary["bag"]).resolve(),
        "csv_sha256": hashlib.sha256(csv_path.read_bytes()).hexdigest(),
    }


def station_grid(bundle, spacing):
    info, points = bundled_reference(bundle)
    # The GT matcher accumulates distances along the resampled XY geometry.
    xy = points[:, 1:3]
    stations = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    grid = np.arange(0.0, stations[-1], spacing)
    xy_grid = np.column_stack([np.interp(grid, stations, axis) for axis in xy.T])
    roi = np.linalg.norm(xy_grid - info["corner_center_m"], axis=1) <= info["corner_radius_m"]
    corner = info["corner"]
    outside_sign = info.get("corner_outside_sign", -1 if corner in ("A", "B") else None)
    if not np.any(roi) or corner not in ("A", "B", "C", "D", "E") or outside_sign not in (-1, 1):
        raise ValueError(f"missing frozen corner ROI or outside sign in {bundle}")
    return (corner, info["reference_sha256"]), (grid[roi], outside_sign)


def align(trial, grid, max_gap_m, max_gap_s):
    time, station, speed, lateral, heading = trial["data"].T
    eligible = trial["moving_corner"]
    aligned = np.full((grid.size, 3), np.nan)
    # Enter each station once. Recrossing or a turn back cannot replace earlier data.
    advances = np.r_[True, station[1:] > np.maximum.accumulate(station)[:-1] + 1e-6]
    indices = np.flatnonzero(advances)
    if indices.size < 2:
        return aligned
    right = np.searchsorted(station[indices], grid, side="right")
    in_range = (right > 0) & (right < indices.size)
    target = np.flatnonzero(in_range)
    pre, post = indices[right[in_range] - 1], indices[right[in_range]]
    ds, dt = station[post] - station[pre], time[post] - time[pre]
    bad_count = np.r_[0, np.cumsum(~eligible)]
    supported = (ds <= max_gap_m) & (dt <= max_gap_s) & (bad_count[post + 1] == bad_count[pre])
    target, pre, post, ds = target[supported], pre[supported], post[supported], ds[supported]
    fraction = (grid[target] - station[pre]) / ds
    heading_step = np.arctan2(np.sin(heading[post] - heading[pre]), np.cos(heading[post] - heading[pre]))
    interp_heading = heading[pre] + fraction * heading_step
    aligned[target] = np.column_stack((
        speed[pre] + fraction * (speed[post] - speed[pre]),
        lateral[pre] + fraction * (lateral[post] - lateral[pre]),
        np.arctan2(np.sin(interp_heading), np.cos(interp_heading)),
    ))
    return aligned


def distribution(values):
    return {
        "rms": float(np.sqrt(np.mean(values ** 2))),
        "p95": float(np.quantile(values, 0.95)),
        "max": float(np.max(values)),
    }


def tracking(values, outside_sign):
    _, lateral, heading = values.T
    outside = outside_sign * lateral
    return {
        "lateral_abs_m": distribution(np.abs(lateral)),
        "lateral_signed_mean_m": float(np.mean(lateral)),
        "outside_m": distribution(np.maximum(0.0, outside)),
        "outside_fraction": float(np.mean(outside > 0.0)),
        "heading_abs_deg": distribution(np.abs(np.degrees(heading))),
    }


def timing_report(trial, topic):
    import rosbag

    valid_topic = "/control/autoware/controller_valid"
    model_topic = "/mpc_lateral_controller/debug/active_model"
    started_s = None
    final_elapsed_s = trial["data"][-1, 0]
    ego_time = trial["data"][:, 0]
    models, corner_models = Counter(), Counter()
    ticks, received_times, malformed = [], [], 0
    with rosbag.Bag(str(trial["bag"]), "r") as bag:
        for name, msg, stamp in bag.read_messages(topics=[valid_topic, topic, model_topic]):
            elapsed = stamp.to_sec()
            if started_s is None:
                if name == valid_topic and msg.data:
                    started_s = elapsed
                continue
            if elapsed - started_s > final_elapsed_s + 1e-6:
                break
            if name == topic:
                entry = np.asarray(msg.data[:7], dtype=float)
                if len(entry) < 7 or not np.isfinite(entry).all() or set(entry[5:]) - {0.0, 1.0}:
                    malformed += 1
                else:
                    ticks.append(entry)
                    received_times.append(elapsed)
            elif name == model_topic and msg.data:
                models[msg.data] += 1
                since_start = elapsed - started_s
                i = int(np.searchsorted(ego_time, since_start, side="right")) - 1
                if i >= 0 and since_start - ego_time[i] <= 0.1 and trial["moving_corner"][i]:
                    corner_models[msg.data] += 1
    result = {
        "topic": topic, "active_ticks": len(ticks), "malformed": malformed,
        "minimum_valid_ticks": MIN_TIMING_VALID_TICKS, "screen_passed": False,
        "active_model_counts": dict(models), "moving_corner_model_counts": dict(corner_models),
    }
    if not ticks:
        return result
    rows = np.asarray(ticks)
    intervals = np.diff(received_times)
    valid = rows[rows[:, 5] == 1]
    misses = int(np.count_nonzero(rows[:, 6]))
    publish_p99 = float(np.quantile(valid[:, 2], 0.99)) if len(valid) else None
    result.update({
        "valid_ticks": len(valid), "invalid_ticks": len(rows) - len(valid), "deadline_misses": misses,
        "release_to_publish_p99_ms": publish_p99,
        "release_to_publish_max_ms": float(np.max(valid[:, 2])) if len(valid) else None,
        "solver_p99_ms": float(np.quantile(valid[:, 3], 0.99)) if len(valid) else None,
        "recorded_tick_rate_hz": float(1.0 / np.mean(intervals)) if len(intervals) and intervals.sum() > 0 else None,
        "recorded_tick_interval_p95_ms": float(1000.0 * np.quantile(intervals, 0.95)) if len(intervals) else None,
        "screen_passed": bool(
            not malformed and not misses and len(valid) >= MIN_TIMING_VALID_TICKS and publish_p99 <= 15.0
        ),
    })
    return result


def compare(pp, mpc, key, grid, outside_sign, args):
    pp_aligned, mpc_aligned = (
        align(trial, grid, args.max_gap_m, args.max_gap_s) for trial in (pp, mpc)
    )
    pp_mask = np.isfinite(pp_aligned[:, 0])
    mpc_mask = np.isfinite(mpc_aligned[:, 0])
    common = pp_mask & mpc_mask
    coverage = float(np.mean(common))
    common_n = int(np.count_nonzero(common))
    errors, tracking_metrics, improvement, speed_mismatch = [], None, None, None
    if common_n:
        compared = (pp_aligned[common], mpc_aligned[common])
        speed_mismatch = float(np.median(np.abs(compared[0][:, 0] - compared[1][:, 0])) * 3.6)
        tracking_metrics = {name: tracking(values, outside_sign) for name, values in zip(("pp", "mpc"), compared)}
        baseline = tracking_metrics["pp"]["lateral_abs_m"]["rms"]
        if baseline > 1e-9:
            improvement = 100.0 * (baseline - tracking_metrics["mpc"]["lateral_abs_m"]["rms"]) / baseline
    if common_n < args.min_common_points or coverage < args.min_coverage:
        errors.append("insufficient_common_station_coverage")
    if speed_mismatch is None or speed_mismatch > args.max_speed_mismatch_kph:
        errors.append("speed_match_unverified_or_outside_limit")
    for name, trial in (("pp", pp), ("mpc", mpc)):
        summary = trial["summary"]
        if summary["corner_samples"] < args.min_corner_samples:
            errors.append(f"{name}_insufficient_moving_corner_samples")
        if not summary["reached_stationary_goal"]:
            errors.append(f"{name}_stationary_goal_unconfirmed")
        if not summary["collision_status_observed"] or summary["collision"]:
            errors.append(f"{name}_collision_status_unconfirmed_or_collision")
        if summary["implausible_pose_steps"]:
            errors.append(f"{name}_implausible_pose_steps")
    result = {
        "corner": key[0], "reference_sha256": key[1],
        "corner_outside_sign": outside_sign,
        "pp_scored_directory": pp["directory"], "mpc_scored_directory": mpc["directory"],
        "pp_bag": str(pp["bag"]), "mpc_bag": str(mpc["bag"]),
        "roi_grid_points": grid.size, "common_points": common_n, "common_coverage": coverage,
        "pp_coverage": float(np.mean(pp_mask)), "mpc_coverage": float(np.mean(mpc_mask)),
        "common_station_min_m": float(grid[common][0]) if common_n else None,
        "common_station_max_m": float(grid[common][-1]) if common_n else None,
        "median_abs_speed_mismatch_kph": speed_mismatch, "tracking_on_common_stations": tracking_metrics,
        "lateral_rms_improvement_pct": improvement, "eligible": not errors, "gates_failed": errors,
    }
    if args.timing:
        result["mpc_active_drive_timing"] = timing_report(mpc, args.timing_topic)
    return result


def campaign(args):
    grids = dict(station_grid(bundle, args.grid_step_m) for bundle in args.bundle)
    used_bags, used_tracks = set(), set()
    pairs = []
    for pp_dir, mpc_dir in args.pair:
        pp, mpc = load_trial(pp_dir), load_trial(mpc_dir)
        keys = {(trial["summary"]["corner"], trial["summary"]["reference_sha256"]) for trial in (pp, mpc)}
        if len(keys) != 1 or not keys <= grids.keys():
            raise ValueError("each pair must match one supplied frozen bundle by corner and reference SHA-256")
        for trial in (pp, mpc):
            if trial["bag"] in used_bags or trial["csv_sha256"] in used_tracks:
                raise ValueError(f"scored tracking data or source bag reused: {trial['directory']}")
            used_bags.add(trial["bag"])
            used_tracks.add(trial["csv_sha256"])
        key = keys.pop()
        grid, outside_sign = grids[key]
        pairs.append(compare(pp, mpc, key, grid, outside_sign, args))
    campaigns = []
    for corner, reference_sha in grids:
        same_reference = [pair for pair in pairs if (pair["corner"], pair["reference_sha256"]) == (corner, reference_sha)]
        eligible = [pair for pair in same_reference if pair["eligible"]]
        improvements = [pair["lateral_rms_improvement_pct"] for pair in eligible
                        if pair["lateral_rms_improvement_pct"] is not None]
        campaigns.append({
            "corner": corner, "reference_sha256": reference_sha,
            "pairs": len(same_reference), "eligible_independent_pairs": len(eligible),
            "repeat_gate_passed": len(eligible) >= args.min_repeats,
            "median_lateral_rms_improvement_pct": float(np.median(improvements)) if improvements else None,
        })
    thresholds = {
        key: value for key, value in vars(args).items()
        if key not in ("bundle", "pair", "output", "timing", "timing_topic", "require_repeats")
    }
    return {"thresholds": thresholds, "pairs": pairs, "campaigns": campaigns}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", action="append", required=True, type=Path, help="frozen bundle, repeat for each corner")
    parser.add_argument("--pair", action="append", nargs=2, required=True, type=Path, metavar=("PP_SCORED", "MPC_SCORED"))
    parser.add_argument("--output", type=Path, help="new JSON file, otherwise stdout")
    parser.add_argument("--grid-step-m", type=float, default=0.25)
    parser.add_argument("--max-gap-m", type=float, default=1.0)
    parser.add_argument("--max-gap-s", type=float, default=0.25)
    parser.add_argument("--min-coverage", type=float, default=0.80)
    parser.add_argument("--min-common-points", type=int, default=30)
    parser.add_argument("--min-corner-samples", type=int, default=20)
    parser.add_argument("--max-speed-mismatch-kph", type=float, default=2.0)
    parser.add_argument("--min-repeats", type=int, default=3, help="independent eligible pairs per fixed bundle")
    parser.add_argument("--require-repeats", action="store_true", help="exit 1 after reporting if any repeat gate fails")
    parser.add_argument("--timing", action="store_true", help="read MPC active-drive timing from the original ROS1 bag")
    parser.add_argument("--timing-topic", default=TIMING_TOPIC)
    args = parser.parse_args()
    positive = (args.grid_step_m, args.max_gap_m, args.max_gap_s, args.min_coverage, args.min_common_points,
                args.min_corner_samples, args.max_speed_mismatch_kph, args.min_repeats)
    if not all(np.isfinite(value) and value > 0 for value in positive) or args.min_coverage > 1:
        parser.error("thresholds must be finite and positive, with 0 < minimum coverage <= 1")
    try:
        report = campaign(args)
        encoded = json.dumps(report, indent=2, allow_nan=False)
        if args.output:
            with args.output.open("x", encoding="utf-8") as stream:
                stream.write(encoded + "\n")
        else:
            print(encoded)
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))
    return int(args.require_repeats and not all(row["repeat_gate_passed"] for row in report["campaigns"]))


if __name__ == "__main__":
    raise SystemExit(main())
