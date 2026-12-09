#!/usr/bin/env python3
"""Score steering, acceleration and speed from a MORAI drive bag and its scored CSV."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


EGO = "/Ego_topic"
COMMAND = "/ctrl_cmd"
VALID = "/control/autoware/controller_valid"
TIME_TOLERANCE_S = 1e-6
LIMIT_TOLERANCE = 1e-6


def tracking_csv(path):
    rows = []
    numeric = ("elapsed_s", "ego_vx_mps", "target_velocity_mps")
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if not set((*numeric, "scored_corner")).issubset(reader.fieldnames or []):
            raise ValueError("tracking CSV lacks elapsed_s, ego_vx_mps, target_velocity_mps or scored_corner")
        for row in reader:
            flag = row["scored_corner"].strip().lower()
            if flag not in ("true", "false", "0", "1"):
                raise ValueError(f"invalid scored_corner at CSV line {reader.line_num}")
            rows.append((*[float(row[key]) for key in numeric], flag in ("true", "1")))
    table = np.asarray(rows)
    if len(table) < 2 or not np.isfinite(table).all() or table[0, 0] < 0 or (np.diff(table[:, 0]) < 0).any():
        raise ValueError("need two or more finite tracking rows in elapsed-time order")
    return table


def read_bag(path):
    import rosbag

    counts = {topic: 0 for topic in (EGO, COMMAND, VALID)}
    invalid = counts.copy()
    rows = {EGO: {}, COMMAND: {}}
    anchor = None
    with rosbag.Bag(str(path), "r") as bag:
        for topic, msg, stamp in bag.read_messages(topics=list(counts)):
            counts[topic] += 1
            when = stamp.to_sec()
            if topic == VALID:
                if msg._type != "std_msgs/Bool":
                    invalid[topic] += 1
                elif msg.data and anchor is None:
                    anchor = when
                continue
            try:
                if topic == EGO and msg._type == "morai_msgs/EgoVehicleStatus":
                    values = (math.radians(msg.wheel_angle), msg.acceleration.x, msg.acceleration.y, msg.velocity.x)
                elif topic == COMMAND and msg._type == "morai_msgs/CtrlCmd":
                    values = (msg.steering,)
                else:
                    raise ValueError("unexpected topic message type")
                if all(map(math.isfinite, values)):
                    rows[topic][when] = values
                else:
                    invalid[topic] += 1
            except (AttributeError, ValueError):
                invalid[topic] += 1
    signals = {}
    topics = {}
    for topic in counts:
        topics[topic] = {"messages": counts[topic], "invalid_messages": invalid[topic]}
        if topic in rows:
            times = sorted(rows[topic])
            topics[topic]["distinct_finite_times"] = len(times)
            topics[topic]["duplicate_finite_times"] = counts[topic] - invalid[topic] - len(times)
            if times and anchor is not None:
                signals[topic] = np.array(times) - anchor, np.asarray([rows[topic][t] for t in times])
    return anchor, topics, signals


def bracketing(t, target):
    right = np.clip(np.searchsorted(t, target), 0, len(t) - 1)
    left = np.clip(right - 1, 0, len(t) - 1)
    return left, right


def resample(t, values, grid, gap):
    if not len(t):
        return np.full(len(grid), np.nan)
    left, right = bracketing(t, grid)
    closest = np.where(abs(t[left] - grid) < abs(t[right] - grid), left, right)
    exact = abs(t[closest] - grid) <= TIME_TOLERANCE_S
    bracketed = (t[left] <= grid) & (grid <= t[right]) & (t[right] - t[left] <= gap)
    return np.where(exact, values[closest], np.where(bracketed, np.interp(grid, t, values), np.nan))


def signal_stats(values):
    values = abs(values[np.isfinite(values)])
    return {"samples": int(values.size), "rms": float(np.sqrt(np.mean(values ** 2))) if values.size else None,
            "p95_abs": float(np.quantile(values, 0.95)) if values.size else None,
            "max_abs": float(np.max(values)) if values.size else None}


def differences(values, selected, intervals, step):
    missing = np.r_[0, np.cumsum(~(selected & np.isfinite(values)))]
    valid = (missing[intervals + 1:] - missing[:-(intervals + 1)]) == 0
    return np.where(valid, (values[intervals:] - values[:-intervals]) / (step * intervals), np.nan)


def limits(values, limit):
    values = abs(values[np.isfinite(values)])
    if limit is None:
        return None
    return {"limit": limit, "checked_samples": int(values.size),
            "violations": int((values > limit + LIMIT_TOLERANCE).sum()) if values.size else None}


def score(args):
    tracking = tracking_csv(args.tracking)
    anchor, topics, signals = read_bag(args.bag)
    result = {
        "bag": str(args.bag.resolve()), "tracking_csv": str(args.tracking.resolve()), "topics": topics,
        "first_valid_bag_time_s": anchor, "status": "missing_first_valid_message" if anchor is None else "scored",
        "period_s": args.period_s, "max_interpolation_gap_s": args.max_gap_s,
        "derivative_span_s": args.derivative_intervals * args.period_s,
        "sample_method": "linear between adjacent bag receipt samples; no extrapolation or long-gap bridging",
        "limit_method": "native angle samples and one-step grid rates; observed rates use bag receipt times",
        "minimum_corner_speed_mps": args.min_corner_speed_mps,
        "windows": {},
    }
    if anchor is None:
        return result
    # Keep the time origin and the moving-corner criterion used in morai_ab.score().
    t_csv, vx_csv, speed_ref, corner = tracking.T
    if EGO in signals:
        t_ego, ego = signals[EGO]
        csv_alignment = resample(t_ego, ego[:, 3], t_csv, 0.0)
        aligned = np.isfinite(csv_alignment)
        mismatched = aligned & (abs(csv_alignment - vx_csv) > 1e-5)
        result["csv_alignment"] = {"rows": len(tracking), "same_bag_ego_time_rows": int(aligned.sum()),
                                   "same_time_speed_mismatch_rows": int(mismatched.sum())}
        if not aligned.any() or mismatched.any():
            raise ValueError("tracking CSV does not align with this bag's Ego time and speed")
    step = args.period_s
    grid_index = np.arange(math.ceil((t_csv[0] - TIME_TOLERANCE_S) / step),
                           math.floor((t_csv[-1] + TIME_TOLERANCE_S) / step) + 1)
    grid = grid_index * step
    if grid.size < 2:
        raise ValueError("tracking range does not contain two resampling ticks")

    channels = ((EGO, 0), (EGO, 1), (EGO, 2), (EGO, 3), (COMMAND, 0))
    data = []
    for topic, column in channels:
        if topic in signals:
            t, values = signals[topic]
            data.append(resample(t, values[:, column], grid, args.max_gap_s))
        else:
            data.append(np.full(len(grid), np.nan))
    steer, ax, ay, vx, command = data
    target = resample(t_csv, speed_ref, grid, args.max_gap_s)

    def in_moving_corner(t):
        scored = resample(t_csv, corner, t, args.max_gap_s)
        speed = resample(t_csv, vx_csv, t, args.max_gap_s)
        return (scored >= 1 - 1e-9) & (speed >= args.min_corner_speed_mps)

    result["grid_time_span_s"] = [float(grid[0]), float(grid[-1])]
    for name, selected in (("scored_run", np.ones(len(grid), dtype=bool)),
                           ("moving_corner", in_moving_corner(grid))):
        signals_to_score = {
            "actual_steering_rad": steer, "command_steering_rad": command,
            "longitudinal_acceleration_mps2": ax, "lateral_acceleration_mps2": ay,
            "speed_tracking_error_mps": vx - target,
        }
        window = {key: signal_stats(values[selected]) for key, values in signals_to_score.items()}
        window["grid_samples"] = int(selected.sum())
        window["joint_coverage_samples"] = int((selected & np.isfinite([*data, target]).all(axis=0)).sum())
        for key, values in (("actual_steering_rate_radps", steer), ("command_steering_rate_radps", command),
                            ("lateral_jerk_mps3", ay)):
            window[key] = signal_stats(differences(values, selected, args.derivative_intervals, step))
        angle_limit = math.radians(args.steering_limit_deg) if args.steering_limit_deg is not None else None
        for label, topic, values, bound in (("actual", EGO, steer, args.actual_rate_limit_radps),
                                            ("command", COMMAND, command, args.command_rate_limit_radps)):
            native_angles = np.empty(0)
            if topic in signals:
                t, source = signals[topic]
                native_mask = (t >= t_csv[0]) & (t <= t_csv[-1])
                if name == "moving_corner":
                    native_mask &= in_moving_corner(t)
                native_angles = source[native_mask, 0]
            window[f"{label}_steering_angle_limit_rad"] = limits(native_angles, angle_limit)
            window[f"{label}_steering_rate_limit_radps"] = limits(differences(values, selected, 1, step), bound)
        result["windows"][name] = window
    if any(not topics[topic]["distinct_finite_times"] for topic in (EGO, COMMAND)):
        result["status"] = "missing_signal_topic_or_finite_samples"
    return result


def positive(arg):
    value = float(arg)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("need a finite positive value")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--tracking", required=True, type=Path, help="gt_tracking.csv from morai_ab.py score")
    parser.add_argument("--output", type=Path, help="optional new JSON file")
    parser.add_argument("--period-s", type=positive, default=0.02)
    parser.add_argument("--max-gap-s", type=positive, default=0.10)
    parser.add_argument("--min-corner-speed-mps", type=positive, default=1.0)
    parser.add_argument("--derivative-intervals", type=int, default=5, help="difference span in resampling ticks")
    parser.add_argument("--steering-limit-deg", type=positive)
    parser.add_argument("--actual-rate-limit-radps", type=positive)
    parser.add_argument("--command-rate-limit-radps", type=positive)
    args = parser.parse_args()
    if args.derivative_intervals < 1:
        parser.error("--derivative-intervals must be at least 1")
    try:
        report = json.dumps(score(args), indent=2, allow_nan=False) + "\n"
        if args.output:
            with args.output.open("x", encoding="utf-8") as stream:
                stream.write(report)
        print(report, end="")
    except (OSError, ValueError) as exc:
        parser.exit(1, f"score_control_quality: {exc}\n")


if __name__ == "__main__":
    main()
