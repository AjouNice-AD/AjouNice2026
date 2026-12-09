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
RAW_COMMAND = "/mpc_ab/raw_ctrl_cmd"
VALID = "/control/autoware/controller_valid"
MPC_STEERING = "/control/command/steering"
MPC_PUBLISHER = "/mpc_lateral_controller"
CONTROL_PERIOD_S = 0.02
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

    counts = {topic: 0 for topic in (EGO, COMMAND, RAW_COMMAND, VALID, MPC_STEERING)}
    invalid = counts.copy()
    callers = {topic: set() for topic in (MPC_STEERING, VALID)}
    rows = {topic: {} for topic in counts}
    anchor = None
    with rosbag.Bag(str(path), "r") as bag:
        for topic, msg, stamp, header in bag.read_messages(topics=list(counts), return_connection_header=True):
            counts[topic] += 1
            when = stamp.to_sec()
            if topic in callers:
                caller = (header or {}).get("callerid", b"")
                callers[topic].add(caller.decode("utf-8", errors="replace") if isinstance(caller, bytes) else caller)
            if topic == VALID:
                if msg._type != "std_msgs/Bool":
                    invalid[topic] += 1
                else:
                    if msg.data and anchor is None:
                        anchor = when
                    rows[topic][when] = (float(msg.data),)
                continue
            try:
                if topic == EGO and msg._type == "morai_msgs/EgoVehicleStatus":
                    values = (math.radians(msg.wheel_angle), msg.acceleration.x, msg.acceleration.y, msg.velocity.x)
                elif topic in (COMMAND, RAW_COMMAND) and msg._type == "morai_msgs/CtrlCmd":
                    full_brake = msg.longlCmdType == 1 and (msg.accel, msg.brake, msg.steering) == (0., 1., 0.)
                    values = (msg.steering, float(full_brake))
                elif topic == MPC_STEERING and msg._type == "std_msgs/Float64":
                    values = (msg.data,)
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
        if topic in callers:
            topics[topic]["caller_ids"] = sorted(callers[topic])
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


def receipt_goal(path, anchor):
    try:
        receipt = json.loads(path.read_text(encoding="utf-8"))
        if (receipt["status"] == "SUCCESS" and receipt["drive"]["status"] == "goal"
                and receipt["bag"]["recorded_terminal_brake_and_ego"] is True):
            return receipt["drive"]["odom_stamp_ns"] * 1e-9 - anchor
    except (OSError, KeyError, TypeError, ValueError):
        pass
    return None


def candidate_scope(signals, topics, t_csv, vx_csv, max_gap, receipt_path, anchor):
    supervised = topics[RAW_COMMAND]["messages"] > 0
    scope = {
        "topic": RAW_COMMAND if supervised else COMMAND,
        "start_elapsed_s": 0.0 if supervised else float(t_csv[0]),
        "end_elapsed_s": float(t_csv[-1]),
        "end_source": "last_scored_ego_sample",
        "stationary_terminal_handoff_verified": False,
        "handoff_ego_vx_mps": None,
        "terminal_neutral_brake_elapsed_s": None,
        "goal_receipt_elapsed_s": None,
    }
    if not supervised or COMMAND not in signals or RAW_COMMAND not in signals:
        return scope
    t, values = signals[COMMAND]
    regular = np.flatnonzero((t >= 0.0) & (values[:, 1] == 0.0))
    if not regular.size or regular[-1] + 2 >= len(t):
        return scope
    brake = float(t[regular[-1] + 1])
    scope["terminal_neutral_brake_elapsed_s"] = brake
    goal = receipt_goal(receipt_path, anchor)
    if goal is not None and math.isfinite(goal) and 0.0 < goal <= t_csv[-1]:
        scope["goal_receipt_elapsed_s"] = goal
        scope["goal_receipt"] = str(receipt_path.resolve())
    raw_time, raw = signals[RAW_COMMAND]
    raw_differs = bool(np.any((raw_time >= brake) & (raw_time <= brake + max_gap) & (raw[:, 1] == 0.0)))
    scope["raw_non_terminal_after_final_brake"] = raw_differs
    if raw_differs and (scope["goal_receipt_elapsed_s"] is None or brake >= goal):
        end, reason = brake, "stationary_terminal_brake_override"
    elif scope["goal_receipt_elapsed_s"] is not None:
        # If both channels already command full brake, the wire cannot identify the
        # ownership change. Keep the raw controller action through the verified goal.
        end, reason = goal, "verified_goal_receipt"
    else:
        return scope
    speed = resample(t_csv, vx_csv, np.asarray([end]), max_gap)[0]
    if np.isfinite(speed) and abs(speed) <= 0.25:
        scope.update(end_elapsed_s=float(end), end_source=reason,
                     stationary_terminal_handoff_verified=True, handoff_ego_vx_mps=float(speed))
    return scope


def mpc_publish_limits(signals, topics, scope, angle_limit, rate_limit):
    period = CONTROL_PERIOD_S
    report = {
        "topic": MPC_STEERING, "validity_topic": VALID, "expected_caller_id": MPC_PUBLISHER,
        "publisher_verified": all(topics[topic]["caller_ids"] == [MPC_PUBLISHER] for topic in (MPC_STEERING, VALID)),
        "active_span_elapsed_s": [scope["start_elapsed_s"], scope["end_elapsed_s"]],
        "nominal_tick_period_s": period,
        "receive_interval_bounds_s": [0.5 * period, 1.5 * period],
        "rate_method": "steering angle delta divided by the nominal tick period for consecutive valid producer ticks",
    }
    if not report["publisher_verified"] or any(topic not in signals for topic in (MPC_STEERING, VALID)):
        return report
    t, values = signals[MPC_STEERING]
    tick, validity = signals[VALID]
    left, right = bracketing(t, tick)
    nearest = np.where(abs(t[left] - tick) < abs(t[right] - tick), left, right)
    close = abs(t[nearest] - tick) <= period / 2
    uses = np.bincount(nearest[close], minlength=len(t))
    matched = close & (uses[nearest] == 1)
    active = (tick >= scope["start_elapsed_s"]) & (tick < scope["end_elapsed_s"])
    valid = matched & (validity[:, 0] == 1.)
    angles = values[nearest, 0]
    intervals = np.diff(t[nearest])
    adjacent = active[:-1] & active[1:]
    valid_pairs = adjacent & valid[:-1] & valid[1:]
    nominal = (intervals >= 0.5 * period) & (intervals <= 1.5 * period) & (np.diff(nearest) == 1)
    rates = np.diff(angles)[valid_pairs & nominal] / period
    in_active = (t >= scope["start_elapsed_s"]) & (t < scope["end_elapsed_s"])
    report.update({
        "active_validity_ticks": int(active.sum()), "active_valid_matched_ticks": int((active & valid).sum()),
        "unpaired_active_validity_ticks": int((active & ~matched).sum()),
        "unpaired_active_steering_messages": int((in_active & (uses != 1)).sum()),
        "invalid_transition_pairs": int((adjacent & matched[:-1] & matched[1:] & ~(valid[:-1] & valid[1:])).sum()),
        "non_nominal_valid_pair_gaps": int((valid_pairs & ~nominal).sum()),
        "angle_limit_rad": limits(angles[active & valid], angle_limit),
        "rate_limit_radps": limits(rates, rate_limit),
        "observed_angle_rad": signal_stats(angles[active & valid]),
        "nominal_rate_radps": signal_stats(rates),
    })
    return report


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

    angle_limit = math.radians(args.steering_limit_deg) if args.steering_limit_deg is not None else None

    def steering_checks(label, topic, values, rate_bound, selected, native_selected):
        native_angles = np.empty(0)
        if topic in signals:
            t, source = signals[topic]
            native_angles = source[native_selected(t), 0]
        return {f"{label}_steering_angle_limit_rad": limits(native_angles, angle_limit),
                f"{label}_steering_rate_limit_radps": limits(differences(values, selected, 1, step), rate_bound)}

    scope = candidate_scope(signals, topics, t_csv, vx_csv, args.max_gap_s, args.bag.parent / "trial.json", anchor)
    result["candidate_steering_limit_scope"] = scope
    result["mpc_publish_steering_limits"] = mpc_publish_limits(signals, topics, scope, angle_limit, args.command_rate_limit_radps)
    candidate_topic = scope["topic"]

    def in_candidate_scope(t):
        starts = t >= scope["start_elapsed_s"]
        ends = (t < scope["end_elapsed_s"] if scope["stationary_terminal_handoff_verified"]
                else t <= scope["end_elapsed_s"])
        return starts & ends

    candidate_command = np.full(len(grid), np.nan)
    if candidate_topic in signals:
        t, raw = signals[candidate_topic]
        source_mask = in_candidate_scope(t)
        candidate_command = resample(t[source_mask], raw[source_mask, 0], grid, args.max_gap_s)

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
        def selected_native(t):
            within_tracking = (t >= t_csv[0]) & (t <= t_csv[-1])
            return within_tracking & in_moving_corner(t) if name == "moving_corner" else within_tracking

        def candidate_selected_native(t):
            return selected_native(t) & in_candidate_scope(t)

        for label, topic, values, bound in (("actual", EGO, steer, args.actual_rate_limit_radps),
                                            ("command", COMMAND, command, args.command_rate_limit_radps)):
            window.update(steering_checks(label, topic, values, bound, selected, selected_native))
        if candidate_topic == RAW_COMMAND:
            active = selected & in_candidate_scope(grid)
            window["candidate_steering_limits"] = {
                **steering_checks("actual", EGO, steer, args.actual_rate_limit_radps, active, candidate_selected_native),
                **steering_checks("command", RAW_COMMAND, candidate_command, args.command_rate_limit_radps,
                                  active, candidate_selected_native),
            }
            finite_positions = np.flatnonzero(np.isfinite(candidate_command[active]))
            size = int(active.sum())
            supported = int(finite_positions.size)
            window["candidate_command_coverage"] = {"grid_samples": size, "finite_grid_samples": supported,
                "leading_uncovered_ticks": int(finite_positions[0]) if supported else None,
                "trailing_uncovered_ticks": size - 1 - int(finite_positions[-1]) if supported else None,
                "interior_uncovered_ticks": int(finite_positions[-1] - finite_positions[0] + 1 - supported) if supported else None,
            }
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
