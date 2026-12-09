#!/usr/bin/env python3
"""Measure MORAI rear-axle tracking of causal online plans from a competition bag.

Use the AW149 runtime environment for ROS bag deserialization. Mission outcomes
remain in the validator events, and a partial attempt only contributes the samples
recorded during its observed control window. The online plans can differ by run.
"""

import argparse
from collections import Counter, defaultdict
import csv
from datetime import datetime
import json
import math
from pathlib import Path

import numpy as np
import rosbag
import yaml
from trajectory_validator.metrics import normalize_angle, yaw_from_quaternion


EGO = "/Ego_topic"
PLAN = "/planning/trajectory"
TF = "/tf_static"
ROUTE = "/competition_route_requester/request_status"
STATE = "/localization/control_kinematic_state"
PP_ERROR = "/purepursuit_autoware/debug/lateral_error"
MPC = "/mpc_lateral_controller/debug/"
COMMAND = "/ctrl_cmd"
COMMAND_OWNER = "/longi_pi_autoware"
GEAR = "/vehicle/status/gear"
FRAME_GT = "morai_map"
FRAME_PLAN = "map"
EGO_BURST_WINDOW_S = .002


def bag_callerid(header):
    caller = header.get("callerid", header.get(b"callerid", ""))
    return caller.decode("utf-8", errors="replace") if isinstance(caller, bytes) else caller


class LocalPlan:
    def __init__(self, message):
        if message.header.frame_id != FRAME_PLAN or len(message.points) < 2:
            raise ValueError("expected a multi-point plan in map")
        self.points = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z,
                                 yaw_from_quaternion(p.pose.orientation),
                                 p.longitudinal_velocity_mps] for p in message.points])
        if not np.isfinite(self.points).all():
            raise ValueError("nonfinite trajectory")
        self.delta = np.diff(self.points[:, :2], axis=0)
        self.length = np.linalg.norm(self.delta, axis=1)
        self.nonzero = self.length > 1e-4
        if not self.nonzero.any():
            raise ValueError("degenerate trajectory")
        self.first_segment, self.last_segment = np.flatnonzero(self.nonzero)[[0, -1]]
        self.divide_length = np.where(self.nonzero, self.length, 1.0)
        self.delta_yaw = angle(np.diff(self.points[:, 3]))
        self.stations = np.r_[0., np.cumsum(self.length)]
        unique = np.r_[True, self.nonzero]
        geometry = self.points[unique, :2]
        stations = self.stations[unique]
        offset = np.gradient(geometry, stations, axis=0)
        headings = np.unwrap(np.arctan2(offset[:, 1], offset[:, 0]))
        self.curvature = np.interp(self.stations, stations, np.gradient(headings, stations))

    def score(self, x, y, z, yaw, max_z_difference_m):
        displacement = np.array([x, y]) - self.points[:-1, :2]
        ratio = np.clip(np.sum(displacement * self.delta, axis=1) /
                        self.divide_length ** 2, 0, 1)
        residual = displacement - ratio[:, None] * self.delta
        squared_error = np.sum(residual ** 2, axis=1)
        z_refs = self.points[:-1, 2] + ratio * np.diff(self.points[:, 2])
        eligible = self.nonzero & (np.abs(z_refs - z) <= max_z_difference_m)
        if not eligible.any():
            return None
        squared_error[~eligible] = np.inf
        i = int(np.argmin(squared_error))
        u = ratio[i]
        point_yaw = self.points[i, 3] + u * self.delta_yaw[i]
        nx, ny = -math.sin(point_yaw), math.cos(point_yaw)
        x_ref, y_ref = self.points[i, :2] + u * self.delta[i]
        z_ref = z_refs[i]
        speed_ref = self.points[i, 4] + u * (self.points[i + 1, 4] - self.points[i, 4])
        curve = self.curvature[i] + u * (self.curvature[i + 1] - self.curvature[i])
        return {
            "ref_x_m": x_ref, "ref_y_m": y_ref, "ref_z_m": z_ref,
            "ref_speed_mps": speed_ref, "ref_curvature_m_inv": curve,
            "lateral_error_m": residual[i] @ np.array([nx, ny]),
            "heading_error_deg": math.degrees(normalize_angle(yaw - point_yaw)),
            "projection_distance_m": math.sqrt(squared_error[i]),
            "segment_idx": i, "fraction": u,
            "projection_extrapolation_endpoint": bool(
                (i == self.first_segment and u == 0.) or (i == self.last_segment and u == 1.)),
        }


def angle(a):
    return np.arctan2(np.sin(a), np.cos(a))


def stats(values):
    x = np.asarray(values, dtype=float)
    if not x.size:
        return None
    return dict(rms=float(np.sqrt(np.mean(x*x))), median=float(np.median(x)),
                p95=float(np.quantile(x, 0.95)), p99=float(np.quantile(x, 0.99)),
                max=float(x.max()))


def position(message, tf, yaw_offset):
    if message.header.frame_id != FRAME_GT:
        raise ValueError("unexpected native Ego frame")
    tx, ty, tz, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    px, py = message.position.x, message.position.y
    return (tx + c*px - s*py, ty + s*px + c*py, tz + message.position.z,
            normalize_angle(math.radians(message.heading + yaw_offset)+yaw))


def ego_tracking_signature(message):
    # The UDP bridge stamps ROS receipt time and does not export the native
    # packet's sec/nsec. Compare only the values used to evaluate tracking.
    p, v = message.position, message.velocity
    return (message.unique_id, p.x, p.y, p.z, message.heading, v.x, v.y, v.z)


def metrics(rows):
    speed = [abs(row["speed_mps"])*3.6 for row in rows]
    curves = [abs(row["ref_curvature_m_inv"]) for row in rows]
    lat = [row["lateral_error_m"] for row in rows]
    head = [row["heading_error_deg"] for row in rows]
    outside = [max(0., -math.copysign(1., row["ref_curvature_m_inv"])*row["lateral_error_m"])
               for row in rows if abs(row["ref_curvature_m_inv"]) >= .01]
    return dict(samples=len(rows), speed_kph=stats(speed), curvature_m_inv=stats(curves),
                lateral_abs_m=stats(np.abs(lat)), heading_abs_deg=stats(np.abs(head)),
                lateral_signed_mean_m=float(np.mean(lat)) if lat else None,
                outside_error_m=stats(outside), turning_samples=len(outside),
                nearest_xy_distance_m=stats([row["projection_distance_m"] for row in rows]),
                abs_z_delta_m=stats([abs(row["ego_z_m"] - row["ref_z_m"]) for row in rows]),
                endpoint_samples=sum(row["projection_extrapolation_endpoint"] for row in rows),
                trajectory_rx_age_s=stats([row["plan_rx_age_s"] for row in rows]))


def rank_events(rows, field, count=6):
    keys = ("elapsed_s", "travel_m", "ego_x_m", "ego_y_m", "native_x_m", "native_y_m",
            "speed_mps", "route_key", "ref_curvature_m_inv", "lateral_error_m",
            "heading_error_deg", "projection_distance_m", "plan_rx_age_s")
    result = []
    for row in sorted(rows, key=lambda r: abs(r[field]), reverse=True):
        if any(abs(row["travel_m"] - p["travel_m"]) < 15. for p in result):
            continue
        result.append({key: row[key] for key in keys})
        if len(result) == count:
            break
    return result


def event_time(row):
    return datetime.fromisoformat(row["time"]).timestamp()


def one_event(events, name, required=True):
    matches = [row for row in events if row["event"] == name]
    if len(matches) == 1:
        return matches[0]
    if required or matches:
        raise ValueError(f"expected exactly one {name}, found {len(matches)}")
    return None


def intervals(samples, gap_s):
    """Group consecutive received values and cap the gap bridged by one sample."""
    spans = []
    for index, (when, value) in enumerate(samples):
        end = when
        if index + 1 < len(samples):
            following = samples[index + 1][0]
            if following - when <= gap_s:
                end = following
        if spans and spans[-1]["value"] == value and when <= spans[-1]["end_elapsed_s"] + 1e-9:
            spans[-1]["end_elapsed_s"] = end
            spans[-1]["samples"] += 1
        else:
            spans.append(dict(value=value, start_elapsed_s=when, end_elapsed_s=end, samples=1))
    for span in spans:
        span["duration_s"] = span["end_elapsed_s"] - span["start_elapsed_s"]
    return spans


def score_bag(bag_path, maximum_age_s, moving_gate_mps, max_z_difference_m,
              max_plan_distance_m, max_plan_heading_deg):
    parent = bag_path.parent
    events = [json.loads(line) for line in (parent/"events.jsonl").read_text().splitlines()]
    controller_event = one_event(events, "CONTROLLER_START", required=False)
    run_finished = one_event(events, "RUN_FINISHED", required=False)
    case_result = one_event(events, "CASE_RESULT", required=False)
    finish_line = one_event(events, "FINISH_LINE_CROSSED", required=False)
    stop_event = run_finished or case_result
    report = {
        "bag": str(bag_path),
        "mission_result": (case_result or run_finished or {}).get("reason"),
        "mission_detail": (case_result or {}).get("error"),
        "finish_event_observed": finish_line is not None,
        "controller_start_event_observed": controller_event is not None,
        "control_window_end_event": stop_event["event"] if stop_event else None,
    }
    if controller_event is None:
        report["tracking_status"] = "controller_start_unobserved"
        return report, []
    snapshot = parent / "ros_parameters_after_control.yaml"
    if not snapshot.is_file():
        snapshot = parent / "ros_parameters.yaml"
    if not snapshot.is_file():
        report["tracking_status"] = "heading_calibration_snapshot_missing"
        return report, []
    motion = (yaml.safe_load(snapshot.read_text()) or {}).get("morai_gt_motion_adapter", {})
    if "use_heading_correction" not in motion or "heading_yaw_offset_deg" not in motion:
        report["tracking_status"] = "heading_calibration_snapshot_missing"
        return report, []
    yaw_offset = float(motion["heading_yaw_offset_deg"]) if motion["use_heading_correction"] else 0.
    start_event_s = event_time(controller_event)
    topics = [TF, EGO, PLAN, ROUTE, STATE, COMMAND, GEAR, PP_ERROR,
              MPC+"timing", MPC+"active_model", MPC+"solver_status"]
    rows, mpc_ticks, command_rx = [], [], []
    coverage_samples, solver_samples = [], []
    counts, models, statuses, route_checks, gear_counts = Counter(), Counter(), Counter(), {}, Counter()
    plan_source_lag, native_vs_control_pose = [], []
    rejected_plan_distances, rejected_plan_headings = [], []
    closest_ego = None
    tf = latest_plan = odom = previous = first_owned_command_s = last_distinct_ego = None
    last_pp_error = last_gear = None
    travel = 0.
    route = ""
    with rosbag.Bag(str(bag_path)) as bag:
        end = event_time(stop_event) if stop_event else bag.get_end_time()
        info = bag.get_type_and_topic_info().topics
        schemas = {topic: {"type": info[topic].msg_type, "n": info[topic].message_count,
                           "approx_rx_hz": info[topic].frequency}
                   for topic in topics if topic in info}
        for topic, message, stamp, header in bag.read_messages(
            topics=topics, return_connection_header=True
        ):
            when = stamp.to_sec()
            if when > end + 0.25:
                break
            active = first_owned_command_s is not None and first_owned_command_s <= when <= end
            if topic == TF:
                for t in message.transforms:
                    if t.header.frame_id == FRAME_PLAN and t.child_frame_id == FRAME_GT:
                        rotation = t.transform.rotation
                        if max(abs(rotation.x), abs(rotation.y)) > 1e-7:
                            raise ValueError("only planar map rotation is supported")
                        v = t.transform.translation
                        observed = v.x, v.y, v.z, yaw_from_quaternion(rotation)
                        if tf is not None and not np.allclose(tf, observed, atol=1e-9, rtol=0):
                            raise ValueError("inconsistent recorded static map transform")
                        tf = observed
            elif topic == PLAN:
                try:
                    latest_plan = when, LocalPlan(message)
                except ValueError:
                    latest_plan = None
                    counts["invalid_plan_messages"] += 1
                if active:
                    counts["active_plan_messages"] += 1
                    if not message.header.stamp.is_zero():
                        plan_source_lag.append(when - message.header.stamp.to_sec())
            elif topic == ROUTE:
                state = json.loads(message.data)
                if state.get("phase") == "VERIFIED":
                    route = state["verified_active"]
                    route_checks[route] = dict(elapsed_s=when-start_event_s, generation=state["generation"])
            elif topic == STATE:
                if message.header.frame_id == FRAME_PLAN and message.child_frame_id == "base_link":
                    odom = when, message.pose.pose
            elif topic == PP_ERROR:
                last_pp_error = when, float(message.data)
            elif topic == GEAR:
                last_gear = when, int(message.data)
                if active:
                    gear_counts[last_gear[1]] += 1
            elif topic == COMMAND and start_event_s <= when <= end:
                if bag_callerid(header) == COMMAND_OWNER:
                    command_rx.append(when)
                    if first_owned_command_s is None:
                        first_owned_command_s = when
                else:
                    counts["other_ctrl_cmd_messages"] += 1
            elif active and topic == MPC+"timing":
                a = np.asarray(message.data[:7], dtype=float)
                if a.size == 7 and np.isfinite(a).all() and set(a[-2:]) <= {0., 1.}:
                    mpc_ticks.append(a)
                else:
                    counts["invalid_mpc_timing_messages"] += 1
            elif active and topic == MPC+"active_model":
                models[message.data] += 1
            elif active and topic == MPC+"solver_status":
                statuses[message.data] += 1
                solver_samples.append((when-first_owned_command_s, message.data))
            elif topic == EGO:
                if finish_line is not None:
                    target_time = event_time(finish_line)
                    dt = abs(when-target_time)
                    if closest_ego is None or dt < closest_ego[0]:
                        closest_ego = dt, message.position.x, message.position.y
                if not active:
                    continue
                elapsed = when-first_owned_command_s
                counts["controller_interval_native_samples"] += 1
                signature = ego_tracking_signature(message)
                if (last_distinct_ego is not None and signature == last_distinct_ego[1]
                    and 0. <= when - last_distinct_ego[0] <= EGO_BURST_WINDOW_S):
                    counts["merged_identical_native_pose_motion_in_rx_burst"] += 1
                    continue
                last_distinct_ego = when, signature
                if tf is None:
                    counts["native_samples_without_causal_map_transform"] += 1
                    coverage_samples.append((elapsed, "missing_map_transform"))
                    continue
                x, y, z, yaw = position(message, tf, yaw_offset)
                speed = float(message.velocity.x)
                if not all(map(math.isfinite, (x, y, z, yaw, speed))):
                    raise ValueError("nonfinite native Ego")
                if previous is not None:
                    previous_t, px, py, previous_speed = previous
                    step = math.hypot(x-px, y-py)
                    dt = when-previous_t
                    if dt > 0. and step <= 1. + 2.*max(abs(speed), abs(previous_speed))*dt:
                        travel += step
                    else:
                        counts["implausible_or_duplicate_pose_steps"] += 1
                previous = when, x, y, speed
                if abs(speed) < moving_gate_mps:
                    counts["below_moving_speed"] += 1
                    coverage_samples.append((elapsed, "below_moving_speed"))
                    continue
                counts["moving_native_samples"] += 1
                if latest_plan is None or when-latest_plan[0] > maximum_age_s:
                    counts["moving_with_no_fresh_causal_plan"] += 1
                    coverage_samples.append((elapsed, "missing_or_stale_plan"))
                    continue
                rx, plan = latest_plan
                if not 0 <= when-rx <= maximum_age_s:
                    raise AssertionError("invalid plan receipt order")
                match = plan.score(x, y, z, yaw, max_z_difference_m)
                if match is None:
                    counts["moving_with_no_plan_within_elevation_limit"] += 1
                    coverage_samples.append((elapsed, "no_plan_within_elevation_limit"))
                    continue
                plan_distance = match["projection_distance_m"]
                plan_heading = abs(match["heading_error_deg"])
                if plan_distance > max_plan_distance_m or plan_heading > max_plan_heading_deg:
                    counts["moving_with_no_nearby_heading_aligned_plan"] += 1
                    coverage_samples.append((elapsed, "no_nearby_heading_aligned_plan"))
                    rejected_plan_distances.append(plan_distance)
                    rejected_plan_headings.append(plan_heading)
                    continue
                coverage_samples.append((elapsed, "scored"))
                if odom is not None and 0 <= when-odom[0] <= 0.10:
                    pose = odom[1]
                    native_vs_control_pose.append(math.hypot(x-pose.position.x, y-pose.position.y))
                row = dict(elapsed_s=elapsed, ego_rx_unix_s=when, plan_rx_unix_s=rx,
                           travel_m=travel, native_x_m=message.position.x, native_y_m=message.position.y,
                           ego_x_m=x, ego_y_m=y, ego_z_m=z, ego_yaw_rad=yaw, speed_mps=speed,
                           route_key=route, plan_rx_age_s=when-rx,
                           morai_gear=(last_gear[1] if last_gear and when-last_gear[0] <= .10 else None),
                           controller_reported_pp_lateral_error_m=(last_pp_error[1] if last_pp_error and
                                                                  when-last_pp_error[0] <= .10 else None),
                           **match)
                rows.append(row)
    finish_sentinel = None
    if finish_line and closest_ego:
        dt, nx, ny = closest_ego
        dx, dy = nx-finish_line["morai_x"], ny-finish_line["morai_y"]
        finish_sentinel = {"nearest_ego_rx_age_s": dt, "native_xy_residual_m": math.hypot(dx, dy),
                           "passed": bool(dt <= .15 and math.hypot(dx, dy) <= 2.)}
    speed_rows = defaultdict(list)
    route_rows = defaultdict(list)
    for row in rows:
        speed = abs(row["speed_mps"])*3.6
        speed_label = "reverse" if row["speed_mps"] < 0. else (
            "below_20_kph" if speed < 20. else "20_to_40_kph" if speed < 40. else "40_plus_kph")
        speed_rows[speed_label].append(row)
        route_rows[row["route_key"]].append(row)
    forward = [r for r in rows if r["speed_mps"] >= moving_gate_mps]
    interval_max_gap_s = .1
    uncovered_spans = [span for span in intervals(coverage_samples, interval_max_gap_s)
                       if span["value"] not in ("scored", "below_moving_speed")]
    report.update(
        tracking_status=("scored_partial" if rows and report["mission_result"] != "SUCCESS" else
                         "scored" if rows else "no_scored_motion" if command_rx else
                         "controller_command_owner_unobserved"),
        message_schemas=schemas, native_xy_body_reference="rear-axle base_link",
        map_transform_xyz_yaw=list(tf) if tf is not None else None,
        heading_offset_deg=yaw_offset, heading_parameters_source=str(snapshot),
        controller_command_owner=COMMAND_OWNER,
        control_window_start_rx_unix_s=first_owned_command_s,
        controller_start_event_to_first_owned_command_s=(first_owned_command_s-start_event_s
                                                          if command_rx else None),
        controller_window_s=end-first_owned_command_s if command_rx else None,
        gt_travel_m=travel, route_verified=route_checks,
        finish_native_sentinel=finish_sentinel, control_window_gear_counts=dict(gear_counts),
        projection_method="closest nondegenerate segment at a compatible elevation, checked for XY and heading plausibility",
        moving_gate_mps=moving_gate_mps, max_plan_rx_age_s=maximum_age_s, coverage=dict(counts),
        gt_sample_weighting=("One receipt per burst of identical pose and motion within the "
                             "merge window. Native packet source time is unavailable in the bag."),
        gt_identical_burst_merge_window_s=EGO_BURST_WINDOW_S,
        max_native_to_plan_z_difference_m=max_z_difference_m,
        max_native_to_plan_xy_distance_m=max_plan_distance_m,
        max_native_to_plan_heading_difference_deg=max_plan_heading_deg,
        rejected_plan_projections={"distance_m": stats(rejected_plan_distances),
                                   "heading_difference_deg": stats(rejected_plan_headings)},
        unmatched_spans=uncovered_spans,
        unmatched_motion_or_pose_span_sum_s=sum(span["duration_s"] for span in uncovered_spans),
        span_max_sample_gap_s=interval_max_gap_s,
        reference_limit=("Tracks each run's own online plan. Compare matching route, spatial, "
                         "speed and curvature support before attributing changes to control."),
        forward_reference_tracking=metrics(forward),
        forward_turning_reference_tracking=metrics([r for r in forward if abs(r["ref_curvature_m_inv"]) >= .01]),
        by_speed={k: metrics(v) for k,v in speed_rows.items()},
        by_route={k: metrics(v) for k,v in route_rows.items()},
        highest_lateral_events=rank_events(forward, "lateral_error_m"),
        highest_heading_events=rank_events(forward, "heading_error_deg"),
        planner_header_to_rx_s=stats(plan_source_lag),
        gt_vs_controller_odom_xy_m_diagnostic=stats(native_vs_control_pose),
        ctrl_cmd_count=len(command_rx), ctrl_cmd_interval_s=stats(np.diff(command_rx)),
    )
    if mpc_ticks:
        a = np.asarray(mpc_ticks)
        valid = a[:, -2] == 1.
        report["mpc_timing"] = dict(
            ticks=len(a), invalid_ticks=int(np.count_nonzero(~valid)),
            deadline_misses=int(a[:, -1].sum()), release_to_command_ms=stats(a[:, 2]),
            valid_release_to_command_ms=stats(a[valid, 2]), solver_ms=stats(a[:, 3]),
            status_counts=dict(statuses), model_counts=dict(models),
            solver_status_spans=intervals(solver_samples, interval_max_gap_s))
    return report, rows


def sanity():
    from types import SimpleNamespace as NS

    def point(x, y):
        return NS(pose=NS(position=NS(x=x, y=y, z=0.),
                          orientation=NS(x=0., y=0., z=0., w=1.)),
                  longitudinal_velocity_mps=4.)
    line = LocalPlan(NS(header=NS(frame_id=FRAME_PLAN), points=[point(0., 0.), point(4., 0.)]))
    r = line.score(2., 1., 0., math.radians(10.), 2.)
    np.testing.assert_allclose([r["lateral_error_m"], r["heading_error_deg"], r["fraction"]],
                               [1., 10., .5], atol=1.e-10)
    assert line.score(2., 1., 5., 0., 2.) is None
    assert len(intervals([(0., "x"), (.01, "x"), (.025, "y"), (.3, "y")], .1)) == 3
    assert bag_callerid({"callerid": b"/longi_pi_autoware"}) == COMMAND_OWNER
    ego = NS(header=NS(frame_id=FRAME_GT), position=NS(x=1., y=2., z=3.), heading=10.)
    np.testing.assert_allclose(position(ego, (10., 20., 30., math.pi/2), -2.),
                               (8., 21., 33., math.radians(98.)), atol=1.e-10)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--max-plan-rx-age", type=float, default=.25)
    parser.add_argument("--moving-gate-mps", type=float, default=1.)
    parser.add_argument("--max-plan-z-difference", type=float, default=2.)
    parser.add_argument("--max-plan-distance-m", type=float, default=10.)
    parser.add_argument("--max-plan-heading-deg", type=float, default=90.)
    args = parser.parse_args()
    for option in ("max_plan_rx_age", "moving_gate_mps", "max_plan_z_difference",
                   "max_plan_distance_m", "max_plan_heading_deg"):
        value = getattr(args, option)
        if not math.isfinite(value) or value <= 0.:
            parser.error(f"{option.replace('_', '-')} must be positive and finite")
    sanity()
    result, rows = score_bag(args.bag.resolve(), args.max_plan_rx_age, args.moving_gate_mps,
                             args.max_plan_z_difference, args.max_plan_distance_m,
                             args.max_plan_heading_deg)
    args.output.mkdir(exist_ok=False, parents=True)
    (args.output/"summary.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    if rows:
        with (args.output/"gt_online_plan.csv").open("x", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    print(args.output/"summary.json")


if __name__ == "__main__":
    main()
