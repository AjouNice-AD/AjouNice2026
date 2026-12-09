#!/usr/bin/env python3
"""Check actual lane occupancy, virtual obstacle gates, and braking overlap."""

import argparse
import math
from pathlib import Path

import numpy as np
from shapely.geometry import Point, Polygon

from check_lane_footprint import footprint_spec, footprint_vertices, load_lanes, read_rows
from morai_ab import bundled_reference, read_json, sha256, write_json
from prepare_kcity_lane_change import gate_intrusions


TRACK_COLUMNS = ("elapsed_s", "ego_x_m", "ego_y_m", "ego_yaw_rad",
                 "ego_vx_mps", "matched_gt_station_m")


def compress_lane_sequence(rows, lanes):
    sequence = []
    outside = 0
    for row in rows:
        position = Point(row["ego_x_m"], row["ego_y_m"])
        choices = [key for key, lane in lanes.items() if lane.polygon.covers(position)]
        if not choices:
            outside += 1
        elif not sequence or sequence[-1] not in choices:
            sequence.append(choices[0])
    return sequence, outside


def score_gates(rows, gate_manifest, vehicle):
    shapes = [(gate["name"], Polygon(gate["corridor_xy_m"]),
               Polygon(gate["cross_section_region_xy_m"])) for gate in gate_manifest]
    verdicts = {name: {"sample_count": 0, "intrusions": 0, "first_intruding_elapsed_s": None}
                for name, _, _ in shapes}
    for row in rows:
        body = Polygon(footprint_vertices(row["ego_x_m"], row["ego_y_m"], row["ego_yaw_rad"], vehicle))
        failures = set(gate_intrusions(body, shapes))
        for name, _, slab in shapes:
            if body.intersection(slab).area > 1e-5:
                stats = verdicts[name]
                stats["sample_count"] += 1
                if name in failures:
                    if stats["first_intruding_elapsed_s"] is None:
                        stats["first_intruding_elapsed_s"] = row["elapsed_s"]
                    stats["intrusions"] += 1
    for verdict in verdicts.values():
        verdict["observed_in_corridor"] = verdict["sample_count"] >= 5 and verdict["intrusions"] == 0
    return verdicts


def observed_actuation(bag_path):
    import rosbag

    latest = None
    start = None
    rows = []
    with rosbag.Bag(str(bag_path), "r") as bag:
        for topic, msg, stamp in bag.read_messages(topics=[
            "/control/autoware/controller_valid", "/ctrl_cmd", "/Ego_topic",
        ]):
            now = stamp.to_sec()
            if topic == "/control/autoware/controller_valid":
                if start is None and msg.data:
                    start = now
            elif topic == "/ctrl_cmd":
                latest = (now, float(msg.brake)) if msg.longlCmdType == 1 else None
            elif start is not None:
                command = latest[1] if latest is not None and 0.0 <= now - latest[0] <= 0.10 else None
                brake = float(msg.brake)
                acceleration = float(msg.acceleration.x)
                height = float(msg.position.z)
                if not (all(map(math.isfinite, (brake, acceleration, height)))
                        and (command is None or math.isfinite(command))):
                    raise ValueError("native Ego height or braking contains a non-finite sample")
                rows.append((now - start, command, brake, acceleration, height))
    return rows


def validate_timeline(rows, evidence):
    if len(rows) != len(evidence) or any(
        abs(row["elapsed_s"] - sample[0]) > 1e-5 for row, sample in zip(rows, evidence)
    ):
        raise ValueError("native Ego timed samples differ from the frozen tracking table")


def score_surface_height(rows, actuation, reference, expected_spawn_z_m):
    station = [row["matched_gt_station_m"] for row in rows]
    # Use the scenario's conversion from authored surface z to measured Ego z.
    center_height_offset = expected_spawn_z_m - reference[0, 3]
    surface = np.interp(station, reference[:, 0], reference[:, 3])
    measured = np.array([sample[4] for sample in actuation])
    residual = measured - surface - center_height_offset
    # Known paved K-City A/B runs and the original full-course 05 check
    # agree within a few cm. The two rejected grass runs differ by >1 m.
    tolerance = 0.35
    consistent = np.abs(residual) <= tolerance
    return {
        "spawn_height_offset_m": float(center_height_offset),
        "tolerance_m": tolerance,
        "signed_residual_p05_m": float(np.quantile(residual, 0.05)),
        "signed_residual_median_m": float(np.median(residual)),
        "signed_residual_p95_m": float(np.quantile(residual, 0.95)),
        "max_abs_residual_m": float(np.abs(residual).max()),
        "outside_samples": int((~consistent).sum()),
        "observed_height_consistent": bool(consistent.all()),
    }


def signed_offset(row, centerline):
    point = Point(row["ego_x_m"], row["ego_y_m"])
    at = centerline.project(point)
    center = centerline.interpolate(at)
    a = centerline.interpolate(max(0.0, at - 0.75))
    b = centerline.interpolate(min(centerline.length, at + 0.75))
    dx, dy = b.x - a.x, b.y - a.y
    return (dx * (point.y - center.y) - dy * (point.x - center.x)) / math.hypot(dx, dy)


def score_braking(rows, actuation, window, source_axis, lateral_direction):
    elapsed = [row["elapsed_s"] for row in rows]
    offsets = [signed_offset(row, source_axis) for row in rows]
    sign = 1 if lateral_direction == "left" else -1
    intervals = []
    overlap_start = None
    previous = None
    eligible = 0
    for index in range(1, len(rows) - 1):
        row = rows[index]
        t, command, brake, acceleration, _ = actuation[index]
        dt = elapsed[index + 1] - elapsed[index - 1]
        moving = 0.0 < dt <= 0.20 and sign * (offsets[index + 1] - offsets[index - 1]) / dt >= 0.13
        overlap = (window[0] <= row["matched_gt_station_m"] <= window[1]
                   and row["ego_vx_mps"] >= 2.0 and moving and command is not None
                   and command >= 0.02 and brake >= 0.01 and acceleration <= -0.25)
        if overlap_start is not None and (not overlap or t - previous > 0.10):
            intervals.append((overlap_start, previous))
            overlap_start = None
        if overlap:
            eligible += 1
            if overlap_start is None:
                overlap_start = t
            previous = t
    if overlap_start is not None:
        intervals.append((overlap_start, previous))
    duration = max((end - start for start, end in intervals), default=0.0)
    return {
        "reference_station_window_m": window, "observed_braking_lateral_motion_samples": eligible,
        "observed_overlap_intervals_s": intervals, "max_contiguous_overlap_s": duration,
        "observed_braking_during_lane_change": duration >= 0.20,
        "minimums": {"commanded_brake": 0.02, "applied_brake": 0.01,
                     "deceleration_mps2": 0.25, "lateral_rate_toward_target_mps": 0.13,
                     "contiguous_overlap_s": 0.20},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, default=Path(__file__).resolve().parents[5])
    parser.add_argument("--bundle", required=True, type=Path)
    parser.add_argument("--trial", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    manifest, reference = bundled_reference(args.bundle)
    provenance = manifest["provenance"]
    maneuver = provenance["maneuver"]
    bag = (args.trial / "drive.bag").resolve()
    score = read_json(args.trial / "scored/summary.json")
    receipt = read_json(args.trial / "trial.json")
    footprint = read_json(args.trial / "footprint.json")
    tracking = args.trial / "scored/gt_tracking.csv"
    if (score["reference_sha256"] != manifest["reference_sha256"]
            or receipt["reference_sha256"] != manifest["reference_sha256"]
            or footprint["provenance"]["reference"]["sha256"] != manifest["reference_sha256"]
            or footprint["provenance"]["tracking"]["sha256"] != sha256(tracking)
            or Path(score["bag"]).resolve() != bag):
        parser.error("the trial evidence does not match the frozen bundle and score")
    rows = read_rows(tracking, TRACK_COLUMNS)
    if (len(rows) < 3 or len(rows) != score["ego_samples"]
            or any(a["elapsed_s"] >= b["elapsed_s"] for a, b in zip(rows, rows[1:]))):
        parser.error("invalid actual tracking timeline")
    root = args.repo_root.resolve()
    map_path = root / "kcity_map/lanelet_map/lanelet2_map_v101.osm"
    projector = root / "kcity_map/lanelet_map/map_projector_info_v1.yaml"
    vehicle_path = root / "configs/vehicle/ioniq5.yaml"
    if any(sha256(path) != provenance[f"{key}_sha256"] for key, path in (
        ("map", map_path), ("projector", projector), ("vehicle", vehicle_path),
    )):
        parser.error("the map, projector or vehicle changed since the bundle was prepared")
    vehicle = footprint_spec(vehicle_path)
    lanes, _, _ = load_lanes(map_path, projector)
    chosen = {key: lanes[int(key[:-1])] for key in manifest["road_keys"]}
    sequence, outside = compress_lane_sequence(rows, chosen)
    actuation = observed_actuation(bag)
    validate_timeline(rows, actuation)
    surface = score_surface_height(rows, actuation, reference, manifest["expected_morai_pose"]["z"])
    expected = list(chosen)
    if maneuver in ("dlc", "moose"):
        expected.append(expected[0])
    brake = gates = None
    if maneuver == "brake-lc":
        brake = score_braking(rows, actuation, provenance["brake_window_station_m"],
                              chosen[expected[0]].centerline, provenance["lateral_direction"])
    if maneuver == "moose":
        gates = score_gates(rows, provenance["obstacle_gates"], vehicle)
    diagnostic_gap = max(b["elapsed_s"] - a["elapsed_s"] for a, b in zip(rows, rows[1:]))
    motion_pass = (sequence == expected and outside == 0 and diagnostic_gap <= 0.20
                   and (brake is None or brake["observed_braking_during_lane_change"])
                   and (gates is None or all(gate["observed_in_corridor"] for gate in gates.values())))
    trial_pass = (receipt["status"] == "SUCCESS" and receipt["park"]["park_verified"]
                  and receipt["bag"]["recorded_terminal_brake_and_ego"]
                  and score["collision_status_observed"] and not score["collision"]
                  and score["reached_stationary_goal"] and score["implausible_pose_steps"] == 0
                  and footprint["observed_tracking_in_corridor"] and surface["observed_height_consistent"])
    result = {
        "maneuver": maneuver, "model": receipt["model"], "trial": str(args.trial.resolve()),
        "reference_sha256": manifest["reference_sha256"],
        "tracking_sha256": sha256(tracking), "expected_lane_order": expected, "observed_lane_order": sequence,
        "rear_center_outside_samples": outside, "tracking_max_sample_gap_s": diagnostic_gap,
        "physical_surface_height": surface,
        "braking_overlap": brake, "virtual_obstacle_gates": gates,
        "motion_pattern_observed": motion_pass, "whole_run_nominal_pass": bool(trial_pass),
        "qualified_maneuver": bool(motion_pass and trial_pass),
    }
    write_json(args.output, result)


if __name__ == "__main__":
    main()
