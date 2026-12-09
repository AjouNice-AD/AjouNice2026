#!/usr/bin/env python3
"""Prepare, publish, and score frozen-reference MORAI corner trials."""

import argparse
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import sys
import time
from urllib.parse import urlparse

import numpy as np
import yaml


VALIDATOR_NETWORK_PROFILE = (
    "base_ws/src/planning_addons/planning_scenario_validator/config/internal/generated/"
    "ego_network_validator_local.json"
)

CORNERS = {
    "A": {
        "xy_m": (33.5, 194.0), "radius_m": 16.0, "snapshot_s": 35.48,
        "lead_m": 60.0, "tail_m": 35.0, "speed_kph": 30.0, "outside_sign": -1,
    },
    "B": {
        "xy_m": (132.5, 655.5), "radius_m": 18.0, "snapshot_s": 140.25,
        "lead_m": 34.0, "tail_m": 36.0, "speed_kph": 34.0, "outside_sign": -1,
    },
    "C": {
        "xy_m": (80.3, 641.7), "radius_m": 14.0, "snapshot_s": 128.27,
        "lead_m": 52.0, "tail_m": 44.0, "speed_kph": 36.0, "outside_sign": 1,
    },
    "D": {
        "xy_m": (157.2, 886.0), "radius_m": 16.0, "snapshot_s": 178.23,
        "lead_m": 70.0, "tail_m": 70.0, "speed_kph": 58.0, "outside_sign": 1,
        "max_speed_kph": 60.0, "stop_decel_mps2": 2.5,
    },
    "E": {
        "xy_m": (53.2, 748.5), "radius_m": 17.0, "snapshot_s": 155.97,
        "lead_m": 80.0, "tail_m": 82.0, "speed_kph": 58.0, "outside_sign": 1,
        "max_speed_kph": 60.0,
    },
}
REFERENCE_FIELDS = (
    "station_m", "x", "y", "z", "yaw_rad", "velocity_mps", "acceleration_mps2", "time_s",
)


def write_json(path, value):
    with path.open("x", encoding="utf-8") as out:
        json.dump(value, out, indent=2, allow_nan=False)
        out.write("\n")


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def existing_yaml(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def bundled_reference(bundle):
    manifest = read_json(bundle / "case.json")
    reference_path = bundle / "reference.csv"
    if sha256(reference_path) != manifest["reference_sha256"]:
        raise ValueError("frozen reference checksum mismatch")
    with reference_path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or []) != REFERENCE_FIELDS:
            raise ValueError("unexpected frozen reference columns")
        points = [tuple(float(row[key]) for key in REFERENCE_FIELDS) for row in reader]
    table = np.asarray(points)
    if len(table) < 3 or not np.isfinite(table).all() or np.any(np.diff(table[:, 0]) <= 0):
        raise ValueError("invalid frozen reference")
    return manifest, table


def extract_reference(bag_path, corner, snapshot_s, target_speed_kph, stop_decel_mps2):
    import rosbag
    import rospy
    from trajectory_validator.metrics import yaw_from_quaternion

    snapshots = []
    with rosbag.Bag(str(bag_path), "r") as bag:
        start = bag.get_start_time()
        for _, msg, stamp in bag.read_messages(
            topics=["/planning/trajectory"],
            start_time=rospy.Time.from_sec(start + snapshot_s - 0.25),
            end_time=rospy.Time.from_sec(start + snapshot_s + 0.25),
        ):
            if not msg.boundary_recovery and msg.header.frame_id.lstrip("/") == "map":
                when = stamp.to_sec() - start
                snapshots.append((abs(when - snapshot_s), when, msg.points))
    if not snapshots:
        raise ValueError(f"no normal map trajectory near bag +{snapshot_s:.3f}s")
    _, actual_snapshot_s, points = min(snapshots, key=lambda sample: sample[0])
    # Keep a single published geometry. The test speed schedule is generated separately.
    data = np.asarray([
        (p.pose.position.x, p.pose.position.y, p.pose.position.z, yaw_from_quaternion(p.pose.orientation))
        for p in points
    ])
    if len(data) < 3 or not np.isfinite(data).all():
        raise ValueError("invalid source trajectory")
    step = np.linalg.norm(np.diff(data[:, :2], axis=0), axis=1)
    data = data[np.r_[True, step > 1e-4]]
    station = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(data[:, :2], axis=0), axis=1))]
    center_distance = np.linalg.norm(data[:, :2] - corner["xy_m"], axis=1)
    center_index = int(np.argmin(center_distance))
    start_s = station[center_index] - corner["lead_m"]
    end_s = station[center_index] + corner["tail_m"]
    if center_distance[center_index] > 3.0 or start_s < 0.0 or end_s > station[-1]:
        raise ValueError(
            f"snapshot +{actual_snapshot_s:.3f}s does not span the corner and required lead/tail "
            f"(center distance {center_distance[center_index]:.2f}m, "
            f"available {station[center_index]:.2f}m/{station[-1]-station[center_index]:.2f}m)"
        )
    clipped_s = np.linspace(start_s, end_s, math.ceil((end_s - start_s) / 0.25) + 1)
    position = [np.interp(clipped_s, station, data[:, i]) for i in range(3)]
    yaw = np.interp(clipped_s, station, np.unwrap(data[:, 3]))
    remaining = np.maximum(0.0, end_s - clipped_s)
    speed = np.minimum(target_speed_kph / 3.6, np.sqrt(2.0 * stop_decel_mps2 * remaining))
    acceleration = np.r_[np.diff(speed ** 2) / (2.0 * np.diff(clipped_s)), 0.0]
    elapsed = np.r_[0.0, np.cumsum(2.0 * np.diff(clipped_s) / (speed[:-1] + speed[1:]))]
    reference = np.column_stack((clipped_s - start_s, *position, yaw, speed, acceleration, elapsed))
    return actual_snapshot_s, reference


def prepare(args):
    from trajectory_batch_runner.config_loader import BatchConfig
    from trajectory_batch_runner.manifest_loader import ManifestRow
    from trajectory_batch_runner.scenario_builder import ensure_scenario
    from trajectory_batch_runner.trajectory_input import TrajectoryStart

    repo = args.repo_root.resolve()
    bag_path = args.bag.resolve()
    bundle = args.output.resolve()
    # The helpers resolve scenario output paths relative to the repository.
    bundle.relative_to(repo / "artifacts" / "evaluation")
    corner = dict(CORNERS[args.corner])
    if args.tail_m is not None:
        if not math.isfinite(args.tail_m) or args.tail_m <= corner["radius_m"]:
            raise ValueError("tail length must extend beyond the corner radius")
        corner["tail_m"] = args.tail_m
    speed = corner["speed_kph"] if args.target_speed_kph is None else args.target_speed_kph
    max_speed = corner.get("max_speed_kph", 42.0)
    if not math.isfinite(speed) or not 10.0 <= speed <= max_speed:
        raise ValueError(f"use a finite target speed between 10 and {max_speed:g} km/h for {args.corner}")
    snapshot_s = corner["snapshot_s"] if args.snapshot_s is None else args.snapshot_s
    if not math.isfinite(snapshot_s) or snapshot_s < 0.25:
        raise ValueError("invalid source snapshot offset")
    stop_decel = corner.get("stop_decel_mps2", 2.0)
    actual_snapshot_s, points = extract_reference(bag_path, corner, snapshot_s, speed, stop_decel)

    bundle.mkdir(parents=True, exist_ok=False)
    reference_path = bundle / "reference.csv"
    with reference_path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(REFERENCE_FIELDS)
        writer.writerows(points)
    checksum = sha256(reference_path)

    batch_root = repo / "base_ws/src/control/trajectory_batch_runner"
    scenario_config = existing_yaml(batch_root / "config/scenario/start_pos.yaml")
    map_config = existing_yaml(batch_root / "config/map/kcity.yaml")
    runtime_config = existing_yaml(batch_root / "config/runtime/default.yaml")
    scenario_directory = bundle / "scenarios"
    network_directory = scenario_directory / "EgoNetwork"
    network_directory.mkdir(parents=True)
    scenario_config["paths"]["files"].update(map_config["paths"]["files"])
    scenario_config["paths"]["files"]["scenario_network_template_json"] = VALIDATOR_NETWORK_PROFILE
    scenario_config["paths"]["directories"].update({
        "scenario_directory": str(scenario_directory.relative_to(repo)),
        "scenario_network_directory": str(network_directory.relative_to(repo)),
    })
    scenario_config["morai"] = {**map_config["morai"], **runtime_config["morai"]}
    scenario_config["scenario_generation"]["initial_gear"] = 1  # Park until the trial is armed.
    scenario_config["morai"]["scenario_load_udp"]["request"]["load_network_connection_data"] = True

    scenario_file = f"mpc_ab_{args.corner.lower()}_pv_{checksum[:10]}.json"
    row = ManifestRow(
        1, "mpc_ab", args.corner.lower(), reference_path.name, scenario_file,
        speed, reference_path, scenario_directory / scenario_file, 2,
    )
    config = BatchConfig(bundle / "case.json", repo, batch_root, bundle / "manifest.csv", scenario_config)
    _, x, y, z, yaw, velocity, _, _ = points[0]
    # GT localization adds the recorded heading calibration to raw MORAI yaw.
    heading_offset_deg = -1.347
    start = TrajectoryStart(x, y, z, yaw - math.radians(heading_offset_deg), "frozen", velocity)
    scenario = ensure_scenario(config, row, start)
    transform_path = repo / map_config["paths"]["files"]["morai_static_tf_yaml"]
    transform = existing_yaml(transform_path)["map_to_morai_map"]
    info = {
        "corner": args.corner,
        "corner_center_m": list(corner["xy_m"]),
        "corner_radius_m": corner["radius_m"],
        "corner_outside_sign": corner["outside_sign"],
        "start_map": {"x": x, "y": y, "z": z, "yaw_rad": yaw},
        "end_map": {"x": points[-1, 1], "y": points[-1, 2]},
        "reference_length_m": float(points[-1, 0]),
        "target_speed_kph": speed,
        "stop_decel_mps2": stop_decel,
        "initial_speed_kph": scenario_config["scenario_generation"]["initial_speed_kph"],
        "initial_gear": scenario_config["scenario_generation"]["initial_gear"],
        "map_to_morai": {"xyz": transform["xyz"], "yaw_rad": transform["rpy"][2]},
        "heading_offset_deg": heading_offset_deg,
        "source_bag": str(bag_path),
        "source_bag_size_bytes": bag_path.stat().st_size,
        "trajectory_at_bag_offset_s": actual_snapshot_s,
        "reference_sha256": checksum,
        "scenario_file": str(scenario.path.relative_to(bundle)),
        "network_file": str(scenario.network_path.relative_to(bundle)),
        "scenario_sha256": sha256(scenario.path),
        "network_sha256": sha256(scenario.network_path),
        "expected_morai_pose": {
            "x": scenario.morai_x, "y": scenario.morai_y,
            "z": scenario.morai_z, "yaw_deg": scenario.morai_yaw_deg,
        },
        "scenario_load_udp": scenario_config["morai"]["scenario_load_udp"],
    }
    write_json(bundle / "case.json", info)
    print(json.dumps(info, indent=2, allow_nan=False))


def require_isolated_master(explicit_uri):
    uri = os.environ.get("ROS_MASTER_URI")
    parsed = urlparse(explicit_uri)
    if (
        uri != explicit_uri or parsed.scheme != "http" or parsed.hostname != "127.0.0.1"
        or parsed.port is None or parsed.port == 11311 or parsed.path not in ("", "/")
        or parsed.username is not None or parsed.query or parsed.fragment
    ):
        raise ValueError("set ROS_MASTER_URI explicitly to the same dedicated http://127.0.0.1:PORT")


def reference_message(table):
    import rospy
    from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint

    message = Trajectory()
    message.header.frame_id = "map"
    for _, x, y, z, yaw, speed, acceleration, elapsed in table:
        point = TrajectoryPoint()
        point.pose.position.x = x
        point.pose.position.y = y
        point.pose.position.z = z
        point.pose.orientation.z = math.sin(0.5 * yaw)
        point.pose.orientation.w = math.cos(0.5 * yaw)
        point.longitudinal_velocity_mps = float(np.float32(speed))
        point.acceleration_mps2 = float(np.float32(acceleration))
        duration = rospy.Duration.from_sec(float(elapsed))
        point.time_from_start.sec = duration.secs
        point.time_from_start.nanosec = duration.nsecs
        message.points.append(point)
    return message


def publish(args):
    import rospy
    from autoware_planning_msgs.msg import Trajectory

    require_isolated_master(args.master_uri)
    manifest, points = bundled_reference(args.bundle)
    message = reference_message(points)
    rospy.init_node("mpc_ab_reference")
    rospy.set_param("~reference_sha256", manifest["reference_sha256"])
    if args.await_subscribers:
        rospy.set_param("~release", False)
        rospy.set_param("~ready", False)
    publisher = rospy.Publisher("/planning/trajectory", Trajectory, queue_size=1, latch=True)
    rate = rospy.Rate(20)
    if args.await_subscribers:
        while not rospy.is_shutdown() and publisher.get_num_connections() < args.await_subscribers:
            rate.sleep()
        rospy.set_param("~ready", True)
        while not rospy.is_shutdown() and not rospy.get_param("~release", False):
            rate.sleep()
    while not rospy.is_shutdown():
        message.header.stamp = rospy.Time.now()
        publisher.publish(message)
        rate.sleep()


def check_start(args):
    import rosgraph
    import rospy
    from nav_msgs.msg import Odometry
    from trajectory_validator.metrics import normalize_angle, yaw_from_quaternion

    require_isolated_master(args.master_uri)
    manifest, _ = bundled_reference(args.bundle)
    start = manifest["start_map"]
    master = rosgraph.Master("/mpc_ab_start_guard")
    rospy.init_node("mpc_ab_start_guard", anonymous=True)
    verified = []
    deadline = time.monotonic() + 8.0
    while len(verified) < 5 and time.monotonic() < deadline:
        publishers = dict(master.getSystemState()[0])
        if publishers.get("/ctrl_cmd"):
            raise ValueError(f"/ctrl_cmd is already owned by {publishers['/ctrl_cmd']}")
        odom = rospy.wait_for_message("/localization/kinematic_state", Odometry, timeout=2.0)
        pose, twist = odom.pose.pose, odom.twist.twist
        age_s = (rospy.Time.now() - odom.header.stamp).to_sec()
        error = math.hypot(pose.position.x - start["x"], pose.position.y - start["y"])
        heading = abs(normalize_angle(yaw_from_quaternion(pose.orientation) - start["yaw_rad"]))
        speed = math.hypot(twist.linear.x, twist.linear.y)
        if (
            odom.header.frame_id == "map" and odom.child_frame_id == "base_link"
            and 0.0 <= age_s <= 0.25 and error <= 0.5 and heading <= math.radians(5)
            and speed <= 0.15
        ):
            stamp = odom.header.stamp.to_nsec()
            if not verified or stamp > verified[-1]:
                verified.append(stamp)
        else:
            verified.clear()
    if len(verified) < 5:
        raise ValueError("vehicle has not settled at the frozen reference start")
    print(f"{len(verified)} fresh odometry messages at the stationary start pose; no /ctrl_cmd owner")


def point_bytes(trajectory):
    # A bag may reconstruct generated ROS message classes dynamically.
    # Wire bytes compare all immutable point fields across both class sources.
    buffer = io.BytesIO()
    for point in trajectory.points:
        point.serialize(buffer)
    return buffer.getvalue()


def score(args):
    import rosbag
    from trajectory_validator.metrics import TrajectoryMatcher, normalize_angle, plausible_ego_travel_step_m

    manifest, points = bundled_reference(args.bundle)
    expected_reference = reference_message(points)
    matcher = TrajectoryMatcher(expected_reference)
    frozen_geometry = point_bytes(expected_reference)
    transform = manifest["map_to_morai"]
    tf_x, tf_y, _ = transform["xyz"]
    tf_yaw = transform["yaw_rad"]
    cosine, sine = math.cos(tf_yaw), math.sin(tf_yaw)
    heading_offset = math.radians(manifest["heading_offset_deg"])
    seen_reference = seen_collision_status = collision = reached_goal = False
    enabled_at = goal_since_s = previous = None
    travelled_m = 0.0
    pose_jumps = reference_count = 0
    rows = []
    with rosbag.Bag(str(args.bag), "r") as bag:
        for topic, msg, stamp in bag.read_messages(topics=[
            "/planning/trajectory", "/control/autoware/controller_valid", "/Ego_topic", "/CollisionData",
        ]):
            when = stamp.to_sec()
            if topic == "/planning/trajectory":
                if (
                    msg.header.frame_id != "map" or msg.boundary_recovery
                    or point_bytes(msg) != frozen_geometry
                ):
                    raise ValueError("recorded /planning/trajectory differs from the frozen reference")
                seen_reference = True
                reference_count += 1
            elif topic == "/control/autoware/controller_valid":
                if enabled_at is None and msg.data:
                    if not seen_reference:
                        raise ValueError("controller became valid before a recorded frozen reference")
                    enabled_at = when
            elif topic == "/CollisionData":
                seen_collision_status = True
                objects = tuple(msg.collision_object) + tuple(msg.collision_objecta)
                collision = collision or any(obj.type >= 0 for obj in objects)
            elif enabled_at is not None:
                if msg.header.frame_id != "morai_map":
                    raise ValueError(f"unexpected Ego frame: {msg.header.frame_id!r}")
                x = tf_x + cosine * msg.position.x - sine * msg.position.y
                y = tf_y + sine * msg.position.x + cosine * msg.position.y
                yaw = normalize_angle(tf_yaw + math.radians(msg.heading) + heading_offset)
                vx = msg.velocity.x
                if not all(math.isfinite(value) for value in (x, y, yaw, vx)):
                    raise ValueError("non-finite Ego pose or velocity")
                if previous is not None:
                    before, px, py, pv = previous
                    step = plausible_ego_travel_step_m(px, py, x, y, when - before, pv, vx, matcher.stations[-1])
                    if step is None:
                        pose_jumps += 1
                    else:
                        travelled_m += step
                previous = (when, x, y, vx)
                match = matcher.match(x, y, yaw, vx)
                goal_distance = math.hypot(x - points[-1, 1], y - points[-1, 2])
                if (
                    goal_distance <= 3.0 and match["matched_gt_station_m"] >= matcher.stations[-1] - 3.0
                    and travelled_m >= 0.85 * matcher.stations[-1] and abs(vx) <= 0.25
                ):
                    goal_since_s = when if goal_since_s is None else goal_since_s
                    reached_goal = reached_goal or when - goal_since_s >= 0.25
                else:
                    goal_since_s = None
                center_x, center_y = manifest["corner_center_m"]
                inside_corner = math.hypot(
                    match["matched_gt_x_m"] - center_x, match["matched_gt_y_m"] - center_y
                ) <= manifest["corner_radius_m"]
                rows.append({
                    "elapsed_s": when - enabled_at, "ego_x_m": x, "ego_y_m": y,
                    "ego_yaw_rad": yaw, "ego_vx_mps": vx, "scored_corner": inside_corner,
                    "goal_distance_m": goal_distance, **match,
                })
    if not rows:
        raise ValueError("no Ego data after a valid controller command")
    selected = [row for row in rows if row["scored_corner"] and row["ego_vx_mps"] >= 1.0]

    def errors(name, scale=1.0):
        values = np.abs(np.asarray([row[name] for row in selected])) * scale
        if not values.size:
            return None
        return {
            "rms": float(np.sqrt(np.mean(values ** 2))),
            "p95": float(np.quantile(values, 0.95)),
            "max": float(values.max()),
        }

    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / "gt_tracking.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    result = {
        "corner": manifest["corner"], "reference_sha256": manifest["reference_sha256"],
        "bag": str(args.bag.resolve()), "reference_messages": reference_count, "ego_samples": len(rows),
        "corner_samples": len(selected), "reached_stationary_goal": reached_goal,
        "collision_status_observed": seen_collision_status, "collision": collision,
        "implausible_pose_steps": pose_jumps, "lateral_error_m": errors("lateral_error_m"),
        "heading_error_deg": errors("heading_error_rad", 180.0 / math.pi),
        "corner_speed_median_kph": float(np.median([row["ego_vx_mps"] for row in selected]) * 3.6)
        if selected else None,
    }
    write_json(args.output / "summary.json", result)
    print(json.dumps(result, indent=2, allow_nan=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)

    prep = sub.add_parser("prepare", help="extract reference and create local scenario assets without ROS online")
    prep.add_argument("--repo-root", type=Path, default=Path.cwd())
    prep.add_argument("--bag", type=Path, required=True)
    prep.add_argument("--corner", choices=tuple(CORNERS), required=True)
    prep.add_argument("--output", type=Path, required=True, help="new directory under artifacts/evaluation")
    prep.add_argument("--snapshot-s", type=float)
    prep.add_argument("--target-speed-kph", type=float)
    prep.add_argument("--tail-m", type=float, help="override distance from corner center to the finish")
    prep.set_defaults(func=prepare)

    for name, operation in (("publish", publish), ("check-start", check_start)):
        action = sub.add_parser(name)
        action.add_argument("--master-uri", required=True)
        action.add_argument("--bundle", type=Path, required=True)
        if name == "publish":
            action.add_argument("--await-subscribers", type=int, default=0,
                                help="wait for this many connections and the runner's private release flag")
        action.set_defaults(func=operation)

    analysis = sub.add_parser("score", help="score a closed-loop bag from raw MORAI Ego poses")
    analysis.add_argument("--bundle", type=Path, required=True)
    analysis.add_argument("--bag", type=Path, required=True)
    analysis.add_argument("--output", type=Path, required=True)
    analysis.set_defaults(func=score)
    args = parser.parse_args()
    if args.mode == "publish" and args.await_subscribers < 0:
        parser.error("--await-subscribers cannot be negative")
    try:
        args.func(args)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"morai_ab: {exc}\n")


if __name__ == "__main__":
    main()
