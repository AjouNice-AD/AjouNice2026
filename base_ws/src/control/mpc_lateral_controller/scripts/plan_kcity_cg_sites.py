#!/usr/bin/env python3
"""Select 3D lanelet-plane candidates at previously driven K-City Ego poses."""

import argparse
from collections import Counter, defaultdict
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.prepared import prep

from inventory_kcity_coverage import extension_path, load_map
from morai_ab import existing_yaml, read_json, sha256, write_json
from trajectory_batch_runner.scenario_builder import _inverse_map_pose
from trajectory_batch_runner.trajectory_input import TrajectoryStart


HEADING_OFFSET_DEG = -1.347
PATCH_STATIONS_M = np.array([-5.0, -2.5, 0.0, 2.5, 5.0])
GRID_M = 25.0
WITNESS_HALF_TRACE_M = 4.0


@dataclass
class LaneGeometry:
    left: np.ndarray
    right: np.ndarray
    center: LineString
    corridor: object


def normal_angle(heading):
    return math.atan2(math.sin(heading), math.cos(heading))


def ego_rows(path):
    if path.suffix == ".csv":
        with path.open(newline="", encoding="utf8") as stream:
            fields = ("t", "x", "y", "z", "heading_deg", "vx")
            return np.asarray([tuple(float(row[key]) for key in fields) for row in csv.DictReader(stream)])
    import rosbag

    rows = []
    with rosbag.Bag(str(path), "r") as bag:
        beginning = bag.get_start_time()
        for _, message, timestamp in bag.read_messages(topics=["/Ego_topic"]):
            rows.append((timestamp.to_sec() - beginning, message.position.x, message.position.y,
                         message.position.z, message.heading, message.velocity.x))
    return np.asarray(rows)


def continuous_witnesses(rows):
    if rows.ndim != 2 or rows.shape[1] != 6 or len(rows) < 3 or not np.isfinite(rows).all():
        raise ValueError("Ego witness needs finite native t,x,y,z,heading_deg,vx columns")
    dt = np.diff(rows[:, 0])
    steps = np.linalg.norm(np.diff(rows[:, 1:3], axis=0), axis=1)
    splits = np.flatnonzero((dt <= 0.0) | (dt > 0.35) | (steps > 3.0)) + 1
    for piece in np.split(rows, splits):
        s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(piece[:, 1:3], axis=0), axis=1))]
        next_station = WITNESS_HALF_TRACE_M
        for i, sample in enumerate(piece):
            if s[i] < next_station or s[i] + WITNESS_HALF_TRACE_M > s[-1] or sample[5] < 1.5:
                continue
            lo = np.searchsorted(s, s[i] - WITNESS_HALF_TRACE_M, side="right") - 1
            hi = np.searchsorted(s, s[i] + WITNESS_HALF_TRACE_M, side="left")
            support = piece[lo:hi + 1: max(1, (hi - lo) // 12)]
            track = piece[hi, 1:3] - piece[lo, 1:3]
            heading_map = math.radians(sample[4] + HEADING_OFFSET_DEG)
            if abs(normal_angle(heading_map - math.atan2(track[1], track[0]))) > math.radians(15.0):
                continue
            next_station = s[i] + 2.0
            yield sample, support


def vertices(line):
    return np.array([(point.x, point.y, point.z) for point in line])


def cross_sections(points, center, forward, left, sign):
    longitudinal = (points[:, :2] - center) @ forward
    transverse = (points[:, :2] - center) @ left
    samples = []
    for section in PATCH_STATIONS_M:
        indices = np.flatnonzero(
            ((longitudinal[:-1] <= section) & (longitudinal[1:] > section))
            | ((longitudinal[:-1] >= section) & (longitudinal[1:] < section))
        )
        matches = []
        for index in indices:
            ratio = (section - longitudinal[index]) / (longitudinal[index + 1] - longitudinal[index])
            side = transverse[index] + ratio * (transverse[index + 1] - transverse[index])
            if 0.8 < sign * side < 5.0:
                height = points[index, 2] + ratio * (points[index + 1, 2] - points[index, 2])
                matches.append((section, side, height))
        if len(matches) != 1:
            return None
        samples.append(matches[0])
    return np.asarray(samples)


def map_to_morai(xyz, yaw, transform, z_offset):
    pose = TrajectoryStart(*xyz, yaw - math.radians(HEADING_OFFSET_DEG), "frozen", 0.0)
    return _inverse_map_pose(pose, transform["xyz"], transform["rpy"][2], z_offset)


def geometry_grid(lanelet_map, roads):
    lanes = {}
    cells = defaultdict(list)
    for road in roads:
        lanelet = lanelet_map.laneletLayer[road["lanelet_id"]]
        if road["direction"] == "reverse":
            lanelet = lanelet.invert()
        lhs, rhs, center = (vertices(line) for line in (lanelet.leftBound, lanelet.rightBound, lanelet.centerline))
        if min(len(lhs), len(rhs), len(center)) < 2:
            continue
        polygon = Polygon(np.concatenate((lhs[:, :2], rhs[::-1, :2])))
        if not polygon.is_valid or polygon.area <= 0.0:
            continue
        key = road["key"]
        lanes[key] = LaneGeometry(lhs, rhs, LineString(center[:, :2]), prep(polygon))
        xmin, ymin, xmax, ymax = map(math.floor, np.asarray(polygon.bounds) / GRID_M)
        for x in range(xmin, xmax + 1):
            for y in range(ymin, ymax + 1):
                cells[x, y].append(key)
    return lanes, cells


def site_at_witness(lane, key, rear_native, trace_native, source, geometry, transform, z_offset, tolerance):
    yaw_tf = transform["rpy"][2]
    transform_matrix = np.array([[math.cos(yaw_tf), -math.sin(yaw_tf)],
                                 [math.sin(yaw_tf), math.cos(yaw_tf)]])
    rear_xy = rear_native[1:3] @ transform_matrix.T + np.asarray(transform["xyz"][:2])
    yaw = math.radians(rear_native[4] + HEADING_OFFSET_DEG) + yaw_tf
    forward = np.array([math.cos(yaw), math.sin(yaw)])
    left = np.array([-forward[1], forward[0]])
    station = lane.center.project(Point(rear_xy))
    if station < 1.0 or station + 1.0 > lane.center.length:
        return None
    tangent = np.asarray(lane.center.interpolate(station + 1).coords[0]) - np.asarray(
        lane.center.interpolate(station - 1).coords[0])
    if abs(normal_angle(yaw - math.atan2(tangent[1], tangent[0]))) > math.radians(15):
        return None
    half_length = (geometry["wheelbase_m"] + geometry["front_overhang_m"] + geometry["rear_overhang_m"]) / 2
    offset = half_length - geometry["rear_overhang_m"]
    center_xy = rear_xy + offset * forward
    half_width = geometry["width_m"] / 2
    corners = np.array([
        (sx * (half_length + 0.20), sy * (half_width + 0.20))
        for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))
    ])
    if not lane.corridor.covers(Polygon(center_xy + corners @ np.stack((forward, left)))):
        return None
    sections = [cross_sections(points, center_xy, forward, left, sign)
                for points, sign in ((lane.left, 1), (lane.right, -1))]
    if any(section is None for section in sections):
        return None
    edge = np.concatenate(sections)
    design = np.column_stack((np.ones(len(edge)), edge[:, :2]))
    intercept, grade, bank = np.linalg.lstsq(design, edge[:, 2], rcond=None)[0]
    plane_errors = np.abs(edge[:, 2] - design @ [intercept, grade, bank])
    if np.max(plane_errors) > 0.025:
        return None
    road_gradient = grade * forward + bank * left
    trace_xy = trace_native[:, 1:3] @ transform_matrix.T + np.asarray(transform["xyz"][:2])
    trace_ground = intercept + (trace_xy - center_xy) @ road_gradient
    scene_offsets = trace_native[:, 3] + transform["xyz"][2] - trace_ground
    measured_offset = rear_native[3] + transform["xyz"][2] - (intercept - offset * grade)
    if max(np.max(abs(scene_offsets - z_offset)), abs(measured_offset - z_offset)) > tolerance:
        return None
    normal = np.r_[-road_gradient, 1.0]
    normal /= np.linalg.norm(normal)
    rear = np.r_[rear_xy, intercept - offset * grade]
    m_x, m_y, _, m_yaw = map_to_morai(rear, yaw, transform, z_offset)
    return {
        "road_key": key, "station_m": station,
        "patch_center_map_m": [*center_xy, float(intercept)],
        "spawn_map": {"position_m": rear.tolist(), "yaw_rad": yaw},
        "spawn_morai": {"position_m": [m_x, m_y, float(rear_native[3])], "yaw_deg": m_yaw},
        "normal_map_candidate": normal.tolist(),
        "contact_plane_verified": False,
        "grade_deg": math.degrees(math.atan(grade)),
        "bank_deg": math.degrees(math.atan(bank)),
        "fit_vertical_rmse_m": float(np.linalg.norm(plane_errors) / math.sqrt(len(plane_errors))),
        "fit_vertical_max_abs_m": float(np.max(plane_errors)),
        "min_width_m": float(np.min(sections[0][:, 1] - sections[1][:, 1])),
        "boundary_samples_map_m": [
            [*(center_xy + x * forward + y * left), z] for x, y, z in edge
        ],
        "pavement_witness": {
            "source": source, "t_s": float(rear_native[0]), "speed_mps": float(rear_native[5]),
            "native_xyz": rear_native[1:4].tolist(), "native_heading_deg": float(rear_native[4]),
            "native_minus_authored_ground_m": float(measured_offset),
            "max_abs_trace_offset_error_m": float(np.max(np.abs(scene_offsets - z_offset))),
            "same_source_trace_length_m": float(np.sum(np.linalg.norm(np.diff(trace_xy, axis=0), axis=1))),
        },
    }


def supported_candidates(lanelet_map, inventory, sources, geometry, transform, z_offset, tolerance):
    lanes, cells = geometry_grid(lanelet_map, inventory["road_directions"])
    angle = transform["rpy"][2]
    rotation = np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
    rows = []
    for path in sources:
        for sample, trace in continuous_witnesses(ego_rows(path)):
            xy = sample[1:3] @ rotation.T + np.asarray(transform["xyz"][:2])
            cell = tuple(np.floor(xy / GRID_M).astype(int))
            choices = [
                site_at_witness(lanes[key], key, sample, trace, str(path), geometry, transform, z_offset, tolerance)
                for key in cells[cell]
            ]
            rows.extend(choice for choice in choices if choice is not None)
    return rows


def select_sites(rows, terrain, selected, count, isolation_m):
    primary = f"{terrain}_deg"
    cross = "bank_deg" if terrain == "grade" else "grade_deg"
    pool = [row for row in rows if 0.65 <= abs(row[primary]) <= 8.0 and abs(row[cross]) <= abs(row[primary])]
    pool.sort(key=lambda row: (
        0.45 * abs(row[cross]) - abs(row[primary]) + 8.0 * row["fit_vertical_rmse_m"],
        row["road_key"], row["station_m"],
    ))
    sites = []
    while len(sites) < count:
        eligible = [row for row in pool if all(
            math.dist(row["spawn_map"]["position_m"][:2], old["spawn_map"]["position_m"][:2]) >= isolation_m
            for old in selected + sites
        )]
        if not eligible:
            break
        # Preserve both signs where distinct road geometry supplies them.
        signs = Counter(math.copysign(1, row[primary]) for row in sites)
        preferred = min((-1, 1), key=lambda sign: (signs[sign], sign))
        signed = [row for row in eligible if row[primary] * preferred > 0]
        site = (signed or eligible)[0]
        sites.append(site)
    return sites


def check_frozen_transform(paths, transform, offset):
    for path in paths:
        frozen = read_json(path)
        start = frozen["start_map"]
        expected = frozen["expected_morai_pose"]
        calc = map_to_morai([start["x"], start["y"], start["z"]], start["yaw_rad"], transform, offset)
        targets = [expected[axis] for axis in ("x", "y", "z", "yaw_deg")]
        if not all(math.isclose(got, target, rel_tol=0, abs_tol=2e-6) for got, target in zip(calc, targets)):
            raise ValueError(f"coordinate conversion differs from frozen reference: {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, default=Path(__file__).resolve().parents[5])
    parser.add_argument("--inventory", type=Path, required=True)
    parser.add_argument("--ego-source", type=Path, action="append", required=True,
                        help="repeat a sealed ROS1 /Ego_topic bag or native Ego CSV")
    parser.add_argument("--height-tolerance-m", type=float, default=0.15)
    parser.add_argument("--extension-library", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--check-frozen", type=Path, action="append", default=[])
    args = parser.parse_args()
    if not math.isfinite(args.height_tolerance_m) or args.height_tolerance_m <= 0.0:
        parser.error("--height-tolerance-m must be finite and positive")
    root = args.repo_root.resolve()
    inventory = read_json(args.inventory)
    manifest_path = root / inventory["inputs"]["map_manifest"]["path"]
    lanelet_map, map_identity, projector_identity = load_map(
        root, existing_yaml(manifest_path), extension_path(root, args.extension_library),
    )
    if map_identity["sha256"] != inventory["inputs"]["map"]["sha256"]:
        raise ValueError("loaded lanelet map differs from inventory")
    transform_path = root / "configs/tf/morai_lanelet_static_tf.yaml"
    transform = existing_yaml(transform_path)["map_to_morai_map"]
    scenario = root / "base_ws/src/control/trajectory_batch_runner/config/scenario/start_pos.yaml"
    z_offset = existing_yaml(scenario)["scenario_generation"]["vehicle_z_offset_m"]
    geometry_path = root / "configs/vehicle/ioniq5.yaml"
    geometry = existing_yaml(geometry_path)["vehicle"]
    check_frozen_transform(args.check_frozen, transform, z_offset)
    sources = [path.resolve(strict=True) for path in args.ego_source]
    if any(path.suffix not in (".csv", ".bag") for path in sources) or len(set(sources)) != len(sources):
        raise ValueError("provide distinct sealed Ego witnesses as .bag or .csv files")
    rows = supported_candidates(lanelet_map, inventory, sources, geometry, transform, z_offset,
                                args.height_tolerance_m)
    selected = []
    terrain_counts = {}
    for terrain in ("grade", "bank"):
        sites = select_sites(rows, terrain, selected, 15, 18.0)
        fit_count = min(8, max(0, len(sites) - 2))
        terrain_counts[terrain] = {"screened_isolated": len(sites), "fit": fit_count,
                                   "holdout": min(len(sites), 2), "requested_fit_holdout": 10}
        selected.extend({
            **site, "terrain": terrain, "site_id": f"cg-{terrain}-{i:02d}",
            "split": "fit" if i <= fit_count else "holdout" if i <= fit_count + 2 else "reserve",
        } for i, site in enumerate(sites, 1))
    for site in selected:
        site["nearest_other_site_m"] = min(
            (math.dist(site["spawn_map"]["position_m"][:2], other["spawn_map"]["position_m"][:2])
             for other in selected if other is not site),
            default=None,
        )
    args.output.mkdir(parents=True, exist_ok=False)
    write_json(args.output / "sites.json", {
        "definition": "Authored boundary planes at recorded moving Ego XY and heading with local height agreement. "
                      "Pavement and contact planes require independent validation before acceptance.",
        "map": "R_KR_PR_K-city_2025",
        "map_identity": map_identity, "projector_identity": projector_identity,
        "inventory_sha256": sha256(args.inventory), "transform_sha256": sha256(transform_path),
        "vehicle_geometry_sha256": sha256(geometry_path),
        "heading_offset_deg": HEADING_OFFSET_DEG, "spawn_z_offset_m": z_offset,
        "frozen_pose_checks": [str(path) for path in args.check_frozen],
        "witness_sources": [{"path": str(path), "sha256": sha256(path)} for path in sources],
        "height_tolerance_m": args.height_tolerance_m,
        "terrain_counts": terrain_counts,
        "witnessed_slope_ranges_deg": {
            f"{kind}_deg": [min(row[f"{kind}_deg"] for row in rows), max(row[f"{kind}_deg"] for row in rows)]
            if rows else None for kind in ("grade", "bank")
        },
        "geometry_screened_candidates": len(rows), "sites": selected,
    })
    with (args.output / "sites.csv").open("x", encoding="utf8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("site_id", "split", "road_key", "grade_deg", "bank_deg", "plane_rmse_m",
                         "min_width_m", "nearest_other_site_m", "morai_x", "morai_y", "morai_z", "morai_yaw_deg"))
        for site in selected:
            writer.writerow((
                site["site_id"], site["split"], site["road_key"], site["grade_deg"], site["bank_deg"],
                site["fit_vertical_rmse_m"], site["min_width_m"], site["nearest_other_site_m"],
                *site["spawn_morai"]["position_m"], site["spawn_morai"]["yaw_deg"],
            ))
    print(f"{len(rows)} screened planes, {len(selected)} isolated grade/bank sites")


if __name__ == "__main__":
    main()
