#!/usr/bin/env python3
"""Freeze a lane change on two legally adjacent K-City v101 lanes."""

import argparse
import math
from pathlib import Path
import re

import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from shapely.prepared import prep

from check_lane_footprint import footprint_spec, footprint_vertices
from inventory_kcity_coverage import extension_path, load_map
from morai_ab import existing_yaml, read_json, sha256
from plan_kcity_routes import route_inputs, write_bundle


def stations(xyz):
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1))]


def lane_geometry(lanelet_map, row):
    lane = lanelet_map.laneletLayer[row["lanelet_id"]]
    if row["direction"] == "reverse":
        lane = lane.invert()
    xyz = np.array([(p.x, p.y, p.z) for p in lane.centerline])
    if len(xyz) < 2 or np.any(np.diff(stations(xyz)) < 1e-3):
        raise ValueError(f"invalid centerline for {row['key']}")
    vertices = [(p.x, p.y) for p in lane.leftBound] + [
        (p.x, p.y) for p in reversed(list(lane.rightBound))
    ]
    polygon = Polygon(vertices)
    if not polygon.is_valid or polygon.area <= 0.0:
        raise ValueError(f"invalid lane polygon for {row['key']}")
    return xyz, polygon


def interpolate(xyz, at):
    arc = stations(xyz)
    return np.column_stack([np.interp(at, arc, axis) for axis in xyz.T])


def quintic(progress):
    x = np.clip(progress, 0.0, 1.0)
    return x ** 3 * (10.0 - 15.0 * x + 6.0 * x ** 2)


def strip(points, width):
    tangent = np.gradient(points[:, :2], axis=0)
    normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    offset = normal * width / 2.0
    ring = np.vstack((points[:, :2] + offset, (points[:, :2] - offset)[::-1]))
    polygon = Polygon(ring)
    if not polygon.is_valid:
        raise ValueError("virtual gate has invalid geometry")
    return polygon


def moose_gates(phase, arc, first, second, approach, return_start, return_length, vehicle):
    width = vehicle["width_m"]
    sections = (
        ("entry", approach - 12.0, approach, first, 1.1 * width + 0.25),
        ("offset", approach + 13.5, return_start, second, width + 1.0),
        ("exit", return_start + return_length, return_start + return_length + 12.0,
         first, max(3.0, 1.3 * width + 0.25)),
    )
    gates = []
    for name, start, finish, center, gate_width in sections:
        s = np.linspace(start, finish, math.ceil((finish - start) / 0.25) + 1)
        points = np.column_stack([np.interp(s, phase, axis) for axis in center.T])
        gate = strip(points, gate_width)
        slab = strip(points, 20.0)
        gates.append({
            "name": name, "length_m": finish - start, "width_m": gate_width,
            "start_ref_station_m": float(np.interp(start, phase, arc)),
            "end_ref_station_m": float(np.interp(finish, phase, arc)),
            "corridor_xy_m": list(gate.exterior.coords),
            "cross_section_region_xy_m": list(slab.exterior.coords),
        })
    return gates


def gate_intrusions(body, gates):
    return [
        name for name, gate, slab in gates
        if body.intersection(slab).difference(gate).area > 1e-6
    ]


def transition_path(first, second, options, first_polygon, second_polygon, vehicle, direction):
    approach = options.approach_m
    moose = options.maneuver == "moose"
    change = 13.5 if moose else options.change_m
    return_length = 12.5 if moose else change
    has_return = options.maneuver in ("dlc", "moose")
    return_start = approach + change + (11.0 if moose else options.between_m)
    end = return_start + return_length if has_return else approach + change
    length = end + options.runout_m
    if moose and (approach < 12.0 or options.runout_m < 12.0):
        raise ValueError("obstacle-avoidance reference needs the full entry and exit corridors")
    phase = np.linspace(0.0, length, math.ceil(length / 0.25) + 1)
    start = options.start_station_m
    finish = start + length
    if start < vehicle["rear_extent_m"] or finish > stations(first)[-1] - vehicle["forward_extent_m"]:
        raise ValueError("approach/transition/runout do not fit within the starting lanelet")
    source = interpolate(first, start + phase)
    second_line = LineString(second[:, :2])
    adjacent_stations = np.array([second_line.project(Point(p[:2])) for p in source])
    if np.any(np.diff(adjacent_stations) <= 0.0):
        raise ValueError("adjacent centers do not form a monotone forward overlap")
    adjacent = interpolate(second, adjacent_stations)
    tangent = np.gradient(source[:, :2], phase, axis=0)
    offset = adjacent[:, :2] - source[:, :2]
    signed_offset = tangent[:, 0] * offset[:, 1] - tangent[:, 1] * offset[:, 0]
    separation = np.linalg.norm(offset, axis=1)
    if (direction * signed_offset).min() < 2.0 or separation.max() > 6.0:
        raise ValueError("paired centers do not form the selected adjacent left/right corridor")
    if moose:
        # The virtual gate bounds stay fixed. The pose tracked by MPC is at
        # the rear axle, so the ego front starts transitioning before it.
        blend = quintic((phase - (approach - 2.0)) / (change + 3.25))
        blend -= quintic((phase - (return_start - 2.0)) / (return_length + 3.25))
    else:
        blend = quintic((phase - approach) / change)
        if has_return:
            blend -= quintic((phase - return_start) / return_length)
    xyz = source + blend[:, None] * (adjacent - source)
    arc = stations(xyz)
    xy_derivative = np.gradient(xyz[:, :2], arc, axis=0)
    yaw = np.unwrap(np.arctan2(xy_derivative[:, 1], xy_derivative[:, 0]))
    corridor = unary_union((first_polygon, second_polygon))
    if corridor.geom_type != "Polygon" or not corridor.is_valid:
        raise ValueError("selected lane polygons do not make one valid connected corridor")
    prepared = prep(corridor)
    first_check = prep(first_polygon)
    second_check = prep(second_polygon)
    gates = moose_gates(phase, arc, source, adjacent, approach,
                        return_start, return_length, vehicle) if moose else []
    gate_shapes = [(item["name"], Polygon(item["corridor_xy_m"]),
                    Polygon(item["cross_section_region_xy_m"])) for item in gates]
    labels = []
    clearance = math.inf
    for station, p, angle, mix in zip(arc, xyz, yaw, blend):
        body = Polygon(footprint_vertices(p[0], p[1], angle, vehicle))
        if not prepared.covers(body):
            raise ValueError(f"reference footprint leaves the legal corridor at {station:.2f} m")
        failed = gate_intrusions(body, gate_shapes)
        if failed:
            raise ValueError(f"reference footprint intrudes into {failed} at {station:.2f} m")
        clearance = min(clearance, body.distance(corridor.boundary))
        point = Point(p[:2])
        can_start = first_check.covers(point)
        can_target = second_check.covers(point)
        if not (can_start or can_target):
            raise ValueError(f"reference has no lane membership at {station:.2f} m")
        labels.append(options.source if can_start and (not can_target or mix < 0.5) else options.target)
    label_sequence = [label for i, label in enumerate(labels) if not i or labels[i - 1] != label]
    expected = [options.source, options.target, options.source] if has_return else [
        options.source, options.target]
    if label_sequence != expected:
        raise ValueError(f"measured lane membership {label_sequence} does not match {expected}")
    return arc, xyz, yaw, labels, phase, clearance, gates


def velocity_plan(arc, yaw, phase, labels, roads, options):
    ds = np.diff(arc)
    curvature = np.abs(np.gradient(yaw, arc))
    limits = np.array([roads[label]["map_speed_limit_kph"] for label in labels])
    max_lateral_accel = 4.5 if options.maneuver == "moose" else 2.0
    speed = np.minimum(np.minimum(limits, options.speed_kph) / 3.6,
                       np.sqrt(max_lateral_accel / np.maximum(curvature, 1e-6)))
    brake_bounds = None
    if options.maneuver == "brake-lc":
        begin = options.approach_m + 0.10 * options.change_m
        end = options.approach_m + 0.90 * options.change_m
        ramp = min(5.0, (end - begin) / 3.0)
        deceleration = options.brake_mps2 * np.minimum(
            np.clip((phase - begin) / ramp, 0.0, 1.0),
            np.clip((end - phase) / ramp, 0.0, 1.0),
        )
        squared_drop = np.r_[0.0, np.cumsum((deceleration[:-1] + deceleration[1:]) * ds)]
        entry_speed = options.speed_kph / 3.6
        if entry_speed ** 2 - squared_drop[-1] < 2.0 ** 2:
            raise ValueError("scheduled brake would stop the car before the lane change finishes")
        speed = np.minimum(speed, np.sqrt(entry_speed ** 2 - squared_drop))
        brake_bounds = tuple(np.interp((begin, end), phase, arc))
    speed[-1] = 0.0
    for i in range(len(ds) - 1, -1, -1):
        speed[i] = min(speed[i], math.sqrt(speed[i + 1] ** 2 + 4.0 * ds[i]))
    speed[0] = min(speed[0], 1.5)
    for i, step in enumerate(ds, 1):
        speed[i] = min(speed[i], math.sqrt(speed[i - 1] ** 2 + 3.0 * step))
    lateral_start = np.searchsorted(phase, options.approach_m)
    if speed[lateral_start] < options.speed_kph / 3.6 - 0.5:
        raise ValueError("the requested reference speed is not reachable by transition entry")
    accel = np.r_[np.diff(speed ** 2) / (2.0 * ds), 0.0]
    if brake_bounds is not None:
        midpoint = arc[(np.abs(phase - (options.approach_m + 0.5 * options.change_m))).argmin()]
        if float(np.interp(midpoint, arc, accel)) > -0.5 * options.brake_mps2:
            raise ValueError("curvature or acceleration caps prevented planned braking at transition midpoint")
    elapsed = np.r_[0.0, np.cumsum(2.0 * ds / (speed[:-1] + speed[1:]))]
    return speed, accel, elapsed, brake_bounds


def finite_positive(value):
    parsed = float(value)
    if not math.isfinite(parsed) or parsed <= 0.0:
        raise argparse.ArgumentTypeError("expected a finite positive value")
    return parsed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, default=Path(__file__).resolve().parents[5])
    parser.add_argument("--inventory", type=Path, required=True)
    parser.add_argument("--extension-library", type=Path)
    parser.add_argument("--source", required=True, help="verified source lane direction key")
    parser.add_argument("--target", required=True, help="adjacent lane direction key")
    parser.add_argument("--name", required=True)
    parser.add_argument("--maneuver", choices=("lc", "dlc", "brake-lc", "moose"), required=True)
    parser.add_argument("--speed-kph", type=finite_positive, default=40.0)
    parser.add_argument("--start-station-m", type=finite_positive, default=20.0)
    parser.add_argument("--approach-m", type=finite_positive, default=55.0)
    parser.add_argument("--change-m", type=finite_positive, default=42.0)
    parser.add_argument("--between-m", type=finite_positive, default=22.0)
    parser.add_argument("--runout-m", type=finite_positive, default=55.0)
    parser.add_argument("--brake-mps2", type=finite_positive, default=1.2)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not re.fullmatch(r"kc[0-9]{3,5}", args.name):
        parser.error("case name must use kc and 3–5 digits")
    repo = args.repo_root.resolve()
    inv = read_json(args.inventory)
    roads, transitions = route_inputs(inv, "mission")
    left = transitions["lane_change_left"]
    right = transitions["lane_change_right"]
    forward = (args.source, args.target)
    direction = 1 if forward in left else -1 if forward in right else 0
    if direction == 0:
        parser.error("the inventory does not permit the chosen directed lane change")
    if args.maneuver in ("dlc", "moose") and forward[::-1] not in (right if direction == 1 else left):
        parser.error("the inventory does not permit the chosen directed return")
    map_manifest = repo / inv["inputs"]["map_manifest"]["path"]
    lanelet_map, map_id, projector_id = load_map(
        repo, existing_yaml(map_manifest), extension_path(repo, args.extension_library),
    )
    for key, actual in (("map", map_id), ("projector", projector_id)):
        if actual["sha256"] != inv["inputs"][key]["sha256"]:
            parser.error(f"{key} differs from the frozen route inventory")
    first, first_polygon = lane_geometry(lanelet_map, roads[args.source])
    second, second_polygon = lane_geometry(lanelet_map, roads[args.target])
    vehicle_path = repo / "configs/vehicle/ioniq5.yaml"
    vehicle = footprint_spec(vehicle_path)
    arc, xyz, yaw, labels, phase, clearance, gates = transition_path(
        first, second, args, first_polygon, second_polygon, vehicle, direction,
    )
    speed, accel, elapsed, brake_bounds = velocity_plan(arc, yaw, phase, labels, roads, args)
    reference = np.column_stack((arc, xyz, yaw, speed, accel, elapsed))
    write_bundle(repo, args.output.resolve(), args.name, [args.source, args.target],
                 reference, labels, args.speed_kph, {
                     "map_sha256": map_id["sha256"],
                     "projector_sha256": projector_id["sha256"],
                     "inventory_sha256": sha256(args.inventory),
                     "vehicle_sha256": sha256(vehicle_path),
                     "policy": "mission",
                     "maneuver": args.maneuver,
                     "lateral_direction": "left" if direction == 1 else "right",
                     "geometry": "quintic blend of approved directed lanelet centers",
                     "minimum_ref_footprint_clearance_m": clearance,
                     "reference_footprint_samples": len(arc),
                     "brake_window_station_m": brake_bounds,
                     "brake_peak_reference_mps2": -args.brake_mps2 if brake_bounds else None,
                     "obstacle_gate_layout": (
                         "virtual gates, ISO 3888-2:2011 longitudinal layout with map lane spacing"
                         if gates else None
                     ),
                     "obstacle_gates": gates,
                 })


if __name__ == "__main__":
    main()
