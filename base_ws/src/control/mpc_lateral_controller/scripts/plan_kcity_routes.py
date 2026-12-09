#!/usr/bin/env python3
"""Plan exhaustive K-City road runs and prepare direction-checked MORAI bundles."""

import argparse
from collections import defaultdict
import csv
import heapq
import math
from pathlib import Path

from inventory_kcity_coverage import extension_path, load_map, sha256 as sha256_file
from morai_ab import (
    REFERENCE_FIELDS, VALIDATOR_NETWORK_PROFILE, bundled_reference, existing_yaml, read_json, sha256, write_json,
)


FOLLOW = "follow"
LANE_CHANGES = ("lane_change_left", "lane_change_right")


def route_inputs(inventory, policy):
    if inventory["schema_version"] != 1:
        raise ValueError("expected a version 1 K-City coverage inventory")
    excluded = set(inventory["mission_policy_coverage"]["excluded_road_keys"]) if policy == "mission" else set()
    roads = {row["key"]: row for row in inventory["road_directions"] if row["key"] not in excluded}
    transitions = {
        name: {(source, target) for source, target in inventory["permitted_transitions"][name]
               if source in roads and target in roads}
        for name in (FOLLOW, *LANE_CHANGES)
    }
    return roads, transitions


def edge_destination(start, remaining, following, lengths, limit, previous):
    """Find the shortest legal continuation ending in a previously uncovered edge."""
    queue = [(0.0, (start,), False)]
    best = {start: 0.0}
    while queue:
        distance, path, complete = heapq.heappop(queue)
        if complete:
            return path[1:]
        source = path[-1]
        if distance != best[source]:
            continue
        for target in following[source]:
            if target in path or target in previous:
                continue
            cost = distance + lengths[target]
            if cost > limit:
                continue
            next_path = path + (target,)
            if (source, target) in remaining:
                heapq.heappush(queue, (cost, next_path, True))
            elif cost < best.get(target, math.inf):
                best[target] = cost
                heapq.heappush(queue, (cost, next_path, False))
    return ()


def cover_following(roads, edges, max_length_m):
    lengths = {key: row["centerline_length_m"] for key, row in roads.items()}
    following = {key: [] for key in roads}
    for source, target in sorted(edges):
        following[source].append(target)
    remaining = set(edges)
    visited = set()
    routes = []
    while remaining:
        incoming, outgoing = defaultdict(int), defaultdict(int)
        for source, target in remaining:
            outgoing[source] += 1
            incoming[target] += 1
        source, target = min(remaining, key=lambda e: (
            incoming[e[0]] != 0, incoming[e[0]] - outgoing[e[0]], e[0], e[1],
        ))
        route = [source, target]
        route_length = lengths[source] + lengths[target]
        remaining.remove((source, target))
        while route_length < max_length_m:
            extension = edge_destination(
                route[-1], remaining, following, lengths, max_length_m - route_length, set(route[:-1]),
            )
            if not extension:
                break
            remaining.difference_update(zip((route[-1], *extension), extension))
            route.extend(extension)
            route_length += sum(lengths[key] for key in extension)
        visited.update(route)
        routes.append(route)
    routes.extend([key] for key in sorted(roads.keys() - visited))
    return routes


def make_plan(inventory, inventory_sha, policy, max_length_m):
    roads, transitions = route_inputs(inventory, policy)
    routes = cover_following(roads, transitions[FOLLOW], max_length_m)
    follow_seen = {pair for route in routes for pair in zip(route, route[1:])}
    if follow_seen != transitions[FOLLOW] or {key for route in routes for key in route} != roads.keys():
        raise RuntimeError("route list does not close its directional coverage")
    tier_limits = sorted({row["target_kph"] for row in inventory["physical_coverage"]["map_speed_tiers"]})
    trips = []
    first_trip = {}
    for idx, route in enumerate(routes, 1):
        name = f"kc{idx:03d}"
        length = math.fsum(roads[key]["centerline_length_m"] for key in route)
        trips.append({
            "id": name,
            "kind": FOLLOW if len(route) > 1 else "separate_start",
            "road_keys": route,
            "planned_length_m": round(length, 3),
            "exceeds_preferred_length": length > max_length_m,
            "authored_speed_eligibility": {
                str(kph): [key for key in route if roads[key]["map_speed_limit_kph"] >= kph]
                for kph in tier_limits
            },
        })
        for key in route:
            first_trip.setdefault(key, name)
    lateral = [
        {"kind": kind, "from": source, "to": target, "geometry": "requires_lane_change_reference"}
        for kind in LANE_CHANGES for source, target in sorted(transitions[kind])
    ]
    return {
        "schema_version": 1,
        "inventory_sha256": inventory_sha,
        "map_sha256": inventory["inputs"]["map"]["sha256"],
        "policy": policy,
        "definition": "Planned graph coverage. A planned route has no achieved driving or speed credit.",
        "counts": {
            "road_directions": len(roads),
            "follow_edges": len(follow_seen),
            "separate_start_routes": sum(len(route) == 1 for route in routes),
            "follow_trips": sum(len(route) > 1 for route in routes),
            "lane_change_candidates": len(lateral),
        },
        "trips": trips,
        "lane_change_candidates": lateral,
        "planned_index": dict(sorted(first_trip.items())),
    }


def finite_positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise argparse.ArgumentTypeError("expected a positive finite number")
    return number


def reference_geometry(lanelet_map, route, roads, vehicle, target_kph, core_road_keys=None):
    import numpy as np
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    from shapely.prepared import prep
    from check_lane_footprint import footprint_vertices

    coordinates, polygons, road_spans = [], [], []
    for key in route:
        row = roads[key]
        lane = lanelet_map.laneletLayer[row["lanelet_id"]]
        if row["direction"] == "reverse":
            lane = lane.invert()
        points = [(p.x, p.y, p.z) for p in lane.centerline]
        if len(points) < 2:
            raise ValueError(f"{key} does not have a usable centerline")
        boundary = [(p.x, p.y) for p in lane.leftBound] + [(p.x, p.y) for p in reversed(list(lane.rightBound))]
        polygon = Polygon(boundary)
        if not polygon.is_valid or polygon.area <= 0.0:
            raise ValueError(f"{key} has invalid lane geometry")
        polygons.append(polygon)
        start_index = len(coordinates)
        if coordinates:
            join_distance = math.dist(coordinates[-1][:2], points[0][:2])
            if join_distance > 0.20:
                raise ValueError(f"centerline join exceeds 0.20 m before {key}")
            if join_distance <= 0.001:
                # The shared point ends the previous road and starts this road.
                start_index -= 1
        for point in points:
            if not coordinates or math.dist(coordinates[-1][:2], point[:2]) > 0.001:
                coordinates.append(point)
        road_spans.append((start_index, len(coordinates) - 1))

    vertices = np.asarray(coordinates)
    raw_s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(vertices[:, :2], axis=0), axis=1))]
    start = vehicle["rear_extent_m"] + 0.4
    finish = raw_s[-1] - vehicle["forward_extent_m"] - 0.4
    if core_road_keys:
        core_start = road_spans[route.index(core_road_keys[0])][0]
        core_end = road_spans[::-1][route[::-1].index(core_road_keys[-1])][1]
        start = max(start, raw_s[core_start] - 12.0)
        finish = min(finish, raw_s[core_end] + 12.0)
    if finish - start < 4.0:
        raise ValueError("route cannot fit a stationary Ego footprint at both ends and still travel 4 m")
    corridor = prep(unary_union(polygons))
    sample_s = np.linspace(start, finish, math.ceil((finish - start) / 0.25) + 1)
    # If the rear-axle centerline does not fit the route, try following the
    # same centerline with the midpoint of the car. The entire resulting
    # rear-axle path and footprint must still pass the same corridor check.
    footprint_offset = 0.5 * (vehicle["forward_extent_m"] - vehicle["rear_extent_m"])
    first_failure = None
    for offset in (0.0, footprint_offset):
        center_s = sample_s + offset
        xyz = np.column_stack([np.interp(center_s, raw_s, axis) for axis in vertices.T])
        xyz[:, 2] = np.interp(sample_s, raw_s, vertices[:, 2])
        # Use a local 2 m chord to avoid orientation artifacts at authored joins.
        left = np.maximum(0.0, center_s - 1.0)
        right = np.minimum(raw_s[-1], center_s + 1.0)
        dx, dy = [np.interp(right, raw_s, axis) - np.interp(left, raw_s, axis) for axis in vertices[:, :2].T]
        tangent = np.unwrap(np.arctan2(dy, dx))
        yaw = tangent.copy()
        if offset > 0.0:
            for i, step in enumerate(np.diff(sample_s), 1):
                # The velocity at the footprint midpoint includes the yaw
                # component about the rear axle. Integrate the kinematic
                # relation so the rear-axle velocity points along heading.
                mid_tangent = 0.5 * (tangent[i - 1] + tangent[i])
                half_yaw = yaw[i - 1] + 0.5 * step * math.sin(mid_tangent - yaw[i - 1]) / offset
                yaw[i] = yaw[i - 1] + step * math.sin(mid_tangent - half_yaw) / offset
            xyz[:, :2] -= offset * np.column_stack((np.cos(yaw), np.sin(yaw)))
        outside = next((s for s, (x, y, _), heading in zip(sample_s, xyz, yaw)
                        if not corridor.covers(Polygon(footprint_vertices(x, y, heading, vehicle)))), None)
        if outside is None:
            break
        if first_failure is None:
            first_failure = outside - start
    else:
        raise ValueError(f"both centerline-derived footprints leave the corridor, first at {first_failure:.2f} m")

    poses = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1))]
    if np.any(np.diff(poses) <= 0.001):
        raise ValueError("reference has coincident rear-axle poses")
    road_starts = raw_s[[start_index for start_index, _ in road_spans]]
    sample_labels = np.asarray(route)[np.searchsorted(road_starts, sample_s, side="right") - 1]
    limits = np.array([roads[key]["map_speed_limit_kph"] for key in sample_labels])
    curvature = np.abs(np.gradient(yaw, poses))
    speed = np.minimum(np.minimum(limits, target_kph) / 3.6, np.sqrt(2.0 / np.maximum(curvature, 1e-6)))
    ds = np.diff(poses)
    speed[-1] = 0.0
    for i in range(len(ds) - 1, -1, -1):
        speed[i] = min(speed[i], math.sqrt(speed[i + 1] ** 2 + 2.0 * 2.0 * ds[i]))
    # A small positive first command starts the common PI from the stationary spawn.
    speed[0] = min(speed[0], 1.5)
    for i, step in enumerate(ds, 1):
        speed[i] = min(speed[i], math.sqrt(speed[i - 1] ** 2 + 2.0 * 1.5 * step))
    acceleration = np.r_[np.diff(speed ** 2) / (2.0 * ds), 0.0]
    elapsed = np.r_[0.0, np.cumsum(2.0 * ds / (speed[:-1] + speed[1:]))]
    geometry = "rear_axle_centerline" if offset == 0.0 else "footprint_midpoint_centerline"
    return np.column_stack((poses, xyz, yaw, speed, acceleration, elapsed)), sample_labels, geometry


def write_bundle(repo, bundle, name, route, reference, labels, target_kph, provenance):
    from trajectory_batch_runner.config_loader import BatchConfig
    from trajectory_batch_runner.manifest_loader import ManifestRow
    from trajectory_batch_runner.scenario_builder import ensure_scenario
    from trajectory_batch_runner.trajectory_input import TrajectoryStart

    bundle.relative_to(repo / "artifacts" / "evaluation")
    batch_root = repo / "base_ws/src/control/trajectory_batch_runner"
    map_config = existing_yaml(batch_root / "config/map/kcity.yaml")
    runtime_config = existing_yaml(batch_root / "config/runtime/default.yaml")
    scenario_config = existing_yaml(batch_root / "config/scenario/start_pos.yaml")
    scenario_dir = bundle / "scenarios"
    network_dir = scenario_dir / "EgoNetwork"
    bundle.mkdir(parents=True, exist_ok=False)
    network_dir.mkdir(parents=True)
    scenario_config["paths"]["files"].update(map_config["paths"]["files"])
    scenario_config["paths"]["files"]["scenario_network_template_json"] = VALIDATOR_NETWORK_PROFILE
    scenario_config["paths"]["directories"].update({
        "scenario_directory": str(scenario_dir.relative_to(repo)),
        "scenario_network_directory": str(network_dir.relative_to(repo)),
    })
    scenario_config["morai"] = {**map_config["morai"], **runtime_config["morai"]}
    scenario_config["scenario_generation"]["initial_gear"] = 1
    scenario_config["morai"]["scenario_load_udp"]["request"]["load_network_connection_data"] = True
    ref_file = bundle / "reference.csv"
    with ref_file.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(REFERENCE_FIELDS)
        writer.writerows(reference)
    digest = sha256(ref_file)
    scenario_name = f"mpc_{name}_{digest[:10]}.json"
    row = ManifestRow(
        1, "mpc_coverage", name, ref_file.name, scenario_name,
        target_kph, ref_file, scenario_dir / scenario_name, 2,
    )
    with (bundle / "route_station.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("station_m", "road_key", "planned_speed_kph"))
        writer.writerows(zip(reference[:, 0], labels, reference[:, 5] * 3.6))
    config = BatchConfig(bundle / "case.json", repo, batch_root, bundle / "manifest.csv", scenario_config)
    _, x, y, z, yaw, speed, _, _ = reference[0]
    heading_offset_deg = -1.347
    scenario = ensure_scenario(config, row, TrajectoryStart(
        x, y, z, yaw - math.radians(heading_offset_deg), "frozen", speed,
    ))
    tf = existing_yaml(repo / map_config["paths"]["files"]["morai_static_tf_yaml"])["map_to_morai_map"]
    middle = reference[len(reference) // 2, 1:3]
    info = {
        "corner": name,
        "corner_center_m": middle.tolist(),
        "corner_radius_m": float(max(math.dist(middle, xy) for xy in reference[:, 1:3]) + 0.1),
        "corner_outside_sign": 1,
        "score_scope": "whole_route",
        "road_keys": route,
        "target_speed_kph": target_kph,
        "maximum_planned_speed_kph": float(reference[:, 5].max() * 3.6),
        "initial_speed_kph": scenario_config["scenario_generation"]["initial_speed_kph"],
        "initial_gear": 1,
        "start_map": {"x": x, "y": y, "z": z, "yaw_rad": yaw},
        "end_map": {"x": reference[-1, 1], "y": reference[-1, 2]},
        "reference_length_m": reference[-1, 0],
        "reference_duration_s": reference[-1, -1],
        "reference_sha256": digest,
        "route_station_sha256": sha256(bundle / "route_station.csv"),
        "scenario_file": str(scenario.path.relative_to(bundle)),
        "network_file": str(scenario.network_path.relative_to(bundle)),
        "scenario_sha256": sha256(scenario.path),
        "network_sha256": sha256(scenario.network_path),
        "map_to_morai": {"xyz": tf["xyz"], "yaw_rad": tf["rpy"][2]},
        "heading_offset_deg": heading_offset_deg,
        "expected_morai_pose": {
            "x": scenario.morai_x, "y": scenario.morai_y,
            "z": scenario.morai_z, "yaw_deg": scenario.morai_yaw_deg,
        },
        "scenario_load_udp": scenario_config["morai"]["scenario_load_udp"],
        "provenance": provenance,
    }
    write_json(bundle / "case.json", info)
    print(f"{name}: {reference[-1, 0]:.1f} m, reference {reference[-1, -1]:.1f} s, {bundle}")


def load_plan_geometry(args, inventory):
    from check_lane_footprint import footprint_spec
    repo = args.repo_root.resolve()
    plan = read_json(args.plan)
    if sha256(args.inventory) != plan["inventory_sha256"]:
        raise ValueError("route plan was generated from a different inventory")
    map_manifest = repo / inventory["inputs"]["map_manifest"]["path"]
    lanelet_map, map_id, projector_id = load_map(
        repo, existing_yaml(map_manifest), extension_path(repo, args.extension_library),
    )
    if map_id["sha256"] != plan["map_sha256"] or projector_id["sha256"] != inventory["inputs"]["projector"]["sha256"]:
        raise ValueError("map or projector no longer matches the route plan")
    return repo, plan, lanelet_map, footprint_spec(repo / "configs/vehicle/ioniq5.yaml")


def verified_reference(trip, lanelet_map, roads, following, vehicle, speed):
    route = trip["road_keys"]
    if any(key not in roads for key in route) or any(edge not in following for edge in zip(route, route[1:])):
        raise ValueError("trip contains a direction or following edge absent from the frozen inventory")
    return reference_geometry(lanelet_map, route, roads, vehicle, speed, trip.get("core_road_keys"))


def prepare_bundle(args, inventory):
    repo, plan, lanelet_map, vehicle = load_plan_geometry(args, inventory)
    roads, transitions = route_inputs(inventory, plan["policy"])
    trip = next((trip for trip in plan["trips"] if trip["id"] == args.trip), None)
    if trip is None:
        raise ValueError(f"unknown trip {args.trip}")
    reference, labels, geometry = verified_reference(
        trip, lanelet_map, roads, transitions[FOLLOW], vehicle, args.target_speed_kph,
    )
    route = trip["road_keys"]
    write_bundle(repo, args.output.resolve(), trip["id"], route, reference, labels, args.target_speed_kph, {
        "plan_sha256": sha256(args.plan),
        "inventory_sha256": plan["inventory_sha256"],
        "map_sha256": plan["map_sha256"],
        "projector_sha256": inventory["inputs"]["projector"]["sha256"],
        "policy": plan["policy"],
        "geometry": geometry,
    })


def geometry_readiness(args, inventory):
    _, plan, lanelet_map, vehicle = load_plan_geometry(args, inventory)
    roads, transitions = route_inputs(inventory, plan["policy"])
    ready_roads = set()
    ready_following = set()
    trips = []
    for trip in plan["trips"]:
        try:
            reference, labels, geometry = verified_reference(
                trip, lanelet_map, roads, transitions[FOLLOW], vehicle, args.target_speed_kph,
            )
        except ValueError as exc:
            trips.append({"id": trip["id"], "ready": False, "reason": str(exc)})
            continue
        ready_roads.update(labels)
        ready_following.update((source, target) for source, target in zip(labels, labels[1:]) if source != target)
        trips.append({
            "id": trip["id"], "ready": True, "geometry": geometry,
            "length_m": float(reference[-1, 0]),
            "duration_s": float(reference[-1, -1]),
            "maximum_planned_speed_kph": float(reference[:, 5].max() * 3.6),
        })
    result = {
        "plan_sha256": sha256(args.plan),
        "scope": "Offline footprint and path readiness. No MORAI driving credit.",
        "target_speed_kph": args.target_speed_kph,
        "ready_trip_count": sum(trip["ready"] for trip in trips),
        "total_trip_count": len(trips),
        "ready_road_keys": sorted(ready_roads),
        "unresolved_road_keys": sorted(roads.keys() - ready_roads),
        "ready_follow_edges": sorted(ready_following & transitions[FOLLOW]),
        "unresolved_follow_edges": sorted(transitions[FOLLOW] - ready_following),
        "trips": trips,
    }
    write_json(args.output, result)
    print(f'{result["ready_trip_count"]}/{len(trips)} trips footprint-verified, {len(ready_roads)}/{len(roads)} roads')


def recover_route_sections(args, inventory):
    """Keep usable subsections when one bad footprint blocks an entire trip."""
    _, plan, lanelet_map, vehicle = load_plan_geometry(args, inventory)
    roads, transitions = route_inputs(inventory, plan["policy"])
    following = transitions[FOLLOW]
    audit = read_json(args.audit)
    if audit["plan_sha256"] != sha256(args.plan) or audit["target_speed_kph"] != args.target_speed_kph:
        raise ValueError("route recovery requires an audit from the same plan and speed")

    tiers = [tier["target_kph"] for tier in inventory["physical_coverage"]["map_speed_tiers"]]
    ready_ids = {trip["id"] for trip in audit["trips"] if trip["ready"]}
    ready = [trip for trip in plan["trips"] if trip["id"] in ready_ids]
    covered_roads = set(audit["ready_road_keys"])
    covered_edges = {tuple(edge) for edge in audit["ready_follow_edges"]}
    unresolved = {}
    attempted = set()

    def add_route(route, core=()):
        identity = (route, core)
        if identity in attempted:
            return identity not in unresolved
        attempted.add(identity)
        needs = core or route
        edges = set(zip(needs, needs[1:]))
        if not set(needs) - covered_roads and not edges - covered_edges:
            return True
        try:
            reference, labels, geometry = verified_reference(
                {"road_keys": route, "core_road_keys": core}, lanelet_map, roads, following, vehicle,
                args.target_speed_kph,
            )
        except ValueError as exc:
            unresolved[identity] = str(exc)
            return False
        covered_roads.update(labels)
        covered_edges.update((s, t) for s, t in zip(labels, labels[1:]) if (s, t) in following)
        ready.append({
            "id": f"kr{len(ready) - len(ready_ids) + 1:03d}",
            "kind": FOLLOW if len(route) > 1 else "separate_start",
            "road_keys": list(route),
            "core_road_keys": list(core),
            "planned_length_m": float(reference[-1, 0]),
            "authored_speed_eligibility": {
                str(kph): [key for key in route if roads[key]["map_speed_limit_kph"] >= kph]
                for kph in tiers
            },
            "geometry": geometry,
        })
        return True

    for trip in plan["trips"]:
        if trip["id"] in ready_ids:
            continue
        sections = [tuple(trip["road_keys"])]
        while sections:
            route = sections.pop()
            if not add_route(route) and len(route) > 2:
                # Try both sides of a failed stretch and keep one road of
                # overlap so only real successor edges appear at the split.
                middle = len(route) // 2
                sections.extend((route[middle:], route[:middle + 1]))
    for edge in sorted(following - covered_edges):
        add_route(edge)
    for key in sorted(roads.keys() - covered_roads):
        add_route((key,))

    predecessors, successors = defaultdict(list), defaultdict(list)
    for source, target in sorted(following):
        predecessors[target].append(source)
        successors[source].append(target)
    for core in [*sorted(following - covered_edges), *((key,) for key in sorted(roads.keys() - covered_roads))]:
        # Short road fragments may only be traversable with the footprint
        # arriving from/terminating in their legal neighbors. Keep those
        # roads in the corridor and restrict the passage to local context.
        before = predecessors[core[0]]
        after = successors[core[-1]]
        candidates = [
            (p,) + core + (s,) for p in before for s in after
            if p != s and p not in core and s not in core
        ]
        candidates += [(p,) + core for p in before if p not in core]
        candidates += [core + (s,) for s in after if s not in core]
        for route in candidates:
            add_route(route, core)
            if set(core) <= covered_roads and set(zip(core, core[1:])) <= covered_edges:
                break

    plan["planned_index"] = {}
    for trip in ready:
        for key in trip["road_keys"]:
            plan["planned_index"].setdefault(key, trip["id"])
    plan["source_plan_sha256"] = sha256(args.plan)
    plan["source_audit_sha256"] = sha256(args.audit)
    plan["definition"] = "Footprint-verified route subset, with explicitly unresolved graph coverage. No driving credit."
    plan["trips"] = ready
    plan["geometry_recovery"] = {
        "target_speed_kph": args.target_speed_kph,
        "original_ready_trips": len(ready_ids),
        "recovered_trips": len(ready) - len(ready_ids),
        "ready_road_keys": sorted(covered_roads),
        "unresolved_road_keys": sorted(roads.keys() - covered_roads),
        "ready_follow_edges": sorted(covered_edges),
        "unresolved_follow_edges": sorted(following - covered_edges),
        "failed_final_sections": [
            {"road_keys": route, "reason": reason}
            for (route, core), reason in sorted(unresolved.items())
            if not core and len(route) <= 2
            and (set(route) - covered_roads or set(zip(route, route[1:])) - covered_edges)
        ],
    }
    write_json(args.output, plan)
    print(f"{len(ready)} footprint-verified routes, {len(covered_roads)}/{len(roads)} roads, "
          f"{len(covered_edges)}/{len(following)} following edges")


def actual_coverage(bundle, trial_dir, output):
    """Associate sealed paired-trial evidence with the frozen road directions."""
    import numpy as np

    info, reference = bundled_reference(bundle)
    route_station = bundle / "route_station.csv"
    tracked_path = trial_dir / "scored/gt_tracking.csv"
    trial_receipt = trial_dir / "trial.json"
    bag_path = trial_dir / "drive.bag"
    footprint_path = trial_dir / "footprint.json"
    trial = read_json(trial_receipt)
    score = read_json(trial_dir / "scored/summary.json")
    footprint = read_json(footprint_path)
    reference_id = info["reference_sha256"]
    tracked_sha = sha256(tracked_path)
    if (sha256(route_station) != info["route_station_sha256"]
            or {trial["reference_sha256"], score["reference_sha256"], footprint["provenance"]["reference"]["sha256"]}
            != {reference_id}
            or Path(score["bag"]).resolve() != bag_path.resolve() or not bag_path.is_file()
            or footprint["provenance"]["tracking"]["sha256"] != tracked_sha
            or footprint["provenance"]["map"]["sha256"] != info["provenance"]["map_sha256"]
            or footprint["provenance"]["projector"]["sha256"] != info["provenance"]["projector_sha256"]
            or set(footprint["corridor_lanelet_ids"]) != {int(key[:-1]) for key in info["road_keys"]}):
        raise ValueError("frozen reference, route ledger, score, or footprint evidence has incompatible inputs")
    with route_station.open(newline="", encoding="utf-8") as stream:
        stations = list(csv.DictReader(stream))
    if len(stations) != len(reference):
        raise ValueError("route station and reference row counts differ")
    # The existing score matcher accumulates distance from the stored XY.
    distances = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(reference[:, 1:3], axis=0), axis=1))]
    keys = np.array([row["road_key"] for row in stations])
    if set(keys) - set(info["road_keys"]):
        raise ValueError("route station contains a direction absent from the case")
    grid = np.arange(0.25, distances[-1], 0.5)
    labels = keys[np.searchsorted(distances, grid, side="right") - 1]
    with tracked_path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) < 2 or len(rows) != score["ego_samples"] or len(rows) != footprint["tracking_footprint"]["samples"]:
        raise ValueError("recorded coverage and score row counts differ")
    fields = ("elapsed_s", "matched_gt_station_m", "ego_vx_mps", "heading_error_rad")
    time, station, speed, heading = np.asarray([[float(row[field]) for field in fields] for row in rows]).T
    if not np.isfinite((time, station, speed, heading)).all() or np.any(np.diff(time) <= 0.0):
        raise ValueError("tracking receipt is non-finite or not time ordered")
    moving = (speed >= 0.5) & (np.abs(heading) < math.pi / 4.0)
    increasing = np.flatnonzero(np.r_[True, np.diff(np.maximum.accumulate(station)) > 1e-6])
    next_sample = np.searchsorted(station[increasing], grid, side="right")
    grid_indices = np.flatnonzero((next_sample > 0) & (next_sample < len(increasing)))
    a, b = increasing[next_sample[grid_indices] - 1], increasing[next_sample[grid_indices]]
    ds, dt = station[b] - station[a], time[b] - time[a]
    # Bridge only a small contiguous window of directionally valid motion.
    invalid = np.r_[0, np.cumsum(~moving)]
    keep = ((invalid[b + 1] == invalid[a]) & (dt <= 0.2) & (ds <= np.maximum(speed[a], speed[b]) * dt + 0.5))
    grid_indices, a, b, ds = grid_indices[keep], a[keep], b[keep], ds[keep]
    observed = np.full(len(grid), np.nan)
    observed[grid_indices] = 3.6 * (
        speed[a] + (speed[b] - speed[a]) * (grid[grid_indices] - station[a]) / ds
    )
    surface_path = bundle / "road_surface.json"
    surface_receipt = trial.get("road_surface", {})
    road_surface_verified = (
        surface_path.is_file()
        and surface_receipt.get("sha256") == sha256(surface_path)
        and bool(surface_receipt.get("checked_stations_m"))
        and "road_height_error_m" in trial.get("drive", {})
    )
    nominal = (
        trial["status"] == "SUCCESS" and trial["park"]["park_verified"]
        and trial["bag"]["recorded_terminal_brake_and_ego"]
        and score["reached_stationary_goal"] and score["collision_status_observed"]
        and not score["collision"] and score["implausible_pose_steps"] == 0
        and bool(footprint["observed_tracking_in_corridor"]) and road_surface_verified
    )
    roads = []
    for key in dict.fromkeys(info["road_keys"]):
        planned_count = int(np.count_nonzero(labels == key))
        speeds = observed[(labels == key) & np.isfinite(observed)]
        roads.append({
            "road_key": key,
            "planned_moving_stations": planned_count,
            "observed_moving_stations": int(len(speeds)),
            "observed_station_fraction": float(len(speeds) / planned_count) if planned_count else None,
            "median_observed_kph": float(np.median(speeds)) if len(speeds) else None,
            "maximum_observed_kph": float(max(speeds)) if len(speeds) else None,
            "observed_stations_at_or_above_kph": {
                str(tier): int(np.count_nonzero(speeds >= tier)) for tier in (20, 35, 55)
            },
        })
    write_json(output, {
        "trial": str(trial_dir.resolve()),
        "model": trial["model"],
        "trip": info["corner"],
        "requested_speed_kph": info["target_speed_kph"],
        "nominal_receipts_pass": bool(nominal),
        "road_surface_verified": bool(road_surface_verified),
        "station_grid_m": 0.5,
        "reference_sha256": reference_id,
        "route_station_sha256": info["route_station_sha256"],
        "trial_receipt_sha256": sha256(trial_receipt),
        "bag_sha256": sha256_file(bag_path),
        "tracking_sha256": tracked_sha,
        "footprint_sha256": sha256(footprint_path),
        "roads": roads,
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subcommands = parser.add_subparsers(dest="command", required=True)
    plan = subcommands.add_parser("plan", help="generate separate follow and lane-change coverage queues")
    plan.add_argument("--inventory", type=Path, required=True)
    plan.add_argument("--policy", choices=("mission", "physical"), default="mission")
    plan.add_argument("--max-length-m", type=finite_positive, default=1000.0)
    plan.add_argument("--output", type=Path, required=True)
    bundle = subcommands.add_parser("bundle", help="prepare a footprint-verified fixed reference and Park ScenarioLoad pair")
    bundle.add_argument("--trip", required=True)
    audit = subcommands.add_parser("audit", help="check reference footprint readiness for every listed trip")
    recover = subcommands.add_parser("recover", help="salvage footprint-verified legal sections of obstructed trips")
    recover.add_argument("--audit", type=Path, required=True)
    for command in (bundle, audit, recover):
        command.add_argument("--inventory", type=Path, required=True)
        command.add_argument("--plan", type=Path, required=True)
        command.add_argument("--target-speed-kph", type=finite_positive, required=True)
        command.add_argument("--output", type=Path, required=True)
        command.add_argument("--repo-root", type=Path, default=Path.cwd())
        command.add_argument("--extension-library", type=Path)
    record = subcommands.add_parser("record", help="record actual directional and speed coverage from a scored trial")
    record.add_argument("--bundle", type=Path, required=True)
    record.add_argument("--trial", type=Path, required=True)
    record.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.command == "record":
            actual_coverage(args.bundle, args.trial, args.output)
        else:
            inventory = read_json(args.inventory)
            if args.command == "plan":
                result = make_plan(inventory, sha256(args.inventory), args.policy, args.max_length_m)
                write_json(args.output, result)
                print(result["counts"])
            elif args.command == "audit":
                geometry_readiness(args, inventory)
            elif args.command == "recover":
                recover_route_sections(args, inventory)
            else:
                prepare_bundle(args, inventory)
    except (KeyError, OSError, ValueError, RuntimeError) as exc:
        parser.exit(2, f"{parser.prog}: {exc}\n")


if __name__ == "__main__":
    main()
