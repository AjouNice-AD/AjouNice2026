#!/usr/bin/env python3
"""Inventory K-City road directions and route connectivity from the v101 map."""

import argparse
from collections import Counter, defaultdict
import ctypes
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import sys


MAP_MANIFEST = Path("configs/map/kcity_v101_shadow_shoulders.yaml")
MISSION_POLICY = Path(
    "base_ws/src/planning_addons/ajounice_planning_integration/config/mission_planner_kcity_v101.yaml"
)
EXTENSION_LIBRARY = "libautoware_lanelet2_extension_lib.so"
SPEED_TIERS_KPH = (20, 35, 55)


@dataclass(frozen=True)
class RoadDirection:
    lanelet_id: int
    direction: str
    centerline_length_m: float
    map_speed_limit_kph: float


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def file_identity(root, path, digest=None):
    path = path.resolve()
    try:
        display_path = path.relative_to(root)
    except ValueError:
        display_path = path
    return {"path": str(display_path), "sha256": digest or sha256(path)}


def extension_path(root, explicit):
    if explicit is not None:
        return explicit.resolve(strict=True)
    directories = [
        root / "planning_ws/install_isolated/lib",
        root / "planning_ws/devel_isolated/autoware_lanelet2_extension/lib",
        root / "planning_ws/install/lib",
        root / "planning_ws/devel/lib",
    ]
    directories.extend(
        Path(prefix) / "lib" for prefix in os.environ.get("CMAKE_PREFIX_PATH", "").split(os.pathsep) if prefix
    )
    directories.extend(Path(path) for path in os.environ.get("LD_LIBRARY_PATH", "").split(os.pathsep) if path)
    for directory in directories:
        candidate = directory / EXTENSION_LIBRARY
        if candidate.is_file():
            return candidate.resolve()
    raise ValueError(
        f"{EXTENSION_LIBRARY} was not found. Source the Autoware planning install overlay "
        "or pass --extension-library with the matching Lanelet2 extension."
    )


def load_map(root, manifest, extension):
    try:
        import lanelet2
    except ImportError as error:
        raise RuntimeError("source the matching ROS Lanelet2 Python environment before running the inventory") from error
    import yaml

    map_path = root / manifest["map_file"]
    projector_path = root / manifest["projector_file"]
    digest = sha256(map_path)
    if digest != manifest["map_sha256"]:
        raise ValueError(f"map SHA-256 {digest} differs from manifest {manifest['map_sha256']}")
    projector_config = yaml.safe_load(projector_path.read_text(encoding="utf-8"))
    if projector_config["projector_type"] != "LocalCartesianUTM":
        raise ValueError("the K-City inventory requires the LocalCartesianUTM projector")
    origin = projector_config["map_origin"]
    projector = lanelet2.projection.UtmProjector(
        lanelet2.io.Origin(origin["latitude"], origin["longitude"], origin.get("altitude", 0.0))
    )
    # Register the custom roundabout and crosswalk regulatory elements before parsing.
    try:
        ctypes.CDLL(str(extension), mode=ctypes.RTLD_GLOBAL)
    except OSError as error:
        raise RuntimeError(f"source the matching ROS and Autoware overlays to load {extension}\n{error}") from error
    lanelet_map, warnings = lanelet2.io.loadRobust(str(map_path), projector)
    if warnings:
        raise ValueError("Lanelet2 map parser reported errors\n" + "\n".join(warnings))
    return lanelet_map, file_identity(root, map_path, digest), file_identity(root, projector_path)


def road_key(lanelet):
    suffix = "-" if lanelet.inverted() else "+"
    return f"{lanelet.id}{suffix}"


def subtype(lanelet):
    return lanelet.attributes["subtype"] if "subtype" in lanelet.attributes else "unspecified"


def map_inventory(lanelet_map):
    import lanelet2

    rules = lanelet2.traffic_rules
    vehicle = rules.create(rules.Locations.Germany, rules.Participants.Vehicle)
    pedestrian = rules.create(rules.Locations.Germany, rules.Participants.Pedestrian)
    graph = lanelet2.routing.RoutingGraph(lanelet_map, vehicle)
    directions = {}
    subtypes = Counter()
    non_road = defaultdict(list)
    pedestrian_crosswalks = []
    vehicle_ineligible_roads = []
    for lanelet in lanelet_map.laneletLayer:
        kind = subtype(lanelet)
        subtypes[kind] += 1
        if kind == "crosswalk" and (pedestrian.canPass(lanelet) or pedestrian.canPass(lanelet.invert())):
            pedestrian_crosswalks.append(lanelet.id)
        if kind != "road":
            non_road[kind].append(lanelet.id)
            continue
        passable = [oriented for oriented in (lanelet, lanelet.invert()) if vehicle.canPass(oriented)]
        if not passable:
            vehicle_ineligible_roads.append(lanelet.id)
        for oriented in passable:
            length = lanelet2.geometry.length2d(oriented)
            # The manifest's authored v101 speed_limit tags are numerical km/h values.
            speed = float(oriented.attributes["speed_limit"])
            if not all(math.isfinite(value) and value > 0.0 for value in (length, speed)):
                raise ValueError(f"invalid centerline length or speed limit on lanelet {oriented.id}")
            directions[road_key(oriented)] = (
                oriented,
                RoadDirection(oriented.id, "reverse" if oriented.inverted() else "forward", length, speed),
            )
    if not directions:
        raise ValueError("map contains no vehicle-passable road directions")

    transitions = {"follow": set(), "lane_change_left": set(), "lane_change_right": set()}
    for key, (oriented, _) in directions.items():
        for following in graph.following(oriented, False):
            target = road_key(following)
            if target in directions:
                transitions["follow"].add((key, target))
        for name, neighbor in (("lane_change_left", graph.left(oriented)), ("lane_change_right", graph.right(oriented))):
            if neighbor is not None and road_key(neighbor) in directions:
                transitions[name].add((key, road_key(neighbor)))

    return (
        {key: direction for key, (_, direction) in directions.items()},
        transitions,
        {
            "lanelet_count_by_subtype": dict(sorted(subtypes.items())),
            "non_road_lanelet_ids_by_subtype": {kind: sorted(ids) for kind, ids in sorted(non_road.items())},
            "pedestrian_crosswalk_ids": sorted(pedestrian_crosswalks),
            "vehicle_ineligible_road_lanelet_ids": sorted(vehicle_ineligible_roads),
            "area_count": len(lanelet_map.areaLayer),
            "regulatory_element_count": len(lanelet_map.regulatoryElementLayer),
        },
    )


def reachable(seeds, adjacency, visited):
    group = set(seeds) - visited
    queue = list(group)
    visited.update(group)
    while queue:
        neighbors = adjacency[queue.pop()] - visited
        visited.update(neighbors)
        group.update(neighbors)
        queue.extend(neighbors)
    return group


def components(nodes, adjacency):
    visited = set()
    groups = []
    for start in nodes:
        if start not in visited:
            groups.append(sorted(reachable((start,), adjacency, visited)))
    return sorted(groups, key=lambda group: (-len(group), group[0]))


def finish_order(nodes, adjacency):
    visited = set()
    finished = []
    for start in nodes:
        if start in visited:
            continue
        visited.add(start)
        stack = [(start, iter(adjacency[start]))]
        while stack:
            source, neighbors = stack[-1]
            target = next(neighbors, None)
            if target is None:
                finished.append(source)
                stack.pop()
            elif target not in visited:
                visited.add(target)
                stack.append((target, iter(adjacency[target])))
    return finished


def graph_summary(roads, transitions):
    nodes = sorted(roads)
    forward = {key: set() for key in nodes}
    reverse = {key: set() for key in nodes}
    for source, target in transitions:
        forward[source].add(target)
        reverse[target].add(source)
    weak = components(nodes, {key: forward[key] | reverse[key] for key in nodes})
    strong = components(reversed(finish_order(nodes, forward)), reverse)
    weak_index = {key: index for index, group in enumerate(weak) for key in group}
    strong_index = {key: index for index, group in enumerate(strong) for key in group}
    has_predecessor = set()
    has_successor = set()
    for source, target in transitions:
        first, second = strong_index[source], strong_index[target]
        if first != second:
            has_successor.add(first)
            has_predecessor.add(second)
    sources = Counter(weak_index[group[0]] for i, group in enumerate(strong) if i not in has_predecessor)
    sinks = Counter(weak_index[group[0]] for i, group in enumerate(strong) if i not in has_successor)

    def describe(groups):
        return [
            {
                "directed_road_count": len(group),
                "centerline_length_m": round(math.fsum(roads[key].centerline_length_m for key in group), 3),
                "road_keys": group,
            }
            for group in groups
        ]

    largest = strong[0]
    from_largest = reachable(largest, forward, set())
    to_largest = reachable(largest, reverse, set())
    return {
        "transition_count": len(transitions),
        "weak_component_count": len(weak),
        "weak_components": describe(weak),
        "strong_component_count": len(strong),
        "strong_components": describe(strong),
        "reachable_from_largest_strong_component_count": len(from_largest),
        "can_reach_largest_strong_component_count": len(to_largest),
        "unconnected_to_largest_strong_component_count": len(set(nodes) - from_largest - to_largest),
        "isolated_road_keys": [key for key in nodes if not forward[key] and not reverse[key]],
        "directed_route_chain_lower_bound": sum(max(sources[index], sinks[index]) for index in range(len(weak))),
    }


def coverage_scope(roads, transitions):
    follows = transitions["follow"]
    lane_changes = transitions["lane_change_left"] | transitions["lane_change_right"]
    return {
        "directed_road_count": len(roads),
        "centerline_length_m": round(math.fsum(road.centerline_length_m for road in roads.values()), 3),
        "map_speed_tiers": [
            {
                "target_kph": target,
                "eligible_directed_road_count": sum(road.map_speed_limit_kph >= target for road in roads.values()),
                "eligible_centerline_length_m": round(math.fsum(
                    road.centerline_length_m for road in roads.values() if road.map_speed_limit_kph >= target
                ), 3),
            }
            for target in SPEED_TIERS_KPH
        ],
        "transition_count_by_type": {kind: len(edges) for kind, edges in transitions.items()},
        "follow_graph": graph_summary(roads, follows),
        "follow_and_lane_change_graph": graph_summary(roads, follows | lane_changes),
    }


def build_inventory(args):
    import yaml

    root = args.repo_root.resolve()
    manifest_path = root / args.map_manifest
    policy_path = root / args.mission_policy
    manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
    policy = yaml.safe_load(policy_path.read_text(encoding="utf-8"))
    exclude_ids = set(policy["route_section_excluded_lanelet_ids"])
    extension = extension_path(root, args.extension_library)
    lanelet_map, map_identity, projector_identity = load_map(root, manifest, extension)
    roads, transitions, counts = map_inventory(lanelet_map)
    mission_roads = {key: road for key, road in roads.items() if road.lanelet_id not in exclude_ids}
    if not mission_roads:
        raise ValueError("mission policy excludes every vehicle-passable road direction")
    mission_transitions = {
        kind: {(source, target) for source, target in edges if source in mission_roads and target in mission_roads}
        for kind, edges in transitions.items()
    }
    limits = Counter(road.map_speed_limit_kph for road in roads.values())
    return {
        "schema_version": 1,
        "map_version": manifest["map_version"],
        "inputs": {
            "map": map_identity,
            "map_manifest": file_identity(root, manifest_path),
            "projector": projector_identity,
            "mission_policy": file_identity(root, policy_path),
            "autoware_lanelet2_extension": file_identity(root, extension),
            "traffic_rules": {"location": "Germany", "participant": "Vehicle"},
        },
        "definitions": {
            "road_key": "OSM relation ID followed by + for native direction or - for inverted direction.",
            "speed_tier": "Authored map limit eligibility. Geometry, stopping distance and achieved speed are trial checks.",
            "mission_graph": "Physical graph filtered by route-section exclusion IDs. Full-stack route checks are separate.",
            "route_chain_lower_bound": "Sum of max(source SCCs, sink SCCs) over weak components.",
        },
        "map_primitives": counts,
        "known_geometry_issues": manifest.get("known_inherited_geometry_issues", []),
        "road_directions": [
            {
                "key": key,
                "lanelet_id": road.lanelet_id,
                "direction": road.direction,
                "centerline_length_m": round(road.centerline_length_m, 3),
                "map_speed_limit_kph": road.map_speed_limit_kph,
            }
            for key, road in sorted(roads.items())
        ],
        "map_speed_limits": [{"limit_kph": limit, "directed_road_count": limits[limit]} for limit in sorted(limits)],
        "permitted_transitions": {kind: sorted(edges) for kind, edges in transitions.items()},
        "physical_coverage": coverage_scope(roads, transitions),
        "mission_policy_coverage": {
            "excluded_lanelet_ids": sorted(exclude_ids),
            "excluded_road_keys": sorted(roads.keys() - mission_roads.keys()),
            "route_section_primitive_overrides": policy.get("route_section_primitive_overrides", {}),
            **coverage_scope(mission_roads, mission_transitions),
        },
    }


def summary(report):
    lines = [f"K-City v{report['map_version']} SHA-256 {report['inputs']['map']['sha256']}"]
    for label, key in (("Physical", "physical_coverage"), ("Mission policy", "mission_policy_coverage")):
        scope = report[key]
        graph = scope["follow_and_lane_change_graph"]
        tiers = ", ".join(
            f"{tier['target_kph']} km/h {tier['eligible_directed_road_count']}"
            for tier in scope["map_speed_tiers"]
        )
        lines.append(
            f"{label} | {scope['directed_road_count']} directions, {scope['centerline_length_m'] / 1000:.2f} km, "
            f"{graph['weak_component_count']} components, {len(graph['isolated_road_keys'])} isolated, "
            f"at least {graph['directed_route_chain_lower_bound']} route chains"
        )
        lines.append(f"  Map-speed eligibility | {tiers}")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog="Use the Lanelet2 Python bindings and Autoware extension from the matching planning overlay.",
    )
    parser.add_argument("--repo-root", type=Path, default=Path.cwd(), help="repository root, default current directory")
    parser.add_argument("--map-manifest", type=Path, default=MAP_MANIFEST, help="map identity and projector YAML")
    parser.add_argument("--mission-policy", type=Path, default=MISSION_POLICY, help="v101 Mission Planner YAML")
    parser.add_argument("--extension-library", type=Path, help="installed Autoware Lanelet2 extension shared library")
    parser.add_argument("--output", type=Path, help="new JSON file, or stdout when omitted")
    parser.add_argument("--summary", action="store_true", help="also print counts to stderr")
    args = parser.parse_args()
    try:
        report = build_inventory(args)
        encoded = json.dumps(report, indent=2, allow_nan=False) + "\n"
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open("x", encoding="utf-8") as stream:
                stream.write(encoded)
        else:
            sys.stdout.write(encoded)
        if args.summary or args.output:
            print(summary(report), file=sys.stderr)
    except (OSError, ValueError, ImportError, KeyError, RuntimeError) as error:
        parser.exit(1, f"inventory_kcity_coverage: {error}\n")


if __name__ == "__main__":
    main()
