#!/usr/bin/env python3
"""Evaluate a rear-axle-referenced rectangular footprint against a frozen map corridor."""

import argparse
import csv
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from pyproj import Transformer
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from shapely.prepared import prep
import yaml


DIRECTION_COS_MIN = 0.5
TRANSITION_DISTANCE_M = 0.35
LANE_SWITCH_COST = 2.0
EDGE_STEP_M = 0.10
GEOMETRY_EPSILON_M = 1e-7
EDGES = ("front", "right", "rear", "left")
VEHICLE_SUBTYPES = {"road", "highway", "play_street", "bus_lane", "emergency_lane"}


@dataclass
class Lane:
    polygon: Polygon
    centerline: LineString
    two_way: bool
    bounds: tuple

    def score(self, point, direction):
        x, y = point.x, point.y
        xmin, ymin, xmax, ymax = self.bounds
        if not (xmin <= x <= xmax and ymin <= y <= ymax and self.polygon.covers(point)):
            return None
        s = self.centerline.project(point)
        a = self.centerline.interpolate(max(0.0, s - 0.75))
        b = self.centerline.interpolate(min(self.centerline.length, s + 0.75))
        dx, dy = b.x - a.x, b.y - a.y
        length = math.hypot(dx, dy)
        if length <= GEOMETRY_EPSILON_M:
            return None
        alignment = (dx * direction[0] + dy * direction[1]) / length
        if self.two_way:
            alignment = abs(alignment)
        if alignment < DIRECTION_COS_MIN:
            return None
        return self.centerline.distance(point) + 0.3 * (1.0 - alignment)


def read_rows(path, columns):
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        missing = set(columns).difference(reader.fieldnames or [])
        if missing:
            raise ValueError(f"{path} is missing CSV fields {sorted(missing)}")
        rows = []
        for row in reader:
            values = {key: float(row[key]) for key in columns}
            if not all(map(math.isfinite, values.values())):
                raise ValueError(f"{path}:{reader.line_num}: non-finite value")
            if "scored_corner" in row:
                flag = row["scored_corner"].strip().lower()
                if flag not in {"true", "false", "1", "0"}:
                    raise ValueError(f"{path}:{reader.line_num}: invalid scored_corner flag")
                values["scored_corner"] = flag in {"true", "1"}
            rows.append(values)
    if not rows:
        raise ValueError(f"{path}: no data rows")
    return rows


def projection(projector_path):
    doc = yaml.safe_load(projector_path.read_text(encoding="utf-8"))
    if doc["projector_type"] != "LocalCartesianUTM" or doc["vertical_datum"] != "WGS84":
        raise ValueError("this tool requires a WGS84 LocalCartesianUTM map projector")
    origin = doc["map_origin"]
    lon, lat = float(origin["longitude"]), float(origin["latitude"])
    if not (-180 <= lon < 180 and -80 <= lat <= 84):
        raise ValueError("invalid UTM origin")
    zone = 1 + int((lon + 180) // 6)
    epsg = (32600 if lat >= 0 else 32700) + zone
    transformer = Transformer.from_crs(4326, epsg, always_xy=True)
    x0, y0 = transformer.transform(lon, lat)
    return transformer, (x0, y0), epsg


def align_way(way, left):
    forward = math.dist(way[0], left[0]) + math.dist(way[-1], left[-1])
    reverse = math.dist(way[-1], left[0]) + math.dist(way[0], left[-1])
    return way if forward <= reverse else way[::-1]


def make_lane(left, right, center, two_way):
    right = align_way(right, left)
    polygon = Polygon(left + right[::-1])
    if not polygon.is_valid or polygon.area <= GEOMETRY_EPSILON_M:
        return None
    if center is None:
        l, r = LineString(left), LineString(right)
        sections = max(2, math.ceil(max(l.length, r.length)))
        samples = [
            (l.interpolate(i / sections, normalized=True), r.interpolate(i / sections, normalized=True))
            for i in range(sections + 1)
        ]
        center = [((a.x + b.x) / 2, (a.y + b.y) / 2) for a, b in samples]
    else:
        center = align_way(center, left)
    centerline = LineString(center)
    if centerline.length <= GEOMETRY_EPSILON_M:
        return None
    return Lane(polygon, centerline, two_way, polygon.bounds)


def load_lanes(map_path, projector_path):
    transformer, (x0, y0), epsg = projection(projector_path)
    # Project in a single transform and keep way order. Local x/y tags are
    # editor metadata, not the published LocalCartesianUTM map coordinates.
    root = ET.parse(map_path).getroot()
    nodes = root.findall("node")
    xs, ys = transformer.transform(
        [float(node.get("lon")) for node in nodes], [float(node.get("lat")) for node in nodes],
    )
    positions = {node.get("id"): (x - x0, y - y0) for node, x, y in zip(nodes, xs, ys)}
    ways = {
        way.get("id"): [positions[node.get("ref")] for node in way.findall("nd")]
        for way in root.findall("way")
    }
    lanes, invalid = {}, []
    for relation in root.findall("relation"):
        tags = {tag.get("k"): tag.get("v") for tag in relation.findall("tag")}
        if tags.get("type") != "lanelet" or tags.get("participant:vehicle") == "no":
            continue
        if tags.get("subtype") not in VEHICLE_SUBTYPES and tags.get("participant:vehicle") != "yes":
            continue
        lane_id = int(relation.get("id"))
        members = {
            member.get("role"): ways.get(member.get("ref"))
            for member in relation.findall("member") if member.get("type") == "way"
        }
        left, right, center = (members.get(key) for key in ("left", "right", "centerline"))
        lane = (
            make_lane(left, right, center if center and len(center) >= 2 else None, tags.get("one_way") == "no")
            if left and right and len(left) >= 2 and len(right) >= 2 else None
        )
        if lane is None:
            invalid.append(lane_id)
        else:
            lanes[lane_id] = lane
    if not lanes:
        raise ValueError("no valid vehicle lanelets in the map")
    return lanes, sorted(invalid), epsg


def reference_direction(rows, i):
    first, last = rows[max(0, i - 2)], rows[min(len(rows) - 1, i + 2)]
    dx, dy = last["x"] - first["x"], last["y"] - first["y"]
    length = math.hypot(dx, dy)
    if length <= GEOMETRY_EPSILON_M:
        return math.cos(rows[i]["yaw_rad"]), math.sin(rows[i]["yaw_rad"])
    return dx / length, dy / length


def membership(rows, lanes):
    result = []
    for i, row in enumerate(rows):
        direction = reference_direction(rows, i)
        point = Point(row["x"], row["y"])
        scores = {}
        for lane_id, lane in lanes.items():
            score = lane.score(point, direction)
            if score is not None:
                scores[lane_id] = score
        result.append(scores)
    return result


def infer_route(options, lanes):
    selected = [None] * len(options)
    disconnected = 0
    transition_cache = {}

    def is_connected(a, b):
        pair = tuple(sorted((a, b)))
        if pair not in transition_cache:
            transition_cache[pair] = lanes[a].polygon.distance(lanes[b].polygon) <= TRANSITION_DISTANCE_M
        return transition_cache[pair]

    # Viterbi on contiguous reference runs. Favor lane continuity in overlapping junctions.
    start = 0
    while start < len(options):
        if not options[start]:
            start += 1
            continue
        costs = options[start].copy()
        predecessors = []
        end = start + 1
        while end < len(options) and options[end]:
            new_costs, parents = {}, {}
            for lane_id, local_cost in options[end].items():
                feasible = [
                    (cost + (LANE_SWITCH_COST if prev != lane_id else 0.0), prev)
                    for prev, cost in costs.items() if prev == lane_id or is_connected(prev, lane_id)
                ]
                if feasible:
                    best_cost, parent = min(feasible)
                    parents[lane_id] = parent
                    new_costs[lane_id] = best_cost + local_cost
            if not new_costs:
                disconnected += 1
                break
            costs = new_costs
            predecessors.append(parents)
            end += 1
        selected[end - 1] = min((cost, lane_id) for lane_id, cost in costs.items())[1]
        for i in range(end - 1, start, -1):
            selected[i - 1] = predecessors[i - start - 1][selected[i]]
        start = end
    return selected, disconnected


def route_segments(route, rows):
    segments = []
    for i, lane_id in enumerate(route):
        if i == 0 or lane_id != route[i - 1]:
            segments.append({"lanelet_id": lane_id, "start_station_m": rows[i]["station_m"]})
        segments[-1]["end_station_m"] = rows[i]["station_m"]
    return segments


def footprint_spec(vehicle_path):
    vehicle = yaml.safe_load(vehicle_path.read_text(encoding="utf-8"))["vehicle"]
    fields = ("wheelbase_m", "front_overhang_m", "rear_overhang_m", "width_m", "length_m")
    dims = {key: float(vehicle[key]) for key in fields}
    if not all(math.isfinite(value) and value > 0.0 for value in dims.values()):
        raise ValueError("vehicle dimensions must be finite and positive")
    front = dims["wheelbase_m"] + dims["front_overhang_m"]
    rear = dims["rear_overhang_m"]
    if abs(front + rear - dims["length_m"]) > 0.02:
        raise ValueError("vehicle length does not match wheelbase plus front and rear overhangs")
    return {"reference_point": "rear_axle_center", "forward_extent_m": front,
            "rear_extent_m": rear, **dims}


def footprint_vertices(x, y, yaw, spec):
    front, rear, half = spec["forward_extent_m"], spec["rear_extent_m"], spec["width_m"] / 2
    local = [(front, half), (front, -half), (-rear, -half), (-rear, half)]
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in local]


def point_clearance(point, corridor, boundary, prepared):
    return point.distance(boundary) if prepared.covers(point) else -point.distance(corridor)


def edge_clearance(a, b, corridor, boundary, prepared):
    line = LineString((a, b))
    if prepared.covers(line):
        return float(line.distance(boundary))
    steps = max(1, math.ceil(line.length / EDGE_STEP_M))
    return min(
        point_clearance(line.interpolate(i / steps, normalized=True), corridor, boundary, prepared)
        for i in range(steps + 1)
    )


def evaluate(rows, keys, spec, corridor):
    prepared = prep(corridor)
    epsilon_corridor = prep(corridor.buffer(GEOMETRY_EPSILON_M))
    boundary = corridor.boundary
    count = inside = center_inside = corner_count = corner_inside = 0
    worst_area = 0.0
    worst_sample = None
    edge_worst = {}
    for row in rows:
        x, y, yaw = (row[key] for key in keys)
        vertices = footprint_vertices(x, y, yaw, spec)
        polygon = Polygon(vertices)
        covered = epsilon_corridor.covers(polygon)
        center_inside += prepared.covers(Point(x, y))
        inside += covered
        count += 1
        if row.get("scored_corner"):
            corner_count += 1
            corner_inside += covered
        ref_station = row.get("station_m", row.get("matched_gt_station_m"))
        location = {"sample_index": count - 1, "reference_station_m": ref_station,
                    "elapsed_s": row.get("elapsed_s"), "rear_x_m": x, "rear_y_m": y,
                    "yaw_rad": yaw}
        if not covered:
            area = polygon.difference(corridor).area
            if area > worst_area:
                worst_area = area
                worst_sample = {**location, "outside_area_m2": area}
        for edge, a, b in zip(EDGES, vertices, vertices[1:] + vertices[:1]):
            clearance = edge_clearance(a, b, corridor, boundary, prepared)
            if edge not in edge_worst or clearance < edge_worst[edge]["signed_clearance_m"]:
                edge_worst[edge] = {**location, "signed_clearance_m": clearance,
                                    "edge_start_xy_m": a, "edge_end_xy_m": b}
    return {
        "samples": count,
        "rear_center_inside_samples": center_inside,
        "footprint_inside_samples": inside,
        "footprint_outside_samples": count - inside,
        "footprint_coverage_ratio": inside / count,
        "corner_samples": corner_count,
        "corner_outside_samples": corner_count - corner_inside,
        "worst_outside_area_sample": worst_sample,
        "worst_edge_clearance": edge_worst,
    }


def fingerprint(path):
    return {"path": str(path.resolve()), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def analyze(args):
    reference = read_rows(args.reference, ("station_m", "x", "y", "yaw_rad"))
    if len(reference) < 2 or any(a["station_m"] >= b["station_m"] for a, b in zip(reference, reference[1:])):
        raise ValueError("reference needs strictly increasing stations")
    spec = footprint_spec(args.vehicle)
    lanes, invalid, epsg = load_lanes(args.map, args.projector)
    if args.lanelet_id:
        selected_ids = sorted(set(args.lanelet_id))
        absent = set(selected_ids).difference(lanes)
        if absent:
            raise ValueError(f"no valid drivable polygons for explicit lanelets {sorted(absent)}")
        lanes = {lane_id: lanes[lane_id] for lane_id in selected_ids}
    options = membership(reference, lanes)
    route, disconnected = infer_route(options, lanes)
    if not args.lanelet_id:
        selected_ids = sorted(set(route).difference({None}))
    if not selected_ids:
        raise ValueError("no directed drivable lanelet contains the frozen reference")
    corridor = unary_union([lanes[lane_id].polygon for lane_id in selected_ids])
    if corridor.is_empty or not corridor.is_valid:
        raise ValueError("invalid lanelet corridor union")
    missing = [row["station_m"] for row, lane_id in zip(reference, route) if lane_id is None]
    # Midpoint support assigns each sampled membership a length without pretending that
    # validating discrete samples proves continuous containment between samples.
    stations = [row["station_m"] for row in reference]
    boundaries = stations[:1] + [(a + b) / 2 for a, b in zip(stations, stations[1:])] + stations[-1:]
    support_m = sum(b - a for a, b, lane_id in zip(boundaries, boundaries[1:], route) if lane_id is not None)
    result = {
        "scope": "2D map corridor coverage at supplied pose samples",
        "corridor_selection": "explicit_lanelet_union" if args.lanelet_id else "inferred_directed_reference_lanelets",
        "provenance": {key: fingerprint(getattr(args, key)) for key in ("map", "projector", "vehicle", "reference")},
        "projection_epsg": epsg,
        "footprint": spec,
        "minimum_direction_cosine": DIRECTION_COS_MIN,
        "geometry_epsilon_m": GEOMETRY_EPSILON_M,
        "outside_edge_sampling_step_m": EDGE_STEP_M,
        "map_invalid_drivable_lanelet_ids": invalid,
        "corridor_lanelet_ids": selected_ids,
        "corridor_area_m2": corridor.area,
        "corridor_components": len(corridor.geoms) if corridor.geom_type == "MultiPolygon" else 1,
        "reference_matches_by_station": route_segments(route, reference),
        "reference_direction_aligned_samples": len(reference) - len(missing),
        "reference_ambiguous_samples": sum(len(scores) > 1 for scores in options),
        "reference_unmatched_station_m": missing,
        "reference_matched_station_support_ratio": support_m / (stations[-1] - stations[0]),
        "reference_disconnected_transition_count": disconnected,
        "reference_footprint": evaluate(reference, ("x", "y", "yaw_rad"), spec, corridor),
    }
    result["reference_complete"] = not missing and not disconnected and result["corridor_components"] == 1
    if args.tracking:
        tracking = read_rows(args.tracking, ("elapsed_s", "ego_x_m", "ego_y_m", "ego_yaw_rad", "matched_gt_station_m"))
        elapsed = [row["elapsed_s"] for row in tracking]
        if any(a > b for a, b in zip(elapsed, elapsed[1:])):
            raise ValueError("tracking elapsed time moves backwards")
        observed_station = [row["matched_gt_station_m"] for row in tracking]
        if min(observed_station) < stations[0] - 0.25 or max(observed_station) > stations[-1] + 0.25:
            raise ValueError("tracking match stations do not fit the frozen reference")
        result["provenance"]["tracking"] = fingerprint(args.tracking)
        result["tracking_footprint"] = evaluate(
            tracking, ("ego_x_m", "ego_y_m", "ego_yaw_rad"), spec, corridor,
        )
        result["tracking_max_sample_gap_s"] = max((b - a for a, b in zip(elapsed, elapsed[1:])), default=None)
        result["tracking_station_span_m"] = [min(observed_station), max(observed_station)]
        result["observed_tracking_in_corridor"] = (
            result["reference_complete"]
            and result["reference_footprint"]["footprint_outside_samples"] == 0
            and result["tracking_footprint"]["footprint_outside_samples"] == 0
        )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", type=Path, required=True, help="Frozen map-frame reference.csv")
    parser.add_argument("--tracking", type=Path, help="Optional MORAI A/B gt_tracking.csv")
    parser.add_argument("--map", type=Path, required=True, help="Lanelet2 OSM map")
    parser.add_argument("--projector", type=Path, required=True, help="LocalCartesianUTM projector YAML")
    parser.add_argument("--vehicle", type=Path, required=True, help="Rear-axle footprint geometry YAML")
    parser.add_argument("--lanelet-id", type=int, action="append", help="Approved corridor lanelet ID; repeat to form a union")
    parser.add_argument("--output", type=Path, help="Write JSON to a new file as well as stdout")
    args = parser.parse_args()
    try:
        result = analyze(args)
        payload = json.dumps(result, indent=2, allow_nan=False) + "\n"
        if args.output:
            with args.output.open("x", encoding="utf-8") as stream:
                stream.write(payload)
        print(payload, end="")
    except (OSError, KeyError, TypeError, ValueError, ET.ParseError) as exc:
        print(f"check_lane_footprint: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
