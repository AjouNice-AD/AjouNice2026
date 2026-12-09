#!/usr/bin/env python3
"""Fit static CG from verified tire contact planes and four measured normal loads.

Input is JSON with a fixed vehicle, vehicle_config_sha256, body_frame, and
axles_body_x_m [rear, front]. Each record in observations is one independently
settled stop. Its site_position_m is fixed across repeats at a map/site.
Use the acquisition ledger fields map, site_id, site_position_m, terrain,
split, run_id, body_rpy_rad, wheel_load_n, and qualified_duration_s. In addition,
provide wheel_contact_body_m (FL, FR, RL, RR keys in lowercase), and
contact_plane_normal (a unit normal in world ENU), contact_plane_source,
load_source, stationary_verified, and contact_plane_verified.

The shared body frame uses forward x, left y, up z. RPY describes
world-from-body (Rz(yaw) Ry(pitch) Rx(roll)). Each wheel contact point is in
that body frame. Measure the road plane independently of body attitude.
wheel_load_n must be wheel contact normal load, synchronized with the pose
and contact geometry. Heights reported above level road use measured
contact planes at the level fit sites.
"""

from __future__ import annotations

import argparse
from collections import defaultdict
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import re

import numpy as np


WHEELS = ("fl", "fr", "rl", "rr")
GRAVITY_MPS2 = 9.80665
MAX_PLANE_RESIDUAL_M = 0.01
MAX_CONDITION_NUMBER = 100.0
LEVEL_MAX_ANGLE_RAD = math.radians(0.5)


@dataclass(frozen=True)
class Stop:
    run_id: str
    site: tuple[str, str]
    terrain: str
    split: str
    site_position: np.ndarray
    points: np.ndarray
    loads: np.ndarray
    normal: np.ndarray
    down: np.ndarray
    center_of_pressure: np.ndarray
    projection: np.ndarray
    mass_kg: float
    normal_alignment: float


def text(data, key):
    value = data.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{key} must be a nonempty string")
    return value


def finite_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def vector(value, count, name):
    if not isinstance(value, list) or len(value) != count:
        raise ValueError(f"{name} must contain {count} coordinates")
    return np.array([finite_number(v, name) for v in value])


def wheel_values(data, key, vector_length=None):
    values = data.get(key)
    if not isinstance(values, dict) or set(values) != set(WHEELS):
        raise ValueError(f"{key} must contain exactly fl, fr, rl, and rr")
    if vector_length is None:
        return np.array([finite_number(values[w], f"{key}.{w}") for w in WHEELS])
    return np.stack([vector(values[w], vector_length, f"{key}.{w}") for w in WHEELS])


def body_to_world(rpy):
    sr, sp, sy = np.sin(rpy)
    cr, cp, cy = np.cos(rpy)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def read_stop(record):
    if not isinstance(record, dict):
        raise ValueError("each observation must be a JSON object")
    run_id = text(record, "run_id")
    site = (text(record, "map"), text(record, "site_id"))
    terrain = text(record, "terrain")
    split = text(record, "split")
    if terrain not in ("level", "grade", "bank") or split not in ("fit", "holdout"):
        raise ValueError(f"{run_id}: invalid terrain or split")
    if record.get("outcome", "accepted") != "accepted":
        raise ValueError(f"{run_id}: observation is not accepted")
    if record.get("stationary_verified") is not True or record.get("contact_plane_verified") is not True:
        raise ValueError(f"{run_id}: verify the stationary state and independent contact plane first")
    text(record, "contact_plane_source")
    text(record, "load_source")
    if finite_number(record.get("qualified_duration_s"), "qualified_duration_s") <= 0:
        raise ValueError(f"{run_id}: no qualified stationary interval")
    loads = wheel_values(record, "wheel_load_n")
    if np.any(loads <= 0):
        raise ValueError(f"{run_id}: all four wheel loads must be positive")
    points = wheel_values(record, "wheel_contact_body_m", 3)
    normal_world = vector(record.get("contact_plane_normal"), 3, "contact_plane_normal")
    norm = float(np.linalg.norm(normal_world))
    if normal_world[2] <= 0.5 or abs(norm - 1.0) > 1e-3:
        raise ValueError(f"{run_id}: expected an upward unit normal in world ENU")
    normal_world /= norm
    if terrain == "level" and normal_world[2] < math.cos(LEVEL_MAX_ANGLE_RAD):
        raise ValueError(f"{run_id}: measured road normal disagrees with level terrain")
    rotation = body_to_world(vector(record.get("body_rpy_rad"), 3, "body_rpy_rad"))
    normal = rotation.T @ normal_world
    down = -rotation[2]
    distances = (points - points.mean(axis=0)) @ normal
    if np.max(np.abs(distances)) > MAX_PLANE_RESIDUAL_M:
        raise ValueError(f"{run_id}: wheel contact points disagree with the measured plane")
    if np.linalg.svd(points - points.mean(axis=0), compute_uv=False)[1] < 0.1:
        raise ValueError(f"{run_id}: wheel contact points do not span a contact plane")
    normal_alignment = float(-normal @ down)
    projection = np.eye(3) - np.outer(down, down)
    center = np.average(points, axis=0, weights=loads)
    return Stop(
        run_id, site, terrain, split, vector(record.get("site_position_m"), 3, "site_position_m"),
        points, loads, normal, down, center, projection,
        float(loads.sum() / (GRAVITY_MPS2 * normal_alignment)), normal_alignment,
    )


def group_stops(observations):
    if not isinstance(observations, list) or not observations:
        raise ValueError("observations must be a nonempty list")
    grouped = defaultdict(list)
    ids = set()
    for record in observations:
        stop = read_stop(record)
        if stop.run_id in ids:
            raise ValueError(f"duplicate run_id {stop.run_id}")
        ids.add(stop.run_id)
        grouped[stop.site].append(stop)
    positions = set()
    for site, stops in grouped.items():
        first = stops[0]
        if any(s.split != first.split or s.terrain != first.terrain
               or not np.array_equal(s.site_position, first.site_position) for s in stops):
            raise ValueError(f"{site}: site anchor, terrain and split must agree across stops")
        position_key = (site[0], *first.site_position)
        if position_key in positions:
            raise ValueError(f"{site}: the same map site anchor appears under different site IDs")
        positions.add(position_key)
    return grouped


def site_equation(stops):
    # Normalize by stop count so extra repeats never increase the site's weight.
    weight = 1.0 / math.sqrt(len(stops))
    matrix = weight * np.vstack([stop.projection for stop in stops])
    rhs = weight * np.concatenate([stop.projection @ stop.center_of_pressure for stop in stops])
    return matrix, rhs


def solve(equations, indices):
    design = np.vstack([equations[i][0] for i in indices])
    target = np.concatenate([equations[i][1] for i in indices])
    cg, _, rank, singular = np.linalg.lstsq(design, target, rcond=None)
    condition = float(singular[0] / singular[-1]) if singular[-1] > 0 else math.inf
    if rank != 3 or condition > MAX_CONDITION_NUMBER:
        raise ValueError("CG height is not identifiable from the sampled orientations; add independent slopes")
    return cg, condition


def estimates(cg, groups, axles):
    level_heights = [
        float(np.mean([s.normal @ (cg - s.points.mean(axis=0)) for s in group]))
        for group in groups if group[0].terrain == "level"
    ]
    if not level_heights:
        raise ValueError("at least one verified level site is needed for CG height above the road")
    return np.array([
        np.mean([np.mean([s.mass_kg for s in g]) for g in groups]),
        *cg, axles[1] - cg[0], cg[0] - axles[0], np.mean(level_heights),
    ])


def predict(cg, mass_kg, stop):
    plane = stop.points.mean(axis=0)
    distance_along_gravity = -float(stop.normal @ (cg - plane)) / float(stop.normal @ stop.down)
    center = cg + distance_along_gravity * stop.down
    total_load = mass_kg * GRAVITY_MPS2 * stop.normal_alignment
    front_x = stop.points[:2, 0]
    rear_x = stop.points[2:, 0]
    front_residual = None
    # Front axle total is identifiable from this first moment when front and
    # rear x levers coincide left-to-right. Individual wheel loads are not.
    if np.ptp(front_x) <= 0.005 and np.ptp(rear_x) <= 0.005 and front_x.mean() > rear_x.mean():
        share = (center[0] - rear_x.mean()) / (front_x.mean() - rear_x.mean())
        front_residual = float(total_load * share - stop.loads[:2].sum())
    return {
        "run_id": stop.run_id, "map": stop.site[0], "site_id": stop.site[1],
        "terrain": stop.terrain, "cop_error_m": float(np.linalg.norm(center - stop.center_of_pressure)),
        "normal_load_error_n": float(total_load - stop.loads.sum()),
        "front_axle_load_error_n": front_residual,
    }


def rmse_by_site(rows, key):
    squares = defaultdict(list)
    for row in rows:
        if row[key] is not None:
            squares[(row["map"], row["site_id"])].append(row[key] ** 2)
    return float(math.sqrt(np.mean([np.mean(values) for values in squares.values()]))) if squares else None


def fit(document, *, pilot=False, bootstrap_samples=1000, seed=0):
    if not isinstance(document, dict) or type(document.get("schema_version")) is not int or document["schema_version"] != 1:
        raise ValueError("expected a schema_version 1 input object")
    vehicle = text(document, "vehicle")
    config = text(document, "vehicle_config_sha256")
    frame = text(document, "body_frame")
    if re.fullmatch(r"[a-f0-9]{64}", config) is None:
        raise ValueError("vehicle_config_sha256 must identify the single measured vehicle configuration")
    axles = vector(document.get("axles_body_x_m"), 2, "axles_body_x_m")
    if axles[1] <= axles[0]:
        raise ValueError("front axle must be ahead of rear axle in the body frame")
    grouped = group_stops(document.get("observations"))
    fit_sites = [stops for stops in grouped.values() if stops[0].split == "fit"]
    holdout = [stops for stops in grouped.values() if stops[0].split == "holdout"]
    if not pilot and (len(fit_sites) < 20 or len(holdout) < 6 or
                      any(len(group) < 3 for group in grouped.values())):
        raise ValueError("campaign fit requires 20 fit sites, 6 held-out sites, and at least 3 stops per site")
    if len(fit_sites) < 3:
        raise ValueError("at least 3 independent fit sites are required")
    terrain_counts = {terrain: sum(group[0].terrain == terrain for group in fit_sites)
                      for terrain in ("level", "grade", "bank")}
    if not pilot and (min(terrain_counts.values()) < 3 or
                      set(group[0].terrain for group in holdout) != set(terrain_counts)):
        raise ValueError("campaign fit needs independent level, grade, and bank sites in both splits")
    equations = [site_equation(group) for group in fit_sites]
    cg, condition = solve(equations, list(range(len(fit_sites))))
    values = estimates(cg, fit_sites, axles)
    if np.any(values[4:] <= 0):
        raise ValueError("fitted CG is outside the supported longitudinal axle or height geometry")
    rng = np.random.default_rng(seed)
    samples = []
    for _ in range(bootstrap_samples):
        draw = rng.integers(0, len(fit_sites), len(fit_sites))
        try:
            draw_cg, _ = solve(equations, draw)
            samples.append(estimates(draw_cg, [fit_sites[i] for i in draw], axles))
        except ValueError:
            continue
    limits = np.quantile(samples, [0.025, 0.975], axis=0).T if samples else None
    keys = ("mass_kg", "cg_body_x_m", "cg_body_y_m", "cg_body_z_m",
            "cg_to_front_axle_m", "cg_to_rear_axle_m", "cg_height_above_level_road_m")
    heldout_rows = [predict(cg, values[0], stop) for group in holdout for stop in group]
    reliable_intervals = len(samples) >= 0.8 * bootstrap_samples
    half_widths = (np.diff(limits, axis=1).ravel() * 0.5 if reliable_intervals else None)
    return {
        "schema_version": 1, "vehicle": vehicle, "vehicle_config_sha256": config,
        "body_frame": frame, "mode": "pilot" if pilot else "campaign",
        "axles_body_x_m": axles.tolist(), "fit_sites": len(fit_sites),
        "fit_stops": sum(map(len, fit_sites)), "fit_sites_by_terrain": terrain_counts,
        "holdout_sites": len(holdout), "design_condition_number": condition,
        "estimate": dict(zip(keys, values.tolist())),
        "site_bootstrap": {"seed": seed, "samples_requested": bootstrap_samples,
                           "samples_valid": len(samples),
                           "ci_95": dict(zip(keys, limits.tolist())) if reliable_intervals else None},
        "meets_distance_precision_targets": bool(
            not pilot and half_widths is not None and max(half_widths[4:6]) <= 0.02
            and half_widths[6] <= 0.05
        ),
        "holdout": {
            "cop_rmse_m": rmse_by_site(heldout_rows, "cop_error_m"),
            "normal_load_rmse_n": rmse_by_site(heldout_rows, "normal_load_error_n"),
            "front_axle_load_rmse_n": rmse_by_site(heldout_rows, "front_axle_load_error_n"),
            "runs": heldout_rows,
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--pilot", action="store_true", help="allow small provisional data sets")
    parser.add_argument("--bootstrap-samples", type=int, default=1000)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    if args.bootstrap_samples < 100 or args.seed < 0:
        parser.error("bootstrap requires at least 100 draws and a nonnegative seed")
    try:
        raw = args.input.read_bytes()
        result = fit(json.loads(raw), pilot=args.pilot, bootstrap_samples=args.bootstrap_samples, seed=args.seed)
        result["input_sha256"] = hashlib.sha256(raw).hexdigest()
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as stream:
            json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write("\n")
    except (OSError, ValueError, np.linalg.LinAlgError) as exc:
        parser.exit(1, f"CG fit failed: {exc}\n")
    print(json.dumps({key: result[key] for key in ("mode", "fit_sites", "holdout_sites", "estimate")},
                     ensure_ascii=False))


if __name__ == "__main__":
    main()
