#!/usr/bin/env python3
"""Freeze a straight highway reference from measured native MORAI coordinates."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from morai_ab import REFERENCE_FIELDS, VALIDATOR_NETWORK_PROFILE, existing_yaml, read_json, sha256, write_json


MAP_NAME = "V_RHT_StraightHighway_1"
NATIVE_MAP_ID = 1009
SCOUT_ROOT = Path("artifacts/evaluation/mpc_kiapi_pilot_20261209")
ROAD_LENGTH_M = 1200.0
STOP_STATION_M = 1100.0
ACCEL_MPS2 = 1.5
DECEL_MPS2 = 3.5


def scout_route(scout, receipt):
    rows = [json.loads(line) for line in scout.read_text().splitlines() if line.strip()]
    if len(rows) != 10 or receipt["configuration"]["map_label"] != MAP_NAME:
        raise ValueError("expected the ten recorded native highway landmarks and matching receipt")
    if any(receipt[key]["map_id"] != NATIVE_MAP_ID or receipt[key]["gear"] != 1
           for key in ("initial", "terminal")):
        raise ValueError("native highway identification did not start and finish in Park")

    settled = np.array([[float(row["settled_pose"]["location"][axis]) for axis in "xyz"] for row in rows])
    yaws = np.array([float(row["settled_pose"]["rotation"]["z"]) for row in rows])
    station = settled[0, 1] - settled[:, 1]
    if (not np.isfinite(settled).all() or not np.isfinite(yaws).all()
            or not np.allclose(settled[:, 0], settled[0, 0], atol=0.01, rtol=0)
            or not np.allclose(yaws, -90.0, atol=0.05, rtol=0)
            or not np.allclose(station[:-1], np.arange(9) * 150.0, atol=0.03, rtol=0)
            or abs(station[-1]) > 0.03
            or math.dist(settled[0], receipt["initial"]["position_m"]) > 0.20
            or any(row["state"]["gearMode"] != "GEAR_MODE_P" or row["state"]["brake"] < 0.99
                   for row in rows)):
        raise ValueError("native highway landmarks do not match one continuous, parked southbound corridor")
    links = list(dict.fromkeys(row["state"]["currentLinkInfo"]["id"]["value"] for row in rows[:-1]))
    if links != ["LN000074", "LN000066", "LN000058"]:
        raise ValueError(f"unexpected highway scout links: {links}")
    return settled[:-1], station[:-1], [float(value) for value in rows[0]["target"]], links


def make_reference(landmarks, measured_station, target_kph):
    station = np.arange(STOP_STATION_M + 1.0)
    xyz = np.column_stack([np.interp(station, measured_station, axis) for axis in landmarks.T])
    yaw = np.full_like(station, -math.pi / 2)
    speed = np.minimum.reduce([
        np.full_like(station, target_kph / 3.6),
        np.sqrt(1.5 ** 2 + 2.0 * ACCEL_MPS2 * station),
        np.sqrt(2.0 * DECEL_MPS2 * (station[-1] - station)),
    ])
    ds = np.diff(station)
    acceleration = np.r_[np.diff(speed ** 2) / (2.0 * ds), 0.0]
    elapsed = np.r_[0.0, np.cumsum(2.0 * ds / (speed[:-1] + speed[1:]))]
    return np.column_stack((station, xyz, yaw, speed, acceleration, elapsed))


def freeze_scenario(repo, bundle, template_path, spawn, reference_path, target_kph, scenario_load):
    from trajectory_batch_runner.config_loader import BatchConfig
    from trajectory_batch_runner.manifest_loader import ManifestRow
    from trajectory_batch_runner.scenario_builder import ensure_scenario
    from trajectory_batch_runner.trajectory_input import TrajectoryStart

    template = read_json(template_path)
    ego = template["egoVehicle"]
    position = ego["initPosition"]["pos"]
    if (template["mapInfo"]["mapName"] != MAP_NAME or ego["DataID"] != 20200012
            or math.hypot(float(position["x"]) - spawn[0], float(position["y"]) - spawn[1]) > 0.5
            or any(template.get(key) for key in ("vehicleList", "pedestrianList", "objectList", "spawnPointList",
                                                  "pedspawnPointList", "aiPedstrianList", "frictionChangeMaterialList"))):
        raise ValueError("save an empty native highway scenario at the surveyed IONIQ 5 start first")
    template_copy = bundle / "native_scenario_template.json"
    template_copy.write_bytes(template_path.read_bytes())
    (bundle / "scenarios/EgoNetwork").mkdir(parents=True)
    tf = bundle / "native_tf.yaml"
    write_json(tf, {"map_to_morai_map": {"xyz": [0.0, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0]}})
    batch = repo / "base_ws/src/control/trajectory_batch_runner"
    config = existing_yaml(batch / "config/scenario/start_pos.yaml")
    config["paths"]["files"].update(
        scenario_template_json=str(template_copy.relative_to(repo)),
        scenario_network_template_json=VALIDATOR_NETWORK_PROFILE, morai_static_tf_yaml=str(tf.relative_to(repo)),
    )
    config["paths"]["directories"].update(scenario_directory=str((bundle / "scenarios").relative_to(repo)),
                                           scenario_network_directory=str((bundle / "scenarios/EgoNetwork").relative_to(repo)))
    config["morai"] = {"expected_map_name": MAP_NAME, "scenario_load_udp": scenario_load}
    config["scenario_generation"].update(initial_gear=1, vehicle_z_offset_m=0.0)
    name = f"mpc_ab_hwy{target_kph}_{sha256(reference_path)[:10]}.json"
    row = ManifestRow(1, "mpc_ab", "highway", reference_path.name, name, target_kph,
                      reference_path, bundle / "scenarios" / name, 2)
    batch_config = BatchConfig(bundle / "case.json", repo, batch, bundle / "manifest.csv", config)
    return ensure_scenario(batch_config, row, TrajectoryStart(*spawn, -math.pi / 2, "frozen", 1.5))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, default=Path.cwd())
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--target-speed-kph", type=int, choices=(110, 125, 140), default=140)
    parser.add_argument("--scenario-template", type=Path, help="MORAI-saved scenario from the native highway start")
    args = parser.parse_args()
    repo, bundle = args.repo_root.resolve(), args.output.resolve()
    scout = repo / SCOUT_ROOT / "highway_scout.jsonl"
    receipt = repo / SCOUT_ROOT / "highway_140_r1/receipt.json"
    target = args.target_speed_kph
    try:
        bundle.relative_to(repo / "artifacts/evaluation")
        landmarks, station, spawn, links = scout_route(scout, read_json(receipt))
        points = make_reference(landmarks, station, target)
        bundle.mkdir(parents=True, exist_ok=False)
        ref_file = bundle / "reference.csv"
        with ref_file.open("x", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(REFERENCE_FIELDS)
            writer.writerows(points)
        req = existing_yaml(repo / "base_ws/src/control/trajectory_batch_runner/config/runtime/default.yaml")
        scenario_load = req["morai"]["scenario_load_udp"]
        scenario = (freeze_scenario(repo, bundle, args.scenario_template, spawn, ref_file, target, scenario_load)
                    if args.scenario_template else None)
        info = {
            "corner": f"highway-{target}", "score_scope": "whole_route", "corner_center_m": points[550, 1:3].tolist(),
            "corner_radius_m": 551.0, "corner_outside_sign": 1, "target_speed_kph": target,
            "morai_map": {"name": MAP_NAME, "native_id": NATIVE_MAP_ID},
            "map_to_morai": {"xyz": [0.0, 0.0, 0.0], "yaw_rad": 0.0}, "heading_offset_deg": 0.0,
            "start_map": dict(zip(("x", "y", "z", "yaw_rad"), points[0, 1:5])),
            "end_map": dict(zip(("x", "y"), points[-1, 1:3])), "reference_length_m": STOP_STATION_M,
            "reference_duration_s": float(points[-1, 7]), "reference_sha256": sha256(ref_file),
            "initial_speed_kph": 0.0, "initial_gear": 1, "stop_decel_mps2": DECEL_MPS2,
            "expected_morai_pose": dict(zip(("x", "y", "z", "yaw_deg"), [*spawn, -90.0])),
            "expected_settled_road_offset_m": 0.0, "scenario_load_udp": scenario_load,
            "scenario_file": str(scenario.path.relative_to(bundle)) if scenario else None,
            "scenario_sha256": sha256(scenario.path) if scenario else None,
            "network_file": str(scenario.network_path.relative_to(bundle)) if scenario else None,
            "network_sha256": sha256(scenario.network_path) if scenario else None,
            "provenance": {"status": "needs_parked_pavement_proof", "scout_file": str(scout.relative_to(repo)),
                           "scout_sha256": sha256(scout), "native_receipt": str(receipt.relative_to(repo)),
                           "native_receipt_sha256": sha256(receipt), "native_links": links,
                           "scouted_length_m": ROAD_LENGTH_M, "speedup_reference_mps2": ACCEL_MPS2},
        }
        write_json(bundle / "case.json", info)
        print(f"{bundle}: draft {target} km/h, {STOP_STATION_M:.0f} m, native scenario {'present' if scenario else 'pending'}")
        print("Execution requires the matching road_surface.json with verified images through the stop station.")
    except (ValueError, KeyError, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
