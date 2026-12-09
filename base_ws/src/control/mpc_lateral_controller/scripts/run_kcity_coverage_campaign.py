#!/usr/bin/env python3
"""Resume paired K-City trials with frozen geometry, scoring and coverage receipts."""

import argparse
from contextlib import contextmanager
import fcntl
import json
import math
from pathlib import Path
import re
import signal
import subprocess
import sys

import numpy as np

from compare_paired_runs import TIMING_TOPIC, compare, load_trial
from morai_ab import bundled_reference, existing_yaml, read_json, require_isolated_master, sha256, write_json
from run_morai_trial import scenario_paths


SCRIPTS = Path(__file__).resolve().parent
MAP = Path("kcity_map/lanelet_map/lanelet2_map_v101.osm")
PROJECTOR = Path("kcity_map/lanelet_map/map_projector_info_v1.yaml")
VEHICLE = Path("configs/vehicle/ioniq5.yaml")
MPC_CONFIG = Path("base_ws/src/control/mpc_lateral_controller/config/ioniq5_effective_test.yaml")
FOLLOWER_CONFIG = Path("base_ws/src/control/trajectory_follower/config")
MODELS = ("pp", "kinematic", "dynamic", "dynamic_lut", "dynamic_pacejka")


class TrialStopped(RuntimeError):
    """No further simulator starts until the failure is reviewed."""


def safe_id(name):
    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}", name):
        raise ValueError(f"invalid case ID {name!r}")
    return name


def fingerprint(path):
    return {"path": str(path), "sha256": sha256(path)}


def bundled_case(bundle):
    info, _ = bundled_reference(bundle)
    if info.get("score_scope") != "whole_route":
        raise ValueError(f"expected a K-City whole-route bundle at {bundle}")
    return {
        "id": safe_id(info["corner"]), "speed_kph": info["target_speed_kph"],
        "bundle": str(bundle), "bundle_case": fingerprint(bundle / "case.json"),
    }


def planned_cases(args):
    if args.bundle:
        cases = [bundled_case(bundle.resolve()) for bundle in args.bundle]
        if args.route_plan or args.inventory or args.trip or args.all_trips:
            raise ValueError("choose frozen bundles or catalog inputs")
    else:
        if args.route_plan is None or args.inventory is None or bool(args.trip) == args.all_trips:
            raise ValueError("provide --bundle or --route-plan/--inventory with --trip or --all-trips")
        plan = read_json(args.route_plan)
        if sha256(args.inventory) != plan["inventory_sha256"]:
            raise ValueError("route plan and inventory do not match")
        trips = {row["id"]: row for row in plan["trips"]}
        chosen = list(trips) if args.all_trips else args.trip
        speeds = args.speed_kph or [20.0]
        cases = [{"id": safe_id(trip), "speed_kph": speed, "bundle": None}
                 for trip in chosen for speed in speeds]
        if any(case["id"] not in trips for case in cases):
            raise ValueError("selected trip is absent from the catalog")
    for case in cases:
        speed = case["speed_kph"]
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError("target speed must be finite and positive")
        case["key"] = f'{case["id"]}-{speed:g}kph'
    if len({case["key"] for case in cases}) != len(cases):
        raise ValueError("duplicate trip and speed")
    return cases


def frozen_plan(args):
    configs = {model: (fingerprint(args.repo_root / MPC_CONFIG)
                       if model in ("kinematic", "dynamic") else None) for model in args.models}
    if args.mpc_config:
        configs.update({model: fingerprint(args.mpc_config) for model in args.models if model != "pp"})
    if args.lut_config:
        if "dynamic_lut" not in args.models:
            raise ValueError("--lut-config requires the dynamic_lut model")
        configs["dynamic_lut"] = fingerprint(args.lut_config)
    if "dynamic_lut" in configs and configs["dynamic_lut"] is None:
        raise ValueError("dynamic_lut requires an explicit calibrated config")
    if args.pacejka_config and "dynamic_pacejka" not in args.models:
        raise ValueError("--pacejka-config requires the dynamic_pacejka model")
    if "dynamic_pacejka" in configs:
        if args.pacejka_config is None:
            raise ValueError("dynamic_pacejka requires --pacejka-config")
        configs["dynamic_pacejka"] = fingerprint(args.pacejka_config)
    return {
        "schema": 1, "repo_root": str(args.repo_root), "master_uri": args.master_uri,
        "scenario_dir": str(args.scenario_dir) if args.scenario_dir else None,
        "inputs": {key: fingerprint(path) for key, path in (
            ("route_plan", args.route_plan), ("inventory", args.inventory),
            ("lanelet_extension", args.extension_library), ("smooth_launch", args.smooth_launch),
            ("map", args.repo_root / MAP), ("projector", args.repo_root / PROJECTOR),
            ("vehicle", args.repo_root / VEHICLE),
            ("follower", args.repo_root / FOLLOWER_CONFIG / "trajectory_follower_autoware.yaml"),
            ("longitudinal_pi", args.repo_root / FOLLOWER_CONFIG / "longi_pi_autoware.yaml"),
            ("pure_pursuit", args.repo_root / FOLLOWER_CONFIG / "purepursuit_autoware.yaml"),
        ) if path is not None},
        "models": args.models, "mpc_configs": configs, "repeats": args.repeats,
        "horizon_steps": args.horizon_steps, "prediction_dt_s": args.prediction_dt_s,
        "fine_steering_steps": args.fine_steering_steps, "tail_block_steps": args.tail_block_steps,
        "cases": planned_cases(args),
    }


@contextmanager
def lock(campaign):
    campaign.mkdir(parents=True, exist_ok=True)
    with (campaign / ".lock").open("a") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise TrialStopped(f"another process owns {campaign}") from exc
        yield


def numbered_dirs(parent, label):
    paths = sorted(parent.glob(f"{label}-[0-9]*"))
    return [path for path in paths if path.is_dir() and path.name[len(label) + 1:].isdigit()]


def next_dir(parent, label):
    parent.mkdir(parents=True, exist_ok=True)
    count = max((int(path.name[len(label) + 1:]) for path in numbered_dirs(parent, label)), default=0)
    path = parent / f"{label}-{count + 1:04d}"
    path.mkdir()
    return path


def run_script(directory, label, script, *args):
    invocation = [sys.executable, str(SCRIPTS / script), *map(str, args)]
    with (directory / f"{label}.log").open("x", encoding="utf-8") as output:
        output.write(json.dumps(invocation) + "\n")
        output.flush()
        with subprocess.Popen(invocation, stdout=output, stderr=subprocess.STDOUT,
                              start_new_session=True) as proc:
            try:
                status = proc.wait()
            except KeyboardInterrupt:
                # Let the trial runner finish its brake/Park path before a restart.
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                proc.wait()
                raise
    if status:
        raise TrialStopped(f"{label} returned {status}. See {directory / (label + '.log')}")


def materialize(case, args, plan):
    if case["bundle"]:
        bundle = Path(case["bundle"])
        if fingerprint(bundle / "case.json") != case["bundle_case"]:
            raise ValueError(f"frozen bundle metadata changed at {bundle}")
        return bundle
    store = args.campaign / "bundles" / case["key"]
    for previous in numbered_dirs(store, "build"):
        bundle = previous / "bundle"
        if (bundle / "case.json").is_file():
            info, _ = bundled_reference(bundle)
            if (info["corner"] == case["id"] and info["target_speed_kph"] == case["speed_kph"]
                    and info["provenance"]["plan_sha256"] == plan["inputs"]["route_plan"]["sha256"]
                    and info["provenance"]["inventory_sha256"] == plan["inputs"]["inventory"]["sha256"]):
                return bundle
            raise ValueError(f"generated bundle provenance mismatch at {bundle}")
    work = next_dir(store, "build")
    extension = ["--extension-library", args.extension_library] if args.extension_library else []
    bundle = work / "bundle"
    run_script(work, "prepare", "plan_kcity_routes.py", "bundle",
               "--repo-root", args.repo_root, "--plan", args.route_plan, "--inventory", args.inventory,
               "--trip", case["id"], "--target-speed-kph", case["speed_kph"], "--output", bundle,
               *extension)
    return bundle


def stage(bundle, info, args, plan):
    if (info["provenance"]["map_sha256"] != plan["inputs"]["map"]["sha256"]
            or info["provenance"]["projector_sha256"] != plan["inputs"]["projector"]["sha256"]):
        raise ValueError("bundle map or projector does not match the campaign inputs")
    if not args.scenario_dir.is_dir():
        raise ValueError(f"missing MORAI scenario directory {args.scenario_dir}")
    scenario_paths(bundle, info, bundle / "scenarios")
    network_dir = args.scenario_dir / "EgoNetwork"
    network_dir.mkdir(exist_ok=True)
    for key, folder in (("scenario", args.scenario_dir), ("network", network_dir)):
        source = (bundle / info[f"{key}_file"]).resolve()
        if bundle.resolve() not in source.parents or sha256(source) != info[f"{key}_sha256"]:
            raise ValueError(f"{key} file escapes the bundle or failed checksum")
        destination = folder / source.name
        try:
            with destination.open("xb") as output:
                output.write(source.read_bytes())
        except FileExistsError:
            pass
        if sha256(destination) != info[f"{key}_sha256"]:
            raise ValueError(f"staged {key} already exists with different contents: {destination}")
    scenario_paths(bundle, info, args.scenario_dir)


def run_one(model, directory, bundle, info, args, plan):
    directory.mkdir()
    output = directory / "trial"
    config = plan["mpc_configs"][model]
    model_args = ["--mpc-config", config["path"]] if config else []
    smooth_args = ["--smooth-launch", args.smooth_launch] if args.smooth_launch else []
    timeout_s = max(45.0, 2.5 * info["reference_duration_s"] + 12.0)
    run_script(directory, "drive", "run_morai_trial.py",
               "--repo-root", args.repo_root, "--bundle", bundle, "--output", output,
               "--master-uri", args.master_uri, "--scenario-dir", args.scenario_dir,
               "--model", model, "--horizon-steps", args.horizon_steps,
               "--prediction-dt-s", args.prediction_dt_s, "--fine-steering-steps", args.fine_steering_steps,
               "--tail-block-steps", args.tail_block_steps, "--timeout-s", timeout_s,
               *model_args, *smooth_args, "--execute-exclusive-morai")
    receipt = read_json(output / "trial.json")
    if (receipt["status"] != "SUCCESS" or not receipt.get("park", {}).get("park_verified")
            or not receipt.get("bag", {}).get("recorded_terminal_brake_and_ego")
            or receipt.get("reference_sha256") != info["reference_sha256"]):
        raise TrialStopped(f"{model} has no verified terminal Park or complete reference receipt at {output}")
    scored = output / "scored"
    bag = output / "drive.bag"
    tracking = scored / "gt_tracking.csv"
    run_script(directory, "score", "morai_ab.py", "score", "--bundle", bundle,
               "--bag", bag, "--output", scored)
    score = read_json(scored / "summary.json")
    if not score.get("collision_status_observed") or score["collision"]:
        raise TrialStopped(f"{model} collision feedback is missing or reported contact at {output}")
    namespace = "purepursuit_autoware" if model == "pp" else "mpc_lateral_controller"
    vehicle_limits = existing_yaml(output / "ros_params.yaml")[namespace]["vehicle"]
    angle = (math.degrees(vehicle_limits["max_steer_rad"]) if "max_steer_rad" in vehicle_limits
             else vehicle_limits["max_wheel_angle_deg"])
    limit_args = [] if model == "pp" else [
        "--command-rate-limit-radps", vehicle_limits["max_steer_rate_radps"],
    ]
    run_script(directory, "quality", "score_control_quality.py", "--bag", bag,
               "--tracking", tracking, "--steering-limit-deg", angle, *limit_args,
               "--output", scored / "control_quality.json")
    lanelets = sorted({int(key[:-1]) for key in info["road_keys"]})
    lane_args = [part for lane in lanelets for part in ("--lanelet-id", lane)]
    run_script(directory, "footprint", "check_lane_footprint.py", "--reference", bundle / "reference.csv",
               "--tracking", tracking, "--map", args.repo_root / MAP, "--projector", args.repo_root / PROJECTOR,
               "--vehicle", args.repo_root / VEHICLE, *lane_args, "--output", output / "footprint.json")
    run_script(directory, "coverage", "plan_kcity_routes.py", "record", "--bundle", bundle,
               "--trial", output, "--output", output / "coverage.json")
    return output


def compare_trials(bundle, info, outputs):
    if "pp" not in outputs or len(outputs) < 2:
        return {}
    _, points = bundled_reference(bundle)
    xy = points[:, 1:3]
    length = float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum())
    common_args = argparse.Namespace(max_gap_m=1.0, max_gap_s=0.25, min_common_points=30,
                                     min_coverage=0.8, max_speed_mismatch_kph=2.0,
                                     min_corner_samples=20, timing=True, timing_topic=TIMING_TOPIC)
    base = load_trial(outputs["pp"] / "scored")
    nominal = {model: read_json(output / "coverage.json")["nominal_receipts_pass"] is True
               for model, output in outputs.items()}
    reports = {}
    for model, output in outputs.items():
        if model == "pp":
            continue
        result = compare(base, load_trial(output / "scored"),
                         (info["corner"], info["reference_sha256"]),
                         np.arange(0.0, length, 0.25), 1, common_args)
        # Whole routes turn in both directions. Footprint reports supply the
        # boundary evidence rather than labeling one sign "outside".
        result.pop("corner_outside_sign")
        for metrics in (result["tracking_on_common_stations"] or {}).values():
            metrics.pop("outside_m")
            metrics.pop("outside_fraction")
        result["candidate_model"] = model
        result["nominal_pass_by_model"] = {"pp": nominal["pp"], model: nominal[model]}
        result["nominal_pair_pass"] = result["eligible"] and nominal["pp"] and nominal[model]
        reports[model] = result
    return reports


def verified_completed(pair, models):
    attempts = numbered_dirs(pair, "attempt")
    if not attempts:
        return False
    final = attempts[-1] / "outcome.json"
    if not final.is_file():
        return False
    report = read_json(final)
    if report["status"] != "complete":
        return False
    if set(report["coverage_receipts"]) != set(models):
        raise ValueError(f"completed pair has inconsistent controller evidence at {pair}")
    for evidence in report["coverage_receipts"].values():
        if fingerprint(Path(evidence["path"])) != evidence:
            raise ValueError(f"completed pair evidence changed at {pair}")
        if not read_json(Path(evidence["path"])).get("road_surface_verified"):
            return False
    named_attempt = attempts[-1]
    if not (named_attempt / "pair.json").is_file() or fingerprint(
        named_attempt / "pair.json"
    ) != report["pair_receipt"]:
        raise ValueError(f"completed pair comparison changed at {pair}")
    return True


def execute(args, plan):
    require_isolated_master(args.master_uri)
    with lock(args.campaign):
        snapshot = args.campaign / "plan.json"
        if snapshot.exists():
            if read_json(snapshot) != plan:
                raise ValueError("campaign plan differs from the frozen plan. Use a new campaign directory")
        else:
            write_json(snapshot, plan)
        completed = 0
        for repeat in range(1, args.repeats + 1):
            for index, case in enumerate(plan["cases"]):
                pair = args.campaign / "pairs" / case["key"] / f"repeat-{repeat:03d}"
                if verified_completed(pair, args.models):
                    continue
                if args.max_new_pairs is not None and completed >= args.max_new_pairs:
                    return
                if numbered_dirs(pair, "attempt") and not args.retry_stopped:
                    raise TrialStopped(f"previous attempt at {pair} stopped. Review the receipt before retrying")
                bundle = materialize(case, args, plan)
                info, _ = bundled_reference(bundle)
                stage(bundle, info, args, plan)
                attempt = next_dir(pair, "attempt")
                order = args.models if (repeat + index) % 2 else list(reversed(args.models))
                write_json(attempt / "request.json", {
                    "case": case["key"], "repeat": repeat, "order": order,
                    "bundle": fingerprint(bundle / "case.json"), "plan_sha256": sha256(snapshot),
                    "scripts": {name: fingerprint(SCRIPTS / name) for name in (
                        "run_morai_trial.py", "morai_ab.py", "score_control_quality.py",
                        "check_lane_footprint.py", "plan_kcity_routes.py",
                    )},
                })
                status = {"status": "stopped"}
                try:
                    outputs = {}
                    for name in order:
                        print(f"{case['key']} r{repeat} {name}", flush=True)
                        outputs[name] = run_one(name, attempt / name, bundle, info, args, plan)
                    write_json(attempt / "pair.json", compare_trials(bundle, info, outputs))
                    status = {
                        "status": "complete", "pair_receipt": fingerprint(attempt / "pair.json"),
                        "coverage_receipts": {name: fingerprint(output / "coverage.json")
                                              for name, output in outputs.items()},
                    }
                except (KeyboardInterrupt, KeyError, OSError, RuntimeError, ValueError) as exc:
                    status["detail"] = str(exc) or type(exc).__name__
                    raise
                finally:
                    write_json(attempt / "outcome.json", status)
                completed += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, default=SCRIPTS.parents[4])
    parser.add_argument("--campaign", type=Path, required=True)
    parser.add_argument("--bundle", type=Path, action="append")
    parser.add_argument("--route-plan", type=Path)
    parser.add_argument("--inventory", type=Path)
    parser.add_argument("--trip", action="append")
    parser.add_argument("--all-trips", action="store_true")
    parser.add_argument("--speed-kph", type=float, action="append")
    parser.add_argument("--extension-library", type=Path)
    parser.add_argument("--models", choices=MODELS, default=["pp", "dynamic"], nargs="+")
    parser.add_argument("--mpc-config", type=Path)
    parser.add_argument("--lut-config", type=Path)
    parser.add_argument("--pacejka-config", type=Path)
    parser.add_argument("--smooth-launch", type=Path)
    parser.add_argument("--master-uri", required=True)
    parser.add_argument("--scenario-dir", type=Path)
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--horizon-steps", type=int, default=30)
    parser.add_argument("--prediction-dt-s", type=float, default=0.05)
    parser.add_argument("--fine-steering-steps", type=int, default=0)
    parser.add_argument("--tail-block-steps", type=int, default=1)
    parser.add_argument("--max-new-pairs", type=int)
    parser.add_argument("--retry-stopped", action="store_true", help="begin a new attempt for a reviewed failure")
    parser.add_argument("--execute-exclusive-morai", action="store_true", help="default is read-only plan preview")
    args = parser.parse_args()
    try:
        if args.repeats < 1 or len(set(args.models)) != len(args.models):
            raise ValueError("use positive repeats and distinct controller names")
        if args.max_new_pairs is not None and args.max_new_pairs < 1:
            raise ValueError("--max-new-pairs must be positive")
        if args.execute_exclusive_morai and not args.scenario_dir:
            raise ValueError("--scenario-dir is required for live execution")
        if args.bundle and args.speed_kph:
            raise ValueError("a frozen bundle already has its target speed")
        for name in ("repo_root", "campaign", "route_plan", "inventory", "extension_library",
                     "mpc_config", "lut_config", "pacejka_config", "smooth_launch", "scenario_dir"):
            value = getattr(args, name)
            if value is not None:
                setattr(args, name, value.resolve())
        plan = frozen_plan(args)
        if not args.execute_exclusive_morai:
            print(json.dumps(plan, indent=2, allow_nan=False))
            return 0
        signal.signal(signal.SIGTERM, lambda _number, _frame: signal.raise_signal(signal.SIGINT))
        execute(args, plan)
        return 0
    except KeyboardInterrupt:
        parser.exit(130, "K-City campaign interrupted. Check the latest attempt receipt.\n")
    except (KeyError, OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"K-City campaign: {exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
