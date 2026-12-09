#!/usr/bin/env python3
"""Export frozen training-only measured-input windows for the MATLAB Pacejka motion fit."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.io import savemat
import yaml

from compare_tire_lut_rollout import EGO_FIELDS
from fit_pacejka import COEFFICIENTS, identity
from fit_tire_lut import AXLES, positive, read_csv
from vehicle_identification_dynamics import DT, Geometry, resample, windows


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-fit", type=Path, required=True,
                        help="fit_tire_lut.py JSON with hashed training and holdout EGO/yaw CSV pairs")
    parser.add_argument("--support-yaml", type=Path, required=True,
                        help="Pacejka YAML for the measured axle-slip and speed envelope")
    parser.add_argument("--prior-yaml", type=Path, required=True,
                        help="Pacejka YAML with the separately calibrated lateral force prior")
    parser.add_argument("--mass-kg", type=positive, required=True)
    parser.add_argument("--iz-kgm2", type=positive, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    return parser.parse_args()


def load_overlay(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))["pacejka"]


def training_windows(ego, yaw, geometry, settings, support, speed_range):
    data = resample(read_csv(ego, EGO_FIELDS), read_csv(yaw, ("t", "gz")), geometry)
    vx, r, vy, steer = (data[key] for key in ("ego_vx", "r", "vy", "delta"))
    front = steer - np.arctan2(vy + geometry.lf_m * r, vx)
    rear = -np.arctan2(vy - geometry.lr_m * r, vx)
    data["mask"] = (data["gap_ok"] & (vx >= speed_range[0]) & (vx <= speed_range[1])
                    & (abs(data["ego_ax"]) <= settings["max_ax_mps2"])
                    & (abs(steer) <= np.deg2rad(settings["max_steer_deg"]))
                    & (front >= support[0, 0]) & (front <= support[0, 1])
                    & (rear >= support[1, 0]) & (rear <= support[1, 1]))
    result = {}
    for group, horizon in (("half", 0.5), ("full", 1.0)):
        try:
            # Window membership and motion observations do not depend on global heading.
            observed = windows(data, horizon, 0.0)
        except ValueError:
            continue
        total = len(observed["vx"])
        selected = np.linspace(0, total - 1, min(total, 90), dtype=int)
        motion = observed["y"][selected]
        result[group] = {"vx": observed["vx"][selected], "steer": observed["delta"][selected],
                         "vy": motion[:, :, 0], "r": motion[:, :, 1],
                         "weight": np.full((len(selected), 1), 1 / len(selected))}
    return result


def main():
    args = arguments()
    source = json.loads(args.source_fit.read_text(encoding="utf-8"))
    settings = source["settings"]
    geometry = Geometry(args.mass_kg, settings["lf_m"], settings["lr_m"])
    envelope = load_overlay(args.support_yaml)
    prior_overlay = load_overlay(args.prior_yaml)
    support = np.array([[envelope[axle][key] for key in ("min_slip_rad", "max_slip_rad")] for axle in AXLES])
    prior = np.array([[prior_overlay[axle][key] for key in COEFFICIENTS] for axle in AXLES])
    speed_range = np.array([envelope["min_speed_mps"], envelope["max_speed_mps"]])
    if (not np.isfinite(support).all()
            or not ((support[:, 0] > -np.pi / 2) & (support[:, 0] < 0)
                    & (support[:, 1] > 0) & (support[:, 1] < np.pi / 2)).all()):
        raise ValueError("both signed slip envelopes must bracket zero within ±pi/2")
    for axle, (minimum, maximum) in zip(AXLES, support):
        knots = source["curves"][axle]["knots"]
        if not knots or minimum < knots[0]["alpha_rad"] - 1e-12 or maximum > knots[-1]["alpha_rad"] + 1e-12:
            raise ValueError(f"{axle}: calibration slip envelope exceeds measured training support")
    if not np.isfinite(speed_range).all() or not 0 < speed_range[0] < speed_range[1]:
        raise ValueError("speed envelope must be positive and ordered")
    if (not np.isfinite(prior).all() or not (prior[:, :3] > 0).all()
            or not ((prior[:, 1] <= 2) & (prior[:, 3] <= 1)).all()):
        raise ValueError("Pacejka priors require positive B/C/D, C <= 2 and E <= 1")

    groups = {"half": [], "full": []}
    runs = {}
    read_training_digests = set()
    heldout_digests = {entry[key]["sha256"] for label, entry in source["inputs"].items()
                       if not label.startswith("train_") for key in ("ego", "imu")}
    for label, entry in source["inputs"].items():
        if not label.startswith("train_"):
            continue
        ego, yaw = (Path(entry[key]["path"]) for key in ("ego", "imu"))
        for key, path in zip(("ego", "imu"), (ego, yaw)):
            actual = identity(path)["sha256"]
            if actual != entry[key]["sha256"] or actual in read_training_digests or actual in heldout_digests:
                raise ValueError(f"{label}/{key}: changed input or repeated signal digest")
            read_training_digests.add(actual)
        by_horizon = training_windows(ego, yaw, geometry, settings, support, speed_range)
        for group, observed in by_horizon.items():
            groups[group].append(observed)
        runs[label] = {"inputs": entry, "training_windows": {key: len(item["vx"]) for key, item in by_horizon.items()}}

    output = {}
    for group, window_group in groups.items():
        if not window_group:
            raise ValueError(f"no eligible training windows for {group}")
        output[group] = {key: np.concatenate([item[key] for item in window_group]) for key in window_group[0]}
        output[group]["weight"] /= len(window_group)
    output.update(support=support, prior=prior, geometry=np.array([args.mass_kg, geometry.lf_m,
                                                                   geometry.lr_m, args.iz_kgm2]),
                  speed_range=speed_range, dt=DT)
    args.output_dir.mkdir(parents=True, exist_ok=False)
    mat = args.output_dir / "motion_training_only.mat"
    savemat(mat, output, do_compression=True)
    manifest = {"source_fit": identity(args.source_fit), "prior": identity(args.prior_yaml),
                "support": identity(args.support_yaml), "mat": identity(mat), "training_runs": runs,
                "geometry": {"mass_kg": args.mass_kg, "lf_m": geometry.lf_m, "lr_m": geometry.lr_m,
                             "effective_iz_kgm2": args.iz_kgm2}, "dt_s": DT}
    (args.output_dir / "motion_training_manifest.json").write_text(
        json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
