#!/usr/bin/env python3
"""Compare offline kinematic, linear and axle-force LUT bicycle predictions on held-out CSVs."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator

from fit_tire_lut import positive, read_csv
from vehicle_identification_dynamics import DT, Geometry, pose_error, resample, rollout, windows


EGO_FIELDS = ("t", "x", "y", "heading_deg", "steer_deg", "vx", "vy", "ax", "fy_fl", "fy_fr", "fy_rl", "fy_rr")
MODELS = ("kinematic", "effective_linear", "force_linear", "force_lut")


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--force-fit", type=Path, required=True, help="tire_model_fit.json from fit_tire_lut.py")
    parser.add_argument("--holdout", type=Path, nargs=2, action="append", metavar="CSV", required=True,
                        help="held-out Ego and IMU CSVs in that order")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--mass-kg", type=positive, required=True)
    parser.add_argument("--linear-parameters", type=positive, nargs=3, required=True,
                        metavar=("CF", "CR", "IZ"),
                        help="frozen effective-linear fit parameters and inertia used for both force models")
    parser.add_argument("--heading-correction-deg", type=float, default=-1.347)
    parser.add_argument("--horizons-s", type=positive, nargs="+", default=(0.5, 1.0, 1.5))
    args = parser.parse_args()
    if not np.isfinite(args.heading_correction_deg) or any(
        horizon < DT or not np.isclose(horizon / DT, round(horizon / DT)) for horizon in args.horizons_s
    ):
        parser.error("provide a finite heading correction and horizons at multiples of the 20 ms sample period")
    return args


def force_rollout(window, geometry, inertia, axle_force):
    """Integrate both force models under identical dynamics and measured speed/steer."""
    mass, lf, lr = geometry.mass_kg, geometry.lf_m, geometry.lr_m

    def derivative(state, speed, steer):
        vy, yaw = state.T
        af = steer - np.arctan2(vy + lf * yaw, speed)
        ar = -np.arctan2(vy - lr * yaw, speed)
        front = axle_force["front"](af) * np.cos(steer)
        rear = axle_force["rear"](ar)
        return np.column_stack(((front + rear) / mass - speed * yaw, (lf * front - lr * rear) / inertia))

    state = window["y"][:, 0, :].copy()
    trace = np.empty_like(window["y"])
    trace[:, 0, :] = state
    for index in range(window["vx"].shape[1] - 1):
        speed = 0.5 * (window["vx"][:, index] + window["vx"][:, index + 1])
        steer = 0.5 * (window["delta"][:, index] + window["delta"][:, index + 1])
        k1 = derivative(state, speed, steer)
        k2 = derivative(state + DT / 2 * k1, speed, steer)
        k3 = derivative(state + DT / 2 * k2, speed, steer)
        k4 = derivative(state + DT * k3, speed, steer)
        state += DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        trace[:, index + 1, :] = state
    return trace


def compare(window, geometry, parameters, linear_force, lut_force):
    kinematic_yaw = window["vx"] * np.tan(window["delta"]) / geometry.wheelbase_m
    predictions = {
        "kinematic": np.stack((geometry.lr_m * kinematic_yaw, kinematic_yaw), axis=-1),
        "effective_linear": rollout(window, parameters, geometry),
        "force_linear": force_rollout(window, geometry, parameters[2], linear_force),
        "force_lut": force_rollout(window, geometry, parameters[2], lut_force),
    }
    full_support = np.logical_and.reduce([np.isfinite(trace).all(axis=(1, 2)) for trace in predictions.values()])

    def score(trace, mask):
        if not mask.any():
            return None
        data = {field: values[mask] for field, values in window.items()}
        estimate = trace[mask]
        residual = estimate[:, -1, :] - data["y"][:, -1, :]
        return {
            **pose_error(data, estimate, geometry),
            "vy_rmse_mps": float(np.sqrt(np.mean(residual[:, 0] ** 2))),
            "yaw_rate_rmse_radps": float(np.sqrt(np.mean(residual[:, 1] ** 2))),
        }

    return {
        "eligible_windows": len(full_support), "common_supported_windows": int(full_support.sum()),
        "common_supported_fraction": float(full_support.mean()),
        "common_windows": {model: score(trace, full_support) for model, trace in predictions.items()},
        "all_eligible_windows": {model: score(trace, np.ones(len(full_support), dtype=bool))
                                 for model, trace in predictions.items() if np.isfinite(trace).all()},
    }


def plot(path, cases, horizons):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(len(cases), 2, squeeze=False, figsize=(11, max(3, 3 * len(cases))),
                               constrained_layout=True)
    for panels, (name, scores) in zip(axes, cases.items()):
        for axis, metric, title in zip(panels, ("lateral_m", "heading_deg"), ("Rear lateral RMS (m)", "Heading RMS (deg)")):
            for model in MODELS:
                values = []
                for horizon in horizons:
                    stats = scores[str(horizon)]["common_windows"][model]
                    values.append(stats[metric] if stats is not None else np.nan)
                axis.plot(horizons, values, "o-", label=model.replace("_", " "))
            axis.set(title=f"{name} / {title}", xlabel="Prediction horizon (s)")
            axis.grid(alpha=0.25)
            axis.legend()
    figure.suptitle("Measured-input rollout / same windows within LUT support")
    figure.savefig(path, dpi=170)
    plt.close(figure)


def main():
    args = arguments()
    fit = json.loads(args.force_fit.read_text(encoding="utf-8"))
    settings = fit["settings"]
    geometry = Geometry(args.mass_kg, settings["lf_m"], settings["lr_m"])
    lut_force = {}
    linear_force = {}
    for axle in ("front", "rear"):
        curve = fit["curves"][axle]
        if not curve["knots"]:
            raise ValueError(f"{axle}: no supported signed-force LUT")
        lut_force[axle] = PchipInterpolator(
            [knot["alpha_rad"] for knot in curve["knots"]], [knot["fy_n"] for knot in curve["knots"]],
            extrapolate=False)
        slope = curve["unrestricted_zero_intercept_linear_n_per_rad"]
        linear_force[axle] = np.poly1d([slope, 0.0])

    blocked = {identity["sha256"] for sources in fit["inputs"].values() for identity in sources.values()}
    known_holdout = {identity["sha256"] for label, sources in fit["inputs"].items()
                     if label.startswith("holdout_") for identity in sources.values()}
    written = {}
    identities = {}
    for number, (ego, imu) in enumerate(args.holdout, 1):
        label = f"holdout_{number}"
        sources = {}
        for name, path in (("ego", ego), ("imu", imu)):
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest in blocked and digest not in known_holdout:
                raise ValueError(f"{path}: reused training or rollout input")
            blocked.add(digest)
            known_holdout.discard(digest)
            sources[name] = {"path": str(path.resolve()), "sha256": digest}
        identities[label] = sources
        data = resample(read_csv(ego, EGO_FIELDS), read_csv(imu, ("t", "gz")), geometry)
        # Force and spline predictions use the same data window and longitudinal demand filters.
        data["mask"] = (
            data["gap_ok"] & (data["ego_vx"] >= settings["min_speed_mps"])
            & (abs(data["ego_ax"]) <= settings["max_ax_mps2"])
            & (abs(data["ego_steer_deg"]) <= settings["max_steer_deg"])
        )
        written[label] = {}
        for horizon in args.horizons_s:
            try:
                window = windows(data, horizon, args.heading_correction_deg)
            except ValueError:
                written[label][str(horizon)] = {
                    "eligible_windows": 0, "common_supported_windows": 0, "common_supported_fraction": None,
                    "common_windows": dict.fromkeys(MODELS), "all_eligible_windows": {},
                }
            else:
                written[label][str(horizon)] = compare(window, geometry, args.linear_parameters, linear_force, lut_force)

    report = {
        "status": "exploratory_offline_only",
        "input_policy": "Recorded future vx, applied steer and measured initial CG vy/yaw. Adjacent windows overlap.",
        "exclusion_policy": "Each LUT query outside signed training support invalidates its whole rollout. "
                            "Common comparison excludes those windows and reports their coverage.",
        "scope": "Longitudinal wheel forces and differential effects are omitted. Geometry and inertia are fixed. "
                 "This diagnostic is not real-time controller or closed-loop evidence.",
        "force_fit": str(args.force_fit.resolve()), "linear_effective_cf_cr_iz": args.linear_parameters,
        "geometry": vars(geometry), "inputs": identities, "results": written,
    }
    args.output_dir.mkdir(parents=True, exist_ok=False)
    (args.output_dir / "tire_model_rollout.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    plot(args.output_dir / "tire_model_rollout.png", written, args.horizons_s)


if __name__ == "__main__":
    main()
