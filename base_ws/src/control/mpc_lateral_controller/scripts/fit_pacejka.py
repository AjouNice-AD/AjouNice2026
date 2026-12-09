#!/usr/bin/env python3
"""Prepare and fit equivalent pure-lateral axle Magic Formula curves from MORAI runs."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from fit_tire_lut import AXLES, load_run, positive


HORIZONS_S = (0.5, 1.0, 1.5)
COEFFICIENTS = ("b_per_rad", "c", "d_n", "e")
MODELS = ("kinematic", "effective_linear", "force_linear", "pacejka")


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-fit", type=Path, required=True,
                        help="existing tire_model_fit.json with hashed CSV manifest and slip support")
    parser.add_argument("--holdout-run", action="append", nargs=3, default=[],
                        metavar=("RUN_ID", "EGO_CSV", "YAW_CSV"))
    parser.add_argument("--output-dir", type=Path, required=True,
                        help="new directory for the exported samples and evaluation")
    parser.add_argument("--prepare-only", action="store_true", help="export measurements for another fitter")
    parser.add_argument("--mass-kg", type=positive, default=1906.7)
    parser.add_argument("--linear-parameters", nargs=3, type=positive, metavar=("CF", "CR", "IZ"))
    parser.add_argument("--external-parameters-yaml", type=Path,
                        help="score a Pacejka overlay fitted separately, for example in MATLAB")
    parser.add_argument("--heading-correction-deg", type=float, default=-1.347)
    parser.add_argument("--overlay-min-speed-mps", type=positive, default=6.0)
    parser.add_argument("--overlay-max-speed-mps", type=positive, default=16.67)
    args = parser.parse_args()
    if not args.prepare_only and args.linear_parameters is None:
        parser.error("provide calibrated CF, CR and IZ for independent vehicle rollout comparisons")
    if args.overlay_max_speed_mps <= args.overlay_min_speed_mps or not np.isfinite(args.heading_correction_deg):
        parser.error("provide ordered candidate speed limits and a finite heading correction")
    return args


def identity(path):
    path = Path(path).resolve(strict=True)
    return {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def load_inputs(source, extra_holdout, settings):
    manifests = source["inputs"].copy()
    for label, ego, yaw in extra_holdout:
        if label in manifests or label.startswith("train_"):
            raise ValueError(f"invalid or duplicate holdout ID: {label}")
        manifests[label] = {"ego": identity(ego), "imu": identity(yaw)}
    if len({label.startswith("train_") for label in manifests}) != 2:
        raise ValueError("the source manifest must include training and held-out drives")
    runs = {}
    seen = set()
    for label, inputs in manifests.items():
        paths = []
        for channel in ("ego", "imu"):
            expected = inputs[channel]
            actual = identity(expected["path"])
            if expected["sha256"] != actual["sha256"] or actual["sha256"] in seen:
                raise ValueError(f"changed or repeated source signal for {label}/{channel}")
            seen.add(actual["sha256"])
            paths.append(Path(actual["path"]))
        runs[label] = load_run(*paths, settings)
    return manifests, runs


def prepare_samples(runs, source):
    limits = {}
    groups = {}
    width = np.deg2rad(source["settings"]["bin_width_deg"])
    for axle in AXLES:
        knots = source["curves"][axle]["knots"]
        if len(knots) < 5:
            raise ValueError(f"{axle}: insufficient signed support in source fit")
        low, high = limits[axle] = knots[0]["alpha_rad"], knots[-1]["alpha_rad"]
        if not -np.pi / 2 < low < 0.0 < high < np.pi / 2:
            raise ValueError(f"{axle}: measured support must bracket zero within ±π/2")
        for label, series in runs.items():
            data = series[axle]
            keep = data["valid"]
            alpha = data["alpha"][keep]
            supported = (alpha >= low) & (alpha <= high)
            supported_bins = np.floor(alpha[supported] / width + 0.5).astype(int)
            sample_weight = np.zeros(alpha.shape)
            if label.startswith("train_") and supported_bins.size:
                _, inverse, counts = np.unique(supported_bins, return_inverse=True, return_counts=True)
                sample_weight[supported] = 1.0 / (counts.size * counts[inverse])
            groups[axle, label] = {
                "alpha": alpha, "force": data["fy"][keep], "supported": supported,
                "t": series["t"][keep], "speed": series["vx"][keep], "weight": sample_weight,
            }
        total = sum(data["weight"].sum() for (name, _), data in groups.items() if name == axle)
        if not total:
            raise ValueError(f"{axle}: no training samples in measured support")
        for (name, _), data in groups.items():
            if name == axle:
                data["weight"] /= total
    return limits, groups


def write_samples(path, groups):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("axle", "alpha_rad", "force_n", "run_id", "split", "weight", "speed_mps", "t_sec", "supported"))
        for (axle, label), data in groups.items():
            split = "train" if label.startswith("train_") else "holdout"
            writer.writerows((axle, a, f, label, split, w, v, t, int(s)) for a, f, w, v, t, s in zip(
                data["alpha"], data["force"], data["weight"], data["speed"], data["t"], data["supported"]))


def write_json(path, report):
    path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def prepare(args):
    source = json.loads(args.source_fit.read_text(encoding="utf-8"))
    settings = SimpleNamespace(**{**source["settings"], "axle_load_edges_n": None})
    manifests, runs = load_inputs(source, args.holdout_run, settings)
    limits, groups = prepare_samples(runs, source)
    args.output_dir.mkdir(parents=True, exist_ok=False)
    samples = args.output_dir / "samples.csv"
    write_samples(samples, groups)
    write_json(args.output_dir / "samples_manifest.json", {
        "source_fit": identity(args.source_fit), "inputs": manifests, "samples": identity(samples),
        "slip_limits_rad": limits, "signal_settings": vars(settings),
        "train_weighting": "Equal total weight per training drive and per occupied slip bin within a drive. "
                           "Supported train weights sum to one separately per axle. Holdout and unsupported weights are zero.",
        "support": "Contiguous signed training bins from the hashed source fit are used for held-out scores. "
                   "Other measured samples remain in the export with supported=0.",
        "validation_scope": "Frozen run split inside the MORAI archive for load-independent lateral force fitting.",
    })
    return source, manifests, limits, groups


def magic_formula(alpha, b, c, d, e):
    scaled = b * alpha
    return d * np.sin(c * np.arctan(scaled - e * (scaled - np.arctan(scaled))))


def fit_axle(train, axle):
    from scipy.optimize import least_squares

    alpha, force, weights = (np.concatenate([data[field][data["weight"] > 0] for data in train])
                             for field in ("alpha", "force", "weight"))
    force_scale = float(np.max(np.abs(force)))
    if not force_scale:
        raise ValueError(f"{axle}: no lateral force excitation")
    # Log coordinates keep B and D positive without choosing their scale from the initial guess.
    lower = np.array([np.log(0.01), 0.5, np.log(1.0), -3.0])
    upper = np.array([np.log(1e4), 2.0, np.log(4.0 * force_scale), 1.0])

    def physical(values):
        return np.exp(values[0]), values[1], np.exp(values[2]), values[3]

    def residual(values):
        return np.sqrt(weights) * (magic_formula(alpha, *physical(values)) - force) / force_scale

    candidates = []
    for shape, curvature in ((1.1, -0.8), (1.3, 0.0), (1.7, 0.7), (1.9, -1.5)):
        initial = [np.log(1.0 / np.max(np.abs(alpha))), shape, np.log(force_scale), curvature]
        outcome = least_squares(residual, initial, bounds=(lower, upper), x_scale="jac", max_nfev=350)
        if outcome.success:
            candidates.append(outcome)
    if not candidates:
        raise ValueError(f"{axle}: no converged Magic Formula fit")
    best = min(candidates, key=lambda result: result.cost)
    singular = np.linalg.svd(best.jac, compute_uv=False)
    coefficient = physical(best.x)
    b, c, d, _ = coefficient
    return coefficient, {
        "optimizer": "scipy bounded least squares in [log(B), C, log(D), E]",
        "weighted_force_rmse_n": float(force_scale * np.linalg.norm(best.fun)),
        "initial_stiffness_n_per_rad": b * c * d,
        "active_bounds": dict(zip(COEFFICIENTS, best.active_mask.tolist())),
        "singular_values_in_fit_coordinates": singular.tolist(),
        "jacobian_condition_number": float(singular[0] / singular[-1]) if singular[-1] > 0 else None,
        "converged_starts": len(candidates),
        "bounds": dict(zip(COEFFICIENTS, zip(physical(lower), physical(upper)))),
        "force_samples": len(alpha),
    }


def qualified_models(args, limits, groups):
    import yaml

    if args.external_parameters_yaml:
        overlay = yaml.safe_load(args.external_parameters_yaml.read_text(encoding="utf-8"))["pacejka"]
        speed_limits = overlay["min_speed_mps"], overlay["max_speed_mps"]
        if not np.isfinite(speed_limits).all() or not 0 < speed_limits[0] < speed_limits[1]:
            raise ValueError("external Pacejka speed limits must be positive and ordered")
        coefficients = {}
        diagnostics = {}
        for axle, support in limits.items():
            bounds = overlay[axle]["min_slip_rad"], overlay[axle]["max_slip_rad"]
            if not np.isfinite(bounds).all() or not support[0] <= bounds[0] < 0 < bounds[1] <= support[1]:
                raise ValueError(f"{axle}: external calibrated slip domain must stay inside measured support")
            limits[axle] = bounds
            coefficients[axle] = tuple(float(overlay[axle][key]) for key in COEFFICIENTS)
            b, c, d, e = coefficients[axle]
            if not np.isfinite(coefficients[axle]).all() or not (b > 0 and 0 < c <= 2 and d > 0 and e <= 1):
                raise ValueError(f"{axle}: external Pacejka coefficients violate the runtime contract")
            diagnostics[axle] = {"initial_stiffness_n_per_rad": b * c * d}
        return overlay, coefficients, diagnostics

    coefficients = {}
    diagnostics = {}
    overlay = {"min_speed_mps": args.overlay_min_speed_mps, "max_speed_mps": args.overlay_max_speed_mps}
    for axle, bounds in limits.items():
        data = [values for (name, label), values in groups.items() if name == axle and label.startswith("train_")]
        coefficients[axle], diagnostics[axle] = fit_axle(data, axle)
        overlay[axle] = {
            **dict(zip(COEFFICIENTS, map(float, coefficients[axle]))),
            "min_slip_rad": bounds[0], "max_slip_rad": bounds[1],
        }
    return overlay, coefficients, diagnostics


def bounded_force(alpha, coefficients, support):
    finite = np.isfinite(alpha)
    filtered = alpha[finite]
    bounded = (filtered >= support[0]) & (filtered <= support[1])
    inside = finite.copy()
    inside[finite] = bounded
    values = np.full(alpha.shape, np.nan)
    values[inside] = magic_formula(alpha[inside], *coefficients)
    return values


def fitted_peak_supported(coefficients, support):
    b, c, _, e = coefficients
    scaled = b * np.asarray(support)
    phase = c * np.arctan(scaled - e * (scaled - np.arctan(scaled)))
    return dict(zip(("negative", "positive"), map(bool, np.abs(phase) >= np.pi / 2)))


def compare_forces(groups, source, limits, coefficients):
    from fit_tire_lut import evaluate

    result = {axle: {} for axle in AXLES}
    for (axle, run), data in groups.items():
        if run.startswith("train_"):
            continue
        slope = source["curves"][axle]["unrestricted_zero_intercept_linear_n_per_rad"]
        model = bounded_force(data["alpha"], coefficients[axle], limits[axle])
        common = np.isfinite(model)
        count = int(common.sum())
        total = len(model)
        result[axle][run] = {
            "available_samples": total, "common_supported_samples": count,
            "support_fraction": count / total if total else None,
            "pacejka": evaluate(data["force"][common], model[common]),
            "small_slip_linear": evaluate(data["force"][common], slope * data["alpha"][common]),
        }
    return result


def rollout_metrics(window, motion, mask, geometry):
    from vehicle_identification_dynamics import pose_error

    if not np.any(mask):
        return None
    measured = {key: values[mask] for key, values in window.items()}
    error = motion[mask, -1] - measured["y"][:, -1]
    return {
        **pose_error(measured, motion[mask], geometry),
        "vy_rmse_mps": float(np.sqrt(np.mean(error[:, 0] ** 2))),
        "yaw_rate_rmse_radps": float(np.sqrt(np.mean(error[:, 1] ** 2))),
    }


def compare_rollouts(manifests, source, limits, coefficients, overlay, args):
    from compare_tire_lut_rollout import EGO_FIELDS, force_rollout
    from fit_tire_lut import read_csv
    from vehicle_identification_dynamics import Geometry, resample, rollout, windows

    settings = source["settings"]
    geometry = Geometry(args.mass_kg, settings["lf_m"], settings["lr_m"])
    inertia = args.linear_parameters[2]
    pure_force = {axle: np.poly1d([source["curves"][axle]["unrestricted_zero_intercept_linear_n_per_rad"], 0.0])
                  for axle in AXLES}
    pacejka_force = {axle: lambda alpha, name=axle: bounded_force(alpha, coefficients[name], limits[name])
                     for axle in AXLES}
    result = {}
    for label, inputs in manifests.items():
        if label.startswith("train_"):
            continue
        ego = read_csv(Path(inputs["ego"]["path"]), EGO_FIELDS)
        gyro = read_csv(Path(inputs["imu"]["path"]), ("t", "gz"))
        data = resample(ego, gyro, geometry)
        data["mask"] = (data["gap_ok"] & (data["ego_vx"] >= settings["min_speed_mps"])
                        & (abs(data["ego_ax"]) <= settings["max_ax_mps2"])
                        & (abs(data["ego_steer_deg"]) <= settings["max_steer_deg"]))
        result[label] = {}
        for horizon in HORIZONS_S:
            summary = {"eligible_windows": 0, "speed_eligible_windows": 0, "common_supported_windows": 0,
                       "support_fraction_of_speed_eligible": None, "common_windows": dict.fromkeys(MODELS),
                       "effective_linear_all_speed_eligible": None}
            result[label][str(horizon)] = summary
            try:
                window = windows(data, horizon, args.heading_correction_deg)
            except ValueError:
                continue
            speed = window["vx"]
            keep = ((speed >= overlay["min_speed_mps"]) & (speed <= overlay["max_speed_mps"])).all(axis=1)
            summary["eligible_windows"] = len(keep)
            summary["speed_eligible_windows"] = int(keep.sum())
            if not keep.any():
                continue
            window = {key: series[keep] for key, series in window.items()}
            yaw = window["vx"] * np.tan(window["delta"]) / geometry.wheelbase_m
            models = {
                "kinematic": np.stack((geometry.lr_m * yaw, yaw), axis=-1),
                "effective_linear": rollout(window, args.linear_parameters, geometry),
                "force_linear": force_rollout(window, geometry, inertia, pure_force),
                "pacejka": force_rollout(window, geometry, inertia, pacejka_force),
            }
            common = np.logical_and.reduce([np.isfinite(trace).all(axis=(1, 2)) for trace in models.values()])
            summary["common_supported_windows"] = int(common.sum())
            summary["support_fraction_of_speed_eligible"] = float(common.mean())
            summary["common_windows"] = {key: rollout_metrics(window, motion, common, geometry)
                                         for key, motion in models.items()}
            summary["effective_linear_all_speed_eligible"] = rollout_metrics(
                window, models["effective_linear"], np.isfinite(models["effective_linear"]).all(axis=(1, 2)), geometry)
    return result, geometry


def force_plot(path, groups, source, limits, coefficients):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, panels = plt.subplots(1, 2, figsize=(11, 4.8), constrained_layout=True)
    for axis, axle in zip(panels, AXLES):
        heldout = [data for (name, label), data in groups.items() if name == axle and not label.startswith("train_")]
        alpha = np.concatenate([data["alpha"] for data in heldout])
        force = np.concatenate([data["force"] for data in heldout])
        axis.scatter(np.rad2deg(alpha), force / 1e3, s=6, c="#546b82", alpha=0.16, label="Held-out MORAI samples")
        low, high = limits[axle]
        grid = np.linspace(low, high, 300)
        axis.axvspan(*np.rad2deg([low, high]), color="#e2f2ec", zorder=-1, label="Training slip support")
        axis.plot(np.rad2deg(grid), magic_formula(grid, *coefficients[axle]) / 1e3,
                  color="#087e68", lw=2.3, label="Pacejka")
        curve = source["curves"][axle]
        slope = curve["unrestricted_zero_intercept_linear_n_per_rad"]
        axis.plot(np.rad2deg(grid), slope * grid / 1e3, "--", color="#bd531c", lw=1.7, label="Small-slip linear")
        knots = np.asarray([(row["alpha_rad"], row["fy_n"]) for row in curve["knots"]])
        axis.scatter(np.rad2deg(knots[:, 0]), knots[:, 1] / 1e3, color="#38445c", s=16,
                     label="Run-balanced training bin medians", zorder=4)
        width = max(abs(low), high)
        axis.set(title=f"{axle.title()} axle", xlabel="Signed equivalent slip (deg)", ylabel="Lateral force (kN)",
                 xlim=tuple(np.rad2deg([low - 0.25 * width, high + 0.25 * width])))
        axis.legend(loc="upper left", fontsize=8)
        axis.grid(alpha=0.22)
    figure.savefig(path, dpi=180)
    plt.close(figure)


def rollout_plot(path, cases, labels):
    import matplotlib.pyplot as plt

    figure, panels = plt.subplots(len(cases), 2, squeeze=False, figsize=(10, 2.6 * len(cases)),
                               constrained_layout=True)
    colors = ("#5d6571", "#ae3a26", "#c07b27", "#087e68")
    for row, (label, trial) in zip(panels, cases.items()):
        for axis, metric, ylabel in zip(row, ("lateral_m", "heading_deg"), ("Rear axle RMS (m)", "Heading RMS (deg)")):
            for model, color in zip(MODELS, colors):
                scores = [trial[str(h)]["common_windows"][model] for h in HORIZONS_S]
                axis.plot(HORIZONS_S, [v[metric] if v else np.nan for v in scores], "o-", color=color,
                          label=model.replace("_", " "))
            axis.set(ylabel=ylabel, xlabel="Horizon (s)", xticks=HORIZONS_S)
            axis.grid(alpha=0.24)
        counts = [f"{trial[str(h)]['common_supported_windows']}/{trial[str(h)]['speed_eligible_windows']}"
                  for h in HORIZONS_S]
        row[0].set_title(labels[label], loc="left", fontsize=10)
        row[1].set_title(f"Common / speed-eligible windows   {',  '.join(counts)}", loc="left", fontsize=10)
    panels[0, 0].legend(loc="best", fontsize=8)
    figure.savefig(path, dpi=170)
    plt.close(figure)


def fit_and_evaluate(args, source, manifests, limits, groups):
    import yaml

    overlay, coefficients, diagnostics = qualified_models(args, limits, groups)
    for axle, support in limits.items():
        diagnostics[axle]["fitted_force_peak_within_sampled_slip"] = fitted_peak_supported(coefficients[axle], support)
    forces = compare_forces(groups, source, limits, coefficients)
    rollouts, geometry = compare_rollouts(manifests, source, limits, coefficients, overlay, args)
    labels = {label: (f"PP {Path(inputs['ego']['path']).stem}" if Path(inputs["ego"]["path"]).stem != "ego"
                      else Path(inputs["ego"]["path"]).parent.name)
              for label, inputs in manifests.items() if label.startswith("holdout_")}
    labels.update({label: label for label in rollouts if label not in labels})
    write_json(args.output_dir / "pacejka_fit.json", {
        "qualification": "offline_provisional",
        "reference": "https://doi.org/10.1080/00423119208969994",
        "formula": "D*sin(C*atan(B*alpha - E*(B*alpha - atan(B*alpha))))",
        "coefficients": overlay,
        "calibration_source": (identity(args.external_parameters_yaml) if args.external_parameters_yaml else None),
        "fit_diagnostics": diagnostics, "heldout_force": forces,
        "heldout_run_labels": labels,
        "heldout_vehicle_rollout": rollouts, "geometry": vars(geometry),
        "effective_linear_cf_cr_iz": args.linear_parameters,
        "rollout_inputs": "Recorded future vx and actual steer with measured initial CG vy/yaw. Windows overlap.",
        "limitations": [
            "The equivalent axle fit assumes zero force at zero signed slip and fixed load-independent coefficients.",
            "Training uses a longitudinal acceleration limit. Longitudinal wheel slip is unmeasured.",
            "The provisional speed limits restrict offline evaluation. Continuous speed coverage requires separate verification.",
            "Saturation requires repeated measured response around the force peak.",
            "The offline evaluator scores windows that stay inside signed axle support at every integration stage.",
        ],
    })
    (args.output_dir / "pacejka_provisional.yaml").write_text(
        "# Offline trial overlay. Verify measured support and closed-loop behavior before use.\n"
        + yaml.safe_dump({"pacejka": overlay}, sort_keys=False), encoding="utf-8")
    force_plot(args.output_dir / "heldout_axle_force.png", groups, source, limits, coefficients)
    rollout_plot(args.output_dir / "heldout_vehicle_rollout.png", rollouts, labels)


def main():
    args = arguments()
    prepared = prepare(args)
    if not args.prepare_only:
        fit_and_evaluate(args, *prepared)
    print(args.output_dir / "samples.csv")


if __name__ == "__main__":
    main()
