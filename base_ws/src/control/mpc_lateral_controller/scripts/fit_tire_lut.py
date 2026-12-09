#!/usr/bin/env python3
"""Fit offline axle lateral-force curves from synchronized MORAI Ego/IMU CSVs."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator


WHEELS = ("fl", "fr", "rl", "rr")
AXLES = {"front": WHEELS[:2], "rear": WHEELS[2:]}
EGO_COLUMNS = ("t", "vx", "vy", "ax", "ay", "steer_deg", *(f"fy_{wheel}" for wheel in WHEELS))
LOAD_COLUMNS = ("fz_valid", "fz_alignment_error_s", *(f"fz_{wheel}" for wheel in WHEELS))


def positive(value):
    number = float(value)
    if not np.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("expected a positive finite value")
    return number


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", type=Path, nargs=2, action="append", metavar="CSV", required=True,
                        help="training Ego and IMU CSVs in that order; repeat for each independent run")
    parser.add_argument("--holdout", type=Path, nargs=2, action="append", metavar="CSV", required=True,
                        help="held-out Ego and IMU CSVs in that order; repeat for each independent run")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--lf-m", type=positive, required=True, help="CG to front axle")
    parser.add_argument("--lr-m", type=positive, required=True, help="CG to rear axle")
    parser.add_argument("--fy-sign", type=int, choices=(-1, 1), default=-1,
                        help="multiply native MORAI Fy by this to obtain left-positive lateral force")
    parser.add_argument("--min-speed-mps", type=positive, default=5.0)
    parser.add_argument("--max-ax-mps2", type=positive, default=1.0,
                        help="select limited longitudinal acceleration for initial lateral-force fit")
    parser.add_argument("--max-steer-deg", type=positive, default=20.0)
    parser.add_argument("--imu-max-gap-s", type=positive, default=0.08)
    parser.add_argument("--bin-width-deg", type=positive, default=0.25)
    parser.add_argument("--linear-slip-limit-deg", type=positive, default=1.0)
    parser.add_argument("--minimum-bin-samples", type=int, default=15)
    parser.add_argument("--minimum-bin-runs", type=int, default=2)
    parser.add_argument("--axle-load-edges-n", type=positive, nargs="+",
                        help="add measured-load fits for intervals between ordered edges in newtons")
    parser.add_argument("--max-load-alignment-error-s", type=positive, default=0.02)
    args = parser.parse_args()
    if args.minimum_bin_samples < 1 or not 2 <= args.minimum_bin_runs <= len(args.train):
        parser.error("bin support requires positive samples and at least two supplied training runs")
    if args.axle_load_edges_n is not None and (
        len(args.axle_load_edges_n) < 2 or np.any(np.diff(args.axle_load_edges_n) <= 0)
    ):
        parser.error("provide two or more strictly increasing axle-load edges")
    return args


def read_csv(path, required):
    data = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    fields = data.dtype.names or ()
    missing = set(required).difference(fields)
    if missing:
        raise ValueError(f"{path}: missing columns {sorted(missing)}")
    if len(data) < 3 or not np.isfinite(data["t"]).all() or np.any(np.diff(data["t"]) <= 0.0):
        raise ValueError(f"{path}: expected strictly increasing finite times")
    return data


def interpolate_yaw(ego_time, imu, max_gap):
    right = np.searchsorted(imu["t"], ego_time, side="right")
    brackets = np.clip(right, 1, len(imu) - 1)
    valid = (
        (right > 0) & (right < len(imu))
        & ((imu["t"][brackets] - imu["t"][brackets - 1]) <= max_gap)
        & np.isfinite(imu["gz"][brackets]) & np.isfinite(imu["gz"][brackets - 1])
    )
    gyro = np.interp(ego_time, imu["t"], imu["gz"])
    gyro[~valid] = np.nan
    return gyro


def load_run(ego_path, imu_path, args):
    use_loads = args.axle_load_edges_n is not None
    ego = read_csv(ego_path, EGO_COLUMNS + (LOAD_COLUMNS if use_loads else ()))
    imu = read_csv(imu_path, ("t", "gz"))
    dt_yaw = interpolate_yaw(ego["t"], imu, args.imu_max_gap_s)
    steer = np.deg2rad(ego["steer_deg"])
    base = (
        (ego["vx"] >= args.min_speed_mps) & (abs(ego["ax"]) <= args.max_ax_mps2)
        & (abs(ego["steer_deg"]) <= args.max_steer_deg) & np.isfinite(dt_yaw)
        & np.isfinite(ego["vy"]) & np.isfinite(ego["vx"])
    )
    run = {
        "t": ego["t"], "base": base, "vx": ego["vx"], "ay": ego["ay"], "steer_rad": steer,
        "front": {"alpha": steer - np.arctan2(ego["vy"] + args.lf_m * dt_yaw, ego["vx"])},
        "rear": {"alpha": -np.arctan2(ego["vy"] - args.lr_m * dt_yaw, ego["vx"])},
    }
    for name, (left, right) in AXLES.items():
        axle = run[name]
        axle["fy"] = args.fy_sign * (ego[f"fy_{left}"] + ego[f"fy_{right}"])
        axle["valid"] = base & np.isfinite(axle["alpha"]) & np.isfinite(axle["fy"])
        optional_slips = (f"slip_{left}", f"slip_{right}")
        if all(field in ego.dtype.names for field in optional_slips):
            raw = np.concatenate([ego[field][axle["valid"]] for field in optional_slips])
            raw = raw[np.isfinite(raw)]
            axle["native_slip_nonnegative_fraction"] = float(np.mean(raw >= 0)) if len(raw) else None
        if use_loads:
            axle["fz"] = ego[f"fz_{left}"] + ego[f"fz_{right}"]
            axle["fz_valid"] = (
                (ego["fz_valid"] == 1.0) & (abs(ego["fz_alignment_error_s"]) <= args.max_load_alignment_error_s)
                & np.isfinite(axle["fz"]) & (ego[f"fz_{left}"] > 0.0) & (ego[f"fz_{right}"] > 0.0)
            )
    return run


def mask_for(axle, load_bin):
    valid = axle["valid"].copy()
    if load_bin is not None:
        lo, hi = load_bin
        valid &= axle["fz_valid"] & (axle["fz"] >= lo) & (axle["fz"] < hi)
    return valid


def training_points(runs, name, load_bin):
    dataset = []
    for run in runs.values():
        axle = run[name]
        mask = mask_for(axle, load_bin)
        dataset.append((axle["alpha"][mask], axle["fy"][mask]))
    return dataset


def fit_curve(dataset, args):
    width = np.deg2rad(args.bin_width_deg)
    bins = [np.floor(alpha / width + 0.5).astype(int) for alpha, _ in dataset]
    possible = sorted(set(np.concatenate(bins)))
    support = {}
    for key in possible:
        by_run = [force[run_bins == key] for (_, force), run_bins in zip(dataset, bins)]
        sizes = [len(values) for values in by_run]
        n_runs = sum(size > 0 for size in sizes)
        n_samples = sum(sizes)
        if n_runs >= args.minimum_bin_runs and n_samples >= args.minimum_bin_samples:
            support[key] = {
                "alpha_rad": float(key * width), "fy_n": float(np.median([
                    np.median(values) for values in by_run if len(values)
                ])),
                "samples": n_samples, "independent_runs": n_runs,
            }
    # Keep the contiguous signed support through zero. Prediction outside it is undefined.
    if not {-1, 0, 1}.issubset(support):
        return {"all_supported_bins": list(support.values()), "knots": [], "status": "insufficient_signed_support"}
    low = high = 0
    while low - 1 in support:
        low -= 1
    while high + 1 in support:
        high += 1
    knots = [support[key] for key in range(low, high + 1)]
    alpha = np.concatenate([item[0] for item in dataset])
    force = np.concatenate([item[1] for item in dataset])
    small = abs(alpha) <= np.deg2rad(args.linear_slip_limit_deg)
    norm = np.sum(alpha[small] ** 2)
    slope = float(np.sum(alpha[small] * force[small]) / norm) if norm > 0.0 else None
    spline = PchipInterpolator([row["alpha_rad"] for row in knots], [row["fy_n"] for row in knots],
                              extrapolate=False)
    for row in knots:
        row["derivative_n_per_rad"] = float(spline.derivative()(row["alpha_rad"]))
    return {
        "status": "offline_fit", "knots": knots, "all_supported_bins": list(support.values()),
        "unrestricted_zero_intercept_linear_n_per_rad": slope,
        "linear_fit_samples": int(np.count_nonzero(small)), "training_samples": len(alpha),
    }


def evaluate(force, prediction):
    if not len(force):
        return None
    error = prediction - force
    return {
        "rmse_n": float(np.sqrt(np.mean(error ** 2))), "mae_n": float(np.mean(abs(error))),
        "bias_n": float(np.mean(error)), "p95_absolute_error_n": float(np.percentile(abs(error), 95)),
    }


def compare(name, axle, run, curve, load_bin):
    rows = []
    metrics = {}
    for label, series in run.items():
        values = series[axle]
        keep = mask_for(values, load_bin)
        slip = values["alpha"][keep]
        target = values["fy"][keep]
        measurement_time = series["t"][keep]
        n_supported = 0
        outcome = {"available_samples": len(slip)}
        if curve["knots"]:
            table = PchipInterpolator([row["alpha_rad"] for row in curve["knots"]],
                                      [row["fy_n"] for row in curve["knots"]], extrapolate=False)
            nonlinear = table(slip)
            linear = slip * curve["unrestricted_zero_intercept_linear_n_per_rad"]
            supported = np.isfinite(nonlinear)
            n_supported = int(np.count_nonzero(supported))
            outcome.update(
                linear=evaluate(target[supported], linear[supported]),
                nonlinear=evaluate(target[supported], nonlinear[supported]),
            )
            rows.extend((name, label, time, alpha, measured, baseline, lut if inside else "", int(inside))
                        for time, alpha, measured, baseline, lut, inside in zip(
                            measurement_time, slip, target, linear, nonlinear, supported))
        outcome.update(
            supported_samples=n_supported,
            support_fraction=n_supported / len(slip) if len(slip) else None,
        )
        metrics[label] = outcome
    return metrics, rows


def make_plot(path, report, holdout):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, plots = plt.subplots(1, 2, figsize=(12, 5), constrained_layout=True)
    for axle, axis in zip(AXLES, plots):
        curve = report["curves"][axle]
        for label, series in holdout.items():
            item = series[axle]
            mask = item["valid"]
            axis.scatter(np.rad2deg(item["alpha"][mask]), item["fy"][mask], s=5, alpha=0.2, label=label)
        if curve["knots"]:
            alpha = np.asarray([knot["alpha_rad"] for knot in curve["knots"]])
            force = [knot["fy_n"] for knot in curve["knots"]]
            points = np.linspace(alpha[0], alpha[-1], 250)
            axis.plot(np.rad2deg(points), PchipInterpolator(alpha, force)(points), label="LUT", color="black")
            axis.plot(np.rad2deg(points), curve["unrestricted_zero_intercept_linear_n_per_rad"] * points,
                      "--", label="Small-slip linear", color="tab:red")
            axis.axvspan(*np.rad2deg(alpha[[0, -1]]), color="0.92", zorder=-1)
        axis.set(title=f"{axle.title()} axle", xlabel="Signed equivalent slip (deg)", ylabel="Lateral force (N)")
        axis.legend()
        axis.grid(alpha=0.25)
    figure.suptitle("MORAI held-out axle force and measured training support")
    figure.savefig(path, dpi=170)
    plt.close(figure)


def identities(split, pairs, seen):
    runs = []
    for idx, (ego, imu) in enumerate(pairs, start=1):
        sources = {}
        for name, path in (("ego", ego.resolve()), ("imu", imu.resolve())):
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest in seen:
                raise ValueError(f"{path}: CSV content already used for {seen[digest]}")
            sources[name] = {"path": str(path), "sha256": digest}
            seen[digest] = f"{split}_{idx}/{name}"
        runs.append((f"{split}_{idx}", sources, ego, imu))
    return runs


def diagnostic(run):
    front = run["front"]
    rear = run["rear"]
    body_force = front["fy"] * np.cos(run["steer_rad"]) + rear["fy"]
    mask = front["valid"] & rear["valid"] & np.isfinite(run["ay"])
    acceleration = run["ay"][mask]
    force = body_force[mask]
    corr = float(np.corrcoef(acceleration, force)[0, 1]) if (
        len(force) >= 3 and np.std(force) > 0 and np.std(acceleration) > 0
    ) else None
    return {
        "valid_dual_axle_samples": int(np.count_nonzero(mask)),
        "recorded_ay_vs_reconstructed_body_fy_correlation": corr,
        "native_slip_nonnegative_fraction": {name: run[name].get("native_slip_nonnegative_fraction")
                                             for name in AXLES},
    }


def main():
    args = arguments()
    seen = {}
    specs = {split: identities(split, pairs, seen)
             for split, pairs in (("train", args.train), ("holdout", args.holdout))}
    runs = {split: {label: load_run(ego, imu, args) for label, _, ego, imu in entries}
            for split, entries in specs.items()}
    report = {
        "schema_version": 1, "status": "exploratory_offline_only",
        "model_input": "signed equivalent axle slip reconstructed from CG velocity, gyro and applied steer",
        "model_output": "left-positive, summed native axle wheel lateral forces",
        "limitations": [
            "No extrapolation, combined-slip forces, or production controller validation.",
            "Front wheel summation assumes equivalent steer and does not close full body force or yaw moment.",
            "Training support requires counts across independent run inputs; sample counts are serially correlated.",
            "The fit restricts longitudinal acceleration but does not prove near-zero longitudinal wheel slip.",
        ],
        "settings": {key: value for key, value in vars(args).items() if key not in {"train", "holdout", "output_dir"}},
        "inputs": {label: sources for entries in specs.values() for label, sources, _, _ in entries},
        "input_diagnostics": {label: diagnostic(run) for split in runs.values() for label, run in split.items()},
        "curves": {},
        "holdout": {},
    }
    load_bins = list(zip(args.axle_load_edges_n[:-1], args.axle_load_edges_n[1:])) if args.axle_load_edges_n else []
    load_bins.insert(0, None)
    rows = []
    for axle in AXLES:
        for load_bin in load_bins:
            name = axle if load_bin is None else f"{axle}_{load_bin[0]:g}_{load_bin[1]:g}N"
            curve = fit_curve(training_points(runs["train"], axle, load_bin), args)
            curve["load_bin_n_left_closed_right_open"] = load_bin
            report["curves"][name] = curve
            report["holdout"][name], predictions = compare(name, axle, runs["holdout"], curve, load_bin)
            rows.extend(predictions)
    args.output_dir.mkdir(parents=True, exist_ok=False)
    (args.output_dir / "tire_model_fit.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    with (args.output_dir / "holdout_force_predictions.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("curve", "run", "t_s", "alpha_rad", "measured_fy_n", "linear_fy_n", "lut_fy_n", "supported"))
        writer.writerows(rows)
    make_plot(args.output_dir / "heldout_axle_force.png", report, runs["holdout"])
    for axle, scores in report["holdout"].items():
        print(axle, json.dumps(scores, allow_nan=False))


if __name__ == "__main__":
    main()
