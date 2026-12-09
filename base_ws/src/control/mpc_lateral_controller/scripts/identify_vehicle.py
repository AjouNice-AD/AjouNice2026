#!/usr/bin/env python3
"""Read sealed PP rosbag files and reproduce the offline MPC vehicle checks."""

import argparse
import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import lfilter, savgol_filter

from vehicle_identification_dynamics import DT, Geometry, identify


WHEELS = ("fl", "fr", "rl", "rr")
TOPIC_SCHEMA = {
    "/ctrl_cmd": ("cmd", ("t", "delta_cmd_rad", "pedal_accel", "pedal_brake")),
    "/Ego_topic": ("ego", (
        "t", "stamp", "x", "y", "z", "heading_deg", "vx", "vy", "ax", "ay", "steer_deg",
        *(f"fy_{wheel}" for wheel in WHEELS),
        *(f"slip_{wheel}" for wheel in WHEELS),
        *(f"stiffness_{wheel}" for wheel in WHEELS),
    )),
    "/sensor/imu": ("imu", ("t", "stamp", "gx", "gy", "gz", "ax", "ay", "az")),
}
TRAIN_LABELS = ("01", "03")
HOLDOUT_LABEL = "05"
GRAVITY = 9.80665


def positive_finite(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise argparse.ArgumentTypeError("expected a positive finite value")
    return number


def arguments():
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog=(
            "Output includes fit.json, dynamic_fit.json, inputs.json and extracted CSVs. "
            "Run with ROS1 Python rosbag, NumPy and SciPy installed. "
            "Use OPENBLAS_NUM_THREADS=1 to limit CPU load. "
            "Output labels 01, 03 and 05 refer to fit bag 1, fit bag 2 and the holdout bag."
        ),
    )
    parser.add_argument("--train-bag", type=Path, action="append", required=True, metavar="BAG",
                        help="sealed .bag path to use for fitting, specified exactly twice")
    parser.add_argument("--holdout-bag", type=Path, required=True, metavar="BAG",
                        help="separate sealed .bag path used only for scoring")
    parser.add_argument("--output-dir", type=Path, required=True,
                        help="directory for data and reports")
    parser.add_argument("--command-publisher", default="/longi_pi_autoware",
                        help="callerid of the accepted /ctrl_cmd publisher")
    parser.add_argument("--wheelbase-m", type=positive_finite, default=3.0)
    parser.add_argument("--front-axle-load-n", type=positive_finite, default=8109.0,
                        help="measured parked front axle load, original sample by default")
    parser.add_argument("--rear-axle-load-n", type=positive_finite, default=10589.0,
                        help="measured parked rear axle load, original sample by default")
    parser.add_argument("--heading-correction-deg", type=float, default=-1.347,
                        help="additive correction to MORAI heading (degrees)")
    args = parser.parse_args()
    if len(args.train_bag) != 2:
        parser.error("--train-bag is required exactly twice")
    if not math.isfinite(args.heading_correction_deg):
        parser.error("--heading-correction-deg must be finite")
    paths = [path.resolve() for path in (*args.train_bag, args.holdout_bag)]
    if any(path.suffix != ".bag" or not path.is_file() for path in paths):
        parser.error("all inputs must be existing sealed .bag files")
    if len(set(paths)) != 3:
        parser.error("the two fit bags and the holdout bag must be distinct")
    return parser, args, dict(zip((*TRAIN_LABELS, HOLDOUT_LABEL), paths))


def topic_row(topic, message, stamp, base):
    time = stamp.to_sec() - base
    if topic == "/ctrl_cmd":
        return time, message.steering, message.accel, message.brake

    header_time = message.header.stamp.to_sec() - base
    if topic == "/Ego_topic":
        return (
            time, header_time, message.position.x, message.position.y, message.position.z,
            message.heading, message.velocity.x, message.velocity.y,
            message.acceleration.x, message.acceleration.y, message.wheel_angle,
            *(getattr(message, f"tire_lateral_force_{wheel}") for wheel in WHEELS),
            *(getattr(message, f"side_slip_angle_{wheel}") for wheel in WHEELS),
            *(getattr(message, f"tire_cornering_stiffness_{wheel}") for wheel in WHEELS),
        )
    return (
        time, header_time, message.angular_velocity.x, message.angular_velocity.y,
        message.angular_velocity.z, message.linear_acceleration.x,
        message.linear_acceleration.y, message.linear_acceleration.z,
    )


def extract(path, command_publisher):
    import rosbag

    rows = {topic: [] for topic in TOPIC_SCHEMA}
    accepted_publishers = (command_publisher, command_publisher.encode())
    try:
        with rosbag.Bag(str(path), "r") as bag:
            base = bag.get_start_time()
            for topic, message, stamp, connection in bag.read_messages(
                topics=list(TOPIC_SCHEMA), return_connection_header=True,
            ):
                if topic == "/ctrl_cmd" and connection.get("callerid") not in accepted_publishers:
                    continue
                try:
                    rows[topic].append(topic_row(topic, message, stamp, base))
                except AttributeError as error:
                    raise ValueError(f"{path}: unexpected message fields on {topic}: {error}") from error
    except rosbag.ROSBagException as error:
        raise ValueError(f"{path}: cannot read sealed bag: {error}") from error

    samples = {}
    counts = {}
    for topic, (label, columns) in TOPIC_SCHEMA.items():
        counts[topic] = len(rows[topic])
        if counts[topic] < 2:
            detail = f" from {command_publisher}" if topic == "/ctrl_cmd" else ""
            raise ValueError(f"{path}: missing or insufficient {topic}{detail} samples")
        data = np.asarray(rows[topic], dtype=[(column, "f8") for column in columns])
        samples[label] = data[np.argsort(data["t"])]
    return samples, {"path": str(path), "bag_start_unix_s": base, "selected_messages": counts}


def resample(samples, heading_correction_deg):
    start = max(series["t"][0] for series in samples.values()) + 1.0
    end = min(series["t"][-1] for series in samples.values()) - 1.0
    grid = np.arange(start, end, DT)
    if len(grid) < 21:
        raise ValueError("insufficient overlapping Ego, IMU and command data")
    signals = {"t": grid}
    for label, series in samples.items():
        for name in series.dtype.names:
            if name in ("t", "stamp"):
                continue
            value = series[name]
            if name == "heading_deg":
                name = "heading_rad"
                value = np.unwrap(np.deg2rad(value + heading_correction_deg))
            signals[f"{label}_{name}"] = np.interp(grid, series["t"], value)

    heading = signals["ego_heading_rad"]
    dx = savgol_filter(signals["ego_x"], 15, 2, deriv=1, delta=DT)
    dy = savgol_filter(signals["ego_y"], 15, 2, deriv=1, delta=DT)
    signals.update({
        "vx_position": dx * np.cos(heading) + dy * np.sin(heading),
        "vy_position": -dx * np.sin(heading) + dy * np.cos(heading),
        "r_heading": savgol_filter(heading, 15, 2, deriv=1, delta=DT),
        "r": savgol_filter(signals["imu_gz"], 15, 2),
        "rdot": savgol_filter(signals["imu_gz"], 21, 2, deriv=1, delta=DT),
        "cmd_delta": signals["cmd_delta_cmd_rad"],
        "delta": np.deg2rad(signals["ego_steer_deg"]),
        "moving": signals["ego_vx"] > 4.0,
    })
    signals["actuator_mask"] = signals["moving"] & (np.abs(signals["cmd_delta"]) < 0.4)
    if np.count_nonzero(signals["actuator_mask"]) < 4:
        raise ValueError("insufficient moving samples in the actuator fit range")
    return signals


def actuator(signals, params):
    gain, bias, delay, tau = params
    time = signals["t"]
    delayed_cmd = np.interp(time - delay, time, signals["cmd_delta"])
    decay = np.exp(-DT / max(tau, 1e-4))
    return lfilter([1 - decay], [1, -decay], gain * delayed_cmd + bias)


def fit_actuator(trials):
    def residual(params):
        return np.concatenate([
            (actuator(trial, params) - trial["delta"])[trial["actuator_mask"]]
            for trial in trials
        ])

    return least_squares(
        residual, [1.0, 0.0, 0.06, 0.04],
        bounds=([0.5, -0.04, 0.0, 0.001], [1.5, 0.04, 0.25, 0.30]),
        loss="soft_l1", f_scale=np.deg2rad(0.4),
    ).x


def rms(values):
    return float(np.sqrt(np.mean(values * values)))


def corr(u, v, mask):
    first, second = u[mask], v[mask]
    if len(first) < 2 or np.std(first) == 0 or np.std(second) == 0:
        return None
    return float(np.corrcoef(first, second)[0, 1])


def axle_slopes(signals, geometry, use_position):
    speed = np.maximum(signals["ego_vx"], 1.0)
    yaw_rate = signals["r"]
    # Reproduce both rear-axle hypotheses with the originally logged forces.
    # The effective dynamic fit separately converts MORAI force signs.
    rear_vy = signals["vy_position"] if use_position else signals["ego_vy"]
    cg_vy = rear_vy + geometry.lr_m * yaw_rate
    alpha_front = signals["delta"] - np.arctan2(cg_vy + geometry.lf_m * yaw_rate, speed)
    alpha_rear = -np.arctan2(cg_vy - geometry.lr_m * yaw_rate, speed)
    force_front = signals["ego_fy_fl"] + signals["ego_fy_fr"]
    force_rear = signals["ego_fy_rl"] + signals["ego_fy_rr"]
    base = (speed > 5.0) & (abs(signals["ego_ax"]) < 1.0) & (abs(signals["delta"]) < np.deg2rad(12))

    def regression(x, y, mask, guess, scale):
        count = int(np.count_nonzero(mask))
        if count < 3:
            return [count, None, None, None]
        params = least_squares(
            lambda b: b[0] * x[mask] + b[1] - y[mask],
            [guess, 0.0], loss="soft_l1", f_scale=scale,
        ).x
        return [count, *map(float, params), corr(x, y, mask)]

    def axle(alpha, force):
        mask = base & (abs(alpha) > np.deg2rad(0.35)) & (abs(alpha) < np.deg2rad(3.0))
        return regression(alpha, force, mask, 100000.0, 150.0)

    moment = geometry.lf_m * (force_front * np.cos(signals["delta"])) - geometry.lr_m * force_rear
    mask = base & (abs(signals["rdot"]) > 0.04)
    return {
        "front": axle(alpha_front, force_front),
        "rear": axle(alpha_rear, force_rear),
        "raw_yaw_moment": regression(signals["rdot"], moment, mask, 3000.0, 400.0),
    }


def position_and_actuator_report(samples, geometry, heading_correction_deg):
    signals = {
        run: resample(data, heading_correction_deg) for run, data in samples.items()
    }
    params = fit_actuator([signals[run] for run in TRAIN_LABELS])
    run_report = {}
    for run, data in signals.items():
        moving, steer = data["moving"], data["actuator_mask"]
        difference = data["vy_position"] - data["ego_vy"]
        predictor = np.column_stack([data["r"][moving], np.ones(np.count_nonzero(moving))])
        lever = np.linalg.lstsq(predictor, difference[moving], rcond=None)[0]
        run_report[run] = {
            "imu_yaw_rate_vs_heading_corr": corr(data["r"], data["r_heading"], moving),
            "vx_raw_vs_position_corr": corr(data["vx_position"], data["ego_vx"], moving),
            "vy_raw_vs_position_corr": corr(data["vy_position"], data["ego_vy"], moving),
            "vy_position_minus_raw_vs_yaw_rate_m_and_intercept": lever.tolist(),
            "vy_position_minus_raw_rmse": rms(difference[moving]),
            "steering_fit_rms_deg": float(np.rad2deg(rms((actuator(data, params) - data["delta"])[steer]))),
            "steering_zero_lag_rms_deg": float(np.rad2deg(rms((data["cmd_delta"] - data["delta"])[steer]))),
            "axle_slopes_with_raw_as_rear": axle_slopes(data, geometry, False),
            "axle_slopes_with_pose_derivative_as_rear": axle_slopes(data, geometry, True),
        }
    return {
        "mass_from_parked_sample_kg": geometry.mass_kg,
        "lf_from_parked_sample_m": geometry.lf_m,
        "lr_from_parked_sample_m": geometry.lr_m,
        "actuator_fit_train_01_03": {
            name: float(value) for name, value in zip(("gain", "bias_rad", "delay_s", "tau_s"), params)
        },
        "runs": run_report,
    }


def write_results(directory, samples, reports):
    # Complete the numerical work and serialize all outputs before replacing prior reports.
    directory.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".identify-", dir=directory) as temporary:
        staged = Path(temporary)
        for run, data in samples.items():
            for label, rows in data.items():
                with (staged / f"{run}_{label}.csv").open("w", newline="") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(rows.dtype.names)
                    writer.writerows(rows)
        for name, report in reports.items():
            (staged / name).write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        for path in staged.iterdir():
            path.replace(directory / path.name)


def main():
    parser, args, bag_paths = arguments()
    total = args.front_axle_load_n + args.rear_axle_load_n
    lf = args.wheelbase_m * args.rear_axle_load_n / total
    geometry = Geometry(total / GRAVITY, lf, args.wheelbase_m - lf)
    inputs = {
        "train_runs": list(TRAIN_LABELS),
        "held_out_run": HOLDOUT_LABEL,
        "sample_dt_s": DT,
        "timestamps": "bag record time relative to each bag start; headers retained in CSVs",
        "heading_correction_deg": args.heading_correction_deg,
        "command_publisher": args.command_publisher,
        "front_axle_load_n": args.front_axle_load_n,
        "rear_axle_load_n": args.rear_axle_load_n,
        "wheelbase_m": args.wheelbase_m,
        "runs": {},
    }
    samples = {}
    try:
        for run, path in bag_paths.items():
            samples[run], inputs["runs"][run] = extract(path, args.command_publisher)
            print(f"{run} {path.name}: {inputs['runs'][run]['selected_messages']}", flush=True)
        fit = position_and_actuator_report(samples, geometry, args.heading_correction_deg)
        dynamics = identify(samples, TRAIN_LABELS, HOLDOUT_LABEL, geometry, args.heading_correction_deg)
        write_results(args.output_dir, samples, {
            "inputs.json": inputs,
            "fit.json": fit,
            "dynamic_fit.json": dynamics,
        })
    except (ValueError, OSError, ImportError) as error:
        parser.exit(1, f"Vehicle identification failed: {error}\n")

    print(json.dumps({
        "output_dir": str(args.output_dir.resolve()),
        "actuator_fit": fit["actuator_fit_train_01_03"],
        "effective_dynamics_fit": dynamics["rollout_fit"]["parameters"],
        "held_out_rollout": dynamics["per_run"][HOLDOUT_LABEL]["contemporaneous_0_5s_rollout"],
    }, indent=2))


if __name__ == "__main__":
    main()
