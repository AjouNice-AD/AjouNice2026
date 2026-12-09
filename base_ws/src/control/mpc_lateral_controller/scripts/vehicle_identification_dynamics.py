"""Offline effective linear bicycle fits from measured steering and vehicle motion.

The force and time-offset checks are model diagnostics. They do not certify
physical inertia, stiffness, or closed-loop controller performance.
"""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import savgol_filter


DT = 0.02
SCALES = np.array([0.06, 0.025])
PARAMETER_SCALES = np.array([2e5, 4e5, 3500.0])
BOUNDS = (np.array([3e4, 3e4, 750.0]), np.array([8e5, 1e6, 12000.0]))


@dataclass(frozen=True)
class Geometry:
    mass_kg: float
    lf_m: float
    lr_m: float

    @property
    def wheelbase_m(self):
        return self.lf_m + self.lr_m


def rms(values):
    return np.sqrt(np.mean(values * values, axis=0))


def scalar_fit(x, y, scale):
    if len(x) < 3 or np.std(x) == 0 or np.std(y) == 0:
        raise ValueError("a force or moment regression has insufficient excitation")
    result = least_squares(
        lambda coefficients: coefficients[0] * x + coefficients[1] - y,
        [float(np.std(y) / np.std(x)), 0.0],
        loss="soft_l1",
        f_scale=scale,
        x_scale="jac",
    )
    return {
        "sample_count": len(x),
        "slope": float(result.x[0]),
        "intercept": float(result.x[1]),
        "corr": float(np.corrcoef(x, y)[0, 1]),
        "rmse": float(rms(result.fun)),
    }


def resample(ego, imu, geometry):
    start = max(ego["t"][0], imu["t"][0]) + 1.0
    end = min(ego["t"][-1], imu["t"][-1]) - 1.0
    times = np.arange(start, end, DT)
    if len(times) < 21:
        raise ValueError("insufficient overlapping Ego and IMU samples for the dynamic fit")

    def interpolate(source, name):
        return np.interp(times, source["t"], source[name])

    def within_gap(source):
        right = np.searchsorted(source["t"], times).clip(1, len(source) - 1)
        return source["t"][right] - source["t"][right - 1] <= 0.08

    data = {
        f"ego_{name}": interpolate(ego, name)
        for name in ego.dtype.names if name not in {"stamp", "t"}
    }
    data.update({
        "t": times,
        "r": savgol_filter(interpolate(imu, "gz"), 9, 2),
        "gap_ok": within_gap(ego) & within_gap(imu),
        "vy": savgol_filter(data["ego_vy"], 7, 2),
        "delta": np.deg2rad(data["ego_steer_deg"]),
        # MORAI force coordinates map to negative ROS body y.
        "ff_measured": -data["ego_fy_fl"] - data["ego_fy_fr"],
        "fr_measured": -data["ego_fy_rl"] - data["ego_fy_rr"],
    })
    speed = np.maximum(data["ego_vx"], 1.0)
    data["af"] = data["delta"] - (data["vy"] + geometry.lf_m * data["r"]) / speed
    data["ar"] = -(data["vy"] - geometry.lr_m * data["r"]) / speed
    data["mask"] = (
        data["gap_ok"]
        & (data["ego_vx"] >= 5.0)
        & (abs(data["delta"]) <= np.deg2rad(14))
        & (abs(data["ego_ax"]) <= 2.0)
        & (abs(data["af"]) <= np.deg2rad(3.5))
        & (abs(data["ar"]) <= np.deg2rad(3.5))
    )
    return data


def windows(data, horizon_s, heading_correction_deg, strict=False, steer_time_offset_s=0.0):
    length = round(horizon_s / DT)
    starts = np.arange(0, len(data["t"]) - length - 1, 4)
    indices = starts[:, None] + np.arange(length + 1)[None, :]
    eligible = data["mask"]
    if strict:
        eligible = eligible & (abs(data["ego_ax"]) <= 1.0) & (abs(data["delta"]) <= np.deg2rad(10))
    indices = indices[np.all(eligible[indices], axis=1)]
    if len(indices) == 0:
        raise ValueError(f"no eligible {horizon_s:g}-second small-slip windows")
    delta = np.interp(data["t"] + steer_time_offset_s, data["t"], data["delta"])
    return {
        "y": np.stack((data["vy"][indices], data["r"][indices]), axis=-1),
        "vx": data["ego_vx"][indices],
        "delta": delta[indices],
        "xy": np.stack((data["ego_x"][indices], data["ego_y"][indices]), axis=-1),
        "heading": np.deg2rad(data["ego_heading_deg"][indices] + heading_correction_deg),
    }


def rollout(window, params, geometry):
    cf, cr, iz = params
    mass = geometry.mass_kg
    lf, lr = geometry.lf_m, geometry.lr_m
    state = window["y"][:, 0, :].copy()
    trace = np.empty_like(window["y"])
    trace[:, 0, :] = state
    # Trapezoidal step at midpoint-held measured steering and forward speed.
    half_dt = DT / 2.0
    moment = lr * cr - lf * cf
    for k in range(window["vx"].shape[1] - 1):
        speed = 0.5 * (window["vx"][:, k] + window["vx"][:, k + 1])
        steer = 0.5 * (window["delta"][:, k] + window["delta"][:, k + 1])
        a11 = -(cf + cr) / (mass * speed)
        a12 = moment / (mass * speed) - speed
        a21 = moment / (iz * speed)
        a22 = -(lf * lf * cf + lr * lr * cr) / (iz * speed)
        q1 = (1 + half_dt * a11) * state[:, 0] + half_dt * a12 * state[:, 1] + DT * cf / mass * steer
        q2 = half_dt * a21 * state[:, 0] + (1 + half_dt * a22) * state[:, 1] + DT * lf * cf / iz * steer
        m11, m12 = 1 - half_dt * a11, -half_dt * a12
        m21, m22 = -half_dt * a21, 1 - half_dt * a22
        determinant = m11 * m22 - m12 * m21
        state = np.stack(
            ((m22 * q1 - m12 * q2) / determinant, (-m21 * q1 + m11 * q2) / determinant),
            axis=1,
        )
        trace[:, k + 1, :] = state
    return trace


def fit_rollout(windows_by_run, geometry, fixed_iz=None, guess=PARAMETER_SCALES,
                scales=SCALES, fix_stiffness=False):
    def parameters(values):
        if fix_stiffness:
            return np.r_[guess[:2], values[0] * PARAMETER_SCALES[2]]
        if fixed_iz is not None:
            return np.r_[values * PARAMETER_SCALES[:2], fixed_iz]
        return values * PARAMETER_SCALES

    def residual(values):
        params = parameters(values)
        return np.concatenate([
            ((rollout(window, params, geometry) - window["y"])[:, 1:, :] / scales).ravel()
            for window in windows_by_run
        ])

    bounds = tuple(bound / PARAMETER_SCALES for bound in BOUNDS)
    free = slice(2, 3) if fix_stiffness else slice(0, 3 if fixed_iz is None else 2)
    result = least_squares(
        residual, (guess / PARAMETER_SCALES)[free],
        bounds=tuple(bound[free] for bound in bounds),
        loss="soft_l1", f_scale=1.0, max_nfev=55,
    )
    return {
        "parameters": parameters(result.x).tolist(),
        "boundary_flags": result.active_mask.tolist(),
        "scaled_robust_cost_per_residual": float(result.cost / len(result.fun)),
        "scaled_jacobian_singular_values": np.linalg.svd(result.jac, compute_uv=False).tolist(),
        "success": bool(result.success),
    }


def pose_error(window, cg_motion, geometry):
    yaw_rate = cg_motion[:, :, 1]
    rear_vy = cg_motion[:, :, 0] - geometry.lr_m * yaw_rate
    increments = DT * 0.5 * (yaw_rate[:, 1:] + yaw_rate[:, :-1])
    heading = window["heading"][:, 0, None] + np.cumsum(increments, axis=1)
    midpoint_heading = heading - increments / 2
    midpoint_vx = 0.5 * (window["vx"][:, 1:] + window["vx"][:, :-1])
    midpoint_vy = 0.5 * (rear_vy[:, 1:] + rear_vy[:, :-1])
    dx = DT * np.sum(
        midpoint_vx * np.cos(midpoint_heading) - midpoint_vy * np.sin(midpoint_heading), axis=1
    )
    dy = DT * np.sum(
        midpoint_vx * np.sin(midpoint_heading) + midpoint_vy * np.cos(midpoint_heading), axis=1
    )
    ex = dx - (window["xy"][:, -1, 0] - window["xy"][:, 0, 0])
    ey = dy - (window["xy"][:, -1, 1] - window["xy"][:, 0, 1])
    reference_heading = window["heading"][:, -1]
    heading_error = heading[:, -1] - reference_heading
    lateral = -ex * np.sin(reference_heading) + ey * np.cos(reference_heading)
    return {
        "xy_m": float(rms(np.hypot(ex, ey))),
        "lateral_m": float(rms(lateral)),
        "heading_deg": float(np.rad2deg(rms(np.arctan2(np.sin(heading_error), np.cos(heading_error))))),
    }


def score(window, params, geometry):
    measured = window["y"]
    prediction = rollout(window, params, geometry)
    error = prediction - measured
    kinematic_rate = window["vx"] * np.tan(window["delta"]) / geometry.wheelbase_m
    kinematic = np.stack((geometry.lr_m * kinematic_rate, kinematic_rate), axis=-1)
    persistence = measured[:, 0:1, :] - measured
    return {
        "n_windows": len(measured),
        "horizon_s": DT * (measured.shape[1] - 1),
        "motion_rmse_vy_mps_yaw_radps": rms(error[:, 1:, :].reshape(-1, 2)).tolist(),
        "terminal_rmse_vy_mps_yaw_radps": rms(error[:, -1, :]).tolist(),
        "kinematic_terminal_rmse": rms((kinematic - measured)[:, -1, :]).tolist(),
        "persistence_terminal_rmse": rms(persistence[:, -1, :]).tolist(),
        "mean_error_terminal_vy_mps_yaw_radps": error[:, -1, :].mean(axis=0).tolist(),
        "terminal_rear_pose_error_dynamic": pose_error(window, prediction, geometry),
        "terminal_rear_pose_error_kinematic": pose_error(window, kinematic, geometry),
    }


def force_moment_lever_fit(data, geometry):
    y_front = data["ff_measured"] * np.cos(data["delta"])
    y_total = y_front + data["fr_measured"]
    rdot = savgol_filter(data["r"], 13, 2, deriv=1, delta=DT)
    use = data["mask"] & (abs(rdot) > 0.04) & (abs(data["ego_ax"]) <= 1.0)
    if np.count_nonzero(use) < 3:
        raise ValueError("insufficient yaw acceleration to check the axle moment balance")
    # Test the front lever arm implied by the two measured axle forces.
    target = geometry.wheelbase_m * data["fr_measured"][use]
    result = least_squares(
        lambda parameters: parameters[0] * y_total[use]
        - parameters[1] * rdot[use] + parameters[2] - target,
        [geometry.lf_m, 3500.0, 0.0], loss="soft_l1", f_scale=300.0, x_scale="jac",
    )
    return {
        "n": int(np.sum(use)),
        "free_lf_m": float(result.x[0]),
        "free_iz_kg_m2": float(result.x[1]),
        "bias_Nm": float(result.x[2]),
        "rmse_Nm": float(rms(result.fun)),
    }


def force_slopes(data, geometry):
    output = {}
    for name, slip, force in (("front", "af", "ff_measured"), ("rear", "ar", "fr_measured")):
        use = data["mask"] & (abs(data[slip]) > np.deg2rad(0.35)) & (abs(data["ego_ax"]) <= 1)
        output[name] = scalar_fit(data[slip][use], data[force][use], 160.0)
    cos_steer = np.cos(data["delta"])
    moment = (
        geometry.lf_m * data["ff_measured"] * cos_steer
        - geometry.lr_m * data["fr_measured"]
    )
    force = data["ff_measured"] * cos_steer + data["fr_measured"]
    rdot = savgol_filter(data["r"], 13, 2, deriv=1, delta=DT)
    expected_ay = savgol_filter(data["vy"], 13, 2, deriv=1, delta=DT) + data["ego_vx"] * data["r"]
    use = data["mask"] & (abs(rdot) > 0.04)
    output["yaw_moment_vs_rdot"] = scalar_fit(rdot[use], moment[use], 350.0)
    use = data["mask"] & (abs(expected_ay) > 0.3)
    output["fy_vs_cg_ay"] = scalar_fit(expected_ay[use], force[use], 180.0)
    return output


def integrals(data, duration_s, geometry):
    length = round(duration_s / DT)
    starts = np.arange(0, len(data["t"]) - length - 1, 4)
    indices = starts[:, None] + np.arange(length + 1)[None, :]
    starts = starts[np.all(data["mask"][indices], axis=1)]
    ends = starts + length

    def integrate(values):
        accumulated = np.r_[0.0, np.cumsum(DT * 0.5 * (values[1:] + values[:-1]))]
        return accumulated[ends] - accumulated[starts]

    lateral = data["vy"][ends] - data["vy"][starts] + integrate(data["ego_vx"] * data["r"])
    yaw = data["r"][ends] - data["r"][starts]
    moment = (
        geometry.lf_m * data["ff_measured"] * np.cos(data["delta"])
        - geometry.lr_m * data["fr_measured"]
    )
    return integrate(data["af"]), integrate(data["ar"]), lateral, yaw, integrate(moment)


def integrated_score(raw, params, geometry):
    af, ar, lateral, yaw, measured = raw
    cf, cr, iz = params
    use = abs(yaw) > 0.03
    return {
        "n_windows": len(af),
        "lat_increment_rmse_mps": float(rms((cf * af + cr * ar) / geometry.mass_kg - lateral)),
        "yaw_increment_rmse_radps": float(rms((geometry.lf_m * cf * af - geometry.lr_m * cr * ar) / iz - yaw)),
        "yaw_increment_measured_moment_rmse_radps": float(rms(measured / iz - yaw)),
        "yaw_integrated_moment_fit": scalar_fit(yaw[use], measured[use], 120.0),
    }


def fit_integral(train, geometry):
    def residual(values):
        cf, cr, iz = values * PARAMETER_SCALES
        return np.concatenate([
            np.r_[
                ((cf * af + cr * ar) / geometry.mass_kg - lateral) / 0.06,
                ((geometry.lf_m * cf * af - geometry.lr_m * cr * ar) / iz - yaw) / 0.035,
            ]
            for af, ar, lateral, yaw, _ in train
        ])

    fit = least_squares(
        residual, np.ones(3), bounds=tuple(bound / PARAMETER_SCALES for bound in BOUNDS),
        loss="soft_l1", f_scale=1.0,
    )
    return {
        "parameters": (fit.x * PARAMETER_SCALES).tolist(),
        "scaled_jacobian_singular_values": np.linalg.svd(fit.jac, compute_uv=False).tolist(),
    }


def identify(samples, train, holdout, geometry, heading_correction_deg):
    signals = {
        run: resample(samples[run]["ego"], samples[run]["imu"], geometry)
        for run in (*train, holdout)
    }
    cases = {
        run: windows(data, 0.50, heading_correction_deg) for run, data in signals.items()
    }
    train_windows = [cases[run] for run in train]
    fit = fit_rollout(train_windows, geometry)
    params = fit["parameters"]
    per_run = {
        run: {
            "force_regressions": force_slopes(data, geometry),
            "reopen_geometry_as_diagnostic": force_moment_lever_fit(data, geometry),
            "contemporaneous_0_5s_rollout": score(cases[run], params, geometry),
            "contemporaneous_1_0s_rollout": score(
                windows(data, 1.0, heading_correction_deg), params, geometry
            ),
        }
        for run, data in signals.items()
    }
    sensitivity = {
        "individual_train_run": {run: fit_rollout([cases[run]], geometry) for run in train},
        "strict_small_excitation": fit_rollout([
            windows(signals[run], 0.50, heading_correction_deg, strict=True)
            for run in train
        ], geometry),
        "yaw_rate_preferred": fit_rollout(train_windows, geometry, scales=np.array([0.09, 0.016])),
        "lateral_velocity_preferred": fit_rollout(train_windows, geometry, scales=np.array([0.04, 0.04])),
        "fixed_inertia_profiles": {
            str(iz): fit_rollout(train_windows, geometry, fixed_iz=iz, guess=np.asarray(params))
            for iz in (1500.0, 2500.0, 3500.0, 4500.0, 6000.0, 9000.0)
        },
        "applied_steering_time_offset_ms": {
            str(ms): fit_rollout([
                windows(signals[run], 0.50, heading_correction_deg, steer_time_offset_s=ms / 1000)
                for run in train
            ], geometry, guess=np.asarray(params))
            for ms in (-40, -20, 20, 40)
        },
    }
    cf = np.mean([per_run[run]["force_regressions"]["front"]["slope"] for run in train])
    cr = np.mean([per_run[run]["force_regressions"]["rear"]["slope"] for run in train])
    force_anchored = fit_rollout(
        train_windows, geometry, guess=np.array([cf, cr, 3500.0]), fix_stiffness=True
    )
    integrated = {run: integrals(data, 0.20, geometry) for run, data in signals.items()}
    integral_fit = fit_integral([integrated[run] for run in train], geometry)
    for run, data in integrated.items():
        per_run[run]["0_2s_integral_score"] = integrated_score(data, integral_fit["parameters"], geometry)
    return {
        "parameter_order": ["Cf_N_per_rad", "Cr_N_per_rad", "Iz_kg_m2"],
        "train_runs": list(train),
        "held_out_run": holdout,
        "sample_dt_s": DT,
        "fixed": {
            "mass_kg": geometry.mass_kg,
            "lf_m": geometry.lf_m,
            "lr_m": geometry.lr_m,
        },
        "description": (
            "Effective fixed parameters for a flat-road small-slip model fit to PP replay. "
            "Measured Ego vy is CG; measured steering and IMU ROS yaw are inputs/states."
        ),
        "rollout_fit": fit,
        "per_run": per_run,
        "sensitivity": sensitivity,
        "force_anchored": {
            "fit": force_anchored,
            f"held_out_{holdout}": score(cases[holdout], force_anchored["parameters"], geometry),
        },
        "integral_fit": integral_fit,
    }
