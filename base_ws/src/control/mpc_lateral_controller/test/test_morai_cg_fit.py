"""Tests for CG from static loads with independently measured contact geometry."""

import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from fit_morai_cg import fit


CG = np.array([1.3, -0.04, 0.19])
MASS = 1906.6


def observation(index, repeat, split, terrain, slope):
    # Generate known reactions on a plane whose orientation is deliberately
    # different from body RPY. Solve support reactions from equilibrium.
    yaw = math.radians(index * 17)
    roll = math.atan(slope) * 0.94 if terrain == "bank" else 0.0
    pitch = math.atan(slope) * 0.91 if terrain == "grade" else 0.0
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    rotation = rz @ ry @ rx
    raw_road_normal = {"level": [0, 0, 1], "grade": [-slope, 0, 1], "bank": [0, -slope, 1]}[terrain]
    road_normal = rz @ raw_road_normal
    road_normal /= np.linalg.norm(road_normal)
    plane_normal = rotation.T @ road_normal
    angle_x, angle_y, angle_z = plane_normal
    road_points = np.array([
        [x, y, -0.37 - (angle_x * x + angle_y * y) / angle_z]
        for x, y in ((3, 0.8), (3, -0.8), (0, 0.8), (0, -0.8))
    ])
    down = rotation.T @ [0, 0, -1]
    in_plane = CG - (plane_normal @ (CG - road_points[0])) / (plane_normal @ down) * down
    front = in_plane[0] / 3.0
    left = (in_plane[1] + 0.8) / 1.6
    fractions = np.array([front * left, front * (1 - left), (1 - front) * left, (1 - front) * (1 - left)])
    loads = (MASS * 9.80665 * road_normal[2] * fractions).tolist()
    wheels = ("fl", "fr", "rl", "rr")
    return {
        "map": "synthetic", "run_id": f"{index}-{repeat}", "site_id": str(index),
        "site_position_m": [index * 10, 0, 0], "terrain": terrain, "split": split,
        "body_rpy_rad": [roll, pitch, yaw], "wheel_load_n": dict(zip(wheels, loads)),
        "wheel_contact_body_m": dict(zip(wheels, road_points.tolist())),
        "contact_plane_normal": road_normal.tolist(), "contact_plane_source": "synthetic mesh",
        "load_source": "synthetic normal reactions", "qualified_duration_s": 5,
        "stationary_verified": True, "contact_plane_verified": True,
    }


def data():
    terrain = ("level", "grade", "bank")
    return {
        "schema_version": 1, "vehicle": "synthetic", "vehicle_config_sha256": "0" * 64,
        "body_frame": "rear_axle", "axles_body_x_m": [0, 3],
        "observations": [
            observation(i, repeat, "fit" if i < 24 else "holdout", terrain[i % 3],
                        (-1.0 if i % 2 else 1.0) * (0.04 + i * 0.002))
            for i in range(30) for repeat in range(3)
        ],
    }


class MoraiCGTest(unittest.TestCase):
    def test_uses_world_gravity_and_independent_planes(self):
        result = fit(data(), bootstrap_samples=100)
        np.testing.assert_allclose(
            list(result["estimate"].values()), [MASS, *CG, 1.7, 1.3, 0.56], atol=1e-10,
        )
        self.assertEqual(result["fit_sites"], 24)
        self.assertEqual(result["holdout_sites"], 6)
        self.assertLess(result["holdout"]["cop_rmse_m"], 1e-10)
        self.assertLess(result["holdout"]["front_axle_load_rmse_n"], 1e-8)
        self.assertTrue(result["meets_distance_precision_targets"])

    def test_level_only_is_unobservable(self):
        fixture = data()
        fixture["observations"] = [x for x in fixture["observations"] if x["terrain"] == "level"]
        with self.assertRaisesRegex(ValueError, "CG height is not identifiable"):
            fit(fixture, pilot=True, bootstrap_samples=100)

    def test_requires_independent_and_coplanar_contact_data(self):
        for key, value, error in (
            ("contact_plane_verified", False, "independent contact plane"),
            ("wheel_contact_body_m", {"fl": [3, 0.8, 0.01], "fr": [3, -0.8, -0.37],
                                      "rl": [0, 0.8, -0.37], "rr": [0, -0.8, -0.37]},
             "contact points disagree"),
        ):
            fixture = data()
            fixture["observations"][0][key] = value
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, error):
                fit(fixture, bootstrap_samples=100)

    def test_rejects_renaming_the_same_site_between_splits(self):
        fixture = data()
        for index in range(72, 75):
            fixture["observations"][index]["site_position_m"] = [0, 0, 0]
        with self.assertRaisesRegex(ValueError, "same map site anchor"):
            fit(fixture, bootstrap_samples=100)


if __name__ == "__main__":
    unittest.main()
