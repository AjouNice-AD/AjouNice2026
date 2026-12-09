"""Regression checks for directional K-City route planning."""

import csv
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from morai_ab import REFERENCE_FIELDS, read_json, sha256, write_json
from plan_kcity_routes import actual_coverage, cover_following, edge_destination, make_plan, reference_geometry
from run_morai_trial import road_surface_receipt


def road(key, length):
    return {
        "key": key,
        "lanelet_id": int(key[:-1]),
        "direction": "forward" if key.endswith("+") else "reverse",
        "centerline_length_m": length,
        "map_speed_limit_kph": 35.0,
    }


class DirectedRoutePlanTest(unittest.TestCase):
    def test_pavement_receipt_accepts_only_rounding_beyond_station_endpoint(self):
        with TemporaryDirectory() as work:
            bundle = Path(work)
            image = bundle / "park.png"
            image.write_bytes(b"park photograph checksum fixture")
            manifest = {"corner": "kr114", "reference_sha256": "reference-hash",
                        "expected_morai_pose": {"z": 0.0}, "map_to_morai": {"xyz": [0., 0., 0.]},
                        "start_map": {"z": 0.0}}
            points = np.asarray([[0., 0., 0., 0.], [10., 10., 0., 0.]])
            common = {"image": image.name, "image_sha256": sha256(image), "surface": "paved",
                      "park_verified": True}
            samples = [{**common, "station_m": 0., "parked_map_xyz_m": [0., 0., 0.]},
                       {**common, "station_m": 10. + 1e-12, "parked_map_xyz_m": [10., 0., 0.]}]
            receipt = {"map": "R_KR_PR_K-city_2025", "source": "MORAI parked visual survey",
                       "reference_sha256": "reference-hash", "paved_samples": samples}
            path = bundle / "road_surface.json"
            write_json(path, receipt)
            self.assertEqual(road_surface_receipt(bundle, manifest, points)["checked_stations_m"], [0., 10.])
            path.unlink()
            samples[-1]["station_m"] = 10.001
            write_json(path, receipt)
            with self.assertRaisesRegex(ValueError, "invalid reference station"):
                road_surface_receipt(bundle, manifest, points)

    def test_covers_cycles_branches_and_untouched_direction(self):
        roads = {key: road(key, 10.0) for key in ("1+", "1-", "2+", "3+", "4+")}
        following = {("1+", "2+"), ("2+", "3+"), ("3+", "1+"), ("2+", "4+")}
        trips = cover_following(roads, following, 40.0)
        self.assertEqual({key for trip in trips for key in trip}, roads.keys())
        self.assertEqual({edge for trip in trips for edge in zip(trip, trip[1:])}, following)
        self.assertIn(["1-"], trips)
        self.assertTrue(all(len(set(trip)) == len(trip) for trip in trips))

    def test_continuation_can_reuse_a_connected_edge_and_obeys_distance(self):
        following = {"1+": ["2+"], "2+": ["3+"], "3+": []}
        lengths = {key: 10 for key in following}
        self.assertEqual(
            edge_destination("1+", {("2+", "3+")}, following, lengths, 20, set()), ("2+", "3+"),
        )
        self.assertEqual(edge_destination("1+", {("2+", "3+")}, following, lengths, 19, set()), ())

    def test_policy_removes_edges_and_lane_change_stays_a_candidate(self):
        inventory = {
            "schema_version": 1,
            "road_directions": [road(key, 12.0) for key in ("1+", "2+", "3+", "4+")],
            "mission_policy_coverage": {"excluded_road_keys": ["4+"]},
            "physical_coverage": {"map_speed_tiers": [{"target_kph": 20}, {"target_kph": 55}]},
            "permitted_transitions": {
                "follow": [["1+", "2+"], ["2+", "4+"]],
                "lane_change_left": [["2+", "3+"]], "lane_change_right": [["3+", "4+"]],
            },
            "inputs": {"map": {"sha256": "map-hash"}},
        }
        plan = make_plan(inventory, "inventory-hash", "mission", 40.0)
        self.assertEqual(plan["counts"]["road_directions"], 3)
        self.assertEqual(plan["counts"]["follow_edges"], 1)
        self.assertEqual(plan["counts"]["separate_start_routes"], 1)
        self.assertEqual(plan["counts"]["lane_change_candidates"], 1)
        self.assertNotIn("4+", plan["planned_index"])
        self.assertEqual(plan["trips"][0]["authored_speed_eligibility"]["55"], [])
        self.assertEqual(plan["lane_change_candidates"][0]["geometry"], "requires_lane_change_reference")

    def test_shared_centerline_endpoints_preserve_road_span_and_speed_limit(self):
        def lane(start, end):
            def points(y):
                return [SimpleNamespace(x=x, y=y, z=0.0) for x in (start, end)]
            return SimpleNamespace(centerline=points(0.0), leftBound=points(2.0), rightBound=points(-2.0))

        lanelet_map = SimpleNamespace(laneletLayer={1: lane(0.0, 40.0), 2: lane(40.0, 90.0), 3: lane(90.0, 130.0)})
        route = ["1+", "2+", "3+"]
        roads = {key: road(key, length) for key, length in zip(route, (40.0, 50.0, 40.0))}
        roads["2+"]["map_speed_limit_kph"] = 20.0
        vehicle = {"forward_extent_m": 3.845, "rear_extent_m": 0.79, "width_m": 1.892}

        reference, labels, _ = reference_geometry(lanelet_map, route, roads, vehicle, 35.0)
        x = reference[:, 1]
        np.testing.assert_array_equal(labels, np.where(x < 40.0, "1+", np.where(x < 90.0, "2+", "3+")))
        self.assertAlmostEqual(np.max(reference[labels == "2+", 5]) * 3.6, 20.0)

        trimmed, _, _ = reference_geometry(lanelet_map, route, roads, vehicle, 35.0, ["2+"])
        np.testing.assert_allclose(trimmed[[0, -1], 1], [28.0, 102.0])

    def test_actual_receipt_counts_observed_speeds_and_requires_frozen_inputs(self):
        with TemporaryDirectory() as work:
            root = Path(work)
            bundle, trial = root / "bundle", root / "trial"
            bundle.mkdir()
            scored = trial / "scored"
            scored.mkdir(parents=True)
            bag = trial / "drive.bag"
            bag.write_bytes(b"test receipt")
            reference = bundle / "reference.csv"
            route_station = bundle / "route_station.csv"
            track = scored / "gt_tracking.csv"
            station_values = (0.0, 0.5, 1.0, 1.5, 2.0)
            with reference.open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(REFERENCE_FIELDS)
                writer.writerows((s, s, 0.0, 0.0, 0.0, 6.0, 0.0, s / 6.0) for s in station_values)
            with route_station.open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("station_m", "road_key", "planned_speed_kph"))
                writer.writerows((s, "1+" if s < 1.0 else "2-", 22.0) for s in station_values)
            with track.open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("elapsed_s", "matched_gt_station_m", "ego_vx_mps", "heading_error_rad"))
                writer.writerows((s / 6.0, s, 6.0, 0.0) for s in station_values)
            digest = sha256(reference)
            write_json(bundle / "case.json", {
                "reference_sha256": digest, "route_station_sha256": sha256(route_station),
                "road_keys": ["1+", "2-"], "corner": "kc001", "target_speed_kph": 22.0,
                "provenance": {"map_sha256": "map-hash", "projector_sha256": "projector-hash"},
            })
            surface = bundle / "road_surface.json"
            write_json(surface, {"reference_sha256": digest})
            trial_info = {
                "reference_sha256": digest, "status": "SUCCESS",
                "park": {"park_verified": True}, "model": "pp",
                "bag": {"recorded_terminal_brake_and_ego": True},
                "drive": {"road_height_error_m": 0.02},
            }
            write_json(trial / "trial.json", trial_info)
            write_json(scored / "summary.json", {
                "bag": str(bag), "reference_sha256": digest, "ego_samples": len(station_values),
                "reached_stationary_goal": True, "collision_status_observed": True, "collision": False,
                "implausible_pose_steps": 0,
            })
            write_json(trial / "footprint.json", {
                "corridor_lanelet_ids": [1, 2], "observed_tracking_in_corridor": True,
                "tracking_footprint": {"samples": len(station_values)},
                "provenance": {key: {"sha256": value} for key, value in (
                    ("reference", digest), ("tracking", sha256(track)), ("map", "map-hash"),
                    ("projector", "projector-hash"),
                )},
            })
            output = root / "coverage.json"
            actual_coverage(bundle, trial, output)
            self.assertFalse(read_json(output)["nominal_receipts_pass"])
            trial_info["road_surface"] = {"sha256": sha256(surface), "checked_stations_m": [0.0, 2.0]}
            (trial / "trial.json").unlink()
            write_json(trial / "trial.json", trial_info)
            output.unlink()
            actual_coverage(bundle, trial, output)
            report = read_json(output)
            self.assertTrue(report["nominal_receipts_pass"])
            self.assertTrue(report["road_surface_verified"])
            self.assertEqual([road["road_key"] for road in report["roads"]], ["1+", "2-"])
            self.assertEqual([road["observed_stations_at_or_above_kph"]["20"] for road in report["roads"]], [2, 2])
            with track.open("a", encoding="utf-8") as stream:
                stream.write("\n")
            with self.assertRaisesRegex(ValueError, "incompatible inputs"):
                actual_coverage(bundle, trial, output)


if __name__ == "__main__":
    unittest.main()
