#!/usr/bin/env python3
"""Extract paired Ego and yaw-rate CSVs from a sealed MORAI ROS1 bag."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import struct

from identify_vehicle import TOPIC_SCHEMA, topic_row


EGO_TOPIC = "/Ego_topic"
IMU_TOPIC = "/sensor/imu"
COMPETITION_TOPIC = "/competition/raw_twist"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="sealed ROS bag or capture_morai_identification UDP JSONL")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--yaw-source", choices=("imu", "competition"), default="imu",
                        help="Competition raw angular components convert from clockwise deg/s to ROS rad/s for yaw")
    args = parser.parse_args()
    if args.bag.suffix not in (".bag", ".jsonl") or not args.bag.is_file():
        parser.error("provide a sealed .bag or native acquisition .jsonl file")
    return args


def extract(args):
    native = args.bag.suffix == ".jsonl"
    yaw = COMPETITION_TOPIC if native or args.yaw_source == "competition" else IMU_TOPIC
    if native:
        rows, origin = from_native_capture(args.bag)
        time_fields = {"t": "native source seconds relative to first source stamp",
                       "stamp": "native source seconds relative to first source stamp"}
    else:
        rows, origin = from_bag(args.bag, yaw)
        time_fields = {"t": "bag receipt seconds relative to bag start",
                       "stamp": "original ROS header seconds relative to bag start"}
    headers = {EGO_TOPIC: TOPIC_SCHEMA[EGO_TOPIC][1], yaw: ("t", "stamp", "gz")}
    if any(len(series) < 3 for series in rows.values()):
        raise RuntimeError(f"missing selected topic or insufficient samples: {[(key, len(rows[key])) for key in rows]}")
    for topic, series in rows.items():
        if any(a[0] >= b[0] for a, b in zip(series, series[1:])):
            raise ValueError(f"duplicate or non-increasing extracted time on {topic}")

    args.output_dir.mkdir(parents=True, exist_ok=False)
    output_names = {EGO_TOPIC: "ego.csv", yaw: "yaw.csv"}
    for topic, series in rows.items():
        with (args.output_dir / output_names[topic]).open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(headers[topic])
            writer.writerows(series)
    manifest = {
        "source": str(args.bag.resolve()), "source_sha256": sha256(args.bag),
        "source_origin_s": origin, "time_fields": time_fields,
        "yaw_source": yaw, "yaw_conversion": "native rad/s" if yaw == IMU_TOPIC else "-pi/180 * native angular.z",
        "samples": {topic: len(series) for topic, series in rows.items()},
        "files": {name: {"path": name, "sha256": sha256(args.output_dir / name)} for name in output_names.values()},
    }
    if not native:
        manifest.update(bag=manifest["source"], bag_sha256=manifest["source_sha256"], bag_start_unix_s=origin)
    (args.output_dir / "extraction.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


def from_bag(path, yaw):
    import rosbag

    rows = {EGO_TOPIC: [], yaw: []}
    with rosbag.Bag(str(path), "r") as bag:
        origin = bag.get_start_time()
        for topic, message, stamp in bag.read_messages(topics=list(rows)):
            if topic == EGO_TOPIC:
                row = topic_row(topic, message, stamp, origin)
            else:
                gz = message.angular_velocity.z if yaw == IMU_TOPIC else -math.radians(message.twist.angular.z)
                row = stamp.to_sec() - origin, message.header.stamp.to_sec() - origin, gz
            rows[topic].append(row)
    return rows, origin


def from_native_capture(path):
    rows = {EGO_TOPIC: [], COMPETITION_TOPIC: []}
    origin = None
    latest = {}
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            record = json.loads(line)
            if record["kind"] == "ego":
                topic = EGO_TOPIC
                ego = record["decoded"]
                stamp = ego["source_stamp_ns"]
                fields = (*ego["position_m"], ego["rpy_deg"][2],
                          *(value / 3.6 for value in ego["velocity_kph"][:2]),
                          *ego["acceleration_mps2"][:2], ego["wheel_angle_deg"],
                          *ego["tire_lateral_force_n"], *ego["wheel_slip_angle_deg"],
                          *ego["tire_cornering_stiffness_native"])
            elif record["kind"] == "competition":
                topic = COMPETITION_TOPIC
                payload = bytes.fromhex(record["raw_hex"])
                if len(payload) != 181 or not payload.startswith(b"#MoraiInfo$") or payload[-2:] != b"\r\n":
                    continue
                sec, nsec = struct.unpack_from("<2i", payload, 27)
                if not 0 <= nsec < 10**9:
                    raise ValueError("invalid nanoseconds in Competition source stamp")
                stamp = sec * 10**9 + nsec
                fields = (-math.radians(struct.unpack_from("<f", payload, 121)[0]),)
            else:
                continue
            if stamp <= 0 or not all(map(math.isfinite, fields)):
                raise ValueError(f"invalid native timestamp or signal on {topic}")
            if topic in latest and stamp < latest[topic]:
                raise ValueError(f"native timestamp rewound on {topic}")
            if stamp == latest.get(topic):
                continue
            latest[topic] = stamp
            origin = origin if origin is not None else stamp
            elapsed = (stamp - origin) / 10**9
            rows[topic].append((elapsed, elapsed, *fields))
    if origin is None:
        raise ValueError("capture has no valid native Ego or Competition samples")
    return rows, origin / 10**9


if __name__ == "__main__":
    extract(arguments())
