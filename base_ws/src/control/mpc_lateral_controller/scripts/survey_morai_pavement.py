#!/usr/bin/env python3
"""Collect parked MORAI road photos and telemetry for manual review."""

import argparse
import ast
from contextlib import ExitStack
import csv
import fcntl
import hashlib
import json
import math
from pathlib import Path
import re
import socket
import subprocess
import tempfile
import time

from capture_morai_identification import command, decode_ego


MAP = "R_KR_PR_K-city_2025"
# Observed on the native Ego UDP stream of this MORAI K-City map.
MAP_ID = 134
MORAI = "127.0.0.1"
ACTOR_SERVICE = "morai_sim_api.actor.Actor"
ACTOR_MESSAGES = {
    "GetAllActorsState": ("morai_sim_api.actor.GetAllActorsFilter", "morai_sim_api.actor.ActorStates"),
    "SetTransform": ("morai_sim_api.actor.SetTransformParam", "morai_sim_api.Result"),
}
PARK = 1
EXTERNAL_CONTROL = 2
TRANSFORM_TIMEOUT_S = 2.0
POSE_TOLERANCE_M = 0.25
STATION_SPACING_LIMIT_M = 25.0
MAX_STOP_SPEED_KPH = 0.05
MAX_PARK_VERTICAL_SPEED_KPH = 0.18


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def atomic_json(path, value):
    temporary = None
    try:
        with tempfile.NamedTemporaryFile("w", dir=path.parent, encoding="utf-8", delete=False) as file:
            temporary = Path(file.name)
            json.dump(value, file, indent=2, allow_nan=False)
            file.write("\n")
        temporary.replace(path)
    finally:
        if temporary and temporary.exists():
            temporary.unlink()


def finite_vector(value, length):
    return isinstance(value, (list, tuple)) and len(value) == length and all(math.isfinite(x) for x in value)


def inverse_pose(xyz, yaw, offset_xyz, offset_yaw, heading_offset_deg, clearance):
    x, y, z = (point - offset for point, offset in zip(xyz, offset_xyz))
    c, s = math.cos(offset_yaw), math.sin(offset_yaw)
    return [c * x + s * y, -s * x + c * y, z + clearance], (
        math.degrees(yaw - offset_yaw) - heading_offset_deg
    ) % 360.0


def route_plan(bundle, spacing):
    manifest = json.loads((bundle / "case.json").read_text())
    ref = bundle / "reference.csv"
    if digest(ref) != manifest["reference_sha256"]:
        raise ValueError("frozen reference checksum mismatch")
    with ref.open(newline="", encoding="utf-8") as stream:
        rows = [tuple(float(row[k]) for k in ("station_m", "x", "y", "z", "yaw_rad"))
                for row in csv.DictReader(stream)]
    if (len(rows) < 2 or any(not finite_vector(row, 5) for row in rows)
            or any(b[0] <= a[0] for a, b in zip(rows, rows[1:])) or rows[0][0] != 0):
        raise ValueError("reference requires finite ascending stations beginning at zero")
    offset = manifest["map_to_morai"]["xyz"]
    offset_yaw = manifest["map_to_morai"]["yaw_rad"]
    heading_offset = manifest["heading_offset_deg"]
    clearance = manifest["expected_morai_pose"]["z"] + offset[2] - manifest["start_map"]["z"]
    if (not finite_vector(offset, 3) or not math.isfinite(offset_yaw)
            or not math.isfinite(heading_offset) or not 0.0 <= clearance <= 1.0):
        raise ValueError("invalid frozen map transform or parked clearance")
    sections = math.ceil(rows[-1][0] / spacing)
    poses = []
    left = 0
    for i in range(sections + 1):
        station = rows[-1][0] * i / sections
        while left + 1 < len(rows) - 1 and rows[left + 1][0] < station:
            left += 1
        a, b = rows[left:left + 2]
        fraction = (station - a[0]) / (b[0] - a[0])
        xyz = [x + fraction * (y - x) for x, y in zip(a[1:4], b[1:4])]
        yaw = a[4] + fraction * math.remainder(b[4] - a[4], 2 * math.pi)
        local, local_yaw = inverse_pose(xyz, yaw, offset, offset_yaw, heading_offset, clearance)
        poses.append({"id": f"pose-{i:04d}", "station_m": station, "reference_z_m": xyz[2],
                      "position_morai_m": local, "yaw_morai_deg": local_yaw})
    return {"poses": poses, "reference_sha256": manifest["reference_sha256"],
            "transform": {"xyz": offset, "yaw_rad": offset_yaw}}


def site_plan(path, selected):
    source = json.loads(path.read_text())
    if source["map"] != MAP:
        raise ValueError("CG site list is not for this K-City map")
    poses = []
    for site in source["sites"]:
        key = site["site_id"]
        if selected and key not in selected:
            continue
        xyz = site["spawn_morai"]["position_m"]
        yaw = site["spawn_morai"]["yaw_deg"]
        if not (re.fullmatch(r"[\w-]+", key, flags=re.ASCII) and finite_vector(xyz, 3) and math.isfinite(yaw)):
            raise ValueError(f"invalid CG site {key!r}")
        poses.append({"id": key, "site_id": key, "road_key": site["road_key"],
                      "reference_z_m": site["spawn_map"]["position_m"][2],
                      "position_morai_m": xyz, "yaw_morai_deg": yaw})
    if not poses or len({p["id"] for p in poses}) != len(poses):
        raise ValueError("CG site selection is empty or has duplicate IDs")
    if set(selected) - {p["id"] for p in poses}:
        raise ValueError("requested CG site was not found")
    return {"poses": poses, "sites_sha256": digest(path)}


def load_official_descriptors(root):
    from google.protobuf import any_pb2, empty_pb2, timestamp_pb2, wrappers_pb2
    from google.protobuf import descriptor_pb2, descriptor_pool, message_factory

    # Read the official generated descriptors without executing imports in the SDK.
    for module in (any_pb2, empty_pb2, timestamp_pb2, wrappers_pb2):
        _ = module.DESCRIPTOR
    pending = {}
    for path in sorted(root.rglob("*_pb2.py")):
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8-sig"))):
            if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                    and node.func.attr == "AddSerializedFile"):
                raw = ast.literal_eval(node.args[0])
                descriptor = descriptor_pb2.FileDescriptorProto.FromString(raw)
                pending[descriptor.name] = descriptor, raw
                break
    pool = descriptor_pool.Default()
    while pending:
        added = []
        for name, (desc, raw) in pending.items():
            if not any(dependency in pending for dependency in desc.dependency):
                pool.AddSerializedFile(raw)
                added.append(name)
        if not added:
            raise ValueError("unable to resolve the official MORAI protobuf dependency graph")
        for name in added:
            del pending[name]
    factory = message_factory.MessageFactory(pool)
    modern = getattr(message_factory, "GetMessageClass", None)
    class_for_descriptor = modern or factory.GetPrototype
    # The official SDK's actor_pb2_grpc.py lists these two method paths.
    return {method: tuple(class_for_descriptor(pool.FindMessageTypeByName(name)) for name in names)
            for method, names in ACTOR_MESSAGES.items()}


def official_rpc(channel, messages, method):
    request, response = messages[method]
    handler = channel.unary_unary(
        f"/{ACTOR_SERVICE}/{method}",
        request_serializer=lambda message: message.SerializeToString(),
        response_deserializer=response.FromString,
    )
    return handler, request


def native_park(receive, hold=None, after_stamp=None, target=None, stable_s=0.6):
    """Confirm exact map, fresh native samples and sustained stationary Park."""
    deadline = time.monotonic() + 6.0
    since = None
    last_stamp = after_stamp or 0
    packet = command(PARK, 0.0, 1.0, 0.0, 40.0)
    while time.monotonic() < deadline:
        if hold:
            hold.sendto(packet, (MORAI, 9093))
        try:
            raw, peer = receive.recvfrom(4096)
        except socket.timeout:
            since = None
            continue
        state = decode_ego(raw) if peer == (MORAI, 9100) else None
        if state is None:
            continue
        if state["map_id"] != MAP_ID:
            raise RuntimeError(f"native Ego map_id={state['map_id']}, expected K-City {MAP_ID}")
        stamp = state["source_stamp_ns"]
        if stamp <= last_stamp:
            continue
        if last_stamp and stamp - last_stamp > 150_000_000:
            since = None
        last_stamp = stamp
        valid = (state["gear"] == PARK and state["control_mode"] == EXTERNAL_CONTROL
                 and abs(state["speed_kph"]) <= MAX_STOP_SPEED_KPH
                 and abs(state["velocity_kph"][2]) <= MAX_PARK_VERTICAL_SPEED_KPH
                 and finite_vector(state["position_m"], 3) and finite_vector(state["rpy_deg"], 3))
        if target:
            valid = (valid and math.dist(state["position_m"][:2], target["position_morai_m"][:2]) <= POSE_TOLERANCE_M
                     and abs(math.remainder(state["rpy_deg"][2] - target["yaw_morai_deg"], 360)) <= 5.0)
        now = time.monotonic()
        if not valid:
            since = None
            if hold is None and target is None:
                raise RuntimeError("native Ego must already be stationary in external-control Park")
            continue
        since = since or now
        if now - since >= stable_s:
            return {"decoded": state, "raw_hex": raw.hex(), "host_monotonic_ns": time.monotonic_ns(),
                    "host_wall_ns": time.time_ns()}
    raise RuntimeError("could not verify sustained Park on the requested MORAI map and pose")


def capture_image(path, display, roi, size):
    subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-f", "x11grab", "-video_size", size,
                    "-i", f"{display}{roi}", "-frames:v", "1", "-threads", "1", str(path)],
                   check=True, timeout=10)


def map_xyz(xyz, transform):
    angle = transform["yaw_rad"]
    c, s = math.cos(angle), math.sin(angle)
    offsets = transform["xyz"]
    x, y, z = xyz
    return [c * x - s * y + offsets[0], s * x + c * y + offsets[1], z + offsets[2]]


def survey(args, plan, pending):
    import grpc
    from google.protobuf.json_format import MessageToDict

    messages = load_official_descriptors(args.proto_root)
    lock_path = args.scenario_dir / ".mpc_ab_trial.lock"
    with ExitStack() as stack:
        lock = stack.enter_context(lock_path.open("a"))
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        channel = stack.enter_context(grpc.insecure_channel(f"{MORAI}:7789"))
        receive = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        hold = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        receive.bind((MORAI, 9110))
        receive.settimeout(0.07)
        hold.bind((MORAI, 9094))
        actor_rpc, actor_query = official_rpc(channel, messages, "GetAllActorsState")
        place_rpc, place_query = official_rpc(channel, messages, "SetTransform")

        def same_ego(native):
            response = actor_rpc(actor_query(vehicle=True), timeout=TRANSFORM_TIMEOUT_S)
            matches = [state for state in response.states if state.actor_info.id.value == "Ego"]
            if len(matches) != 1:
                raise RuntimeError("official MORAI actor response does not uniquely identify Ego")
            state = matches[0]
            loc = state.transform.location
            vel = state.velocity
            if (state.vehicle_state.gear_mode != PARK
                    or not math.hypot(vel.x, vel.y) <= MAX_STOP_SPEED_KPH / 3.6
                    or not abs(vel.z) <= MAX_PARK_VERTICAL_SPEED_KPH / 3.6
                    or not math.dist((loc.x, loc.y, loc.z), native["decoded"]["position_m"]) <= 0.35):
                raise RuntimeError("official Ego does not agree with the stationary native Ego")
            return state

        starting = native_park(receive)
        ego = same_ego(starting)
        for point in pending:
            previous = native_park(receive, stable_s=0.1)
            if same_ego(previous).actor_info != ego.actor_info:
                raise RuntimeError("official Ego identity changed")
            query = place_query()
            query.actor_info.CopyFrom(ego.actor_info)
            query.transform.location.x, query.transform.location.y, query.transform.location.z = point["position_morai_m"]
            query.transform.rotation.z = point["yaw_morai_deg"]
            try:
                result = place_rpc(query, timeout=TRANSFORM_TIMEOUT_S)
            finally:
                # A failed or timed-out reply can still follow a server-side placement.
                # Re-establish native Park before propagating the error.
                parked = native_park(receive, hold, previous["decoded"]["source_stamp_ns"])
            if result.status != 1:
                raise RuntimeError(f"official SetTransform rejected the pose: {result}")
            parked = native_park(receive, hold, parked["decoded"]["source_stamp_ns"], target=point)
            state = same_ego(parked)
            image = args.output / f"{point['id']}.png"
            temporary = image.with_name(f".{image.stem}.partial.png")
            begin_ns = time.time_ns()
            try:
                capture_image(temporary, args.display, args.roi_offset, args.roi_size)
                finish_ns = time.time_ns()
                after = native_park(receive, after_stamp=parked["decoded"]["source_stamp_ns"],
                                    target=point, stable_s=0.1)
                range_after = math.dist(parked["decoded"]["position_m"], after["decoded"]["position_m"])
                if range_after > 0.05:
                    raise RuntimeError("vehicle moved during screenshot capture")
                temporary.replace(image)
            finally:
                if temporary.exists():
                    temporary.unlink()
            actual = parked["decoded"]["position_m"]
            observation = {
                **point, "park_verified": True, "map_id": MAP_ID,
                "image": image.name, "image_sha256": digest(image),
                "capture_start_wall_ns": begin_ns, "capture_end_wall_ns": finish_ns,
                "parked_morai_xyz_m": actual, "parked_morai_rpy_deg": parked["decoded"]["rpy_deg"],
                "clearance_residual_m": actual[2] - point["position_morai_m"][2],
                "native_before_image": parked, "native_after_image": after,
                "ego": MessageToDict(state),
            }
            if "transform" in plan:
                observation["parked_map_xyz_m"] = map_xyz(actual, plan["transform"])
            atomic_json(args.output / f"{point['id']}.json", observation)
            print(f"{point['id']}: parked photo captured", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--bundle", type=Path, help="frozen K-City case and reference.csv")
    inputs.add_argument("--sites", type=Path, help="K-City CG planned sites.json")
    parser.add_argument("--site", action="append", default=[], help="optional CG site ID, repeatable")
    parser.add_argument("--spacing-m", type=float, default=12.0)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--execute", action="store_true", help="actually place and photograph parked Ego")
    parser.add_argument("--proto-root", type=Path, help="official MORAI generated Python protobuf directory")
    parser.add_argument("--scenario-dir", type=Path, help="K-City scenario directory with the shared trial lock")
    parser.add_argument("--display", default=":0.0")
    parser.add_argument("--roi-size", default="1280x780")
    parser.add_argument("--roi-offset", default="+2880,100")
    args = parser.parse_args()
    try:
        if not math.isfinite(args.spacing_m) or not 0 < args.spacing_m <= STATION_SPACING_LIMIT_M:
            raise ValueError("spacing must be positive and at most 25 m")
        if args.site and not args.sites:
            raise ValueError("--site requires --sites")
        if not re.fullmatch(r":\d+(\.\d+)?", args.display):
            raise ValueError("expected a local X11 display")
        if not re.fullmatch(r"[1-9]\d*x[1-9]\d*", args.roi_size) or not re.fullmatch(r"\+\d+,\d+", args.roi_offset):
            raise ValueError("expected X11 geometry such as 1280x780 +2880,100")
        plan = route_plan(args.bundle, args.spacing_m) if args.bundle else site_plan(args.sites, args.site)
        plan.update(map=MAP, native_map_id=MAP_ID, appearance_requires_manual_review=True)
        plan["capture"] = {"display": args.display, "size": args.roi_size, "offset": args.roi_offset}
        if not args.execute:
            print(json.dumps(plan, indent=2, allow_nan=False))
            return
        if not args.proto_root or not args.proto_root.is_dir() or not args.scenario_dir or not args.scenario_dir.is_dir():
            raise ValueError("--execute requires the official --proto-root and the active K-City --scenario-dir")
        args.output.mkdir(parents=True, exist_ok=True)
        manifest_path = args.output / "survey-plan.json"
        if manifest_path.exists():
            if json.loads(manifest_path.read_text()) != plan:
                raise ValueError("existing survey plan differs from the requested inputs")
        else:
            atomic_json(manifest_path, plan)
        pending = []
        for point in plan["poses"]:
            receipt = args.output / f"{point['id']}.json"
            if not receipt.exists():
                pending.append(point)
                continue
            old = json.loads(receipt.read_text())
            image = args.output / f"{point['id']}.png"
            if any(old.get(k) != v for k, v in point.items()) or not image.is_file() or old["image_sha256"] != digest(image):
                raise ValueError(f"saved evidence changed for {point['id']}")
        if pending:
            survey(args, plan, pending)
        print(f"Survey observations: {len(plan['poses'])}. Review the photos before authoring road_surface.json.")
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.SubprocessError) as error:
        parser.exit(1, f"error: {error}\n")


if __name__ == "__main__":
    main()
