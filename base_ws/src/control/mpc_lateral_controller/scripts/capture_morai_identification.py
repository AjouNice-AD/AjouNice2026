#!/usr/bin/env python3
"""Capture native MORAI UDP and optionally run one guarded identification stimulus."""

import argparse
from collections import Counter
from contextlib import ExitStack
import csv
import hashlib
import json
import math
from pathlib import Path
import selectors
import signal
import socket
import struct
import time


HOST = "127.0.0.1"
TICK_S = 0.02
FRESH_S = 0.15
STOP_KPH = 0.3
EXTERNAL_CONTROL = 2
PARK = 1
DRIVE = 4
COLLISION_SIZE = 181
COMMAND = struct.Struct("<14s4i3b5f2s")


def decode_ego(payload):
    if len(payload) != 229 or not payload.startswith(b"#MoraiInfo$") or payload[-2:] != b"\r\n":
        return None
    sec, nsec, mode, gear, speed, map_id = struct.unpack_from("<2i2bfi", payload, 27)
    accel, brake = struct.unpack_from("<2f", payload, 45)
    position_rpy = struct.unpack_from("<6f", payload, 77)
    motion = struct.unpack_from("<10f", payload, 101)
    tire = struct.unpack_from("<12f", payload, 179)
    return {
        "source_stamp_ns": sec * 10**9 + nsec, "control_mode": mode, "gear": gear,
        "speed_kph": speed, "map_id": map_id, "accel": accel, "brake": brake,
        "position_m": position_rpy[:3], "rpy_deg": position_rpy[3:],
        "velocity_kph": motion[:3], "angular_velocity_degps": motion[3:6],
        "acceleration_mps2": motion[6:9], "wheel_angle_deg": motion[9],
        "link": payload[141:179].split(b"\0")[0].decode("ascii", errors="replace"),
        "tire_lateral_force_n": tire[:4], "wheel_slip_angle_deg": tire[4:8],
        "tire_cornering_stiffness_native": tire[8:],
    }


def collision_observed(payload):
    if (len(payload) != COLLISION_SIZE or not payload.startswith(b"#CollisionData$")
            or payload[-2:] != b"\r\n"):
        return None
    contacts = [struct.unpack_from("<hh", payload, 39 + i * 28) for i in range(5)]
    return any(type_id >= 0 and (object_id != 0 or type_id != 0)
               for object_id, type_id in contacts)


def command(gear, accel, brake, steer_deg, max_steer_deg):
    return COMMAND.pack(b"#MoraiCtrlCmd$", 23, 0, 0, 0, EXTERNAL_CONTROL, gear, 1,
                        0.0, 0.0, accel, brake, steer_deg / max_steer_deg, b"\r\n")


def profile(path, max_steer_deg):
    if path is None:
        return []
    with path.open(newline="") as stream:
        rows = [tuple(float(row[key]) for key in ("t_s", "accel", "brake", "steer_deg"))
                for row in csv.DictReader(stream)]
    if len(rows) < 2 or rows[0][0] != 0.0 or rows[-1][2] < 0.5:
        raise ValueError("profile starts at t=0 and ends with brake >=0.5")
    for i, (elapsed, accel, brake, steer) in enumerate(rows):
        if (not all(math.isfinite(v) for v in rows[i])
                or (i and elapsed <= rows[i - 1][0])
                or not 0.0 <= accel <= 1.0 or not 0.0 <= brake <= 1.0
                or (accel > 0.0 and brake > 0.0) or abs(steer) > max_steer_deg):
            raise ValueError(f"invalid profile row {i + 1}")
    return rows


class Acquisition:
    def __init__(self, options, stack, logs):
        self.opts = options
        self.watch = stack.enter_context(selectors.DefaultSelector())
        self.logs = logs
        self.counts = Counter()
        self.ego = None
        self.collision = None
        self.first_ego = None
        self.max_speed_kph = 0.0
        self.fault = None
        self.command_socket = None
        if options.execute:
            self.command_socket = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            self.command_socket.bind((HOST, options.command_source_port))
        for stream, port, source_port in (
            ("ego", options.ego_port, options.ego_source_port),
            ("competition", options.competition_port, options.competition_source_port),
            ("collision", options.collision_port, options.collision_source_port),
        ):
            receiver = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            receiver.bind((HOST, port))
            self.watch.register(receiver, selectors.EVENT_READ, (stream, source_port))

    def transmit(self, gear, accel, brake, steer):
        data = command(gear, accel, brake, steer, self.opts.max_steer_deg)
        self.command_socket.sendto(data, (HOST, self.opts.command_port))
        self.write("command", data, (HOST, self.opts.command_port),
                   {"gear": gear, "accel": accel, "brake": brake, "steer_deg": steer})

    def write(self, stream, data, address, fields=None):
        self.counts[stream] += 1
        self.logs.write(json.dumps({
            "kind": stream, "host_wall_ns": time.time_ns(), "host_monotonic_ns": time.monotonic_ns(),
            "peer": address, "raw_hex": data.hex(), "decoded": fields,
        }, allow_nan=False) + "\n")

    def receive_until(self, deadline):
        while deadline > time.monotonic():
            for key, _ in self.watch.select(max(0.0, deadline - time.monotonic())):
                data, address = key.fileobj.recvfrom(16384)
                stream, source_port = key.data
                if address != (HOST, source_port):
                    self.counts[f"{stream}_unexpected_source"] += 1
                    continue
                if stream == "ego":
                    state = decode_ego(data)
                    if state is None:
                        self.write("ego_malformed", data, address)
                        continue
                    numeric = (state["speed_kph"], state["accel"], state["brake"],
                               *state["position_m"], *state["rpy_deg"], *state["velocity_kph"],
                               *state["angular_velocity_degps"], *state["acceleration_mps2"],
                               state["wheel_angle_deg"], *state["tire_lateral_force_n"],
                               *state["wheel_slip_angle_deg"], *state["tire_cornering_stiffness_native"])
                    if not all(map(math.isfinite, numeric)):
                        self.write("ego_nonfinite", data, address)
                        continue
                    self.ego = (time.monotonic(), state)
                    self.first_ego = self.first_ego or state
                    self.max_speed_kph = max(self.max_speed_kph, abs(state["speed_kph"]))
                    self.write(stream, data, address, state)
                elif stream == "collision":
                    contact = collision_observed(data)
                    if contact is not None:
                        self.collision = (time.monotonic(), contact)
                        if contact:
                            self.fault = "collision observed"
                    self.write(stream, data, address, {"contact": contact})
                else:
                    self.write(stream, data, address)

    def fresh_state(self):
        now = time.monotonic()
        if self.ego is None or now - self.ego[0] > FRESH_S:
            raise RuntimeError("Ego reception is stale")
        if self.collision is None or now - self.collision[0] > FRESH_S:
            raise RuntimeError("Collision reception is stale")
        return self.ego[1]

    def park_until_still(self, stop_s):
        deadline = time.monotonic() + stop_s
        settled_since = None
        while time.monotonic() < deadline:
            tick = time.monotonic()
            # Brake in Drive until stopped, then select Park.
            stopped = (self.ego is not None and tick - self.ego[0] < FRESH_S
                       and abs(self.ego[1]["speed_kph"]) <= STOP_KPH)
            gear = PARK if stopped else DRIVE
            self.transmit(gear, 0.0, 1.0, 0.0)
            self.receive_until(tick + TICK_S)
            try:
                state = self.fresh_state()
            except RuntimeError:
                settled_since = None
                continue
            if state["gear"] == PARK and abs(state["speed_kph"]) <= STOP_KPH:
                settled_since = settled_since or time.monotonic()
                if time.monotonic() - settled_since >= 0.5:
                    return state
            else:
                settled_since = None
        raise RuntimeError("stationary Park was not verified")

    def drive(self, rows, initial):
        started = time.monotonic()
        row_index = 0
        next_tick = started
        yaw = math.radians(initial["rpy_deg"][2])
        left_x, left_y = -math.sin(yaw), math.cos(yaw)
        initial_x, initial_y = initial["position_m"][:2]
        while time.monotonic() - started < rows[-1][0] + 0.1:
            state = self.motion_state(initial)
            if self.opts.max_lateral_m is not None:
                x, y = state["position_m"][:2]
                lateral = left_x * (x - initial_x) + left_y * (y - initial_y)
                if abs(lateral) > self.opts.max_lateral_m:
                    raise RuntimeError("profile lateral guard exceeded")
            elapsed = time.monotonic() - started
            while row_index + 1 < len(rows) and rows[row_index + 1][0] <= elapsed:
                row_index += 1
            self.transmit(DRIVE, *rows[row_index][1:])
            next_tick = max(next_tick + TICK_S, time.monotonic())
            self.receive_until(next_tick)

    def motion_state(self, initial):
        state = self.fresh_state()
        if self.fault:
            raise RuntimeError(self.fault)
        if state["map_id"] != initial["map_id"] or state["control_mode"] != EXTERNAL_CONTROL:
            raise RuntimeError("map or external control changed")
        if abs(state["speed_kph"]) > self.opts.max_speed_kph:
            raise RuntimeError("speed guard exceeded")
        if math.dist(state["position_m"][:2], initial["position_m"][:2]) > self.opts.max_displacement_m:
            raise RuntimeError("distance guard exceeded")
        return state

    def check_followup_runout(self, rows, initial, current):
        brake_start = rows[-1][0]
        for elapsed, _, brake, _ in reversed(rows):
            if brake < 0.5:
                break
            brake_start = elapsed
        speed_limit = self.opts.max_speed_kph / 3.6
        distance = math.dist(initial["position_m"][:2], current["position_m"][:2])
        reserve = speed_limit * (brake_start + 0.3) + speed_limit * speed_limit / 6.0
        if distance + reserve > self.opts.max_displacement_m:
            raise RuntimeError("insufficient straight-track runout for the followup profile")

    def straight_speed_run(self, initial, progress):
        started = time.monotonic()
        next_tick = started
        target = self.opts.target_speed_kph
        heading = math.radians(initial["rpy_deg"][2])
        course = (math.cos(heading), math.sin(heading))
        center_x, center_y = initial["position_m"][:2]
        integral = 0.0
        stable_since = None
        while time.monotonic() - started < self.opts.duration:
            state = self.motion_state(initial)
            speed = state["speed_kph"] / 3.6
            error = (target - state["speed_kph"]) / 3.6
            dx = state["position_m"][0] - center_x
            dy = state["position_m"][1] - center_y
            along = dx * course[0] + dy * course[1]
            lateral = -dx * course[1] + dy * course[0]
            progress["max_abs_lateral_m"] = max(progress["max_abs_lateral_m"], abs(lateral))
            progress["traveled_before_brake_m"] = max(progress["traveled_before_brake_m"], along)
            if abs(lateral) > self.opts.max_lateral_m:
                raise RuntimeError("straight-lane lateral guard exceeded")
            if along + 0.3 * speed + speed * speed / 6.0 > self.opts.max_displacement_m:
                raise RuntimeError("insufficient remaining distance for braking reserve")
            heading_error = math.remainder(math.radians(state["rpy_deg"][2]) - heading, 2 * math.pi)
            steer = math.degrees(-0.8 * heading_error - math.atan2(0.8 * lateral, max(speed, 4.0)))
            steer = max(-min(4.0, self.opts.max_steer_deg), min(steer, 4.0, self.opts.max_steer_deg))
            now = time.monotonic()
            if abs(error) <= 2.0 / 3.6:
                stable_since = stable_since or now
                progress["near_target_dwell_s"] = max(progress["near_target_dwell_s"], now - stable_since)
                if (now - stable_since >= self.opts.target_hold_s
                        and self.max_speed_kph >= target - 0.05):
                    return
            else:
                stable_since = None
            if abs(error) < 2.0:
                integral = max(-0.14, min(0.35, integral + 0.065 * error * TICK_S))
            throttle = max(0.0, min(self.opts.max_throttle, 0.17 + 0.16 * error + integral))
            brake = min(0.25, max(0.0, -0.12 * (error + 0.3))) if throttle == 0.0 else 0.0
            self.transmit(DRIVE, throttle, brake, steer)
            next_tick = max(next_tick + TICK_S, time.monotonic())
            self.receive_until(next_tick)
        raise RuntimeError("straight-speed target and dwell were not verified before the timeout")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--map-label", required=True)
    parser.add_argument("--expected-link-prefix")
    parser.add_argument("--duration", type=float, default=6.0)
    stimulus = parser.add_mutually_exclusive_group()
    stimulus.add_argument("--profile", type=Path)
    stimulus.add_argument("--park-only", action="store_true", help="verify Park and capture an independent stop")
    stimulus.add_argument("--target-speed-kph", type=float, help="guarded straight-track speed and dwell measurement")
    parser.add_argument("--followup-profile", type=Path,
                        help="run a steering stimulus after the straight-speed dwell is verified")
    parser.add_argument("--execute", action="store_true", help="send commands to the exclusive simulator")
    parser.add_argument("--max-speed-kph", type=float)
    parser.add_argument("--max-displacement-m", type=float)
    parser.add_argument("--max-lateral-m", type=float)
    parser.add_argument("--target-hold-s", type=float, default=5.0)
    parser.add_argument("--max-throttle", type=float, default=0.75)
    parser.add_argument("--max-steer-deg", type=float, default=40.0)
    for flag, port in (
        ("ego-port", 9110), ("ego-source-port", 9100),
        ("competition-port", 9099), ("competition-source-port", 9088),
        ("collision-port", 9092), ("collision-source-port", 9091),
        ("command-port", 9093), ("command-source-port", 9094),
    ):
        parser.add_argument(f"--{flag}", type=int, default=port)
    args = parser.parse_args()
    if not all(math.isfinite(x) and x > 0 for x in (args.duration, args.max_steer_deg)):
        parser.error("duration and maximum steering angle must be finite and positive")
    if bool(args.profile or args.park_only or args.target_speed_kph is not None) != args.execute:
        parser.error("command modes need --execute; omit all command modes for passive capture")
    if args.execute and not args.expected_link_prefix:
        parser.error("commands require the expected link series")
    if (args.profile or args.target_speed_kph is not None) and not all(
        x is not None and math.isfinite(x) and x > 0 for x in
        (args.max_speed_kph, args.max_displacement_m)
    ):
        parser.error("motion requires explicit speed/distance guards")
    if args.max_lateral_m is not None and (
        not math.isfinite(args.max_lateral_m) or args.max_lateral_m <= 0
    ):
        parser.error("lateral guard must be finite and positive")
    if args.followup_profile and args.target_speed_kph is None:
        parser.error("--followup-profile requires --target-speed-kph")
    if args.target_speed_kph is not None and (
        not all(x is not None and math.isfinite(x) and x > 0 for x in
                (args.target_speed_kph, args.max_lateral_m, args.target_hold_s, args.max_throttle))
        or args.max_speed_kph <= args.target_speed_kph or args.max_throttle > 1.0
    ):
        parser.error("straight speed mode requires a finite target below the guard, lateral guard and bounded throttle")
    return args


def interrupted(_number, _frame):
    raise KeyboardInterrupt


def main():
    args = parse_args()
    requested_profile = args.profile or args.followup_profile
    rows = profile(requested_profile, args.max_steer_deg)
    args.output.mkdir(parents=True, exist_ok=False)
    metadata = vars(args).copy()
    for key in ("output", "profile", "followup_profile"):
        metadata[key] = str(metadata[key]) if metadata[key] else None
    if requested_profile:
        content = requested_profile.read_bytes()
        (args.output / "profile.csv").write_bytes(content)
        metadata["profile_sha256"] = hashlib.sha256(content).hexdigest()
    summary = {"configuration": metadata, "initial": None, "terminal": None, "status": "FAILED"}
    signal.signal(signal.SIGTERM, interrupted)
    with ExitStack() as stack:
        logs = stack.enter_context((args.output / "udp.jsonl").open("x", buffering=1))
        try:
            runner = Acquisition(args, stack, logs)
            runner.receive_until(time.monotonic() + min(args.duration, 1.0))
            initial = runner.fresh_state()
            summary["initial"] = initial
            if args.expected_link_prefix and not initial["link"].startswith(args.expected_link_prefix):
                raise RuntimeError(f"expected start link {args.expected_link_prefix}, saw {initial['link']}")
            if args.park_only:
                if initial["control_mode"] != EXTERNAL_CONTROL:
                    raise RuntimeError("Park capture requires external control")
                runner.park_until_still(10.0)
                runner.receive_until(time.monotonic() + args.duration)
                terminal = runner.fresh_state()
                if (terminal["gear"] != PARK or abs(terminal["speed_kph"]) > STOP_KPH
                        or terminal["link"] != initial["link"] or runner.fault):
                    raise RuntimeError("stationary Park acquisition was interrupted")
                summary["terminal"] = terminal
                summary["status"] = "CAPTURED"
            elif args.execute:
                if (initial["gear"] != PARK or initial["control_mode"] != EXTERNAL_CONTROL
                        or abs(initial["speed_kph"]) > STOP_KPH or runner.fault):
                    raise RuntimeError("initial stationary Park / external control / collision check failed")
                try:
                    if args.target_speed_kph is None:
                        runner.drive(rows, initial)
                    else:
                        progress = {"near_target_dwell_s": 0.0, "traveled_before_brake_m": 0.0,
                                    "max_abs_lateral_m": 0.0}
                        summary["straight_speed_run"] = progress
                        runner.straight_speed_run(initial, progress)
                        if args.followup_profile:
                            summary["followup_initial"] = runner.motion_state(initial)
                            runner.check_followup_runout(rows, initial, summary["followup_initial"])
                            runner.drive(rows, initial)
                finally:
                    summary["terminal"] = runner.park_until_still(10.0)
                summary["status"] = "CAPTURED"
            else:
                runner.receive_until(time.monotonic() + max(0.0, args.duration - 1.0))
                summary["terminal"] = runner.fresh_state()
                summary["status"] = "CAPTURED"
        except (OSError, RuntimeError, KeyboardInterrupt) as error:
            summary["detail"] = str(error) or type(error).__name__
        finally:
            if "runner" in locals():
                summary["counts"] = dict(runner.counts)
                summary["max_speed_kph"] = runner.max_speed_kph
                summary["collision_fault"] = runner.fault
            (args.output / "receipt.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({key: summary.get(key) for key in
                      ("status", "detail", "counts", "max_speed_kph", "collision_fault")}))
    return 0 if summary["status"] == "CAPTURED" else 1


if __name__ == "__main__":
    raise SystemExit(main())
