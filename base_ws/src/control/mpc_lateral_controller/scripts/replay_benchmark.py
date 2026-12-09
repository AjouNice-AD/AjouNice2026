#!/usr/bin/env python3
"""Replay a finished ROS1 bag into the MPC shadow node and record wall timing."""

import argparse
from collections import Counter
from contextlib import ExitStack
import csv
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from urllib.parse import urlsplit
import xmlrpc.client


NODE = "/mpc_lateral_controller"
OBSERVER = "/mpc_replay_benchmark"
TRAJECTORY = "/planning/trajectory"
STATE = "/localization/control_kinematic_state"
TIMING_FIELDS = (
    "release_lateness_ms", "tick_compute_ms", "release_to_command_ms",
    "solver_ms", "iterations", "controller_valid", "deadline_miss",
    "state_age_ms", "trajectory_age_ms", "qp_update_ms", "core_total_ms",
    "control_variables", "qp_step_fraction",
)
BLOCKED_OUTPUTS = {"/ctrl_cmd", "/control/command/steering"}


class LocalMasterTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 0.5
        return connection


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def master_call(master, method, *args):
    code, status, value = getattr(master, method)(OBSERVER, *args)
    if code != 1:
        raise RuntimeError(f"ROS master {method} failed: {status}")
    return value


def allocate_local_port():
    inherited = urlsplit(os.environ.get("ROS_MASTER_URI", "http://localhost:11311")).port
    while True:
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        if port != 11311 and port != inherited:
            return port


def start_process(stack, output, name, argv):
    log = stack.enter_context((output / f"{name}.log").open("w"))
    process = subprocess.Popen(
        argv, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
        start_new_session=True,
    )
    stack.callback(stop_process, process)
    return process


def stop_process(process):
    # Send signals only to a subprocess group started by this invocation.
    for sig, timeout in ((signal.SIGINT, 4), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
        if process.poll() is not None:
            return
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=timeout)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            pass


def wait_ready(description, deadline_s, process, condition):
    deadline = time.monotonic() + deadline_s
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"{description} exited with code {process.returncode}")
        try:
            if condition():
                return
        except (OSError, xmlrpc.client.ProtocolError):
            pass
        time.sleep(0.1)
    raise RuntimeError(f"{description} did not become ready")


def stats(values):
    values = sorted(value for value in values if value is not None and math.isfinite(value))
    if not values:
        return {"n": 0}

    def percentile(fraction):
        position = (len(values) - 1) * fraction
        i = int(position)
        return values[i] + (position - i) * (values[min(i + 1, len(values) - 1)] - values[i])

    return {
        "n": len(values), "p50": percentile(0.5), "p95": percentile(0.95),
        "p99": percentile(0.99), "max": values[-1],
    }


def qp_step_category(row):
    fraction = row.get("qp_step_fraction")
    if fraction is None:
        return "unavailable"
    if fraction == 1.0:
        return "full"
    if fraction == 0.0:
        return "anchor_only"
    return "backtracked"


class Collector:
    def __init__(self, output, warmup_s):
        import rospy
        from std_msgs.msg import Float64MultiArray, String

        self.rospy = rospy
        self.warmup_ns = int(warmup_s * 1e9)
        self.lock = threading.Lock()
        self.output = output
        self.rows = []
        self.first_ros_ns = None
        self.previous_ros_ns = None
        self.malformed = 0
        self.status_counts = Counter()
        self.model_counts = Counter()
        self.failure_counts = Counter()
        self.subscribers = [
            rospy.Subscriber(f"{NODE}/debug/timing", Float64MultiArray, self.timing, queue_size=100),
            rospy.Subscriber(f"{NODE}/debug/solver_status", String, self.status, queue_size=100),
            rospy.Subscriber(f"{NODE}/debug/active_model", String, self.model, queue_size=100),
            rospy.Subscriber(f"{NODE}/shadow/failure_reason", String, self.failure, queue_size=100),
        ]

    def timing(self, msg):
        ros_ns = self.rospy.Time.now().to_nsec()
        receive_ns = time.monotonic_ns()
        with self.lock:
            if (len(msg.data) < 9 or any(msg.data[i] not in (0.0, 1.0) for i in (5, 6))
                    or (len(msg.data) >= len(TIMING_FIELDS) and not 0.0 <= msg.data[12] <= 1.0)):
                self.malformed += 1
                return
            if ros_ns and self.first_ros_ns is None:
                self.first_ros_ns = ros_ns
            after_warmup = self.first_ros_ns is not None and ros_ns >= self.first_ros_ns + self.warmup_ns
            advancing = bool(ros_ns and ros_ns != self.previous_ros_ns)
            self.previous_ros_ns = ros_ns
            values = {
                field: value if math.isfinite(value) else None
                for field, value in zip(TIMING_FIELDS, msg.data)
            }
            self.rows.append({
                "ros_stamp_ns": ros_ns, "receive_monotonic_ns": receive_ns,
                "measured": after_warmup and advancing, **values,
            })

    def count(self, counters, value):
        ros_ns = self.rospy.Time.now().to_nsec()
        with self.lock:
            if self.first_ros_ns is not None and ros_ns >= self.first_ros_ns + self.warmup_ns:
                counters[value] += 1

    def status(self, msg):
        self.count(self.status_counts, msg.data)

    def model(self, msg):
        self.count(self.model_counts, msg.data)

    def failure(self, msg):
        if msg.data:
            self.count(self.failure_counts, msg.data)

    def finish(self):
        for subscriber in self.subscribers:
            subscriber.unregister()
        with self.lock, (self.output / "timing.csv").open("w", newline="") as file:
            writer = csv.DictWriter(file, (
                "ros_stamp_ns", "receive_monotonic_ns", "measured", *TIMING_FIELDS,
            ))
            writer.writeheader()
            writer.writerows(self.rows)
            measured = [row for row in self.rows if row["measured"]]
            valid = [row for row in measured if row["controller_valid"] == 1.0]
            total = len(measured)
            publish = stats(row.get("release_to_command_ms") for row in valid)
            publish_by_qp_step = {}
            for row in valid:
                publish_by_qp_step.setdefault(qp_step_category(row), []).append(
                    row.get("release_to_command_ms"))
            deadline_misses = sum(row["deadline_miss"] == 1.0 for row in measured)
            valid_span_ns = valid[-1]["receive_monotonic_ns"] - valid[0]["receive_monotonic_ns"] if valid else 0
            return {
                "received_rows": len(self.rows), "measured_rows": total,
                "valid_commands": len(valid), "invalid_commands": total - len(valid),
                "deadline_misses": deadline_misses, "malformed_messages": self.malformed,
                "release_lateness_ms": stats(row.get("release_lateness_ms") for row in measured),
                "release_to_valid_command_ms": publish,
                "valid_qp_step_counts": {group: len(samples) for group, samples in publish_by_qp_step.items()},
                "release_to_valid_command_ms_by_qp_step": {
                    group: stats(samples) for group, samples in publish_by_qp_step.items()
                },
                "core_timing_on_valid_commands": {
                    field: stats(row.get(field) for row in valid)
                    for field in ("solver_ms", "qp_update_ms", "core_total_ms", "iterations")
                },
                "controller_valid_rate_hz": (
                    (len(valid) - 1) * 1e9 / valid_span_ns if valid_span_ns > 0 else None
                ),
                "solver_status_topic_counts": dict(self.status_counts),
                "active_model_topic_counts": dict(self.model_counts),
                "failure_reason_topic_counts": dict(self.failure_counts),
                "replay_timing_screen": bool(
                    total and not self.malformed and not deadline_misses
                    and publish.get("p99", math.inf) <= 15.0
                ),
            }


def run_worker(manifest_file):
    case = json.loads(manifest_file.read_text())
    output = manifest_file.parent
    port = case["master_port"]
    master_uri = f"http://127.0.0.1:{port}"
    os.environ.update(
        ROS_MASTER_URI=master_uri, ROS_IP="127.0.0.1", ROS_HOME=str(output / "ros"),
        ROS_LOG_DIR=str(output / "ros" / "log"),
    )
    os.environ.pop("ROS_HOSTNAME", None)
    (output / "ros" / "log").mkdir(parents=True, exist_ok=True)
    master = xmlrpc.client.ServerProxy(master_uri, transport=LocalMasterTransport())

    # Check readiness of the master we own. A pre-existing server on the port is rejected.
    with ExitStack() as processes:
        master_process = start_process(processes, output, "rosmaster", [
            "rosmaster", "--core", "--port", str(port),
        ])

        def master_ready():
            if master_call(master, "getPid") != master_process.pid:
                raise RuntimeError("ROS master belongs to another process")
            return True

        wait_ready("isolated ROS master", 10, master_process, master_ready)
        master_call(master, "setParam", "/use_sim_time", True)
        import rospy
        rospy.init_node(OBSERVER.lstrip("/"), disable_signals=True)
        collector = Collector(output, case["warmup_s"])
        launch = [
            "roslaunch", "mpc_lateral_controller", "mpc_pi.launch", "shadow:=true",
            f"model:={case['model']}", f"horizon_steps:={case['horizon_steps']}",
            f"prediction_dt_s:={case['prediction_dt_s']}",
            f"fine_steering_steps:={case['fine_steering_steps']}",
            f"tail_block_steps:={case['tail_block_steps']}",
        ]
        if case["mpc_config"]:
            launch.append(f"mpc_config:={case['mpc_config']}")
        try:
            controller = start_process(processes, output, "mpc_launch", launch)

            def controller_ready():
                pubs, subs, _ = master_call(master, "getSystemState")
                advertised = dict(pubs)
                subscribed = dict(subs)
                if BLOCKED_OUTPUTS.intersection(advertised):
                    raise RuntimeError("Actuating output detected in the shadow ROS master")
                return (
                    NODE in advertised.get(f"{NODE}/debug/timing", [])
                    and NODE in subscribed.get(TRAJECTORY, [])
                    and NODE in subscribed.get(STATE, [])
                )

            wait_ready("MPC shadow controller", 20, controller, controller_ready)
            write_json(output / "loaded_controller_params.json", master_call(master, "getParam", NODE))
            # The topic allowlist excludes every command or actuator topic in the recording.
            playback = [
                "rosbag", "play", "--quiet", "--clock", "--delay=0.5",
                "--start", str(case["start_s"]), "--duration", str(case["duration_s"]),
                case["bag"], "--topics", TRAJECTORY, STATE,
            ]
            player = start_process(processes, output, "rosbag_play", playback)
            deadline = time.monotonic() + case["duration_s"] + 25.0
            while player.poll() is None:
                if time.monotonic() > deadline:
                    raise RuntimeError("Bag replay exceeded its wall-clock allowance")
                if controller.poll() is not None:
                    raise RuntimeError("MPC shadow controller exited during replay")
                if not controller_ready():
                    raise RuntimeError("MPC shadow controller lost its topics during replay")
                time.sleep(0.2)
            if player.returncode != 0:
                raise RuntimeError(f"rosbag play exited with code {player.returncode}")
        finally:
            result = collector.finish()
            write_json(output / "summary.json", {**case, **result})
            rospy.signal_shutdown("replay benchmark finished")

    if result["measured_rows"] == 0:
        raise RuntimeError("No MPC timing data were collected in the replay window")
    return 0


def load_bag_info(path):
    import rosbag

    with rosbag.Bag(str(path), "r") as bag:
        topics = bag.get_type_and_topic_info().topics
        for name, expected in (
            (TRAJECTORY, "autoware_planning_msgs/Trajectory"), (STATE, "nav_msgs/Odometry"),
        ):
            record = topics.get(name)
            if record is None or record.msg_type != expected or not record.message_count:
                raise ValueError(f"{path}: missing {name} with type {expected}")
        start, end = bag.get_start_time(), bag.get_end_time()
        return start, end, {name: topics[name].message_count for name in (TRAJECTORY, STATE)}


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", action="append", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="A new output directory")
    parser.add_argument("--horizon-steps", type=int, nargs="+", default=[30, 24])
    parser.add_argument("--prediction-dt", type=float, default=0.05, help="Seconds per step")
    parser.add_argument("--fine-steering-steps", type=int, default=0)
    parser.add_argument("--tail-block-steps", type=int, default=1)
    parser.add_argument("--model", choices=("kinematic", "dynamic", "dynamic_lut", "dynamic_pacejka"),
                        default="kinematic")
    parser.add_argument("--mpc-config", type=Path, help="Identified vehicle/controller YAML")
    parser.add_argument("--start", type=float, default=0.0, help="Start offset in each bag")
    parser.add_argument("--duration", type=float, help="Seconds of playback, default entire bag")
    parser.add_argument("--warmup", type=float, default=2.0, help="Seconds excluded from metrics")
    args = parser.parse_args(argv)
    if any(not shutil.which(name) for name in ("rosmaster", "roslaunch", "rosbag")):
        parser.error("Source the ROS and built MPC workspace setup.bash files first")
    if args.model != "kinematic" and args.mpc_config is None:
        parser.error(f"{args.model} replay requires explicit identified parameters in --mpc-config")
    if args.mpc_config is not None and not args.mpc_config.is_file():
        parser.error("--mpc-config does not exist")
    times = [args.start, args.warmup, args.prediction_dt]
    if args.duration is not None:
        times.append(args.duration)
    if not all(map(math.isfinite, times)) or min(times) < 0 or args.prediction_dt == 0:
        parser.error("Replay and prediction times must be finite and nonnegative, with dt > 0")
    if min(args.horizon_steps) < 1 or len(set(args.horizon_steps)) != len(args.horizon_steps):
        parser.error("Horizon steps must be positive and unique")
    if not 0 <= args.fine_steering_steps <= min(args.horizon_steps) or args.tail_block_steps < 1:
        parser.error("Invalid steering block lengths")

    bags = [path.resolve() for path in args.bag]
    if len(set(bags)) != len(bags) or any(p.suffix != ".bag" or not p.is_file() for p in bags):
        parser.error("Supply distinct finalized .bag files")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    all_summaries = []
    for index, bag in enumerate(bags, 1):
        start, end, counts = load_bag_info(bag)
        duration = end - start - args.start
        if args.duration is not None:
            duration = min(args.duration, duration)
        if duration <= args.warmup:
            raise ValueError(f"{bag}: replay duration must exceed warm up")
        for horizon in args.horizon_steps:
            directory = output / f"{index:02d}_{args.model}_N{horizon:03d}"
            directory.mkdir()
            manifest = directory / "case.json"
            bag_stat = bag.stat()
            write_json(manifest, {
                "bag": str(bag), "bag_start": start, "bag_end": end,
                "bag_size_bytes": bag_stat.st_size, "bag_mtime_ns": bag_stat.st_mtime_ns,
                "bag_input_message_counts": counts, "measurement": "offline_shadow_replay",
                "master_port": allocate_local_port(), "model": args.model,
                "horizon_steps": horizon, "prediction_dt_s": args.prediction_dt,
                "fine_steering_steps": args.fine_steering_steps, "tail_block_steps": args.tail_block_steps,
                "mpc_config": str(args.mpc_config.resolve()) if args.mpc_config else None,
                "start_s": args.start, "duration_s": duration, "warmup_s": args.warmup,
            })
            print(f"Replaying {bag.name}, N={horizon}, logs {directory}", flush=True)
            subprocess.run([sys.executable, str(Path(__file__).resolve()), "--_worker", str(manifest)],
                           check=True)
            detail = json.loads((directory / "summary.json").read_text())
            all_summaries.append(detail)
            write_json(output / "summary.json", all_summaries)
    return 0


if __name__ == "__main__":
    try:
        if len(sys.argv) == 3 and sys.argv[1] == "--_worker":
            sys.exit(run_worker(Path(sys.argv[2])))
        sys.exit(main(sys.argv[1:]))
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        print(f"replay_benchmark: {error}", file=sys.stderr)
        sys.exit(1)
