#!/usr/bin/env python3
"""Run one frozen MORAI trial on an operator-coordinated, sensor-only ROS graph."""

import argparse
from contextlib import ExitStack
import fcntl
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
from threading import Lock
import time
from xml.etree import ElementTree
import xmlrpc.client

from morai_ab import VALIDATOR_NETWORK_PROFILE, bundled_reference, reference_message, require_isolated_master, sha256
from replay_benchmark import LocalMasterTransport, start_process, stop_process, wait_ready


CTRL = "/ctrl_cmd"
RAW_CTRL = "/mpc_ab/raw_ctrl_cmd"
PI = "/longi_pi_autoware"
SENDER = "/morai_ctrl_cmd_udp_sender"
REFERENCE = "/mpc_ab_reference"
GATE = "/mpc_ab_command_gate"
RECORDER = "/mpc_ab_recorder"
ODOM = "/localization/kinematic_state"
SMOOTH = "/localization/control_kinematic_state"
SMOOTH_GLOBAL = "/mpc_ab/smooth_global_state"
SMOOTH_NODE = "/mpc_ab/smooth/smooth_control_state_publisher"
BAG_TOPICS = (
    "/planning/trajectory", "/Ego_topic", "/CollisionData", ODOM, CTRL, RAW_CTRL,
    SMOOTH, SMOOTH_GLOBAL, "/sensor/gps", "/sensor/imu", "/Competition_topic",
    "/vehicle/status/gear", "/vehicle/status/control_mode",
    "/control/command/steering", "/control/autoware/controller_valid",
    "/control/autoware/failure_reason", "/purepursuit_autoware/debug/controller_state",
    "/mpc_lateral_controller/debug/timing", "/mpc_lateral_controller/debug/solver_status",
    "/mpc_lateral_controller/debug/active_model", "/mpc_lateral_controller/debug/estimated_vy",
    "/mpc_lateral_controller/debug/estimated_vy_valid", "/competition/raw_twist", "/tf", "/tf_static",
    "/mpc_ab/smooth/tf", "/mpc_ab/smooth/tf_static",
)


class Graph:
    def __init__(self, uri):
        self.master = xmlrpc.client.ServerProxy(uri, transport=LocalMasterTransport())

    def snapshot(self):
        code, status, state = self.master.getSystemState(GATE)
        if code != 1:
            raise RuntimeError(status)
        return dict(state[0]), dict(state[1])

    def idle(self):
        publishers, subscribers = self.snapshot()
        occupied = (
            "/planning/trajectory", CTRL, RAW_CTRL, "/control/command/steering",
            "/control/autoware/controller_valid",
        )
        if any(publishers.get(topic) for topic in occupied) or SENDER in subscribers.get(CTRL, []):
            raise RuntimeError("trial graph already has a command sender, controller or trajectory publisher")
        for topic in ("/Ego_topic", "/CollisionData"):
            if publishers.get(topic) != ["/morai_ego_udp_receiver"]:
                raise RuntimeError(f"expected the sensor-only MORAI receiver on {topic}")
        if len(publishers.get(ODOM, [])) != 1:
            raise RuntimeError("expected one MORAI GT odometry provider")

    def assert_owners(self, armed, reference_ready=True):
        publishers, subscribers = self.snapshot()
        expected = {CTRL: [GATE], "/planning/trajectory": [REFERENCE] if reference_ready else []}
        if armed:
            expected[RAW_CTRL] = [PI]
        for topic, owners in expected.items():
            if publishers.get(topic, []) != owners:
                raise RuntimeError(f"unexpected publisher on {topic}: {publishers.get(topic)}")
        if SENDER not in subscribers.get(CTRL, []):
            raise RuntimeError("owned UDP command sender is unavailable")

    def executable(self, name):
        code, status, uri = self.master.lookupNode(GATE, name)
        if code != 1:
            raise RuntimeError(status)
        node = xmlrpc.client.ServerProxy(uri, transport=LocalMasterTransport())
        code, status, pid = node.getPid(GATE)
        if code != 1:
            raise RuntimeError(status)
        exe = Path(f"/proc/{pid}/exe")
        return {"pid": pid, "file": os.readlink(exe), "sha256": sha256(exe)}


class CommandGate:
    """Forward unmodified PI commands while armed and hold brake in every other state."""

    def __init__(self):
        import rospy
        from morai_msgs.msg import CtrlCmd

        self.lock = Lock()
        self.armed = False
        self.last_forward = 0.0
        self.publisher = rospy.Publisher(CTRL, CtrlCmd, queue_size=1, tcp_nodelay=True)
        self.subscriber = rospy.Subscriber(RAW_CTRL, CtrlCmd, self.receive, queue_size=1, tcp_nodelay=True)
        self.brake = CtrlCmd(longlCmdType=1, brake=1.0)
        self.timer = rospy.Timer(rospy.Duration(0.02), self.tick)

    def receive(self, message):
        if (message._connection_header or {}).get("callerid") != PI or message.longlCmdType != 1:
            return
        if not all(math.isfinite(value) for value in (message.accel, message.brake, message.steering)):
            return
        with self.lock:
            if self.armed:
                self.publisher.publish(message)
                self.last_forward = time.monotonic()

    def tick(self, _event):
        with self.lock:
            if not self.armed or time.monotonic() - self.last_forward > 0.06:
                self.publisher.publish(self.brake)

    def arm(self):
        with self.lock:
            self.last_forward = 0.0
            self.armed = True

    def disarm(self):
        with self.lock:
            self.armed = False
            self.publisher.publish(self.brake)

    def close(self):
        self.timer.shutdown()
        self.subscriber.unregister()
        self.publisher.unregister()


def candidate_launch(repo, args):
    follower = repo / "base_ws/src/control/trajectory_follower"
    state_topic = SMOOTH if getattr(args, "smooth_launch", None) else ODOM
    if args.model == "pp":
        return follower / "launch/pp_pi_autoware.launch", {
            "repo_root": repo, "kinematic_state_topic": state_topic,
        }
    mpc = follower.parent / "mpc_lateral_controller"
    return mpc / "launch/mpc_pi.launch", {
        "shadow": "false", "kinematic_state_topic": state_topic, "model": args.model,
        "horizon_steps": args.horizon_steps, "prediction_dt_s": args.prediction_dt_s,
        "fine_steering_steps": args.fine_steering_steps, "tail_block_steps": args.tail_block_steps,
        "mpc_config": args.mpc_config or mpc / "config/ioniq5_effective_test.yaml",
        "common_config": follower / "config/trajectory_follower_autoware.yaml",
        "pi_config": follower / "config/longi_pi_autoware.yaml",
        "vehicle_config": repo / "configs/vehicle/ioniq5.yaml",
    }


def controller_wrapper(path, launch, arguments, use_smooth=False):
    root = ElementTree.Element("launch")
    group = ElementTree.SubElement(root, "group")
    ElementTree.SubElement(group, "remap", {"from": CTRL, "to": RAW_CTRL})
    if use_smooth:
        ElementTree.SubElement(group, "remap", {"from": ODOM, "to": SMOOTH_GLOBAL})
    include = ElementTree.SubElement(group, "include", {"file": str(launch)})
    for name, value in arguments.items():
        ElementTree.SubElement(include, "arg", {"name": name, "value": str(value)})
    ElementTree.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def scenario_paths(bundle, manifest, scenario_dir):
    native_map = manifest.get("morai_map")
    if native_map and any(not manifest.get(key) for key in ("scenario_file", "scenario_sha256")):
        raise ValueError("alternate-map trial needs a saved native MORAI scenario")
    names = [Path(manifest[field]).name for field in ("scenario_file", "network_file")]
    route = str(manifest["corner"])
    route_scenario = (
        re.fullmatch(r"k[cr][0-9][a-z0-9]*", route)
        and names[0] == f"mpc_{route}_{manifest['reference_sha256'][:10]}.json"
        and re.fullmatch(r"mpc_k[cr][0-9][a-z0-9]*_[a-f0-9]{10}\.json", names[0])
    )
    if (not (names[0].startswith("mpc_ab_") or route_scenario)
            or names[1] != f"{Path(names[0]).stem}_MN.json"):
        raise ValueError("expected a frozen MPC scenario and matching sidecar")
    paths = (scenario_dir / names[0], scenario_dir / "EgoNetwork" / names[1])
    for path, field in zip(paths, ("scenario_sha256", "network_sha256")):
        if sha256(path) != manifest[field]:
            raise ValueError(f"staged MORAI file differs from the bundle: {path}")
    if native_map and (scenario_dir.name != native_map["name"]
                       or json.loads(paths[0].read_text())["mapInfo"]["mapName"] != native_map["name"]):
        raise ValueError("staged scenario and scenario directory must match the alternate native MORAI map")
    bundle_network = bundle / manifest["network_file"]
    if sha256(bundle_network) != manifest["network_sha256"]:
        raise ValueError("network sidecar in the trial bundle differs from its manifest")
    return paths


def settled_road_offset(manifest):
    if manifest.get("morai_map"):
        offset = float(manifest["expected_settled_road_offset_m"])
        if not math.isfinite(offset):
            raise ValueError("alternate-map trial needs a finite settled road offset")
        return offset
    return (manifest["expected_morai_pose"]["z"] + manifest["map_to_morai"]["xyz"][2]
            - manifest["start_map"]["z"])


def road_surface_receipt(bundle, manifest, points):
    """Bind live pavement observations to the exact frozen route."""
    path = bundle / "road_surface.json"
    route = str(manifest["corner"])
    native_map = manifest.get("morai_map")
    if not path.is_file():
        if native_map or re.fullmatch(r"k[cr][0-9][a-z0-9]*", route):
            raise ValueError("generated routes need road_surface.json with MORAI pavement observations")
        return None
    proof = json.loads(path.read_text())
    expected_map_name = native_map["name"] if native_map else "R_KR_PR_K-city_2025"
    if (proof.get("reference_sha256") != manifest["reference_sha256"]
            or proof.get("map") != expected_map_name
            or proof.get("source") != "MORAI parked visual survey"
            or (native_map and proof.get("native_map_id") != native_map["native_id"])):
        raise ValueError("road surface proof must match the current MORAI map and reference")
    import numpy as np

    clearance = settled_road_offset(manifest)
    end_station = float(points[-1, 0])
    station_rounding_m = 1e-9
    positions = []
    for sample in proof.get("paved_samples", []):
        station = float(sample["station_m"])
        if not -station_rounding_m <= station <= end_station + station_rounding_m:
            raise ValueError("road surface observation has an invalid reference station")
        station = max(0.0, min(station, end_station))
        image = (path.parent / sample["image"]).resolve()
        if not image.is_file() or sha256(image) != sample["image_sha256"]:
            raise ValueError("road surface observation image does not match its SHA-256")
        expected = [float(np.interp(station, points[:, 0], points[:, dimension])) for dimension in (1, 2, 3)]
        actual = [float(coordinate) for coordinate in sample["parked_map_xyz_m"]]
        if (sample.get("surface") != "paved" or sample.get("park_verified") is not True
                or len(actual) != 3 or not all(math.isfinite(x) for x in actual)
                or math.dist(actual[:2], expected[:2]) > 0.5
                or abs(actual[2] - (expected[2] + clearance)) > 0.35):
            raise ValueError(f"MORAI pavement or parked geometry is unverified at station {station:.2f}")
        positions.append(station)
    positions = sorted(set(positions))
    if (len(positions) < 2 or positions[0] > 0.5 or end_station - positions[-1] > 0.5
            or any(b - a > 25.0 for a, b in zip(positions, positions[1:]))):
        raise ValueError("MORAI pavement observations must cover the start, end and intervals of at most 25 m")
    return {"path": str(path.resolve()), "sha256": sha256(path), "checked_stations_m": positions}


def load_scenario(path, request):
    from trajectory_batch_runner.morai_udp_client import MoraiScenarioLoadClient

    if (request["host"], request["port"]) != ("127.0.0.1", 9095):
        raise ValueError("expected the local MORAI ScenarioLoad endpoint")
    if not request["request"]["load_network_connection_data"]:
        raise ValueError("scenario loads must reconnect the validator network sidecar")
    with MoraiScenarioLoadClient({"morai.scenario_load_udp": request}) as client:
        return client.send(path)


def write_state(folder, state):
    path = folder / "trial.json"
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(state, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def bag_receipt(path):
    import rosbag

    with rosbag.Bag(str(path), "r") as bag:
        counts = {topic: bag.get_message_count(topic_filters=[topic]) for topic in BAG_TOPICS}
        last_command = None
        terminal_ego_time = None
        for topic, msg, stamp in bag.read_messages(topics=[CTRL, "/Ego_topic"]):
            if topic == CTRL:
                last_command = (stamp.to_sec(), msg)
            else:
                terminal_ego_time = stamp.to_sec()
        if not last_command or terminal_ego_time is None:
            terminal_brake = False
        else:
            stamp, msg = last_command
            terminal_brake = (
                msg.longlCmdType == 1 and msg.accel == 0.0 and msg.brake == 1.0 and msg.steering == 0.0
                and abs(stamp - terminal_ego_time) <= 0.25
            )
        return {"topic_counts": counts, "recorded_terminal_brake_and_ego": terminal_brake}


def release_sender(process, graph):
    stop_process(process)
    deadline = time.monotonic() + 2
    while SENDER in graph.snapshot()[1].get(CTRL, []):
        if time.monotonic() >= deadline:
            raise RuntimeError("command transport has not released its ROS subscription")
        time.sleep(0.05)


def start_smooth_provider(stack, output, graph, launch_path, manifest):
    import rospy
    from nav_msgs.msg import Odometry
    from trajectory_validator.metrics import normalize_angle, yaw_from_quaternion

    if graph.snapshot()[0].get(SMOOTH):
        raise RuntimeError("Smooth state already has a publisher before trial startup")
    process = start_process(stack, output, "smooth_localization", ["roslaunch", str(launch_path)])
    wait_ready("Smooth state provider", 15, process, lambda: graph.snapshot()[0].get(SMOOTH) == [SMOOTH_NODE])
    start = manifest["start_map"]
    deadline = time.monotonic() + 10
    settled = 0
    while time.monotonic() < deadline:
        message = rospy.wait_for_message(SMOOTH, Odometry, timeout=3)
        pose = message.pose.pose
        distance = math.hypot(pose.position.x - start["x"], pose.position.y - start["y"])
        heading = abs(normalize_angle(yaw_from_quaternion(pose.orientation) - start["yaw_rad"]))
        age = (rospy.Time.now() - message.header.stamp).to_sec()
        valid = (
            message.header.frame_id == "map" and message.child_frame_id == "base_link"
            and 0 <= age <= 0.25 and distance <= 0.75 and heading <= math.radians(5)
        )
        settled = settled + 1 if valid else 0
        if settled >= 3:
            return process, {"topic": SMOOTH, "node": SMOOTH_NODE, "start_position_error_m": distance,
                             "start_heading_error_deg": math.degrees(heading), "source_age_s": age,
                             "launch": str(launch_path), "launch_sha256": sha256(launch_path)}
    raise RuntimeError("Smooth pose did not settle at the verified stationary start")


def execute(args, repo, manifest, points, launch, launch_args):
    import rospy
    from morai_trial_monitor import TrialFailure, TrialMonitor

    require_isolated_master(args.master_uri)
    surface = road_surface_receipt(args.bundle, manifest, points)
    scenario, network = scenario_paths(args.bundle, manifest, args.scenario_dir)
    local_profile = repo / VALIDATOR_NETWORK_PROFILE
    if json.loads(network.read_text()) != json.loads(local_profile.read_text()):
        raise ValueError("staged network profile must match the local MORAI validator profile")
    script = Path(__file__).with_name("morai_ab.py")
    graph = Graph(args.master_uri)
    output = args.output
    output.mkdir(parents=True, exist_ok=False)
    wrapper = output / "controller.launch"
    smooth_launch = getattr(args, "smooth_launch", None)
    controller_wrapper(wrapper, launch, launch_args, use_smooth=bool(smooth_launch))
    state = {
        "status": "PREPARING", "model": args.model, "reference_sha256": manifest["reference_sha256"],
        "scenario_sha256": manifest["scenario_sha256"], "network_sha256": manifest["network_sha256"],
        "git_sha": subprocess.check_output(["git", "-C", str(repo), "rev-parse", "HEAD"], text=True).strip(),
        "controller_launch": str(launch), "controller_arguments": {k: str(v) for k, v in launch_args.items()},
    }
    if surface:
        state["road_surface"] = surface
    monitor_manifest = manifest
    if manifest.get("morai_map"):
        state["morai_map"] = manifest["morai_map"]
        state["expected_settled_road_offset_m"] = settled_road_offset(manifest)
        # The monitor derives its observed height profile from the expected Ego
        # center height. MORAI's serialized init height may be above that pose.
        settled_pose = {**manifest["expected_morai_pose"], "z": (
            manifest["start_map"]["z"] + state["expected_settled_road_offset_m"]
            - manifest["map_to_morai"]["xyz"][2]
        )}
        monitor_manifest = {**manifest, "expected_morai_pose": settled_pose}
    write_state(output, state)
    rosbag_path = output / "drive.bag"
    sensor_launch = [
        "roslaunch", "sensor_interface", "morai_udp_interface.launch", f"repo_root:={repo}",
        f"network_config:={network}", "enable_sensors:=false", "enable_lidar:=false",
        "enable_ego_network:=false", "enable_control:=true",
    ]
    park_launch = [
        "roslaunch", str(repo / "base_ws/src/planning_addons/planning_scenario_validator/launch/parking_hold.launch"),
        f"repo_root:={repo}", f"network_config:={network}",
    ]
    with (args.scenario_dir / ".mpc_ab_trial.lock").open("a") as session_lock, ExitStack() as stack:
        fcntl.flock(session_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        graph.idle()
        rospy.init_node(GATE[1:], disable_signals=True)
        if rospy.get_param("/use_sim_time", False):
            raise RuntimeError("the command watchdog requires the realtime ROS graph")
        monitor = TrialMonitor(monitor_manifest, reference_message(points), monitor_road_height=bool(surface))
        stack.callback(monitor.close)
        record = start_process(stack, output, "record", [
            "rosbag", "record", "-O", str(rosbag_path), *BAG_TOPICS, f"__name:={RECORDER[1:]}",
        ])
        wait_ready("bag recorder", 12, record, lambda: RECORDER in graph.snapshot()[1].get("/Ego_topic", []))
        graph.idle()
        gate = CommandGate()
        stack.callback(gate.close)
        park_at = time.monotonic()
        prepare_sender = start_process(stack, output, "prepare_park_sender", park_launch)
        try:
            wait_ready("startup Park sender", 8, prepare_sender, lambda: (
                SENDER in graph.snapshot()[1].get(CTRL, [])
                and rospy.get_param(f"{SENDER}/gear", 0) == 1
            ))
            graph.assert_owners(armed=False, reference_ready=False)
            state["preload_park"] = monitor.wait_stopped(park_at, 8, require_park=True)
            state["status"] = "SCENARIO_REQUESTED"
            write_state(output, state)
            load_at = monitor.mark_reload()
            state["scenario_load_bytes"] = load_scenario(scenario, manifest["scenario_load_udp"])
            state["start"] = monitor.wait_at_start(load_at, 15)
        except TrialFailure as exc:
            state["start"] = exc.to_dict()
            state["status"] = "START_UNCONFIRMED"
            try:
                state["park"] = monitor.wait_stopped(time.monotonic(), 8, require_park=True)
            except TrialFailure as park_failure:
                state["stop_error"] = str(park_failure)
                state["status"] = "STOP_UNCONFIRMED"
            write_state(output, state)
            return state
        smooth_process = None
        if smooth_launch:
            try:
                smooth_process, state["smooth_state"] = start_smooth_provider(
                    stack, output, graph, smooth_launch, manifest,
                )
            except (RuntimeError, rospy.ROSException) as exc:
                state["status"] = "SMOOTH_UNCONFIRMED"
                state["smooth_error"] = str(exc)
                write_state(output, state)
                return state
        release_sender(prepare_sender, graph)
        sender = start_process(stack, output, "drive_sender", sensor_launch)
        controller = None
        try:
            wait_ready("drive command sender", 8, sender, lambda: SENDER in graph.snapshot()[1].get(CTRL, []))
            graph.assert_owners(armed=False, reference_ready=False)
            controller = start_process(stack, output, "controller", ["roslaunch", str(wrapper)])
            wait_ready("remapped longitudinal PI", 10, controller, lambda: graph.snapshot()[0].get(RAW_CTRL) == [PI])
            graph.assert_owners(armed=True, reference_ready=False)
            subprocess.run(["rosparam", "dump", str(output / "ros_params.yaml")], check=True, timeout=8)
            lateral = "/purepursuit_autoware" if args.model == "pp" else "/mpc_lateral_controller"
            state["active_executables"] = {name: graph.executable(name) for name in (lateral, PI, SENDER)}
            if smooth_process:
                wait_ready("candidate and PI use Smooth", 5, controller, lambda: (
                    {lateral, PI} <= set(graph.snapshot()[1].get(SMOOTH, []))
                ))
                state["smooth_state"]["controller_nodes"] = [lateral, PI]

            def process_check():
                for process in (record, reference, sender, controller, smooth_process):
                    if process is not None and process.poll() is not None:
                        raise RuntimeError(f"owned subprocess {process.pid} died with exit {process.returncode}")
                graph.assert_owners(armed=True)

            # Keep the trajectory unpublished until both controllers and the bag
            # subscribe. This also prevents unsent steering history before arm.
            reference = start_process(stack, output, "reference", [
                sys.executable, str(script), "publish", "--bundle", str(args.bundle),
                "--master-uri", args.master_uri, "--await-subscribers", "3",
            ])
            wait_ready("frozen reference", 8, reference, lambda: (
                graph.snapshot()[0].get("/planning/trajectory") == [REFERENCE]
                and rospy.get_param(f"{REFERENCE}/reference_sha256", "") == manifest["reference_sha256"]
                and rospy.get_param(f"{REFERENCE}/ready", False)
            ))
            state["status"] = "DRIVING"
            write_state(output, state)
            gate.arm()
            rospy.set_param(f"{REFERENCE}/release", True)
            state["drive"] = monitor.drive(args.timeout_s, process_check)
        except TrialFailure as exc:
            state["drive"] = exc.to_dict()
        except KeyboardInterrupt:
            state["drive"] = {"status": "INTERRUPTED"}
        except Exception as exc:
            state["drive"] = {"status": "TRIAL_ERROR", "detail": str(exc)}
        finally:
            brake_at = time.monotonic()
            gate.disarm()
            # Preserve sustained brake on the drive transport until stop is observed.
            old_handlers = [(sig, signal.signal(sig, signal.SIG_IGN)) for sig in (signal.SIGINT, signal.SIGTERM)]
            try:
                state["stop"] = monitor.wait_stopped(brake_at, 12)
                if sender.poll() is not None:
                    raise RuntimeError("drive transport exited before verified stop")
                release_sender(sender, graph)
                parked_after = time.monotonic()
                park = start_process(stack, output, "park_sender", park_launch)
                wait_ready("Park command sender", 8, park, lambda: (
                    SENDER in graph.snapshot()[1].get(CTRL, [])
                    and rospy.get_param(f"{SENDER}/gear", 0) == 1
                ))
                state["park"] = monitor.wait_stopped(parked_after, 8, require_park=True)
                if park.poll() is not None:
                    raise RuntimeError("Park transport exited before verified park")
                stop_process(park)
            except Exception as exc:
                state["stop_error"] = str(exc)
            finally:
                for sig, handler in old_handlers:
                    signal.signal(sig, handler)
            write_state(output, state)

        if controller is not None:
            stop_process(controller)
        stop_process(record)
        try:
            state["bag"] = bag_receipt(rosbag_path)
        except Exception as exc:
            state["bag_error"] = str(exc)
        if "stop_error" in state:
            state["status"] = "STOP_UNCONFIRMED"
        elif "bag_error" in state or not state["bag"]["recorded_terminal_brake_and_ego"] or any(
            state["bag"]["topic_counts"][topic] == 0 for topic in (
            "/Ego_topic", "/CollisionData", "/planning/trajectory", CTRL, RAW_CTRL, ODOM,
        )):
            state["status"] = "BAG_INCOMPLETE"
        else:
            drive_status = state["drive"]["status"]
            state["status"] = "SUCCESS" if drive_status == "goal" else drive_status
        write_state(output, state)
    return state


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="new trial directory")
    parser.add_argument("--repo-root", type=Path, default=Path.cwd())
    parser.add_argument("--master-uri", required=True)
    parser.add_argument("--scenario-dir", type=Path, help="MORAI map folder containing the staged bundle")
    parser.add_argument("--model", required=True,
                        choices=("pp", "kinematic", "dynamic", "dynamic_lut", "dynamic_pacejka"))
    parser.add_argument("--mpc-config", type=Path)
    parser.add_argument("--smooth-launch", type=Path,
                        help="isolated localization launch started after reset for the production Smooth input")
    parser.add_argument("--horizon-steps", type=int, default=30)
    parser.add_argument("--prediction-dt-s", type=float, default=0.05)
    parser.add_argument("--fine-steering-steps", type=int, default=0)
    parser.add_argument("--tail-block-steps", type=int, default=1)
    parser.add_argument("--timeout-s", type=float, default=45)
    parser.add_argument("--execute-exclusive-morai", action="store_true",
                        help="run only during an agreed exclusive MORAI session; default prints the plan")
    args = parser.parse_args()
    if not math.isfinite(args.timeout_s) or args.timeout_s <= 0:
        parser.error("--timeout-s must be finite and positive")
    if args.execute_exclusive_morai and not args.scenario_dir:
        parser.error("--scenario-dir is required for a live trial")
    args.bundle = args.bundle.resolve()
    args.output = args.output.resolve()
    args.mpc_config = args.mpc_config.resolve() if args.mpc_config else None
    if args.model in ("dynamic_lut", "dynamic_pacejka") and (
        args.mpc_config is None or not args.mpc_config.is_file()
    ):
        parser.error(f"{args.model} requires an explicit calibrated --mpc-config")
    if args.smooth_launch:
        args.smooth_launch = args.smooth_launch.resolve()
        if not args.smooth_launch.is_file():
            parser.error("--smooth-launch file does not exist")
    repo = args.repo_root.resolve()
    try:
        manifest, points = bundled_reference(args.bundle)
        launch, launch_args = candidate_launch(repo, args)
        if not args.execute_exclusive_morai:
            preflight = {
                "model": args.model, "launch": str(launch), "arguments": {k: str(v) for k, v in launch_args.items()},
                "corner": manifest["corner"], "reference_sha256": manifest["reference_sha256"],
                "ros_master_uri": args.master_uri, "output": str(args.output),
            }
            if manifest.get("morai_map"):
                preflight.update(morai_map=manifest["morai_map"], timeout_s=args.timeout_s,
                                 planned_duration_s=manifest["reference_duration_s"],
                                 native_scenario_present=bool(manifest.get("scenario_sha256")),
                                 pavement_receipt_present=(args.bundle / "road_surface.json").is_file())
            print(json.dumps(preflight, indent=2))
            return 0
        def stop_trial(_sig, _frame):
            raise KeyboardInterrupt

        signal.signal(signal.SIGTERM, stop_trial)
        state = execute(args, repo, manifest, points, launch, launch_args)
        print(json.dumps(state, indent=2, allow_nan=False))
        return 0 if state["status"] == "SUCCESS" else 1
    except KeyboardInterrupt:
        parser.exit(130, "run_morai_trial: interrupted\n")
    except (OSError, KeyError, ValueError, RuntimeError, subprocess.SubprocessError,
            xmlrpc.client.Error) as exc:
        parser.exit(1, f"run_morai_trial: {exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
