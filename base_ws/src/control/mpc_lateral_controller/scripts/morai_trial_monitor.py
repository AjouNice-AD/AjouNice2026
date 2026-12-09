"""Read-only GT feedback gates for a single isolated MORAI trial."""

from bisect import bisect_right
from collections import deque
from dataclasses import dataclass
import math
import threading
import time

from trajectory_validator.metrics import (
    TrajectoryMatcher,
    goal_conditions_met,
    normalize_angle,
    plausible_ego_travel_step_m,
    yaw_from_quaternion,
)


ODOM_MAX_AGE_S = 0.25
STATUS_MAX_AGE_S = 0.75
POLL_S = 0.025
RELOAD_GAP_S = 0.4
RELOAD_DISTANCE_M = 0.75
RELOAD_HEADING_RAD = math.radians(8.0)
PROGRESS_STEP_M = 0.5
PROGRESS_TIMEOUT_S = 5.0
MAX_LATERAL_ERROR_M = 2.5
ROAD_HEIGHT_TOLERANCE_M = 0.35
GOAL_MARGIN_M = 3.0
GOAL_TRAVEL_RATIO = 0.85
GOAL_MAX_SPEED_MPS = 0.25
GOAL_HOLD_S = 0.25
STOP_MAX_SPEED_MPS = 0.05
STOP_HOLD_S = 0.5
PARK = 1
EXTERNAL_CONTROL = 2


class TrialFailure(RuntimeError):
    """Machine-readable abort evidence consumed by the process that owns braking."""

    def __init__(self, status, detail, observations):
        super().__init__(f"{status}: {detail}")
        self.status = status
        self.detail = detail
        self.observations = observations

    def to_dict(self):
        return {"status": self.status, "detail": self.detail, **self.observations}


@dataclass(frozen=True)
class OdometrySample:
    received: float
    stamp_ns: int
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    z: float = 0.0

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)

    def follows(self, earlier):
        return (
            0 < self.stamp_ns - earlier.stamp_ns <= ODOM_MAX_AGE_S * 1e9
            and 0 < self.received - earlier.received <= ODOM_MAX_AGE_S
        )


class SignalHold:
    """Accumulate distinct odometry samples without spanning input gaps."""

    def __init__(self):
        self.clear()

    def clear(self):
        self.first = self.last = None
        self.count = 0

    def add(self, sample):
        if self.last is not None:
            if sample.stamp_ns == self.last.stamp_ns:
                return
            if not sample.follows(self.last):
                self.clear()
        if self.first is None:
            self.first = sample
        self.last = sample
        self.count += 1

    @property
    def elapsed_s(self):
        if self.first is None:
            return 0.0
        return min(
            self.last.received - self.first.received,
            (self.last.stamp_ns - self.first.stamp_ns) * 1e-9,
        )


class TrialMonitor:
    """Observe a trial after the owning process has initialized rospy."""

    def __init__(self, manifest, reference_message, *, ros=None, monotonic=time.monotonic,
                 monitor_road_height=False):
        if ros is None:
            import rospy as ros
        from morai_msgs.msg import CollisionData
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Int8

        self._ros = ros
        self._clock = monotonic
        self._start = manifest["start_map"]
        self._end = manifest["end_map"]
        self._matcher = TrajectoryMatcher(reference_message)
        self._length = self._matcher.stations[-1]
        self._road_height = None
        if monitor_road_height:
            clearance = (manifest["expected_morai_pose"]["z"] + manifest["map_to_morai"]["xyz"][2]
                         - self._start["z"])
            self._road_height = [point.pose.position.z + clearance for point in reference_message.points]
            if not all(math.isfinite(z) for z in self._road_height):
                raise ValueError("pavement guard needs a finite elevation profile")
        if not math.isfinite(self._length) or self._length <= 0.0:
            raise ValueError("GT monitor requires a finite, nonzero reference length")
        self._condition = threading.Condition()
        self._pending = deque(maxlen=256)
        self._odom = None
        self._odom_issue = "no valid odometry received"
        self._collision = None
        self._contact = None
        self._gear = self._mode = None
        self._reload_marker = None
        self._reload_pose = None
        self._start_marker = None
        self._subscribers = (
            ros.Subscriber("/localization/kinematic_state", Odometry, self._on_odom, queue_size=32),
            ros.Subscriber("/CollisionData", CollisionData, self._on_collision, queue_size=32),
            ros.Subscriber("/vehicle/status/gear", Int8, self._on_gear, queue_size=8),
            ros.Subscriber("/vehicle/status/control_mode", Int8, self._on_mode, queue_size=8),
        )

    def close(self):
        for subscriber in self._subscribers:
            subscriber.unregister()

    def _on_odom(self, msg):
        pose = msg.pose.pose
        velocity = msg.twist.twist.linear
        orientation = pose.orientation
        stamp_ns = msg.header.stamp.to_nsec()
        fields = (
            pose.position.x, pose.position.y, velocity.x, velocity.y,
            orientation.x, orientation.y, orientation.z, orientation.w,
        )
        issue = ""
        if msg.header.frame_id != "map" or msg.child_frame_id != "base_link":
            issue = f"unexpected odometry frames {msg.header.frame_id!r}/{msg.child_frame_id!r}"
        elif stamp_ns <= 0:
            issue = "odometry has no source stamp"
        elif not all(math.isfinite(value) for value in fields) or not math.isclose(
            sum(value * value for value in fields[-4:]), 1.0, abs_tol=0.01
        ):
            issue = "odometry has an invalid pose or velocity"
        with self._condition:
            self._odom_issue = issue
            if issue:
                self._odom = None
            else:
                z = getattr(pose.position, "z", 0.0)
                self._odom = OdometrySample(
                    self._clock(), stamp_ns, pose.position.x, pose.position.y,
                    yaw_from_quaternion(orientation), velocity.x, velocity.y, z,
                )
            self._pending.append(self._odom)
            self._condition.notify_all()

    def _on_collision(self, msg):
        stamp_ns = msg.header.stamp.to_nsec()
        contacts = [
            {"type": int(obj.type), "id": int(obj.unique_id)}
            for obj in (*msg.collision_object, *msg.collision_objecta) if obj.type >= 0
        ]
        with self._condition:
            if not self._source_fresh(stamp_ns, STATUS_MAX_AGE_S):
                return
            if self._collision is not None and stamp_ns <= self._collision[1]:
                return
            now = self._clock()
            self._collision = (now, stamp_ns)
            if contacts:
                self._contact = (now, contacts)
            self._condition.notify_all()

    def _on_gear(self, msg):
        with self._condition:
            self._gear = (self._clock(), int(msg.data))
            self._condition.notify_all()

    def _on_mode(self, msg):
        with self._condition:
            self._mode = (self._clock(), int(msg.data))
            self._condition.notify_all()

    def _source_fresh(self, stamp_ns, max_age_s):
        age_s = (self._ros.Time.now().to_nsec() - stamp_ns) * 1e-9
        return stamp_ns > 0 and 0.0 <= age_s <= max_age_s

    def _odometry_fresh(self, sample, after, now):
        return (
            sample is not None and sample.received > after
            and now - sample.received <= ODOM_MAX_AGE_S
            and self._source_fresh(sample.stamp_ns, ODOM_MAX_AGE_S)
        )

    @staticmethod
    def _status_value(sample, after, now):
        if sample is not None and sample[0] > after and now - sample[0] <= STATUS_MAX_AGE_S:
            return sample[1]
        return None

    def _snapshot(self, after):
        with self._condition:
            now = self._clock()
            readings = list(self._pending)
            self._pending.clear()
            odom_fresh = self._odometry_fresh(self._odom, after, now)
            collision_stamp = self._status_value(self._collision, after, now)
            collision_fresh = collision_stamp is not None and self._source_fresh(collision_stamp, STATUS_MAX_AGE_S)
            contacts = None
            if self._contact is not None and self._contact[0] > after:
                contacts = self._contact[1]
            odom = self._odom if odom_fresh else None
            observations = {
                "odometry_fresh": odom_fresh,
                "odometry_issue": "" if odom_fresh else self._odom_issue or "odometry is stale",
                "collision_status_fresh": collision_fresh,
                "collision_contacts": contacts or [],
                "gear": self._status_value(self._gear, after, now),
                "control_mode": self._status_value(self._mode, after, now),
            }
            if odom is not None:
                observations.update(
                    x_m=odom.x, y_m=odom.y, yaw_rad=odom.yaw, speed_mps=odom.speed,
                    odom_stamp_ns=odom.stamp_ns,
                )
            return now, odom, readings, observations

    def _wait(self, remaining):
        if remaining > 0.0:
            with self._condition:
                self._condition.wait(min(remaining, POLL_S))

    def _deadline(self, timeout_s):
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise ValueError("trial timeout must be finite and positive")
        return self._clock() + timeout_s

    def _shutdown_guard(self, observations):
        if self._ros.is_shutdown():
            raise TrialFailure("ros_shutdown", "ROS shut down while monitoring the trial", observations)

    def mark_reload(self, timeout_s=3.0):
        """Capture the current stationary GT pose immediately before sending the load request."""
        deadline = self._deadline(timeout_s)
        while True:
            now, odom, _, observations = self._snapshot(-math.inf)
            self._shutdown_guard(observations)
            if odom is not None and odom.speed <= 0.15 and now <= deadline:
                self._reload_pose = odom
                self._reload_marker = now
                self._start_marker = None
                return now
            if now >= deadline:
                raise TrialFailure("reload_baseline_unverified", "no fresh stationary GT before reload", observations)
            self._wait(deadline - now)

    def wait_at_start(self, after_monotonic, timeout_s):
        deadline = self._deadline(timeout_s)
        if after_monotonic != self._reload_marker or self._reload_pose is None:
            raise TrialFailure("reload_unmarked", "capture the GT baseline immediately before reload", {})
        hold = SignalHold()
        previous_receipt = self._reload_pose.received
        reload_evidence = None
        while True:
            now, odom, readings, observations = self._snapshot(after_monotonic)
            self._shutdown_guard(observations)
            for sample in readings:
                if sample is None or sample.received <= after_monotonic:
                    continue
                if sample.received - previous_receipt >= RELOAD_GAP_S:
                    reload_evidence = "gt_receipt_gap"
                previous_receipt = sample.received
                if reload_evidence is None and self._is_at_start(sample) and self._reload_pose_changed(sample):
                    reload_evidence = "gt_pose_changed"
            observations["reload_evidence"] = reload_evidence
            if observations["collision_contacts"]:
                raise TrialFailure("collision", "contact reported after scenario reset", observations)
            status = "start_timeout"
            if odom is None:
                issue = observations["odometry_issue"]
            elif not observations["collision_status_fresh"]:
                issue = "no fresh CollisionData after scenario reset"
            elif observations["gear"] != PARK:
                issue = "no fresh Park status after scenario reset"
            elif observations["control_mode"] != EXTERNAL_CONTROL:
                issue = "no fresh External Control status after scenario reset"
            else:
                issue = self._accumulate_start(hold, readings, after_monotonic, observations)
                if not issue and reload_evidence and now <= deadline:
                    self._start_marker = after_monotonic
                    return {"status": "at_start", "detail": "frozen stationary start verified", **observations}
                if not issue:
                    status = "reload_unobserved"
                    issue = "continuous GT at the same start leaves reload unverified"
            if now >= deadline:
                raise TrialFailure(status, issue, observations)
            if odom is None or not observations["collision_status_fresh"] or (
                observations["gear"] != PARK or observations["control_mode"] != EXTERNAL_CONTROL
            ):
                hold.clear()
            self._wait(deadline - now)

    def _reload_pose_changed(self, sample):
        pre = self._reload_pose
        return (
            math.hypot(sample.x - pre.x, sample.y - pre.y) >= RELOAD_DISTANCE_M
            or abs(normalize_angle(sample.yaw - pre.yaw)) >= RELOAD_HEADING_RAD
        )

    def _start_pose_errors(self, sample):
        return (
            math.hypot(sample.x - self._start["x"], sample.y - self._start["y"]),
            abs(normalize_angle(sample.yaw - self._start["yaw_rad"])),
        )

    def _is_at_start(self, sample):
        distance, heading = self._start_pose_errors(sample)
        return distance <= 0.5 and heading <= math.radians(5.0) and sample.speed <= 0.15

    def _accumulate_start(self, hold, readings, after, observations):
        if readings and readings[-1] is not None:
            distance, heading = self._start_pose_errors(readings[-1])
            observations.update(start_distance_m=distance, start_heading_error_deg=math.degrees(heading))
        for sample in readings:
            if sample is None:
                hold.clear()
                continue
            if sample.received <= after:
                continue
            if self._is_at_start(sample):
                self._check_road_height(sample, 0.0, observations)
                hold.add(sample)
            else:
                hold.clear()
        observations["settled_samples"] = hold.count
        return "" if hold.count >= 5 else "fewer than five fresh samples at the frozen stationary start"

    def _check_road_height(self, sample, station, observations):
        if self._road_height is None:
            return
        stations = self._matcher.stations
        right = min(len(stations) - 1, bisect_right(stations, station))
        left = max(0, right - 1)
        length = stations[right] - stations[left]
        ratio = min(1.0, max(0.0, (station - stations[left]) / length)) if length > 0.0 else 1.0
        expected = self._road_height[left] + ratio * (self._road_height[right] - self._road_height[left])
        if not math.isfinite(sample.z):
            raise TrialFailure("road_height_unverified", "GT elevation is invalid", observations)
        residual = sample.z - expected
        observations.update(road_height_station_m=station, road_height_expected_m=expected,
                            road_height_actual_m=sample.z, road_height_error_m=residual)
        if abs(residual) > ROAD_HEIGHT_TOLERANCE_M:
            raise TrialFailure("road_height_unverified", "GT elevation differs from the verified paved route",
                               observations)

    def drive(self, timeout_s, process_check):
        """Wait for the scored goal or raise with evidence for the runner to brake."""
        deadline = self._deadline(timeout_s)
        started = self._clock()
        if self._start_marker is None:
            raise TrialFailure("start_unverified", "verify the frozen start before the drive", {})
        hold = SignalHold()
        previous = None
        travelled = last_progress_station = 0.0
        progress_time = started
        progress = {}
        while True:
            now, odom, readings, observations = self._snapshot(self._start_marker)
            observations.update(progress)
            self._shutdown_guard(observations)
            if observations["collision_contacts"]:
                raise TrialFailure("collision", "contact reported during the trial", observations)
            if odom is None:
                raise TrialFailure("stale_odometry", observations["odometry_issue"], observations)
            if not observations["collision_status_fresh"]:
                raise TrialFailure("stale_collision", "CollisionData feedback stopped", observations)
            if observations["control_mode"] != EXTERNAL_CONTROL:
                raise TrialFailure("control_mode_lost", "fresh External Control feedback is missing", observations)
            try:
                healthy = process_check()
            except Exception as exc:
                raise TrialFailure("process_failed", str(exc), observations) from exc
            if healthy is False:
                raise TrialFailure("process_failed", "a required trial process exited", observations)

            for current in readings:
                if current is None:
                    raise TrialFailure("invalid_odometry", "invalid odometry received during the drive", observations)
                if current.received <= started:
                    continue
                if previous is not None:
                    if current.stamp_ns == previous.stamp_ns:
                        continue
                    if not current.follows(previous):
                        raise TrialFailure("stale_odometry", "odometry source or receipt gap during the drive", observations)
                    dt_s = (current.stamp_ns - previous.stamp_ns) * 1e-9
                    step = plausible_ego_travel_step_m(
                        previous.x, previous.y, current.x, current.y, dt_s,
                        previous.vx, current.vx, self._length,
                    )
                    if step is None:
                        raise TrialFailure("pose_jump", "GT displacement is inconsistent with vehicle motion", observations)
                    travelled += step
                previous = current
                match = self._matcher.match(current.x, current.y, current.yaw, current.vx)
                station = match["matched_gt_station_m"]
                self._check_road_height(current, station, observations)
                distance = math.hypot(current.x - self._end["x"], current.y - self._end["y"])
                if station >= last_progress_station + PROGRESS_STEP_M:
                    last_progress_station = station
                    progress_time = current.received
                at_goal = goal_conditions_met(
                    distance, GOAL_MARGIN_M, station, self._length, GOAL_MARGIN_M, travelled, GOAL_TRAVEL_RATIO,
                ) and abs(current.vx) <= GOAL_MAX_SPEED_MPS
                if at_goal:
                    hold.add(current)
                else:
                    hold.clear()
                progress = {
                    "station_m": station, "reference_length_m": self._length, "travelled_m": travelled,
                    "goal_distance_m": distance, "goal_hold_s": hold.elapsed_s,
                    "lateral_error_m": match["lateral_error_m"],
                }
                observations.update(progress)
                if abs(match["lateral_error_m"]) > MAX_LATERAL_ERROR_M:
                    raise TrialFailure("lateral_runaway", "projected lateral error exceeded 2.5 m", observations)
            if hold.elapsed_s >= GOAL_HOLD_S and now <= deadline:
                return {"status": "goal", "detail": "stationary scored goal verified", **observations}
            if now >= deadline:
                raise TrialFailure("timeout", "trial time limit reached before the scored goal", observations)
            if hold.count == 0 and now - progress_time >= PROGRESS_TIMEOUT_S:
                raise TrialFailure("no_progress", "matched station failed to advance by 0.5 m in 5 s", observations)
            self._wait(deadline - now)

    def wait_stopped(self, after_monotonic, timeout_s, require_park=False):
        """Verify post-brake stationary feedback and, if requested, measured Park."""
        deadline = self._deadline(timeout_s)
        hold = SignalHold()
        while True:
            now, odom, readings, observations = self._snapshot(after_monotonic)
            self._shutdown_guard(observations)
            park_verified = observations["gear"] == PARK
            observations.update(park_verified=park_verified, park_required=require_park)
            if odom is None or (require_park and not park_verified):
                hold.clear()
            else:
                for sample in readings:
                    if sample is None:
                        hold.clear()
                    elif sample.received > after_monotonic:
                        if sample.speed <= STOP_MAX_SPEED_MPS:
                            hold.add(sample)
                        else:
                            hold.clear()
            observations["stop_hold_s"] = hold.elapsed_s
            if hold.elapsed_s >= STOP_HOLD_S and now <= deadline:
                return {"status": "stopped", "detail": "post-brake stop verified", **observations}
            if now >= deadline:
                if odom is None:
                    issue = observations["odometry_issue"]
                elif require_park and not park_verified:
                    issue = "fresh Park status was not observed"
                else:
                    issue = "speed did not hold at or below 0.05 m/s for 0.5 s"
                raise TrialFailure("stop_timeout", issue, observations)
            self._wait(deadline - now)
