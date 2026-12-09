#!/usr/bin/env python3
"""Publish the validation odometry with fresh, causal MORAI yaw-rate data."""

import argparse
from collections import Counter, deque
from copy import deepcopy
import json
import math
from pathlib import Path
from threading import Lock
from time import monotonic_ns

import rospy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry


RAW_ODOMETRY = "/mpc_native_validation/raw_odometry"
ODOMETRY = "/localization/kinematic_state"
RAW_TWIST = "/competition/raw_twist"
MAX_AGE_NS = 50_000_000


class MoraiValidationOdometry:
    def __init__(self, proof):
        self.proof = proof
        self.gyro_history = deque(maxlen=32)
        self.lock = Lock()
        self.closed = False
        self.counts = Counter()
        self.publisher = rospy.Publisher(ODOMETRY, Odometry, queue_size=10, tcp_nodelay=True)
        self.gyro_subscriber = rospy.Subscriber(
            RAW_TWIST, TwistStamped, self.receive_gyro, queue_size=100, tcp_nodelay=True
        )
        self.odom_subscriber = rospy.Subscriber(
            RAW_ODOMETRY, Odometry, self.receive_odometry, queue_size=100, tcp_nodelay=True
        )

    def receive_gyro(self, message):
        arrival_ns = monotonic_ns()
        stamp_ns = message.header.stamp.to_nsec()
        yaw_degps = message.twist.angular.z
        if stamp_ns <= 0 or not math.isfinite(yaw_degps) or message.header.frame_id.lstrip("/") != "base_link":
            return
        with self.lock:
            if not self.closed:
                self.gyro_history.append((stamp_ns, arrival_ns, yaw_degps))

    def receive_odometry(self, message):
        arrival_ns = monotonic_ns()
        stamp_ns = message.header.stamp.to_nsec()
        original_yaw = message.twist.twist.angular.z
        with self.lock:
            if self.closed:
                return
            gyro = max(
                (sample for sample in self.gyro_history if sample[0] <= stamp_ns and sample[1] <= arrival_ns),
                key=lambda sample: sample[:2],
                default=None,
            )
            age_ns = stamp_ns - gyro[0] if gyro is not None else None
            status = "native_gyro"
            if stamp_ns <= 0:
                status = "fallback_invalid_odom_stamp"
            elif message.header.frame_id.lstrip("/") != "map" or message.child_frame_id.lstrip("/") != "base_link":
                status = "fallback_wrong_odom_frames"
            elif gyro is None:
                status = "fallback_no_causal_gyro"
            elif age_ns > MAX_AGE_NS:
                status = "fallback_stale_gyro"

            output = message
            if status == "native_gyro":
                output = deepcopy(message)
                # Competition angular components are clockwise degrees per second.
                output.twist.twist.angular.z = -math.radians(gyro[2])
            self.publisher.publish(output)
            self.counts[status] += 1
            event = {
                "status": status,
                "odometry_stamp_ns": stamp_ns,
                "original_yaw_rate_radps": original_yaw if math.isfinite(original_yaw) else None,
                "published_yaw_rate_radps": output.twist.twist.angular.z,
                "raw_gyro_stamp_ns": gyro[0] if gyro is not None else None,
                "raw_gyro_age_ns": age_ns,
                "raw_clockwise_yaw_rate_degps": gyro[2] if gyro is not None else None,
            }
            if not math.isfinite(event["published_yaw_rate_radps"]):
                event["published_yaw_rate_radps"] = None
            self.proof.write(json.dumps(event, allow_nan=False, separators=(",", ":")) + "\n")

    def close(self):
        with self.lock:
            self.closed = True
        self.odom_subscriber.unregister()
        self.gyro_subscriber.unregister()
        with self.lock:
            rospy.loginfo("MORAI validation gyro samples: %s", dict(self.counts))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--proof", required=True, type=Path)
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node("native_validation_causal_gyro_adapter")
    with args.proof.open("x", buffering=1, encoding="utf-8") as proof:
        adapter = MoraiValidationOdometry(proof)
        try:
            rospy.spin()
        finally:
            adapter.close()


if __name__ == "__main__":
    main()
