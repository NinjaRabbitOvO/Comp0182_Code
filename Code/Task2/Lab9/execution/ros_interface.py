
"""
M8.2.2a - ROS 2 Read-only Feedback Interface
Version: 1.1.0

Features:
- Map-frame robot pose acquisition
- Odometry velocity acquisition
- Feedback freshness validation
- Inter-robot separation monitoring
- CSV and JSON verification outputs

No publishers.
No action clients.
No robot movement commands.
"""

from __future__ import annotations

import csv
import json
import math
import time
from collections import deque

from dataclasses import asdict, dataclass
from pathlib import Path

import rclpy

from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data

from nav_msgs.msg import Odometry

from tf2_ros import (
    Buffer,
    TransformListener,
    TransformException,
)


# =====================================================
# 1. Configuration
# =====================================================

VERSION = "1.1.0"

ROBOT_NAMES = {
    "A": "tb_lab8_a",
    "B": "tb_lab8_b",
}

EXPECTED_POSES = {
    "A": (-3.0, -1.2, math.pi / 2),
    "B": (-0.5, 1.3, -math.pi / 2),
}

SAMPLE_RATE_HZ = 10.0
TARGET_SAMPLES = 100

MAX_TF_AGE_S = 0.5
MAX_ODOM_AGE_S = 0.5
MAX_FUTURE_STAMP_S = 0.05
ALIGNMENT_DELAY_S = 0.15
ODOM_HISTORY_SIZE = 256
CLOCK_STALL_TIMEOUT_S = 1.0

POSITION_TOLERANCE_M = 0.05
YAW_TOLERANCE_RAD = math.radians(5.0)

LINEAR_SPEED_LIMIT_MPS = 0.01
ANGULAR_SPEED_LIMIT_RADPS = 0.05

REQUIRED_SEPARATION_M = math.sqrt(0.18)

STARTUP_TIMEOUT_S = 30.0
SAMPLING_TIMEOUT_S = 40.0

OUTPUT_DIR = Path("results/m8/verification")

CSV_PATH = OUTPUT_DIR / "06_ros_feedback_samples.csv"
JSON_PATH = OUTPUT_DIR / "06_ros_feedback_summary.json"


# =====================================================
# 2. Mathematical utilities
# =====================================================

def quaternion_to_yaw(x, y, z, w):

    sin_yaw = 2.0 * (w * z + x * y)

    cos_yaw = 1.0 - 2.0 * (y * y + z * z)

    return math.atan2(sin_yaw, cos_yaw)


def angle_error(actual, expected):

    difference = actual - expected

    return abs(
        math.atan2(
            math.sin(difference),
            math.cos(difference),
        )
    )


def stamp_to_seconds(stamp):

    return (
        float(stamp.sec)
        + float(stamp.nanosec) * 1e-9
    )


def timestamp_valid(age, maximum_age):

    return (
        math.isfinite(age)
        and -MAX_FUTURE_STAMP_S <= age <= maximum_age
    )


# =====================================================
# 3. Feedback data structures
# =====================================================

@dataclass(frozen=True)
class RobotFeedback:

    agent: str
    robot_name: str

    x_m: float
    y_m: float
    yaw_rad: float

    linear_speed_mps: float
    angular_speed_radps: float

    tf_age_s: float
    odom_age_s: float

    position_error_m: float
    yaw_error_rad: float

    fresh: bool
    stationary: bool


@dataclass(frozen=True)
class FeedbackSample:

    sample_id: int
    sim_time_s: float
    wall_elapsed_s: float

    robot_a: RobotFeedback
    robot_b: RobotFeedback

    separation_m: float
    safety_margin_m: float

    fresh: bool
    safe: bool
    stationary: bool


# =====================================================
# 4. ROS 2 feedback node
# =====================================================

class ROSFeedbackInterface(Node):

    def __init__(self):

        super().__init__(
            "m8_ros_feedback_interface"
        )

        self.tf_buffer = Buffer(node=self)

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=False,
        )

        self.odometry = {}

        self.odom_history = dict(
            (agent, deque(maxlen=ODOM_HISTORY_SIZE))
            for agent in ROBOT_NAMES
        )

        self.reference_time_s = None
        self.reference_clock_s = None

        self.odom_received_wall = {}

        self.odom_subscriptions = []

        for agent, robot_name in ROBOT_NAMES.items():

            topic = f"/{robot_name}/odom"

            subscription = self.create_subscription(
                Odometry,
                topic,
                lambda msg, name=agent:
                    self.odom_callback(name, msg),
                qos_profile_sensor_data,
            )

            self.odom_subscriptions.append(
                subscription
            )

        self.get_logger().info(
            "Read-only ROS feedback interface created"
        )

        self.get_logger().info(
            "Robot movement commands enabled: NO"
        )

    # -------------------------------------------------
    # Odometry callback
    # -------------------------------------------------

    def odom_callback(self, agent, message):

        self.odometry[agent] = message

        received_wall = time.monotonic()

        self.odom_received_wall[agent] = received_wall

        self.odom_history[agent].append(
            (message, received_wall)
        )

    # -------------------------------------------------
    # ROS simulation time
    # -------------------------------------------------

    def simulation_time(self):

        return (
            self.get_clock().now().nanoseconds
            * 1e-9
        )

    # -------------------------------------------------
    # Individual robot feedback
    # -------------------------------------------------

    def robot_feedback(self, agent):

        robot_name = ROBOT_NAMES[agent]

        if agent not in self.odometry:
            return None

        try:

            transform = self.tf_buffer.lookup_transform(
                "map",
                f"{robot_name}/base_footprint",
                Time(
                    nanoseconds=int(
                        self.reference_time_s * 1e9
                    ),
                    clock_type=self.get_clock().clock_type,
                ),
            )

        except TransformException:

            return None

        now = self.reference_clock_s

        if now <= 0.0:
            return None

        translation = transform.transform.translation

        rotation = transform.transform.rotation

        x = float(translation.x)
        y = float(translation.y)

        yaw = quaternion_to_yaw(
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        )

        candidates = [
            (message, received_wall)
            for message, received_wall
            in self.odom_history[agent]
            if stamp_to_seconds(message.header.stamp)
            <= self.reference_time_s
        ]

        if not candidates:
            return None

        odom, odom_received_wall = max(
            candidates,
            key=lambda item: (
                stamp_to_seconds(item[0].header.stamp),
                item[1],
            ),
        )

        linear = odom.twist.twist.linear
        angular = odom.twist.twist.angular

        linear_speed = math.hypot(
            linear.x,
            linear.y,
        )

        angular_speed = abs(angular.z)

        tf_age = now - stamp_to_seconds(
            transform.header.stamp
        )

        odom_age = now - stamp_to_seconds(
            odom.header.stamp
        )

        odom_wall_age = (
            time.monotonic()
            - odom_received_wall
        )

        expected_x, expected_y, expected_yaw = (
            EXPECTED_POSES[agent]
        )

        position_error = math.hypot(
            x - expected_x,
            y - expected_y,
        )

        yaw_error = angle_error(
            yaw,
            expected_yaw,
        )

        values = (
            x,
            y,
            yaw,
            linear_speed,
            angular_speed,
            tf_age,
            odom_age,
        )

        if not all(math.isfinite(v) for v in values):
            return None

        fresh = (
            timestamp_valid(
                tf_age,
                MAX_TF_AGE_S,
            )
            and timestamp_valid(
                odom_age,
                MAX_ODOM_AGE_S,
            )
            and odom_wall_age <= MAX_ODOM_AGE_S
        )

        stationary = (
            linear_speed <= LINEAR_SPEED_LIMIT_MPS
            and angular_speed <= ANGULAR_SPEED_LIMIT_RADPS
        )

        return RobotFeedback(
            agent=agent,
            robot_name=robot_name,
            x_m=x,
            y_m=y,
            yaw_rad=yaw,
            linear_speed_mps=linear_speed,
            angular_speed_radps=angular_speed,
            tf_age_s=tf_age,
            odom_age_s=odom_age,
            position_error_m=position_error,
            yaw_error_rad=yaw_error,
            fresh=fresh,
            stationary=stationary,
        )

    # -------------------------------------------------
    # Combined feedback snapshot
    # -------------------------------------------------

    def capture(self, sample_id, wall_start):

        self.reference_clock_s = self.simulation_time()

        if self.reference_clock_s <= ALIGNMENT_DELAY_S:
            return None

        self.reference_time_s = (
            self.reference_clock_s - ALIGNMENT_DELAY_S
        )

        robot_a = self.robot_feedback("A")
        robot_b = self.robot_feedback("B")

        if robot_a is None or robot_b is None:
            return None

        separation = math.hypot(
            robot_a.x_m - robot_b.x_m,
            robot_a.y_m - robot_b.y_m,
        )

        margin = separation - REQUIRED_SEPARATION_M

        return FeedbackSample(
            sample_id=sample_id,
            sim_time_s=self.reference_clock_s,
            wall_elapsed_s=(
                time.monotonic() - wall_start
            ),
            robot_a=robot_a,
            robot_b=robot_b,
            separation_m=separation,
            safety_margin_m=margin,
            fresh=robot_a.fresh and robot_b.fresh,
            safe=margin >= 0.0,
            stationary=(
                robot_a.stationary
                and robot_b.stationary
            ),
        )


# =====================================================
# 5. CSV output
# =====================================================

def flatten_sample(sample):

    row = {
        "sample_id": sample.sample_id,
        "sim_time_s": sample.sim_time_s,
        "reference_time_s": (
            sample.sim_time_s - ALIGNMENT_DELAY_S
        ),
        "alignment_delay_s": ALIGNMENT_DELAY_S,
        "wall_elapsed_s": sample.wall_elapsed_s,
        "separation_m": sample.separation_m,
        "safety_margin_m": sample.safety_margin_m,
        "fresh": sample.fresh,
        "safe": sample.safe,
        "stationary": sample.stationary,
    }

    for prefix, robot in (
        ("a", sample.robot_a),
        ("b", sample.robot_b),
    ):

        for key, value in asdict(robot).items():

            row[f"{prefix}_{key}"] = value

    return row


def write_csv(samples):

    rows = [
        flatten_sample(sample)
        for sample in samples
    ]

    if not rows:
        return

    with CSV_PATH.open("w", newline="") as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(rows[0]),
        )

        writer.writeheader()
        writer.writerows(rows)


# =====================================================
# 6. Verification and statistics
# =====================================================

def build_summary(samples, missing_samples):

    if not samples:

        return {
            "version": VERSION,
            "samples": 0,
            "result": "FAIL",
            "reason": "No feedback samples collected",
            "movement_commands_sent": 0,
        }

    robot_statistics = {}

    for agent in ("A", "B"):

        feedback = [
            sample.robot_a
            if agent == "A"
            else sample.robot_b
            for sample in samples
        ]

        robot_statistics[agent] = {

            "mean_x_m": sum(
                f.x_m for f in feedback
            ) / len(feedback),

            "mean_y_m": sum(
                f.y_m for f in feedback
            ) / len(feedback),

            "max_position_error_m": max(
                f.position_error_m
                for f in feedback
            ),

            "max_yaw_error_deg": math.degrees(
                max(
                    f.yaw_error_rad
                    for f in feedback
                )
            ),

            "max_linear_speed_mps": max(
                f.linear_speed_mps
                for f in feedback
            ),

            "max_angular_speed_radps": max(
                f.angular_speed_radps
                for f in feedback
            ),

            "max_tf_age_s": max(
                f.tf_age_s for f in feedback
            ),

            "max_odom_age_s": max(
                f.odom_age_s for f in feedback
            ),
        }

    fresh_count = sum(
        sample.fresh for sample in samples
    )

    safe_count = sum(
        sample.safe for sample in samples
    )

    stationary_count = sum(
        sample.stationary for sample in samples
    )

    minimum_separation = min(
        sample.separation_m
        for sample in samples
    )

    duration = (
        samples[-1].wall_elapsed_s
        - samples[0].wall_elapsed_s
    )

    actual_rate = (
        (len(samples) - 1) / duration
        if duration > 0
        else 0.0
    )

    position_pass = all(
        stats["max_position_error_m"]
        <= POSITION_TOLERANCE_M
        for stats in robot_statistics.values()
    )

    yaw_pass = all(
        stats["max_yaw_error_deg"]
        <= math.degrees(YAW_TOLERANCE_RAD)
        for stats in robot_statistics.values()
    )

    clock_pass = all(
        b.sim_time_s > a.sim_time_s
        for a, b in zip(samples, samples[1:])
    )

    checks = {
        "sample_count": len(samples) == TARGET_SAMPLES,
        "missing_feedback": missing_samples == 0,
        "feedback_freshness": fresh_count == len(samples),
        "stationary_robots": stationary_count == len(samples),
        "position_accuracy": position_pass,
        "yaw_accuracy": yaw_pass,
        "separation_safety": safe_count == len(samples),
        "simulation_clock_progress": clock_pass,
    }

    return {
        "version": VERSION,
        "samples": len(samples),
        "target_samples": TARGET_SAMPLES,
        "missing_samples": missing_samples,
        "fresh_samples": fresh_count,
        "safe_samples": safe_count,
        "stationary_samples": stationary_count,
        "target_rate_hz": SAMPLE_RATE_HZ,
        "alignment_delay_s": ALIGNMENT_DELAY_S,
        "odom_history_size": ODOM_HISTORY_SIZE,
        "clock_stall_timeout_s": CLOCK_STALL_TIMEOUT_S,
        "simulation_duration_s": (
            samples[-1].sim_time_s
            - samples[0].sim_time_s
        ),
        "repeated_clock_samples": sum(
            b.sim_time_s == a.sim_time_s
            for a, b in zip(samples, samples[1:])
        ),
        "backward_clock_samples": sum(
            b.sim_time_s < a.sim_time_s
            for a, b in zip(samples, samples[1:])
        ),
        "actual_rate_hz": actual_rate,
        "sampling_duration_s": duration,
        "required_separation_m": REQUIRED_SEPARATION_M,
        "minimum_separation_m": minimum_separation,
        "minimum_safety_margin_m": (
            minimum_separation
            - REQUIRED_SEPARATION_M
        ),
        "robots": robot_statistics,
        "checks": checks,
        "movement_commands_sent": 0,
        "result": (
            "PASS"
            if all(checks.values())
            else "FAIL"
        ),
    }


# =====================================================
# 7. Main verification procedure
# =====================================================

def main():

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    print("=" * 65)
    print("M8.2.2a ROS FEEDBACK INTERFACE")
    print("=" * 65)

    print(f"Version: {VERSION}")
    print(f"Target samples: {TARGET_SAMPLES}")
    print(f"Target rate: {SAMPLE_RATE_HZ} Hz")
    print("Movement commands enabled: NO")

    rclpy.init()

    node = ROSFeedbackInterface()

    samples = []
    missing_samples = 0

    try:

        if not node.get_parameter("use_sim_time").value:

            raise RuntimeError(
                "use_sim_time must be true"
            )

        # ---------------------------------------------
        # Wait for ROS feedback
        # ---------------------------------------------

        print()
        print("===== WAITING FOR ROS FEEDBACK =====")

        startup_start = time.monotonic()

        ready = False

        while (
            rclpy.ok()
            and time.monotonic() - startup_start
            < STARTUP_TIMEOUT_S
        ):

            rclpy.spin_once(
                node,
                timeout_sec=0.05,
            )

            snapshot = node.capture(
                0,
                startup_start,
            )

            if snapshot is not None and snapshot.fresh:

                ready = True
                break

        if not ready:

            raise RuntimeError(
                "Fresh TF and odometry unavailable"
            )

        print("Robot A feedback: AVAILABLE")
        print("Robot B feedback: AVAILABLE")
        print("Simulation clock: AVAILABLE")

        # ---------------------------------------------
        # Collect feedback samples
        # ---------------------------------------------

        print()
        print("===== SAMPLING =====")

        wall_start = time.monotonic()

        period = 1.0 / SAMPLE_RATE_HZ

        next_sample = node.simulation_time()

        last_clock = next_sample
        last_clock_progress_wall = time.monotonic()

        while (
            rclpy.ok()
            and len(samples) < TARGET_SAMPLES
            and time.monotonic() - wall_start
            < SAMPLING_TIMEOUT_S
        ):

            rclpy.spin_once(
                node,
                timeout_sec=0.02,
            )

            wall_now = time.monotonic()
            now = node.simulation_time()

            if now < last_clock - 1e-9:
                raise RuntimeError(
                    "Simulation clock moved backwards"
                )

            if now > last_clock + 1e-9:
                last_clock = now
                last_clock_progress_wall = wall_now

            if (
                wall_now - last_clock_progress_wall
                > CLOCK_STALL_TIMEOUT_S
            ):
                raise RuntimeError(
                    "Simulation clock stalled"
                )

            if now + 1e-8 < next_sample:
                continue

            if (
                samples
                and now <= samples[-1].sim_time_s + 1e-9
            ):
                continue

            next_sample = now + period

            sample = node.capture(
                len(samples) + 1,
                wall_start,
            )

            if sample is None:

                missing_samples += 1

                print(
                    "WARNING: Missing feedback snapshot"
                )

                continue

            samples.append(sample)

            if (
                len(samples) == 1
                or len(samples) % 10 == 0
            ):

                print(
                    f"Sample {len(samples):03d}/"
                    f"{TARGET_SAMPLES} | "
                    f"A=({sample.robot_a.x_m:.3f}, "
                    f"{sample.robot_a.y_m:.3f}) | "
                    f"B=({sample.robot_b.x_m:.3f}, "
                    f"{sample.robot_b.y_m:.3f}) | "
                    f"Separation={sample.separation_m:.4f} m | "
                    f"Fresh={sample.fresh} | "
                    f"Safe={sample.safe}"
                )

        # ---------------------------------------------
        # Save results
        # ---------------------------------------------

        write_csv(samples)

        summary = build_summary(
            samples,
            missing_samples,
        )

        JSON_PATH.write_text(
            json.dumps(
                summary,
                indent=4,
                allow_nan=False,
            )
        )

        print()
        print("===== FEEDBACK SUMMARY =====")

        print(json.dumps(summary, indent=4))

        print()
        print("===== OUTPUT FILES =====")

        if CSV_PATH.is_file():
            print(CSV_PATH)

        print(JSON_PATH)

        print()
        print(
            "M8.2.2a ROS FEEDBACK INTERFACE: "
            + summary["result"]
        )

        return (
            0
            if summary["result"] == "PASS"
            else 1
        )

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":

    raise SystemExit(main())
