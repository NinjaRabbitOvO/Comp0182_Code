"""
M8.2.4.4.3.1 - ROS Feedback Adapter
Version: 1.0.0

Adapts ROSFeedbackInterface for continuous execution.

Responsibilities:
- Reuse the existing ROS feedback node.
- Process ROS callbacks.
- Capture synchronized robot feedback.
- Monitor simulation clock progression.
- Detect missing and stale feedback.

ROS lifecycle is managed externally.

No publishers.
No movement commands.
No independent ROS initialization.
No independent ROS shutdown.
"""

from __future__ import annotations

import math
import time

import rclpy

from execution.ros_interface import (
    ROSFeedbackInterface,
    FeedbackSample,
    CLOCK_STALL_TIMEOUT_S,
)


class ROSFeedbackAdapter:

    def __init__(
        self,
        node: ROSFeedbackInterface,
        *,
        spin_once_fn=None,
    ):

        if node is None:
            raise ValueError("Feedback node is required")

        self.node = node

        self.spin_once_fn = (
            spin_once_fn or rclpy.spin_once
        )

        self.wall_start = time.monotonic()

        self.sample_id = 0

        self.last_sim_time = None

        self.last_clock_progress_wall = (
            time.monotonic()
        )

        self.history = []

    # -------------------------------------------------
    # ROS callback processing
    # -------------------------------------------------

    def spin_once(self, timeout_sec=0.02):

        if not math.isfinite(timeout_sec) or timeout_sec < 0:
            raise ValueError("Invalid spin timeout")

        if not rclpy.ok():
            raise RuntimeError("ROS context is not active")

        self.spin_once_fn(
            self.node,
            timeout_sec=timeout_sec,
        )

    # -------------------------------------------------
    # Simulation clock monitoring
    # -------------------------------------------------

    def check_simulation_clock(self):

        now = self.node.simulation_time()

        if not math.isfinite(now) or now <= 0:
            raise RuntimeError("Invalid simulation clock")

        wall_now = time.monotonic()

        if self.last_sim_time is None:
            self.last_sim_time = now
            self.last_clock_progress_wall = wall_now
            return True

        if now < self.last_sim_time - 1e-9:
            raise RuntimeError(
                "Simulation clock moved backwards"
            )

        if now > self.last_sim_time + 1e-9:

            self.last_sim_time = now

            self.last_clock_progress_wall = wall_now

        if (
            wall_now - self.last_clock_progress_wall
            > CLOCK_STALL_TIMEOUT_S
        ):
            raise RuntimeError(
                "Simulation clock stalled"
            )

        return True

    # -------------------------------------------------
    # Synchronized feedback capture
    # -------------------------------------------------

    def capture_once(self, timeout_sec=0.02):

        self.spin_once(timeout_sec)

        self.check_simulation_clock()

        self.sample_id += 1

        sample = self.node.capture(
            self.sample_id,
            self.wall_start,
        )

        if sample is None:

            self.history.append({
                "sample_id": self.sample_id,
                "available": False,
            })

            return None

        self.history.append({
            "sample_id": self.sample_id,
            "available": True,
            "fresh": sample.fresh,
            "safe": sample.safe,
            "stationary": sample.stationary,
            "separation_m": sample.separation_m,
        })

        return sample

    # -------------------------------------------------
    # Startup feedback validation
    # -------------------------------------------------

    def wait_for_feedback(
        self,
        timeout_s=30.0,
    ):

        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Invalid startup timeout")

        deadline = time.monotonic() + timeout_s

        while (
            rclpy.ok()
            and time.monotonic() < deadline
        ):

            sample = self.capture_once(
                timeout_sec=0.05
            )

            if (
                sample is not None
                and sample.fresh
                and sample.robot_a.fresh
                and sample.robot_b.fresh
            ):

                return sample

        raise TimeoutError(
            "Fresh feedback unavailable for both robots"
        )

    # -------------------------------------------------
    # Diagnostics
    # -------------------------------------------------

    def diagnostics(self):

        return {
            "sample_id": self.sample_id,
            "history_samples": len(self.history),
            "last_sim_time_s": self.last_sim_time,
            "ros_context_active": rclpy.ok(),
            "feedback_node": self.node.get_name(),
        }


# =====================================================
# End of M8.2.4.4.3.1
# =====================================================
