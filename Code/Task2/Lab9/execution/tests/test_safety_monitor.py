"""
M8.2.4.4.2 - Safety Monitor Tests

Pure Python tests.
No ROS dependencies.
No Gazebo dependencies.
No robot movement commands.
"""

import math
import unittest

from types import SimpleNamespace

from execution.ros_execution_bridge import (
    SafetyMonitor,
    NavigationTarget,
)


class SafetyMonitorTests(unittest.TestCase):

    def setUp(self):

        self.monitor = SafetyMonitor()

        self.robot_a = SimpleNamespace(
            x_m=-3.0,
            y_m=-1.2,
            yaw_rad=math.pi / 2,
            linear_speed_mps=0.0,
            angular_speed_radps=0.0,
            tf_age_s=0.10,
            odom_age_s=0.10,
            fresh=True,
        )

        self.robot_b = SimpleNamespace(
            x_m=-0.5,
            y_m=1.3,
            yaw_rad=-math.pi / 2,
            linear_speed_mps=0.0,
            angular_speed_radps=0.0,
            tf_age_s=0.10,
            odom_age_s=0.10,
            fresh=True,
        )

        self.sample = SimpleNamespace(
            robot_a=self.robot_a,
            robot_b=self.robot_b,
            fresh=True,
        )

        self.targets = {
            "A": NavigationTarget(
                agent="A",
                step=0,
                x_m=-3.0,
                y_m=-1.2,
                yaw_rad=math.pi / 2,
            ),
            "B": NavigationTarget(
                agent="B",
                step=0,
                x_m=-0.5,
                y_m=1.3,
                yaw_rad=-math.pi / 2,
            ),
        }

    def test_01_normal_feedback(self):

        report = self.monitor.evaluate(self.sample)

        self.assertTrue(report.safe)
        self.assertAlmostEqual(
            report.separation_m,
            3.535533906,
            places=6,
        )
        self.assertEqual(report.violations, ())

    def test_02_stale_combined_feedback(self):

        self.sample.fresh = False

        report = self.monitor.evaluate(self.sample)

        self.assertFalse(report.safe)
        self.assertIn(
            "STALE_COMBINED_FEEDBACK",
            report.violations,
        )

    def test_03_expired_tf_timestamp(self):

        self.robot_a.tf_age_s = 0.6

        report = self.monitor.evaluate(self.sample)

        self.assertFalse(report.safe)
        self.assertIn(
            "A_TF_EXPIRED",
            report.violations,
        )

    def test_04_future_timestamp(self):

        self.robot_a.odom_age_s = -0.06

        report = self.monitor.evaluate(self.sample)

        self.assertFalse(report.safe)
        self.assertIn(
            "A_ODOM_FUTURE_TIMESTAMP",
            report.violations,
        )

    def test_05_nan_feedback(self):

        self.robot_a.x_m = float("nan")

        report = self.monitor.evaluate(self.sample)

        self.assertFalse(report.safe)
        self.assertIn(
            "A_NON_FINITE_FEEDBACK",
            report.violations,
        )

    def test_06_insufficient_separation(self):

        self.robot_b.x_m = -2.9
        self.robot_b.y_m = -1.2

        report = self.monitor.evaluate(self.sample)

        self.assertFalse(report.safe)
        self.assertIn(
            "MINIMUM_SEPARATION_BREACHED",
            report.violations,
        )

    def test_07_linear_speed_exceeded(self):

        self.robot_a.linear_speed_mps = 0.20

        report = self.monitor.evaluate(self.sample)

        self.assertFalse(report.safe)
        self.assertIn(
            "A_LINEAR_SPEED_EXCEEDED",
            report.violations,
        )

    def test_08_angular_speed_exceeded(self):

        self.robot_b.angular_speed_radps = 0.60

        report = self.monitor.evaluate(self.sample)

        self.assertFalse(report.safe)
        self.assertIn(
            "B_ANGULAR_SPEED_EXCEEDED",
            report.violations,
        )

    def test_09_position_error_at_barrier(self):

        self.robot_a.x_m += 0.10

        report = self.monitor.evaluate(
            self.sample,
            self.targets,
            at_barrier=True,
        )

        self.assertFalse(report.safe)
        self.assertIn(
            "A_POSITION_ERROR",
            report.violations,
        )

    def test_10_robot_not_stopped_at_barrier(self):

        self.robot_a.linear_speed_mps = 0.02

        report = self.monitor.evaluate(
            self.sample,
            self.targets,
            at_barrier=True,
        )

        self.assertFalse(report.safe)
        self.assertIn(
            "A_NOT_STOPPED_LINEAR",
            report.violations,
        )

    def test_11_yaw_error_at_barrier(self):

        self.robot_b.yaw_rad += 0.20

        report = self.monitor.evaluate(
            self.sample,
            self.targets,
            at_barrier=True,
        )

        self.assertFalse(report.safe)
        self.assertIn(
            "B_YAW_ERROR",
            report.violations,
        )

    def test_12_history_recorded(self):

        self.monitor.evaluate(self.sample)

        self.monitor.evaluate(self.sample)

        self.assertEqual(
            len(self.monitor.history),
            2,
        )

        self.assertTrue(
            all(
                report.safe
                for report in self.monitor.history
            )
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
