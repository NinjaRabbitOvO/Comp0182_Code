"""
M8.2.4.2 - Mock Action Manager Tests

No ROS dependencies.
No Gazebo dependencies.
No robot movement commands.
"""

import unittest

from execution.ros_execution_bridge import (
    MockActionManager,
    MockGoalState,
    NavigationTarget,
)


class MockActionManagerTests(unittest.TestCase):

    def setUp(self):
        self.manager = MockActionManager()

    def test_01_two_robot_submission(self):
        a = self.manager.submit_goal("A", "A1")
        b = self.manager.submit_goal("B", "B1")

        self.assertEqual(a.state, MockGoalState.ACCEPTED)
        self.assertEqual(b.state, MockGoalState.ACCEPTED)

    def test_02_concurrent_execution(self):
        self.manager.submit_goal("A", "A1")
        self.manager.submit_goal("B", "B1")

        self.manager.start_goal("A1")
        self.manager.start_goal("B1")

        self.assertEqual(
            self.manager.goals["A1"].state,
            MockGoalState.EXECUTING,
        )
        self.assertEqual(
            self.manager.goals["B1"].state,
            MockGoalState.EXECUTING,
        )

    def test_03_successful_completion(self):
        self.manager.submit_goal("A", "A1")
        self.manager.start_goal("A1")
        self.manager.finish_goal("A1")

        self.assertEqual(
            self.manager.goals["A1"].state,
            MockGoalState.SUCCEEDED,
        )
        self.assertNotIn("A", self.manager.active_goals)

    def test_04_goal_rejection(self):
        goal = self.manager.submit_goal(
            "A", "A1", accepted=False
        )

        self.assertEqual(goal.state, MockGoalState.REJECTED)
        self.assertNotIn("A", self.manager.active_goals)

    def test_05_duplicate_goal_id_rejected(self):
        self.manager.submit_goal("A", "A1")

        with self.assertRaises(RuntimeError):
            self.manager.submit_goal("B", "A1")

    def test_06_active_robot_goal_rejected(self):
        self.manager.submit_goal("A", "A1")

        with self.assertRaises(RuntimeError):
            self.manager.submit_goal("A", "A2")

    def test_07_navigation_failure(self):
        self.manager.submit_goal("A", "A1")
        self.manager.start_goal("A1")
        self.manager.finish_goal("A1", succeeded=False)

        self.assertEqual(
            self.manager.goals["A1"].state,
            MockGoalState.ABORTED,
        )
        self.assertNotIn("A", self.manager.active_goals)

    def test_08_single_goal_cancellation(self):
        self.manager.submit_goal("A", "A1")
        self.manager.start_goal("A1")

        result = self.manager.cancel_goal("A1")

        self.assertTrue(result)
        self.assertEqual(
            self.manager.goals["A1"].state,
            MockGoalState.CANCELED,
        )

    def test_09_dual_robot_cancellation(self):
        self.manager.submit_goal("A", "A1")
        self.manager.submit_goal("B", "B1")

        self.manager.start_goal("A1")
        self.manager.start_goal("B1")

        report = self.manager.cancel_all()

        self.assertTrue(report.success)
        self.assertEqual(
            set(report.confirmed_agents),
            {"A", "B"},
        )
        self.assertFalse(report.timed_out_agents)
        self.assertFalse(self.manager.active_goals)

    def test_10_partial_cancellation_timeout(self):
        self.manager.submit_goal("A", "A1")
        self.manager.submit_goal("B", "B1")

        self.manager.start_goal("A1")
        self.manager.start_goal("B1")

        report = self.manager.cancel_all(
            timeout_agents=("B",)
        )

        self.assertFalse(report.success)
        self.assertEqual(report.confirmed_agents, ("A",))
        self.assertEqual(report.timed_out_agents, ("B",))

        self.assertEqual(
            self.manager.goals["A1"].state,
            MockGoalState.CANCELED,
        )
        self.assertEqual(
            self.manager.goals["B1"].state,
            MockGoalState.EXECUTING,
        )

        self.assertIn("B", self.manager.active_goals)

    def test_11_cancel_completed_goal_rejected(self):
        self.manager.submit_goal("A", "A1")
        self.manager.start_goal("A1")
        self.manager.finish_goal("A1")

        self.assertFalse(
            self.manager.cancel_goal("A1")
        )

    def test_12_unknown_goal_rejected(self):
        with self.assertRaises(KeyError):
            self.manager.start_goal("UNKNOWN")

    def test_13_invalid_agent_rejected(self):
        with self.assertRaises(ValueError):
            self.manager.submit_goal("C", "C1")

    def test_14_target_agent_mismatch(self):
        target = NavigationTarget(
            agent="B",
            step=1,
            x_m=1.0,
            y_m=1.0,
            yaw_rad=0.0,
        )

        with self.assertRaises(ValueError):
            self.manager.submit_goal(
                "A", "A1", target
            )

    def test_15_duplicate_goal_after_completion_rejected(self):
        self.manager.submit_goal("A", "A1")
        self.manager.start_goal("A1")
        self.manager.finish_goal("A1")

        with self.assertRaises(RuntimeError):
            self.manager.submit_goal("B", "A1")


if __name__ == "__main__":
    unittest.main(verbosity=2)
