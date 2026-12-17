"""
M8.2.4.3 - Phase Coordinator Tests

Mock execution only.
No ROS dependencies.
No robot movement commands.
"""

import unittest

from execution.schedule_executor import (
    load_execution_schedule,
    ScheduleExecutor,
    State,
)

from execution.ros_execution_bridge import (
    MockActionManager,
    MockGoalState,
    PhaseCoordinator,
)


class RejectRobotBManager(MockActionManager):

    def submit_goal(self, agent, goal_id, target=None, *, accepted=True):

        if agent == "B":
            accepted = False

        return super().submit_goal(
            agent,
            goal_id,
            target,
            accepted=accepted,
        )


class TimeoutRobotBManager(MockActionManager):

    def cancel_all(self, *, timeout_agents=()):

        return super().cancel_all(
            timeout_agents=("B",),
        )


class PhaseCoordinatorTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.schedule = load_execution_schedule()

    def create_system(self, manager_class=MockActionManager):

        executor = ScheduleExecutor(self.schedule)

        manager = manager_class(
            self.schedule.agents
        )

        coordinator = PhaseCoordinator(
            executor,
            manager,
        )

        return executor, manager, coordinator

    def test_01_full_schedule_execution(self):

        executor, manager, coordinator = self.create_system()

        self.assertTrue(coordinator.run_mock())

        summary = coordinator.summary()

        self.assertEqual(executor.state, State.COMPLETED)
        self.assertEqual(summary["phases_started"], 13)
        self.assertEqual(summary["robot_confirmations"], 26)
        self.assertEqual(summary["barriers_reached"], 13)
        self.assertEqual(summary["move_goals_submitted"], 20)

    def test_02_wait_and_parked_preserved(self):

        executor, manager, coordinator = self.create_system()

        self.assertTrue(coordinator.run_mock())

        self.assertEqual(len(manager.goals), 20)

        self.assertEqual(
            self.schedule.count(
                __import__(
                    "execution.schedule_executor",
                    fromlist=["Action"]
                ).Action.WAIT
            ),
            2,
        )

        self.assertEqual(
            self.schedule.count(
                __import__(
                    "execution.schedule_executor",
                    fromlist=["Action"]
                ).Action.PARKED
            ),
            2,
        )

    def test_03_robot_b_failure_cancels_robot_a(self):

        executor, manager, coordinator = self.create_system()

        executor.start()
        self.assertTrue(coordinator.execute_current_phase())
        executor.advance()

        result = coordinator.execute_current_phase(
            fail_agents=("B",)
        )

        self.assertFalse(result)
        self.assertEqual(executor.state, State.ABORTED)

        self.assertEqual(
            manager.goals["B_STEP_01"].state,
            MockGoalState.ABORTED,
        )

        self.assertEqual(
            manager.goals["A_STEP_01"].state,
            MockGoalState.CANCELED,
        )

        self.assertFalse(manager.active_goals)

    def test_04_multiple_failures_cancel_remaining_goals(self):

        executor, manager, coordinator = self.create_system()

        executor.start()
        coordinator.execute_current_phase()
        executor.advance()

        result = coordinator.execute_current_phase(
            fail_agents=("A", "B")
        )

        self.assertFalse(result)
        self.assertEqual(executor.state, State.ABORTED)

        self.assertEqual(
            manager.goals["A_STEP_01"].state,
            MockGoalState.ABORTED,
        )

        self.assertEqual(
            manager.goals["B_STEP_01"].state,
            MockGoalState.CANCELED,
        )

        self.assertFalse(manager.active_goals)

    def test_05_rejected_goal_cancels_accepted_partner(self):

        executor, manager, coordinator = self.create_system(
            RejectRobotBManager
        )

        executor.start()
        coordinator.execute_current_phase()
        executor.advance()

        result = coordinator.execute_current_phase()

        self.assertFalse(result)
        self.assertEqual(executor.state, State.ABORTED)

        self.assertEqual(
            manager.goals["A_STEP_01"].state,
            MockGoalState.CANCELED,
        )

        self.assertEqual(
            manager.goals["B_STEP_01"].state,
            MockGoalState.REJECTED,
        )

        self.assertFalse(manager.active_goals)

    def test_06_cancellation_timeout_is_reported(self):

        executor, manager, coordinator = self.create_system(
            TimeoutRobotBManager
        )

        executor.start()
        coordinator.execute_current_phase()
        executor.advance()

        result = coordinator.execute_current_phase(
            fail_agents=("A",)
        )

        self.assertFalse(result)
        self.assertEqual(executor.state, State.ABORTED)

        self.assertEqual(
            manager.goals["B_STEP_01"].state,
            MockGoalState.EXECUTING,
        )

        self.assertIn("B", manager.active_goals)

        abort_event = [
            event for event in coordinator.history
            if event["event"] == "COORDINATOR_ABORTED"
        ][-1]

        self.assertFalse(
            abort_event["cancellation_success"]
        )

        self.assertEqual(
            abort_event["timed_out_agents"],
            ["B"],
        )

    def test_07_abort_blocks_schedule_advance(self):

        executor, manager, coordinator = self.create_system()

        executor.start()
        coordinator.execute_current_phase()
        executor.advance()

        coordinator.execute_current_phase(
            fail_agents=("A",)
        )

        with self.assertRaises(RuntimeError):
            executor.advance()

        self.assertEqual(executor.state, State.ABORTED)

    def test_08_invalid_agent_failure_rejected(self):

        executor, manager, coordinator = self.create_system()

        executor.start()

        with self.assertRaises(ValueError):
            coordinator.execute_current_phase(
                fail_agents=("C",)
            )

        self.assertEqual(executor.state, State.EXECUTING)


if __name__ == "__main__":
    unittest.main(verbosity=2)
