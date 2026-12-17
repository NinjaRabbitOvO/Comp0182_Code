
"""
M8.2.1 - Schedule Executor Unit Tests

These tests simulate execution feedback.
No real or simulated robot is commanded.
"""

import unittest

from execution.schedule_executor import (
    Action,
    State,
    ScheduleExecutor,
    load_execution_schedule,
)


class ScheduleExecutorTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):

        cls.schedule = load_execution_schedule()

    def setUp(self):

        self.executor = ScheduleExecutor(
            self.schedule
        )

    # =================================================
    # Test helpers
    # =================================================

    def confirm(self, agent, **overrides):

        command = next(
            command
            for command in self.executor.current_phase.commands
            if command.agent == agent
        )

        arguments = {
            "agent": agent,
            "step": self.executor.current_step,
            "position": command.target_map,
            "speed_mps": 0.0,
            "angular_speed_radps": 0.0,
            "feedback_fresh": True,
            "motion_succeeded": True,
        }

        arguments.update(overrides)

        return self.executor.acknowledge(
            **arguments
        )

    def finish_phase(self):

        for agent in self.schedule.agents:

            self.assertTrue(
                self.confirm(agent)
            )

    # =================================================
    # T01-T03: Schedule integrity
    # =================================================

    def test_01_schedule_statistics(self):

        self.assertEqual(
            self.schedule.agents, ("A", "B")
        )

        self.assertEqual(
            self.schedule.makespan, 12
        )

        self.assertEqual(
            len(self.schedule.phases), 13
        )

        self.assertEqual(
            self.schedule.count(Action.MOVE), 20
        )

        self.assertEqual(
            self.schedule.count(Action.WAIT), 2
        )

        self.assertEqual(
            self.schedule.sum_of_costs, 22
        )

    def test_02_wait_preserved(self):

        for step in (5, 6):

            command = self.schedule.phases[
                step
            ].commands[0]

            self.assertEqual(
                command.agent, "A"
            )

            self.assertEqual(
                command.action, Action.WAIT
            )

            self.assertEqual(
                command.target_cell, (8, 7)
            )

            self.assertEqual(
                command.source_cell,
                command.target_cell,
            )

    def test_03_parked_preserved(self):

        for step in (11, 12):

            command = self.schedule.phases[
                step
            ].commands[1]

            self.assertEqual(
                command.agent, "B"
            )

            self.assertEqual(
                command.action, Action.PARKED
            )

            self.assertEqual(
                command.target_cell, (5, 6)
            )

        self.assertEqual(
            self.schedule.count(Action.PARKED), 2
        )

    # =================================================
    # T04-T07: State transitions and barrier
    # =================================================

    def test_04_initial_state(self):

        self.assertEqual(
            self.executor.state, State.READY
        )

        self.assertEqual(
            self.executor.current_step, -1
        )

    def test_05_start_execution(self):

        phase = self.executor.start()

        self.assertEqual(phase.step, 0)

        self.assertEqual(
            self.executor.state,
            State.EXECUTING,
        )

        self.assertEqual(
            self.executor.pending,
            {"A", "B"},
        )

    def test_06_single_robot_cannot_advance(self):

        self.executor.start()

        self.assertTrue(self.confirm("A"))

        self.assertEqual(
            self.executor.pending, {"B"}
        )

        with self.assertRaises(RuntimeError):

            self.executor.advance()

    def test_07_barrier_and_advance(self):

        self.executor.start()

        self.finish_phase()

        self.assertEqual(
            self.executor.state,
            State.BARRIER,
        )

        phase = self.executor.advance()

        self.assertEqual(phase.step, 1)

        self.assertEqual(
            self.executor.state,
            State.EXECUTING,
        )

    # =================================================
    # T08-T14: Invalid feedback rejection
    # =================================================

    def test_08_wrong_step_rejected(self):

        self.executor.start()

        self.assertFalse(
            self.confirm("A", step=1)
        )

    def test_09_duplicate_feedback_rejected(self):

        self.executor.start()

        self.assertTrue(self.confirm("A"))

        self.assertFalse(self.confirm("A"))

    def test_10_position_error_rejected(self):

        self.executor.start()

        self.assertFalse(
            self.confirm(
                "A",
                position=(100.0, 100.0),
            )
        )

    def test_11_moving_robot_rejected(self):

        self.executor.start()

        self.assertFalse(
            self.confirm(
                "A",
                speed_mps=0.10,
            )
        )

    def test_12_rotating_robot_rejected(self):

        self.executor.start()

        self.assertFalse(
            self.confirm(
                "A",
                angular_speed_radps=0.20,
            )
        )

    def test_13_stale_feedback_rejected(self):

        self.executor.start()

        self.assertFalse(
            self.confirm(
                "A",
                feedback_fresh=False,
            )
        )

    def test_14_failed_navigation_rejected(self):

        self.executor.start()

        self.finish_phase()

        self.executor.advance()

        self.assertFalse(
            self.confirm(
                "A",
                motion_succeeded=False,
            )
        )

    # =================================================
    # T15-T16: Abort and full execution
    # =================================================

    def test_15_abort_blocks_execution(self):

        self.executor.start()

        self.executor.abort(
            "Feedback lost"
        )

        self.assertEqual(
            self.executor.state,
            State.ABORTED,
        )

        self.assertEqual(
            self.executor.abort_reason,
            "Feedback lost",
        )

        self.assertFalse(self.confirm("A"))

        with self.assertRaises(RuntimeError):

            self.executor.advance()

        with self.assertRaises(RuntimeError):

            self.executor.start()

    def test_16_complete_execution(self):

        self.executor.start()

        for step in range(
            self.schedule.makespan + 1
        ):

            self.assertEqual(
                self.executor.current_step,
                step,
            )

            self.finish_phase()

            self.assertEqual(
                self.executor.state,
                State.BARRIER,
            )

            self.executor.advance()

        self.assertEqual(
            self.executor.state,
            State.COMPLETED,
        )

        self.assertEqual(
            self.executor.current_step, 12
        )

        events = self.executor.history

        self.assertEqual(
            sum(
                e["event"] == "PHASE_STARTED"
                for e in events
            ),
            13,
        )

        self.assertEqual(
            sum(
                e["event"] == "ROBOT_CONFIRMED"
                for e in events
            ),
            26,
        )

        self.assertEqual(
            sum(
                e["event"] == "BARRIER_REACHED"
                for e in events
            ),
            13,
        )


if __name__ == "__main__":

    unittest.main(verbosity=2)

