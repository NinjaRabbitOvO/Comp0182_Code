
"""
M8.2.1 - CBS Schedule Executor Core
Version: 1.0.0

Pure Python execution logic.
No ROS 2 dependencies.
No robot movement commands.

Supports:
- Validated CBS schedule loading
- MOVE, WAIT and PARKED actions
- Event-based synchronization barriers
- Position and velocity confirmation
- Stale acknowledgement rejection
- Abort state and execution history
"""

from __future__ import annotations

import math

from dataclasses import dataclass
from enum import Enum
from typing import Callable


# =====================================================
# 1. Type definitions
# =====================================================

Cell = tuple[int, int]
Point = tuple[float, float]


class Action(str, Enum):

    START = "START"
    MOVE = "MOVE"
    WAIT = "WAIT"
    PARKED = "PARKED"


class State(str, Enum):

    READY = "READY"
    EXECUTING = "EXECUTING"
    BARRIER = "BARRIER"
    COMPLETED = "COMPLETED"
    ABORTED = "ABORTED"


# =====================================================
# 2. Data structures
# =====================================================

@dataclass(frozen=True)
class RobotCommand:

    agent: str
    step: int
    action: Action

    source_cell: Cell
    target_cell: Cell

    source_map: Point
    target_map: Point


@dataclass(frozen=True)
class ExecutionPhase:

    step: int
    commands: tuple[RobotCommand, ...]


# =====================================================
# 3. Schedule construction
# =====================================================

class ExecutionSchedule:

    def __init__(
        self,
        paths: dict[str, list[Cell]],
        cell_to_map: Callable[[Cell], Point],
    ):

        if not paths:
            raise ValueError("Schedule is empty")

        if any(not path for path in paths.values()):
            raise ValueError("Empty robot path")

        self.paths = {
            agent: tuple(path)
            for agent, path in sorted(paths.items())
        }

        self.agents = tuple(self.paths)

        self.makespan = max(
            len(path) - 1
            for path in self.paths.values()
        )

        self.phases = tuple(
            self._build_phase(step, cell_to_map)
            for step in range(self.makespan + 1)
        )

    def _build_phase(self, step, cell_to_map):

        commands = []

        for agent, path in self.paths.items():

            last = len(path) - 1

            source = path[
                min(max(step - 1, 0), last)
            ]

            target = path[min(step, last)]

            if step == 0:
                action = Action.START

            elif step > last:
                action = Action.PARKED

            elif source == target:
                action = Action.WAIT

            else:
                action = Action.MOVE

            commands.append(
                RobotCommand(
                    agent=agent,
                    step=step,
                    action=action,
                    source_cell=source,
                    target_cell=target,
                    source_map=tuple(cell_to_map(source)),
                    target_map=tuple(cell_to_map(target)),
                )
            )

        return ExecutionPhase(
            step=step,
            commands=tuple(commands),
        )

    def count(self, action: Action) -> int:

        return sum(
            command.action == action
            for phase in self.phases
            for command in phase.commands
        )

    @property
    def sum_of_costs(self):

        return sum(
            len(path) - 1
            for path in self.paths.values()
        )


# =====================================================
# 4. Execution state machine
# =====================================================

class ScheduleExecutor:

    def __init__(
        self,
        schedule: ExecutionSchedule,
        position_tolerance_m: float = 0.05,
        stop_speed_mps: float = 0.01,
        stop_angular_radps: float = 0.05,
    ):

        limits = (
            position_tolerance_m,
            stop_speed_mps,
            stop_angular_radps,
        )

        if not all(
            math.isfinite(v) and v > 0
            for v in limits
        ):
            raise ValueError("Invalid execution tolerance")

        self.schedule = schedule

        self.position_tolerance_m = position_tolerance_m
        self.stop_speed_mps = stop_speed_mps
        self.stop_angular_radps = stop_angular_radps

        self.state = State.READY

        self.current_step = -1

        self.pending: set[str] = set()

        self.history: list[dict] = []

        self.abort_reason = None

    def _record(self, event, **details):

        self.history.append({
            "event": event,
            "step": self.current_step,
            "state": self.state.value,
            **details,
        })

    @property
    def current_phase(self):

        if self.current_step < 0:
            raise RuntimeError("Execution not started")

        return self.schedule.phases[self.current_step]

    def start(self):

        if self.state != State.READY:
            raise RuntimeError("Executor is not READY")

        return self._activate_phase(0)

    def _activate_phase(self, step):

        self.current_step = step

        self.pending = set(self.schedule.agents)

        self.state = State.EXECUTING

        self._record(
            "PHASE_STARTED",
            pending=sorted(self.pending),
        )

        return self.current_phase

    def acknowledge(
        self,
        agent: str,
        step: int,
        position: Point,
        speed_mps: float,
        angular_speed_radps: float,
        *,
        feedback_fresh: bool,
        motion_succeeded: bool = False,
    ) -> bool:
        """
        Confirm completion of one robot's current action.

        The ROS adapter must supply fresh, verified feedback.

        MOVE requires successful navigation.
        All actions require target position and stationary robot.

        Returns False for an invalid or premature acknowledgement.
        """

        if self.state != State.EXECUTING:
            return False

        if step != self.current_step:
            return False

        if agent not in self.pending:
            return False

        if not feedback_fresh:
            return False

        values = (
            *position,
            speed_mps,
            angular_speed_radps,
        )

        if len(position) != 2:
            return False

        if not all(math.isfinite(v) for v in values):
            return False

        command = next(
            command
            for command in self.current_phase.commands
            if command.agent == agent
        )

        if (
            command.action == Action.MOVE
            and not motion_succeeded
        ):
            return False

        error = math.dist(
            position,
            command.target_map,
        )

        if error > self.position_tolerance_m:
            return False

        if abs(speed_mps) > self.stop_speed_mps:
            return False

        if abs(angular_speed_radps) > self.stop_angular_radps:
            return False

        self.pending.remove(agent)

        self._record(
            "ROBOT_CONFIRMED",
            agent=agent,
            action=command.action.value,
            position_error_m=error,
            speed_mps=speed_mps,
            angular_speed_radps=angular_speed_radps,
        )

        if not self.pending:

            self.state = State.BARRIER

            self._record("BARRIER_REACHED")

        return True

    def advance(self):
        """
        Advance only after every robot has been confirmed.

        Returns the next phase, or None on completion.
        """

        if self.state != State.BARRIER:
            raise RuntimeError(
                "Cannot advance: barrier not reached"
            )

        if self.current_step == self.schedule.makespan:

            self.state = State.COMPLETED

            self._record("EXECUTION_COMPLETED")

            return None

        return self._activate_phase(
            self.current_step + 1
        )

    def abort(self, reason: str):

        if self.state in (
            State.COMPLETED,
            State.ABORTED,
        ):
            return

        self.abort_reason = str(reason)

        self.state = State.ABORTED

        self._record(
            "EXECUTION_ABORTED",
            reason=self.abort_reason,
            pending=sorted(self.pending),
        )


# =====================================================
# 5. Load the official validated CBS schedule
# =====================================================

def load_execution_schedule(
    filename="results/schedule.json",
):

    from scripts.planning_case import load_case
    from scripts.schedule_io import read_schedule

    case = load_case()

    paths = read_schedule(
        filename,
        case,
    )

    return ExecutionSchedule(
        paths=paths,
        cell_to_map=case.grid.cell_to_map,
    )


# =====================================================
# 6. Standalone inspection
# =====================================================

def main():

    schedule = load_execution_schedule()

    print("=" * 65)
    print("M8.2.1 SCHEDULE EXECUTOR CORE")
    print("=" * 65)

    print(f"Agents: {schedule.agents}")
    print(f"Makespan: {schedule.makespan}")
    print(f"Phases: {len(schedule.phases)}")
    print(f"Total moves: {schedule.count(Action.MOVE)}")
    print(f"Total waits: {schedule.count(Action.WAIT)}")
    print(f"Parked actions: {schedule.count(Action.PARKED)}")
    print(f"Sum of costs: {schedule.sum_of_costs}")

    print()
    print("===== EXECUTION PHASES =====")

    for phase in schedule.phases:

        print(f"\nStep {phase.step:02d}")

        for command in phase.commands:

            print(
                f"  Robot {command.agent} | "
                f"{command.action.value:6s} | "
                f"{command.source_cell} -> "
                f"{command.target_cell}"
            )

    executor = ScheduleExecutor(schedule)

    assert executor.state == State.READY

    print()
    print("Initial state:", executor.state.value)

    print("Robot movement commands sent: 0")

    print()
    print("M8.2.1 SCHEDULE INSPECTION: PASS")


if __name__ == "__main__":

    main()
