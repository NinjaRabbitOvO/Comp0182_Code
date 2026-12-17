"""
M8.2.4 - ROS Execution Bridge
Version: 1.0.0

CBS schedule to ROS 2 navigation integration.

This initial version contains only:
- Bridge state definitions
- Configuration
- Target data structures
- Geometry utilities
- Footprint safety calculation

No ROS Action Clients.
No publishers.
No robot movement commands.
"""

from __future__ import annotations

import math

from dataclasses import dataclass
from enum import Enum

from scripts.schedule_io import footprint_radius


# =====================================================
# 1. Bridge state
# =====================================================

class BridgeState(str, Enum):

    INITIALIZED = "INITIALIZED"
    READY = "READY"
    EXECUTING = "EXECUTING"
    BARRIER = "BARRIER"
    STOPPING = "STOPPING"
    COMPLETED = "COMPLETED"
    ABORTED = "ABORTED"


# =====================================================
# 2. Configuration
# =====================================================

@dataclass(frozen=True)
class BridgeConfig:

    position_tolerance_m: float = 0.05

    feedback_timeout_s: float = 0.5

    phase_timeout_wall_s: float = 30.0

    goal_acceptance_timeout_s: float = 15.0

    stop_timeout_wall_s: float = 5.0

    safety_check_period_s: float = 0.1

    stop_speed_mps: float = 0.01

    stop_angular_radps: float = 0.05

    def __post_init__(self):

        values = (
            self.position_tolerance_m,
            self.feedback_timeout_s,
            self.phase_timeout_wall_s,
            self.goal_acceptance_timeout_s,
            self.stop_timeout_wall_s,
            self.safety_check_period_s,
            self.stop_speed_mps,
            self.stop_angular_radps,
        )

        if not all(
            math.isfinite(value) and value > 0
            for value in values
        ):
            raise ValueError("Invalid bridge configuration")


# =====================================================
# 3. Navigation target
# =====================================================

@dataclass(frozen=True)
class NavigationTarget:

    agent: str

    step: int

    x_m: float

    y_m: float

    yaw_rad: float

    def __post_init__(self):

        if self.agent not in ("A", "B"):
            raise ValueError("Unknown robot agent")

        if self.step < 0:
            raise ValueError("Invalid schedule step")

        if not all(
            math.isfinite(value)
            for value in (
                self.x_m,
                self.y_m,
                self.yaw_rad,
            )
        ):
            raise ValueError("Invalid navigation target")


# =====================================================
# 4. Geometry utilities
# =====================================================

def distance_xy(a, b):

    values = (*a, *b)

    if not all(math.isfinite(v) for v in values):
        raise ValueError("Non-finite position")

    return math.hypot(
        a[0] - b[0],
        a[1] - b[1],
    )


def required_separation_m():

    radius = footprint_radius()

    return 2.0 * radius


def target_position_error(feedback, target):

    return distance_xy(
        (feedback.x_m, feedback.y_m),
        (target.x_m, target.y_m),
    )


def target_yaw_error(actual, target):

    difference = actual - target

    return abs(
        math.atan2(
            math.sin(difference),
            math.cos(difference),
        )
    )


# =====================================================
# 5. Safety validation
# =====================================================

def validate_separation(position_a, position_b):

    separation = distance_xy(
        position_a,
        position_b,
    )

    required = required_separation_m()

    return {
        "separation_m": separation,
        "required_separation_m": required,
        "safety_margin_m": separation - required,
        "safe": separation >= required,
    }


# =====================================================
# 6. Bridge implementation
# =====================================================

class ROSExecutionBridge:
    """
    ROS execution integration layer.

    Action management and ROS callbacks will be
    implemented in subsequent development stages.
    """

    def __init__(
        self,
        config: BridgeConfig | None = None,
    ):

        self.config = config or BridgeConfig()

        self.state = BridgeState.INITIALIZED

        self.abort_reason = None

        self.required_separation = (
            required_separation_m()
        )

        self.active_goals = {}

        self.history = []

    def initialize(self):

        if self.state != BridgeState.INITIALIZED:
            raise RuntimeError(
                "Bridge already initialized"
            )

        self.state = BridgeState.READY

        self.history.append({
            "event": "BRIDGE_INITIALIZED",
            "state": self.state.value,
        })

    def abort(self, reason):

        if self.state in (
            BridgeState.COMPLETED,
            BridgeState.ABORTED,
        ):
            return

        self.abort_reason = str(reason)

        self.state = BridgeState.ABORTED

        self.history.append({
            "event": "BRIDGE_ABORTED",
            "reason": self.abort_reason,
        })


# =====================================================
# End of M8.2.4.1 skeleton
# =====================================================


# =====================================================
# 7. Mock navigation action states
# =====================================================

class MockGoalState(str, Enum):

    ACCEPTED = "ACCEPTED"
    EXECUTING = "EXECUTING"
    SUCCEEDED = "SUCCEEDED"
    ABORTED = "ABORTED"
    CANCELED = "CANCELED"
    REJECTED = "REJECTED"


@dataclass
class MockGoal:

    goal_id: str

    agent: str

    target: NavigationTarget | None

    state: MockGoalState

    cancel_requested: bool = False


@dataclass(frozen=True)
class MockCancelReport:

    confirmed_agents: tuple[str, ...]

    timed_out_agents: tuple[str, ...]

    @property
    def success(self):
        return not self.timed_out_agents


# =====================================================
# 8. Mock Action Manager
# =====================================================

class MockActionManager:
    """
    Deterministic simulation of two FollowPath clients.

    No ROS dependencies.
    No asynchronous threads.
    No publishers.
    No robot movement commands.
    """

    def __init__(self, agents=("A", "B")):

        self.agents = tuple(agents)

        if (
            not self.agents
            or len(set(self.agents)) != len(self.agents)
            or any(agent not in ("A", "B") for agent in self.agents)
        ):
            raise ValueError("Invalid mock agent configuration")

        self.goals = {}

        self.active_goals = {}

        self.history = []

    def _record(self, event, **details):

        self.history.append({
            "event": event,
            **details,
        })

    def submit_goal(
        self,
        agent,
        goal_id,
        target=None,
        *,
        accepted=True,
    ):

        if agent not in self.agents:
            raise ValueError("Unknown robot agent")

        if not isinstance(goal_id, str) or not goal_id.strip():
            raise ValueError("Invalid goal ID")

        if goal_id in self.goals:
            raise RuntimeError("Duplicate goal ID")

        if agent in self.active_goals:
            raise RuntimeError("Robot already has an active goal")

        if target is not None and target.agent != agent:
            raise ValueError("Goal target agent mismatch")

        state = (
            MockGoalState.ACCEPTED
            if accepted
            else MockGoalState.REJECTED
        )

        goal = MockGoal(
            goal_id=goal_id,
            agent=agent,
            target=target,
            state=state,
        )

        self.goals[goal_id] = goal

        if accepted:
            self.active_goals[agent] = goal_id

        self._record(
            "GOAL_ACCEPTED" if accepted else "GOAL_REJECTED",
            agent=agent,
            goal_id=goal_id,
        )

        return goal

    def start_goal(self, goal_id):

        goal = self._get_goal(goal_id)

        if goal.state != MockGoalState.ACCEPTED:
            raise RuntimeError("Goal is not ACCEPTED")

        goal.state = MockGoalState.EXECUTING

        self._record(
            "GOAL_EXECUTING",
            agent=goal.agent,
            goal_id=goal_id,
        )

        return goal

    def finish_goal(self, goal_id, *, succeeded=True):

        goal = self._get_goal(goal_id)

        if goal.state != MockGoalState.EXECUTING:
            raise RuntimeError("Goal is not EXECUTING")

        goal.state = (
            MockGoalState.SUCCEEDED
            if succeeded
            else MockGoalState.ABORTED
        )

        self.active_goals.pop(goal.agent, None)

        self._record(
            "GOAL_SUCCEEDED" if succeeded else "GOAL_ABORTED",
            agent=goal.agent,
            goal_id=goal_id,
        )

        return goal

    def cancel_goal(self, goal_id, *, confirmed=True):

        goal = self._get_goal(goal_id)

        if goal.state not in (
            MockGoalState.ACCEPTED,
            MockGoalState.EXECUTING,
        ):
            return False

        goal.cancel_requested = True

        if not confirmed:

            self._record(
                "CANCEL_TIMEOUT",
                agent=goal.agent,
                goal_id=goal_id,
            )

            return False

        goal.state = MockGoalState.CANCELED

        self.active_goals.pop(goal.agent, None)

        self._record(
            "GOAL_CANCELED",
            agent=goal.agent,
            goal_id=goal_id,
        )

        return True

    def cancel_all(self, *, timeout_agents=()):

        confirmed = []
        timed_out = []

        for agent in self.agents:

            goal_id = self.active_goals.get(agent)

            if goal_id is None:
                continue

            success = self.cancel_goal(
                goal_id,
                confirmed=agent not in timeout_agents,
            )

            if success:
                confirmed.append(agent)
            else:
                timed_out.append(agent)

        report = MockCancelReport(
            confirmed_agents=tuple(confirmed),
            timed_out_agents=tuple(timed_out),
        )

        self._record(
            "CANCEL_ALL_COMPLETED",
            confirmed=list(confirmed),
            timed_out=list(timed_out),
        )

        return report

    def _get_goal(self, goal_id):

        if goal_id not in self.goals:
            raise KeyError(f"Unknown goal: {goal_id}")

        return self.goals[goal_id]


# =====================================================
# End of M8.2.4.2 Mock Action Manager
# =====================================================


# =====================================================
# 9. Phase Coordinator
# =====================================================

from execution.schedule_executor import (
    Action,
    ScheduleExecutor,
    State as ExecutorState,
)


class PhaseCoordinator:
    """
    Coordinates CBS phases with Mock Action Manager.

    MOVE:
        Submit and execute navigation goals.

    START / WAIT / PARKED:
        Require stationary feedback without navigation goals.

    Every phase requires confirmation from all robots
    before the next phase can start.
    """

    def __init__(
        self,
        executor: ScheduleExecutor,
        action_manager: MockActionManager,
    ):

        if executor.schedule.agents != action_manager.agents:
            raise ValueError("Executor and manager agents mismatch")

        self.executor = executor
        self.action_manager = action_manager

        self.history = []

    def _record(self, event, **details):

        self.history.append({
            "event": event,
            "step": self.executor.current_step,
            **details,
        })

    def execute_current_phase(self, fail_agents=()):
        """
        Execute one complete mock phase.

        All MOVE goals are submitted before any goal
        is completed, preserving concurrent execution.
        """

        if self.executor.state != ExecutorState.EXECUTING:
            raise RuntimeError("Executor is not EXECUTING")

        phase = self.executor.current_phase

        if not set(fail_agents).issubset(
            self.executor.schedule.agents
        ):
            raise ValueError("Unknown failure agent")

        commands = {
            command.agent: command
            for command in phase.commands
        }

        move_goals = {}

        # ---------------------------------------------
        # 1. Submit all MOVE goals
        # ---------------------------------------------

        for agent, command in commands.items():

            if command.action != Action.MOVE:
                continue

            goal_id = f"{agent}_STEP_{phase.step:02d}"

            goal = self.action_manager.submit_goal(
                agent,
                goal_id,
            )

            if goal.state != MockGoalState.ACCEPTED:
                self.abort("Navigation goal rejected")
                return False

            move_goals[agent] = goal_id

        self._record(
            "MOVE_GOALS_SUBMITTED",
            agents=sorted(move_goals),
        )

        # ---------------------------------------------
        # 2. Start all accepted MOVE goals
        # ---------------------------------------------

        for goal_id in move_goals.values():

            self.action_manager.start_goal(goal_id)

        # ---------------------------------------------
        # 3. Detect navigation failure immediately
        # ---------------------------------------------

        failed = [
            agent
            for agent in move_goals
            if agent in fail_agents
        ]

        if failed:

            # Record the first navigation failure.
            failed_agent = sorted(failed)[0]

            self.action_manager.finish_goal(
                move_goals[failed_agent],
                succeeded=False,
            )

            # Cancel every remaining active goal.
            self.abort(
                f"Navigation failed: {failed}"
            )

            return False

        # ---------------------------------------------
        # 4. Complete successful navigation
        # ---------------------------------------------

        for goal_id in move_goals.values():

            self.action_manager.finish_goal(
                goal_id,
                succeeded=True,
            )

        # ---------------------------------------------
        # 4. Confirm every robot
        # ---------------------------------------------

        for agent, command in commands.items():

            motion_succeeded = (
                command.action == Action.MOVE
            )

            accepted = self.executor.acknowledge(
                agent=agent,
                step=phase.step,
                position=command.target_map,
                speed_mps=0.0,
                angular_speed_radps=0.0,
                feedback_fresh=True,
                motion_succeeded=motion_succeeded,
            )

            if not accepted:

                self.abort(
                    f"Feedback acknowledgement rejected: {agent}"
                )

                return False

            self._record(
                "ROBOT_CONFIRMED",
                agent=agent,
                action=command.action.value,
            )

        # ---------------------------------------------
        # 5. Verify synchronization barrier
        # ---------------------------------------------

        if self.executor.state != ExecutorState.BARRIER:
            self.abort("Synchronization barrier not reached")
            return False

        self._record("PHASE_BARRIER_REACHED")

        return True

    def abort(self, reason):

        if self.executor.state not in (
            ExecutorState.COMPLETED,
            ExecutorState.ABORTED,
        ):
            self.executor.abort(reason)

        report = self.action_manager.cancel_all()

        self._record(
            "COORDINATOR_ABORTED",
            reason=str(reason),
            cancellation_success=report.success,
            confirmed_agents=list(report.confirmed_agents),
            timed_out_agents=list(report.timed_out_agents),
        )

        return report

    def run_mock(self, fail_steps=None):
        """
        Execute the complete CBS schedule using mock actions.

        fail_steps maps schedule steps to failing agents.
        Example: {3: ("B",)}
        """

        fail_steps = fail_steps or {}

        self.executor.start()

        while True:

            step = self.executor.current_step

            failed = fail_steps.get(step, ())

            if not self.execute_current_phase(
                fail_agents=failed
            ):
                return False

            next_phase = self.executor.advance()

            if next_phase is None:
                break

        self._record("COORDINATOR_COMPLETED")

        return self.executor.state == ExecutorState.COMPLETED

    def summary(self):

        events = [
            item["event"]
            for item in self.history
        ]

        executor_events = [
            item["event"]
            for item in self.executor.history
        ]

        return {
            "final_state": self.executor.state.value,
            "phases_started": executor_events.count(
                "PHASE_STARTED"
            ),
            "robot_confirmations": executor_events.count(
                "ROBOT_CONFIRMED"
            ),
            "barriers_reached": executor_events.count(
                "BARRIER_REACHED"
            ),
            "move_goals_submitted": sum(
                event["event"] == "GOAL_ACCEPTED"
                for event in self.action_manager.history
            ),
            "coordinator_completed": (
                "COORDINATOR_COMPLETED" in events
            ),
        }


# =====================================================
# End of M8.2.4.3 Phase Coordinator
# =====================================================


# =====================================================
# 10. Safety Monitor
# =====================================================

@dataclass(frozen=True)
class SafetyReport:

    safe: bool

    separation_m: float

    safety_margin_m: float

    violations: tuple[str, ...]


class SafetyMonitor:
    """
    ROS-independent safety evaluation.

    In-motion checks:
    - Feedback freshness
    - TF and odometry timestamp age
    - Robot separation
    - Linear and angular speed limits

    Barrier checks:
    - Target position accuracy
    - Target yaw accuracy
    - Stationary robot confirmation

    This class does not issue stop commands.
    """

    def __init__(
        self,
        config: BridgeConfig | None = None,
        *,
        max_linear_speed_mps=0.18,
        max_angular_speed_radps=0.5,
        yaw_tolerance_rad=math.radians(5.0),
        max_future_stamp_s=0.05,
    ):

        self.config = config or BridgeConfig()

        values = (
            max_linear_speed_mps,
            max_angular_speed_radps,
            yaw_tolerance_rad,
            max_future_stamp_s,
        )

        if not all(
            math.isfinite(v) and v > 0
            for v in values
        ):
            raise ValueError("Invalid safety limits")

        self.max_linear_speed_mps = max_linear_speed_mps
        self.max_angular_speed_radps = max_angular_speed_radps
        self.yaw_tolerance_rad = yaw_tolerance_rad
        self.max_future_stamp_s = max_future_stamp_s

        self.required_separation = required_separation_m()

        self.history = []

    def evaluate(
        self,
        sample,
        targets=None,
        *,
        at_barrier=False,
    ):
        """
        Evaluate one synchronized two-robot feedback sample.

        targets:
            Optional mapping {"A": NavigationTarget,
                              "B": NavigationTarget}

        Position and yaw accuracy are enforced only
        when at_barrier=True.
        """

        violations = []

        robots = {
            "A": sample.robot_a,
            "B": sample.robot_b,
        }

        if not sample.fresh:
            violations.append("STALE_COMBINED_FEEDBACK")

        positions = {}

        for agent, robot in robots.items():

            # -----------------------------------------
            # Feedback freshness
            # -----------------------------------------

            if not robot.fresh:
                violations.append(
                    f"{agent}_STALE_FEEDBACK"
                )

            for label, age in (
                ("TF", robot.tf_age_s),
                ("ODOM", robot.odom_age_s),
            ):

                if not math.isfinite(age):
                    violations.append(
                        f"{agent}_{label}_INVALID_TIMESTAMP"
                    )

                elif age < -self.max_future_stamp_s:
                    violations.append(
                        f"{agent}_{label}_FUTURE_TIMESTAMP"
                    )

                elif age > self.config.feedback_timeout_s:
                    violations.append(
                        f"{agent}_{label}_EXPIRED"
                    )

            # -----------------------------------------
            # Finite position and velocity
            # -----------------------------------------

            values = (
                robot.x_m,
                robot.y_m,
                robot.yaw_rad,
                robot.linear_speed_mps,
                robot.angular_speed_radps,
            )

            if not all(math.isfinite(v) for v in values):
                violations.append(
                    f"{agent}_NON_FINITE_FEEDBACK"
                )
                continue

            positions[agent] = (
                robot.x_m,
                robot.y_m,
            )

            # -----------------------------------------
            # Motion limits
            # -----------------------------------------

            if (
                robot.linear_speed_mps
                > self.max_linear_speed_mps
            ):
                violations.append(
                    f"{agent}_LINEAR_SPEED_EXCEEDED"
                )

            if (
                abs(robot.angular_speed_radps)
                > self.max_angular_speed_radps
            ):
                violations.append(
                    f"{agent}_ANGULAR_SPEED_EXCEEDED"
                )

            # -----------------------------------------
            # Barrier-specific checks
            # -----------------------------------------

            if at_barrier:

                if targets is None or agent not in targets:
                    violations.append(
                        f"{agent}_TARGET_MISSING"
                    )
                    continue

                target = targets[agent]

                if target.agent != agent:
                    violations.append(
                        f"{agent}_TARGET_MISMATCH"
                    )
                    continue

                position_error = target_position_error(
                    robot,
                    target,
                )

                if (
                    position_error
                    > self.config.position_tolerance_m
                ):
                    violations.append(
                        f"{agent}_POSITION_ERROR"
                    )

                yaw_error = target_yaw_error(
                    robot.yaw_rad,
                    target.yaw_rad,
                )

                if yaw_error > self.yaw_tolerance_rad:
                    violations.append(
                        f"{agent}_YAW_ERROR"
                    )

                if (
                    robot.linear_speed_mps
                    > self.config.stop_speed_mps
                ):
                    violations.append(
                        f"{agent}_NOT_STOPPED_LINEAR"
                    )

                if (
                    abs(robot.angular_speed_radps)
                    > self.config.stop_angular_radps
                ):
                    violations.append(
                        f"{agent}_NOT_STOPPED_ANGULAR"
                    )

        # ---------------------------------------------
        # Inter-robot separation
        # ---------------------------------------------

        if len(positions) == 2:

            separation = distance_xy(
                positions["A"],
                positions["B"],
            )

        else:
            separation = float("nan")

            violations.append(
                "ROBOT_POSITION_UNAVAILABLE"
            )

        if math.isfinite(separation):

            margin = (
                separation - self.required_separation
            )

            if separation < self.required_separation:
                violations.append(
                    "MINIMUM_SEPARATION_BREACHED"
                )

        else:
            margin = float("nan")

        report = SafetyReport(
            safe=not violations,
            separation_m=separation,
            safety_margin_m=margin,
            violations=tuple(violations),
        )

        self.history.append(report)

        return report


# =====================================================
# End of M8.2.4.4.1 Safety Monitor
# =====================================================
