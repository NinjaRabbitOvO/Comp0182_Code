"""Space-Time A* planner for multi-agent path planning."""

from __future__ import annotations

import heapq
from itertools import count
from typing import TYPE_CHECKING

from exercises.supplied.constraints import (
    EdgeConstraint,
    VertexConstraint,
    checked_timed_constraints,
)

from exercises.supplied.grid import (
    Cell,
    checked_grid,
    require_cell,
)

if TYPE_CHECKING:
    from nav2_msgs.msg import Costmap


def space_time_a_star(
    *,
    nav2_cost_map: Costmap,
    start_point: Cell,
    goal_point: Cell,
    vertex_constraints: tuple[VertexConstraint, ...] = (),
    edge_constraints: tuple[EdgeConstraint, ...] = (),
) -> list[Cell]:

    # ==================================================
    # 1. Input validation
    # ==================================================

    grid = checked_grid(nav2_cost_map)

    require_cell(start_point)
    require_cell(goal_point)

    vertices, edges = checked_timed_constraints(
        grid,
        vertex_constraints,
        edge_constraints,
    )

    # Reject blocked or invalid endpoints
    if not grid.passable(start_point):
        return []

    if not grid.passable(goal_point):
        return []

    # Reject a forbidden starting position
    if VertexConstraint(start_point, 0) in vertices:
        return []

    # ==================================================
    # 2. Search horizon
    # ==================================================

    last_constraint_step = max(
        [0]
        + [constraint.step for constraint in vertices]
        + [constraint.step for constraint in edges]
    )

    max_step = (
        last_constraint_step
        + grid.free_count
        - 1
    )

    # ==================================================
    # 3. Admissible heuristic
    # ==================================================

    def heuristic(cell: Cell) -> int:

        return grid.step_distance(
            cell,
            goal_point,
        )

    # ==================================================
    # 4. Transition constraint checking
    # ==================================================

    def transition_allowed(
        source: Cell,
        target: Cell,
        arrival_step: int,
    ) -> bool:

        # Vertex constraint
        if VertexConstraint(
            target,
            arrival_step,
        ) in vertices:

            return False

        # Directed edge constraint
        if EdgeConstraint(
            source,
            target,
            arrival_step,
        ) in edges:

            return False

        return True

    # ==================================================
    # 5. Future goal safety checking
    # ==================================================

    def goal_safe(arrival_step: int) -> bool:

        # Check future vertex constraints at the goal
        for constraint in vertices:

            if (
                constraint.cell == goal_point
                and constraint.step > arrival_step
            ):
                return False

        # Check future waiting constraints at the goal
        for constraint in edges:

            if (
                constraint.source == goal_point
                and constraint.target == goal_point
                and constraint.step > arrival_step
            ):
                return False

        return True

    # ==================================================
    # 6. Initialise Space-Time A*
    # ==================================================

    start_state = (start_point, 0)

    # Lexicographic score:
    # (number of steps, accumulated cell cost)
    best = {
        start_state: (0, 0)
    }

    predecessor = {}

    frontier = []
    sequence = count()

    # Priority:
    # (g_steps + h_steps, accumulated_cost,
    #  sequence, state)

    heapq.heappush(
        frontier,
        (
            heuristic(start_point),
            0,
            next(sequence),
            start_state,
        )
    )

    # ==================================================
    # 7. Main A* search
    # ==================================================

    while frontier:

        (
            f_steps,
            total_cost,
            _,
            current_state,
        ) = heapq.heappop(frontier)

        current, steps = current_state

        # Ignore outdated queue entries
        if best.get(current_state) != (
            steps,
            total_cost,
        ):
            continue

        # ==============================================
        # 7.1 Goal detection
        # ==============================================

        if current == goal_point and goal_safe(steps):

            path = [current]

            state = current_state

            while state != start_state:

                state = predecessor[state]

                path.append(state[0])

            path.reverse()

            return path

        # ==============================================
        # 7.2 Search horizon checking
        # ==============================================

        if steps >= max_step:
            continue

        # ==============================================
        # 7.3 Generate legal actions
        # ==============================================

        # Legal movement actions
        candidates = grid.neighbours(current)

        # Additional waiting action
        candidates.append(current)

        # ==============================================
        # 7.4 Expand neighbouring states
        # ==============================================

        for neighbour in candidates:

            new_steps = steps + 1

            # Check timed constraints
            if not transition_allowed(
                current,
                neighbour,
                new_steps,
            ):
                continue

            # Include the entered-cell cost.
            # Waiting also incurs the current cell cost.
            new_cost = (
                total_cost
                + grid.cost(neighbour)
            )

            new_state = (
                neighbour,
                new_steps,
            )

            new_score = (
                new_steps,
                new_cost,
            )

            old_score = best.get(new_state)

            # Lexicographic optimisation:
            # fewer steps first, lower cost second
            if (
                old_score is None
                or new_score < old_score
            ):

                best[new_state] = new_score

                predecessor[new_state] = current_state

                heapq.heappush(
                    frontier,
                    (
                        new_steps + heuristic(neighbour),
                        new_cost,
                        next(sequence),
                        new_state,
                    )
                )

    # ==================================================
    # 8. No feasible path
    # ==================================================

    return []