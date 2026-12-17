"""Conflict-Based Search for multi-agent path planning."""

from __future__ import annotations

import heapq

from itertools import count
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from exercises.conflicts import (
    AgentRule,
    detect_conflict,
    conflict_to_constraint,
)

from exercises.supplied.constraints import (
    VertexConstraint,
    EdgeConstraint,
)

from exercises.supplied.grid import (
    Cell,
    Grid,
    checked_grid,
)

from exercises.supplied.paths import (
    Path,
    check_separation,
    sum_of_costs,
)

from exercises.supplied.planner_api import (
    validate_problem,
    plan_agent,
    SearchLimitReached,
)

if TYPE_CHECKING:
    from nav2_msgs.msg import Costmap


# ======================================================
# 1. CBS Search Node
# ======================================================

@dataclass
class CBSNode:

    """A candidate schedule and its accumulated constraints."""

    paths: dict[str, Path]

    constraints: frozenset[AgentRule]

    @property
    def cost(self) -> int:

        """Total moves and waits until final arrival."""

        return sum_of_costs(self.paths)


# ======================================================
# 2. Conflict-Based Search
# ======================================================

@dataclass
class CBS:

    nav2_cost_map: Costmap

    starts: dict[str, Cell]

    goals: dict[str, Cell]

    low_level: Callable[..., Path]

    max_expansions: int = 10000

    min_separation_m: float = 0.0

    grid: Grid = field(init=False)

    # ==================================================
    # 2.1 Input validation
    # ==================================================

    def __post_init__(self):

        self.grid = checked_grid(
            self.nav2_cost_map
        )

        validate_problem(
            self.grid,
            self.starts,
            self.goals,
            self.max_expansions,
        )

        check_separation(
            self.grid.resolution,
            self.min_separation_m,
        )

    # ==================================================
    # M4.1 - Generate the root node
    # ==================================================

    def root_node(self) -> CBSNode | None:

        """Plan an independent path for every robot."""

        paths: dict[str, Path] = {}

        for agent in sorted(self.starts):

            path = plan_agent(
                self.low_level,
                self.nav2_cost_map,
                self.grid,
                self.starts[agent],
                self.goals[agent],
            )

            if not path:
                return None

            paths[agent] = path

        return CBSNode(
            paths=paths,
            constraints=frozenset(),
        )

    # ==================================================
    # M4.2 - Generate a replanned child node
    # ==================================================

    def replan_child(
        self,
        parent: CBSNode,
        alternative: AgentRule,
    ) -> CBSNode | None:

        """Add one constraint and replan only its robot."""

        # ----------------------------------------------
        # 1. Validate the new constraint
        # ----------------------------------------------

        agent, constraint = alternative

        if agent not in self.starts:

            raise ValueError(
                f"Unknown agent: {agent}"
            )

        if not isinstance(
            constraint,
            (VertexConstraint, EdgeConstraint),
        ):

            raise ValueError(
                f"Invalid constraint: {constraint}"
            )

        # ----------------------------------------------
        # 2. Inherit parent constraints
        # ----------------------------------------------

        child_constraints = (
            parent.constraints
            | frozenset({alternative})
        )

        # ----------------------------------------------
        # 3. Collect agent-specific constraints
        # ----------------------------------------------

        vertices = []
        edges = []

        for owner, rule in child_constraints:

            if owner != agent:
                continue

            if isinstance(rule, VertexConstraint):

                vertices.append(rule)

            elif isinstance(rule, EdgeConstraint):

                edges.append(rule)

        vertices.sort(
            key=lambda rule: (
                rule.step,
                rule.cell,
            )
        )

        edges.sort(
            key=lambda rule: (
                rule.step,
                rule.source,
                rule.target,
            )
        )

        # ----------------------------------------------
        # 4. Replan only the affected robot
        # ----------------------------------------------

        new_path = plan_agent(
            self.low_level,
            self.nav2_cost_map,
            self.grid,
            self.starts[agent],
            self.goals[agent],
            vertices=vertices,
            edges=edges,
        )

        if not new_path:
            return None

        # ----------------------------------------------
        # 5. Preserve the parent node
        # ----------------------------------------------

        child_paths = {
            name: path.copy()
            for name, path in parent.paths.items()
        }

        child_paths[agent] = new_path

        return CBSNode(
            paths=child_paths,
            constraints=child_constraints,
        )

    # ==================================================
    # M5 - High-Level CBS Search
    # ==================================================

    def plan(self) -> dict[str, Path] | None:

        """Search for a minimum-cost conflict-free schedule."""

        # ----------------------------------------------
        # M5.1 - Initialise the root node
        # ----------------------------------------------

        root = self.root_node()

        if root is None:
            return None

        # Priority queue:
        # (total cost, insertion order, CBS node)

        frontier = []

        sequence = count()

        heapq.heappush(
            frontier,
            (
                root.cost,
                next(sequence),
                root,
            )
        )

        # Store constraint sets already considered.
        seen = {root.constraints}

        expansions = 0

        # ----------------------------------------------
        # M5.2 - Best-first search
        # ----------------------------------------------

        while frontier:

            # Search budget exhausted while candidates
            # still remain in the priority queue.
            if expansions >= self.max_expansions:

                raise SearchLimitReached(
                    f"CBS reached the search limit of "
                    f"{self.max_expansions} expansions"
                )

            (
                _,
                _,
                current,
            ) = heapq.heappop(frontier)

            expansions += 1

            # ------------------------------------------
            # M5.3 - Detect the earliest conflict
            # ------------------------------------------

            conflict = detect_conflict(
                current.paths,
                step_m=self.grid.resolution,
                min_separation_m=self.min_separation_m,
            )

            # A conflict-free node is a valid solution.
            if conflict is None:

                return current.paths

            # ------------------------------------------
            # M5.4 - Generate two alternative branches
            # ------------------------------------------

            alternatives = conflict_to_constraint(
                conflict
            )

            for alternative in alternatives:

                # Construct the candidate constraint set.
                child_constraints = (
                    current.constraints
                    | frozenset({alternative})
                )

                # --------------------------------------
                # M5.5 - Duplicate-state pruning
                # --------------------------------------

                if child_constraints in seen:
                    continue

                seen.add(child_constraints)

                # --------------------------------------
                # M5.6 - Local replanning
                # --------------------------------------

                child = self.replan_child(
                    current,
                    alternative,
                )

                # Discard infeasible branches.
                if child is None:
                    continue

                # --------------------------------------
                # M5.7 - Queue the feasible child
                # --------------------------------------

                heapq.heappush(
                    frontier,
                    (
                        child.cost,
                        next(sequence),
                        child,
                    )
                )

        # ----------------------------------------------
        # M5.8 - All candidate branches exhausted
        # ----------------------------------------------

        return None


# ======================================================
# 3. Public CBS planner interface
# ======================================================

def cbs_plan(
    *,
    nav2_cost_map: Costmap,
    starts: dict[str, Cell],
    goals: dict[str, Cell],
    low_level: Callable[..., Path],
    max_expansions: int = 10000,
    min_separation_m: float = 0.0,
) -> dict[str, Path] | None:

    return CBS(
        nav2_cost_map=nav2_cost_map,
        starts=starts,
        goals=goals,
        low_level=low_level,
        max_expansions=max_expansions,
        min_separation_m=min_separation_m,
    ).plan()