"""Multi-agent conflict detection for CBS path planning."""

from __future__ import annotations

from itertools import combinations

from exercises.supplied.constraints import (
    Conflict,
    EdgeConstraint,
    VertexConstraint,
    validate_conflict,
)

from exercises.supplied.grid import Cell

from exercises.supplied.paths import (
    Path,
    check_separation,
    position_at,
    minimum_distance,
    footprints_overlap,
)


AgentRule = tuple[str, VertexConstraint | EdgeConstraint]


# ======================================================
# M2.1 - Vertex Conflict
# ======================================================

def vertex_conflict(
    a: Cell,
    b: Cell,
) -> bool:

    """Check whether two robots occupy the same cell."""

    return a == b


# ======================================================
# M2.2 - Edge Conflict
# ======================================================

def edge_conflict(
    a0: Cell,
    a1: Cell,
    b0: Cell,
    b1: Cell,
) -> bool:

    """Check whether two robots swap different cells."""

    return (
        a0 != a1
        and a0 == b1
        and a1 == b0
    )


# ======================================================
# M2.3 - Cross Conflict
# ======================================================

def cross_conflict(
    a0: Cell,
    a1: Cell,
    b0: Cell,
    b1: Cell,
) -> bool:

    """Check whether two simultaneous moves intersect."""

    # A crossing requires four distinct endpoints.
    # Vertex conflicts and edge swaps are handled separately.

    if len({a0, a1, b0, b1}) != 4:
        return False

    distance = minimum_distance(
        a0,
        a1,
        b0,
        b1,
    )

    return distance <= 1e-10


# ======================================================
# M2.4 - Clearance Conflict
# ======================================================

def clearance_conflict(
    a0: Cell,
    a1: Cell,
    b0: Cell,
    b1: Cell,
    *,
    step_m: float,
    min_separation_m: float,
) -> bool:

    """Check whether robot footprints overlap."""

    # Validate physical distance parameters
    check_separation(
        step_m,
        min_separation_m,
    )

    # Zero separation selects the point-robot model
    if min_separation_m == 0:
        return False

    # Minimum centre distance in grid cells
    distance_cells = minimum_distance(
        a0,
        a1,
        b0,
        b1,
    )

    # Convert grid distance into metres
    distance_m = distance_cells * step_m

    # Touching the clearance boundary is allowed
    return footprints_overlap(
        distance_m,
        min_separation_m,
    )


# ======================================================
# M2.5 - Unified Conflict Detection
# ======================================================

def detect_conflict(
    paths: dict[str, Path],
    *,
    step_m: float,
    min_separation_m: float = 0.0,
) -> Conflict | None:

    """Return the earliest conflict in a candidate schedule."""

    # --------------------------------------------------
    # 1. Input validation
    # --------------------------------------------------

    check_separation(
        step_m,
        min_separation_m,
    )

    if not paths:
        return None

    if any(not path for path in paths.values()):
        raise ValueError(
            "All agent paths must be non-empty"
        )

    # --------------------------------------------------
    # 2. Deterministic agent ordering
    # --------------------------------------------------

    agent_names = sorted(paths)

    agent_pairs = list(
        combinations(agent_names, 2)
    )

    if not agent_pairs:
        return None

    # --------------------------------------------------
    # 3. Determine the schedule duration
    # --------------------------------------------------

    max_step = max(
        len(path) - 1
        for path in paths.values()
    )

    # --------------------------------------------------
    # 4. Scan the schedule in chronological order
    # --------------------------------------------------

    for step in range(max_step + 1):

        # ==============================================
        # 4.1 Check ALL vertex conflicts first
        # ==============================================

        for agent_a, agent_b in agent_pairs:

            a1 = position_at(
                paths[agent_a],
                step,
            )

            b1 = position_at(
                paths[agent_b],
                step,
            )

            if vertex_conflict(a1, b1):

                return Conflict(
                    "vertex",
                    (agent_a, agent_b),
                    step,
                    (a1,),
                )

        # ==============================================
        # 4.2 Check movement-related conflicts
        # ==============================================

        for agent_a, agent_b in agent_pairs:

            a1 = position_at(
                paths[agent_a],
                step,
            )

            b1 = position_at(
                paths[agent_b],
                step,
            )

            # At step zero both robots are stationary
            if step == 0:

                a0 = a1
                b0 = b1

            else:

                a0 = position_at(
                    paths[agent_a],
                    step - 1,
                )

                b0 = position_at(
                    paths[agent_b],
                    step - 1,
                )

                # --------------------------------------
                # Edge conflict
                # --------------------------------------

                if edge_conflict(a0, a1, b0, b1):

                    return Conflict(
                        "edge",
                        (agent_a, agent_b),
                        step,
                        (a0, a1),
                    )

                # --------------------------------------
                # Cross conflict
                # --------------------------------------

                if cross_conflict(a0, a1, b0, b1):

                    return Conflict(
                        "cross",
                        (agent_a, agent_b),
                        step,
                        (a0, a1, b0, b1),
                    )

            # ------------------------------------------
            # Clearance conflict
            # Includes stationary robots at step zero
            # ------------------------------------------

            if min_separation_m > 0:

                if clearance_conflict(
                    a0,
                    a1,
                    b0,
                    b1,
                    step_m=step_m,
                    min_separation_m=min_separation_m,
                ):

                    return Conflict(
                        "clearance",
                        (agent_a, agent_b),
                        step,
                        (a0, a1, b0, b1),
                    )

    # --------------------------------------------------
    # 5. No conflict detected
    # --------------------------------------------------

    return None


# ======================================================
# M3 - Conflict Splitting
# ======================================================

def conflict_to_constraint(
    conflict: Conflict,
) -> tuple[AgentRule, AgentRule]:

    """Convert a conflict into two independent CBS rules."""

    # --------------------------------------------------
    # 1. Validate the conflict record
    # --------------------------------------------------

    validate_conflict(conflict)

    agent_a, agent_b = conflict.agents

    step = conflict.step

    cells = conflict.cells

    # --------------------------------------------------
    # 2. Vertex conflict
    # --------------------------------------------------

    if conflict.kind == "vertex":

        cell = cells[0]

        return (
            (
                agent_a,
                VertexConstraint(cell, step),
            ),
            (
                agent_b,
                VertexConstraint(cell, step),
            ),
        )

    # --------------------------------------------------
    # 3. Edge conflict
    # --------------------------------------------------

    if conflict.kind == "edge":

        a0, a1 = cells

        return (
            (
                agent_a,
                EdgeConstraint(a0, a1, step),
            ),
            (
                agent_b,
                EdgeConstraint(a1, a0, step),
            ),
        )

    # --------------------------------------------------
    # 4. Cross and clearance conflicts
    # --------------------------------------------------

    if conflict.kind in ("cross", "clearance"):

        a0, a1, b0, b1 = cells

        # ==============================================
        # 4.1 Initial-position clearance conflict
        # ==============================================

        if step == 0:

            return (
                (
                    agent_a,
                    VertexConstraint(a0, 0),
                ),
                (
                    agent_b,
                    VertexConstraint(b0, 0),
                ),
            )

        # ==============================================
        # 4.2 Movement-related conflict
        # ==============================================

        return (
            (
                agent_a,
                EdgeConstraint(a0, a1, step),
            ),
            (
                agent_b,
                EdgeConstraint(b0, b1, step),
            ),
        )

    # --------------------------------------------------
    # 5. Unsupported conflict type
    # --------------------------------------------------

    raise ValueError(
        f"Unsupported conflict type: {conflict.kind}"
    )
