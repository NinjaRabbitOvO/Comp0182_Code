"""Coordinate the two routes one logical step at a time, in map metres."""

import math
from itertools import permutations

from exercises.supplied.paths import minimum_distance, position_at


def peer(name):
    return "B" if name == "A" else "A"


def clearance(start, goal, parked):
    return minimum_distance(start, goal, parked, parked)


def move_order(positions, targets, movers, required):
    """Choose the serial order with the greatest clearance over the full step."""
    best, best_gap = None, -math.inf
    for order in permutations(movers):
        pose = positions.copy()
        gap = math.dist(pose["A"], pose["B"])
        for name in order:
            gap = min(gap, clearance(pose[name], targets[name], pose[peer(name)]))
            pose[name] = targets[name]
        if gap >= required and gap > best_gap:
            best, best_gap = order, gap
    if best is None:
        raise RuntimeError("No serial move order maintains clearance; holding both robots")
    return best


def execute(paths, driver, required, delay=None, log=print):
    """A driver returns from settle only after both robots are at rest at their targets."""
    expected = {name: path[0] for name, path in paths.items()}
    actual = driver.settle(expected)
    for step in range(1, max(map(len, paths.values()))):
        targets = {name: position_at(path, step) for name, path in paths.items()}
        movers = [name for name in paths if targets[name] != expected[name]]
        order = move_order(actual, targets, movers, required)
        for name in paths:
            if name not in movers:
                state = "parked" if step >= len(paths[name]) else "wait"
                log(f"step {step}: {name} {state} at {expected[name]}")
        for name in order:
            if delay and (name, step) == delay[:2]:
                log(f"step {step}: delaying {name} for {delay[2]:g}s; both hold")
                driver.hold(delay[2], expected)
            actual = driver.settle(expected)
            if clearance(actual[name], targets[name], actual[peer(name)]) < required:
                raise RuntimeError(f"step {step}: {peer(name)} has not cleared {name}'s move")
            log(f"step {step}: release {name} to {targets[name]}")
            driver.move(name, actual[name], targets[name], expected)
            expected[name] = targets[name]
            actual = driver.settle(expected)
            log(f"step {step}: {name} arrival confirmed")
        if not order:
            actual = driver.settle(expected)


class Preview:
    """Ideal straight segments with exact stops. Has no ROS or timing feedback."""

    def __init__(self, starts):
        self.positions = starts.copy()
        self.minimum = math.dist(starts["A"], starts["B"])
        self.moves = 0
        self.delay_seconds = 0.0

    def settle(self, expected):
        if self.positions != expected:
            raise RuntimeError("Preview target mismatch")
        return self.positions.copy()

    def hold(self, seconds, expected):
        self.settle(expected)
        self.delay_seconds += seconds

    def move(self, name, start, goal, expected):
        self.minimum = min(self.minimum, clearance(start, goal, self.positions[peer(name)]))
        self.positions[name] = goal
        self.moves += 1
