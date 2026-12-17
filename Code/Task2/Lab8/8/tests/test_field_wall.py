import math
import unittest

from scripts.field_swap_plan import square_wall_gap


class FieldWallTests(unittest.TestCase):
    def test_square_turning_near_wall(self):
        wall = [(0.19, -0.5, 0.39, 0.5)]
        radius = 0.15 * math.sqrt(2)
        self.assertAlmostEqual(square_wall_gap((0, 0), 0, radius, wall), 0.04)
        self.assertLess(square_wall_gap((0, 0), math.pi/4, radius, wall), 0)

    def test_wall_above_robot(self):
        wall = [(-0.5, 0.17, 0.5, 0.37)]
        self.assertAlmostEqual(square_wall_gap((0, 0), 0, 0.15*math.sqrt(2), wall), 0.02)
