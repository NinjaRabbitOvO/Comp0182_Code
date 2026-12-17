import unittest

from scripts.schedule_motion import Preview, execute, move_order


class ExecutionTests(unittest.TestCase):
    def test_delayed_robot_clears_passage_before_partner_enters(self):
        paths = {"A": [(0, 0), (0, 0), (1, 0)], "B": [(1, 0), (2, 0)]}
        driver = Preview({name: route[0] for name, route in paths.items()})
        events = []
        execute(paths, driver, 0.9, ("B", 1, 5), events.append)
        self.assertEqual(driver.positions, {"A": (1, 0), "B": (2, 0)})
        self.assertEqual(driver.moves, 2)
        self.assertEqual(driver.delay_seconds, 5)
        self.assertEqual(driver.minimum, 1)
        self.assertLess(events.index("step 1: B arrival confirmed"),
                        events.index("step 2: release A to (1, 0)"))
        self.assertIn("step 2: B parked at (2, 0)", events)

    def test_serial_order_and_unsafe_swap(self):
        starts = {"A": (0, 0), "B": (1, 0)}
        self.assertEqual(move_order(starts, {"A": (1, 0), "B": (2, 0)}, starts, 0.9), ("B", "A"))
        with self.assertRaisesRegex(RuntimeError, "No serial move order"):
            move_order(starts, {"A": (1, 0), "B": (0, 0)}, starts, 0.9)

    def test_failed_move_does_not_release_partner(self):
        class FailedDriver(Preview):
            def move(self, name, start, goal, expected):
                raise RuntimeError("navigation failed")

        paths = {"A": [(0, 0), (1, 0)], "B": [(2, 0), (3, 0)]}
        driver = FailedDriver({name: route[0] for name, route in paths.items()})
        events = []
        with self.assertRaisesRegex(RuntimeError, "navigation failed"):
            execute(paths, driver, 0.9, log=events.append)
        self.assertEqual(len(events), 1)
