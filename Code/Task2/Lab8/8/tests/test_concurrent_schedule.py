import unittest

from scripts.execute_concurrent_schedule import Preview, execute, groups_for_step, swept_gap


class ConcurrentScheduleTests(unittest.TestCase):
    def test_crossing_and_collinear_overlap_are_unsafe_at_independent_speeds(self):
        self.assertEqual(swept_gap((0, 0), (3, 0), (1, -2), (1, 1)), 0)
        self.assertEqual(swept_gap((0, 0), (3, 0), (1, 0), (2, 0)), 0)
        self.assertEqual(swept_gap((0, 0), (1, 0), (2, 0), (2, 0)), 1)

    def test_parallel_lanes_and_following_into_a_vacated_cell(self):
        self.assertEqual(groups_for_step({"A": (0, 0), "B": (0, 1)},
                                         {"A": (1, 0), "B": (1, 1)}, ["A", "B"], 0.44),
                         [("A", "B")])
        # In lockstep the robots stay one unit apart. If B stalls, A would hit B.
        self.assertEqual(groups_for_step({"A": (0, 0), "B": (1, 0)},
                                         {"A": (1, 0), "B": (2, 0)}, ["A", "B"], 0.44),
                         [("B",), ("A",)])
        with self.assertRaisesRegex(RuntimeError, "No serial move order"):
            groups_for_step({"A": (0, 0), "B": (1, 0)},
                            {"A": (1, 0), "B": (0, 0)}, ["A", "B"], 0.44)

    def test_wait_at_passage_until_delayed_departure_is_confirmed(self):
        paths = {"A": [(0, 0), (0, 0), (1, 0)], "B": [(1, 0), (2, 0)]}
        driver = Preview(paths)
        events = []
        execute(paths, driver, 0.44, ("B", 1, 5), events.append)
        self.assertEqual(driver.points, {"A": (1, 0), "B": (2, 0)})
        self.assertLess(next(i for i, e in enumerate(events) if "delay B" in e),
                        events.index("step 1: B arrival confirmed"))
        self.assertLess(events.index("step 1: B arrival confirmed"),
                        next(i for i, e in enumerate(events) if "release A" in e))

    def test_failed_pair_blocks_next_step(self):
        class FailedPair(Preview):
            def move(self, step, segments, held):
                self.attempt = step, tuple(segments)
                raise RuntimeError("B navigation failed")

        paths = {"A": [(0, 0), (1, 0), (2, 0)], "B": [(0, 2), (1, 2), (2, 2)]}
        driver = FailedPair(paths)
        with self.assertRaisesRegex(RuntimeError, "B navigation failed"):
            execute(paths, driver, 0.44, log=lambda _: None)
        self.assertEqual(driver.attempt, (1, ("A", "B")))
