"""Check junction events against the MTS160 manual's fork and merge figures."""

import unittest

from agv_control.junction import JunctionDetector

ONE = (0, 0, 0, 0)                       # (left mm, left deg, right mm, right deg)
# Fork branches are 30 mm apart: two tapes are only told apart once more than about a tape
# width (25 mm) separates them, and below merge_gap (40 mm) the junction is a fork.


def feed(messages, detector=None):
    detector = detector or JunctionDetector()
    return [e for m in messages if (e := detector.update(*m)) is not None]


def junction(two_track, n=40):
    return [ONE] * 10 + [two_track] * n + [ONE] * 25


class JunctionTests(unittest.TestCase):

    def test_fork_branch_right(self):        # manual figure 15
        self.assertEqual(feed(junction((0, 0, 30, 30))), ['start', ('end', 'fork')])

    def test_fork_branch_left(self):
        self.assertEqual(feed(junction((-30, -30, 0, 0))), ['start', ('end', 'fork')])

    def test_merge_from_right(self):         # manual figure 16
        self.assertEqual(feed(junction((0, 0, 80, -30))), ['start', ('end', 'merge')])

    def test_merge_from_left(self):
        self.assertEqual(feed(junction((-80, 30, 0, 0))), ['start', ('end', 'merge')])

    def test_signs_disagree_is_unknown(self):
        self.assertEqual(feed(junction((0, 0, 80, 30))), ['start', ('end', 'unknown')])

    def test_first_gap_is_taken_when_the_track_appears(self):
        # a fork spreading from 5 mm to 73 mm: two tracks from 17 mm (above same_mm), still a fork
        spreading = [(0, 0, 5 + 2 * i, 30) for i in range(35)]
        self.assertEqual(feed([ONE] * 10 + spreading + [ONE] * 25), ['start', ('end', 'fork')])

    def test_start_and_end_timing(self):
        detector = JunctionDetector()
        events = [detector.update(*m) for m in junction((0, 0, 30, 30))]
        self.assertEqual(events.index('start'), 10 + 4)          # 5th two-track message
        self.assertEqual(events.index(('end', 'fork')), 50 + 19)  # 20th single-track message

    def test_short_flicker_is_ignored(self):
        self.assertEqual(feed([ONE] * 10 + [(0, 0, 80, -30)] * 3 + [ONE] * 25), [])

    def test_flicker_does_not_leak_into_the_next_junction(self):
        flicker = [(0, 0, 80, -30)] * 3 + [ONE] * 5   # merge-like noise
        self.assertEqual(feed([ONE] * 10 + flicker + junction((0, 0, 30, 30))),
                         ['start', ('end', 'fork')])

    def test_short_gap_inside_a_junction_is_one_junction(self):
        two = (0, 0, 30, 30)
        messages = [ONE] * 10 + [two] * 20 + [ONE] * 5 + [two] * 20 + [ONE] * 25
        self.assertEqual(feed(messages), ['start', ('end', 'fork')])

    def test_reset_cancels_the_junction(self):
        detector = JunctionDetector()
        events = feed([ONE] * 10 + [(0, 0, 30, 30)] * 20, detector)
        detector.reset()
        events += feed([ONE] * 25, detector)
        self.assertEqual(events, ['start'])

    def test_real_single_tape_spread_is_not_a_junction(self):
        # readings on one straight tape (robot, 2026-12-03/04, drag test): positions a few mm
        # apart, angles up to 12 deg apart
        readings = [(-5, -1, -4, 2), (-1, -3, 10, 3), (-8, 4, -6, -2), (4, 4, 0, -8)]
        self.assertEqual(feed([r for r in readings for _ in range(100)]), [])

    def test_tolerance_limits(self):
        detector = JunctionDetector(same_mm=15)
        self.assertTrue(detector.one_tape(0, 15))
        self.assertFalse(detector.one_tape(0, 16))
        self.assertFalse(detector.one_tape(0, 25))           # closest two-track in the sim

    def test_wider_tolerance_is_configurable(self):
        spread = [(-10, 0, 10, 0)] * 50                      # 20 mm apart
        self.assertEqual(feed(spread), ['start'])
        self.assertEqual(feed(spread, JunctionDetector(same_mm=25)), [])


if __name__ == '__main__':
    unittest.main()
