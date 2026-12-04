"""TapeWatch: which tape_detected changes reach the follower's log."""

from agv_control.tape_watch import TapeWatch


def run(watch, pattern):
    """Feed a string of 1 (tape) and 0 (no tape); return the reported changes in order."""
    reports = [watch.update(c == '1') for c in pattern]
    return [r for r in reports if r is not None]


def test_first_state_is_reported_after_hold():
    assert run(TapeWatch(hold=10), '1' * 9) == []
    assert run(TapeWatch(hold=10), '1' * 10) == [True]
    assert run(TapeWatch(hold=10), '0' * 10) == [False]


def test_short_flicker_is_not_reported():
    watch = TapeWatch(hold=10)
    assert run(watch, '1' * 10 + '000' + '1' * 20 + '0' * 9 + '1') == [True]


def test_every_real_change_is_reported():
    watch = TapeWatch(hold=10)
    assert run(watch, '1' * 10 + '0' * 50 + '1' * 10 + '0' * 10) == [True, False, True, False]


def test_disagreeing_run_must_be_unbroken():
    watch = TapeWatch(hold=10)
    run(watch, '1' * 10)
    assert run(watch, ('0' * 9 + '1') * 5) == []                # never 10 in a row
