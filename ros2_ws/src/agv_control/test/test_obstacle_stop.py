"""StopGate: thresholds, freshness, bad settings and which sensors each motion checks."""

import math

import pytest
from geometry_msgs.msg import Twist

from agv_control.obstacle_stop import SOURCES, StopGate, motion


def feed(gate, distances, start, end, step=0.05, group='forward'):
    """Give every source a reading each step; return whether `group` is held at the end."""
    t = start
    while t <= end + 1e-9:
        for name in SOURCES:
            gate.update(name, distances.get(name, 1.0), t)
        held = gate.refresh(t)[group]
        t += step
    return held


def test_defaults_keep_the_simulation_values():
    gate = StopGate()
    assert (gate.stop_distance, gate.clear_distance, gate.clear_time) == (0.40, 0.55, 0.50)
    assert feed(gate, {'front_right': 0.52}, 0.0, 2.0)          # inside the 0.40-0.55 band


def test_configured_distances():
    gate = StopGate(stop_distance=0.30, clear_distance=0.40)
    assert feed(gate, {'front_right': 0.52}, 0.0, 0.4)          # still waiting for clear_time
    assert not feed(gate, {'front_right': 0.52}, 0.45, 1.0)     # 0.52 >= 0.40: released
    assert not feed(gate, {'front_right': 0.35}, 1.05, 1.5)     # 0.35 > 0.30: keeps moving
    assert feed(gate, {'front_right': 0.30}, 1.55, 1.6)         # 0.30: stops
    assert feed(gate, {'front_right': 0.35}, 1.65, 3.0)         # 0.35 < 0.40: stays stopped
    assert not feed(gate, {}, 3.05, 3.6)                        # all clear for 0.5 s


def test_no_echo_is_clear_and_missing_data_stops():
    gate = StopGate(stop_distance=0.30, clear_distance=0.40)
    assert not feed(gate, {'rear_left': math.inf}, 0.0, 0.6, group='reverse')
    assert feed(gate, {'rear_left': None}, 0.65, 0.7, group='reverse')   # NaN arrives as None
    assert feed(gate, {'rear_left': -math.inf}, 0.75, 1.5, group='reverse')


def test_stale_readings_stop():
    gate = StopGate(ultrasonic_timeout=0.3, lidar_timeout=0.5)
    assert not feed(gate, {}, 0.0, 0.6)
    assert not gate.refresh(0.85)['forward']                    # newest readings 0.25 s old
    assert gate.refresh(0.95)['forward']                        # ultrasonics 0.35 s old


@pytest.mark.parametrize('settings', [
    {'stop_distance': 0.40, 'clear_distance': 0.40},
    {'stop_distance': 0.50, 'clear_distance': 0.40},
    {'stop_distance': 0.0},
    {'clear_time': -0.1},
    {'ultrasonic_timeout': 0.0},
])
def test_bad_settings_are_refused(settings):
    with pytest.raises(ValueError):
        StopGate(**settings)


def twist(x, z):
    command = Twist()
    command.linear.x, command.angular.z = x, z
    return command


def test_motion_from_command():
    assert motion(twist(0.05, 0.3)) == 'forward'
    assert motion(twist(-0.05, 0.0)) == 'reverse'
    assert motion(twist(0.0, -0.6)) == 'spin'
    assert motion(twist(0.0, 0.0)) is None


def test_each_motion_checks_only_its_side():
    behind = {'rear_right': 0.20}
    ahead = {'lidar_front': 0.10}
    for group, held in (('forward', False), ('reverse', True), ('spin', True)):
        assert feed(StopGate(), behind, 0.0, 1.0, group=group) == held
    for group, held in (('forward', True), ('reverse', False), ('spin', True)):
        assert feed(StopGate(), ahead, 0.0, 1.0, group=group) == held


def test_switching_direction():
    gate = StopGate(stop_distance=0.30, clear_distance=0.40)
    assert feed(gate, {'front_left': 0.20}, 0.0, 1.0)                   # held going forward...
    assert not gate.refresh(1.01)['reverse']                            # ...reverse passes at once
    assert feed(gate, {}, 1.05, 1.4)                                    # front clear 0.35 s
    assert not feed(gate, {}, 1.45, 1.6)                                # forward after 0.5 s


def test_stale_sensor_on_the_other_side_still_stops():
    gate = StopGate(ultrasonic_timeout=0.3)
    assert not feed(gate, {}, 0.0, 0.6)
    for name in SOURCES:
        if name != 'rear_left':
            gate.update(name, 1.0, 0.9)
    assert gate.refresh(0.95)['forward']                                # rear_left 0.35 s old
    assert gate.missing(0.95) == ['rear_left']
