"""StopGate thresholds: defaults, configured distances, freshness and bad settings."""

import math

import pytest

from agv_control.obstacle_stop import SOURCES, StopGate


def feed(gate, distances, start, end, step=0.05):
    """Give every source a reading each step; return whether the gate is blocked at the end."""
    t = start
    while t <= end + 1e-9:
        for name in SOURCES:
            gate.update(name, distances.get(name, 1.0), t)
        blocked = gate.is_blocked(t)
        t += step
    return blocked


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
    assert not feed(gate, {'rear_left': math.inf}, 0.0, 0.6)
    assert feed(gate, {'rear_left': None}, 0.65, 0.7)           # NaN arrives as None
    assert feed(gate, {'rear_left': -math.inf}, 0.75, 1.5)


def test_stale_readings_stop():
    gate = StopGate(ultrasonic_timeout=0.3, lidar_timeout=0.5)
    assert not feed(gate, {}, 0.0, 0.6)
    assert not gate.is_blocked(0.85)                            # newest readings 0.25 s old
    assert gate.is_blocked(0.95)                                # ultrasonics 0.35 s old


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
