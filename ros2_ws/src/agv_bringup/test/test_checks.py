"""The self-test's pass rules, with no ROS and no hardware."""

import math

import pytest

from agv_bringup.checks import (GRAVITY, check_battery, check_imu, check_lidar,
                                check_motor_driver, check_mts160, check_turn, check_ultrasonic,
                                wheel_yaw)

RADIUS, SEPARATION = 0.0655, 0.3744
CLEAR = {c: (10.0, 1.2) for c in ('front_left', 'front_right', 'rear_left', 'rear_right')}


def test_battery():
    good = (10.0, 28.207, 0.9, 25.3, True)
    assert check_battery(good, 10.5, 21.0) == (True, '28.21 V, 90 %, 25.3 C')
    assert check_battery((10.0, 28.2, 0.9, math.nan, True), 10.5, 21.0) == (True, '28.20 V, 90 %')
    assert check_battery((10.0, 21.0, 0.05, 25.0, True), 10.5, 21.0)[0]       # at the limit
    passed, detail = check_battery((10.0, 20.6, 0.02, 25.0, True), 10.5, 21.0)
    assert not passed and detail == '20.60 V, 2 %, 25.0 C: below 21.0 V, charge the battery'
    passed, detail = check_battery((10.0, 28.2, 0.9, 25.0, False), 10.5, 21.0)
    assert not passed and 'BMS alarm' in detail
    passed, detail = check_battery(good, 15.0, 21.0)
    assert not passed and detail == '/battery silent for 5 s'
    passed, detail = check_battery(None, 15.0, 21.0)
    assert not passed and detail.startswith('no data on /battery')


def test_mts160():
    assert check_mts160([1] * 200, 2.0)[0]
    assert check_mts160([], 2.0) == (False, 'no data on /mts160/track: CAN link or sensor silent')
    assert not check_mts160([1] * 90, 2.0)[0]                  # 45 Hz
    passed, detail = check_mts160([1] * 150 + [0] * 50, 2.0)
    assert not passed and '25%' in detail
    assert check_mts160([0] * 200, 2.0, require_tape=False)[0]


def test_ultrasonic():
    assert check_ultrasonic(CLEAR, 10.1) == (True, 'nearest 1.20 m')
    far = {c: (10.0, math.inf) for c in CLEAR}
    assert check_ultrasonic(far, 10.1) == (True, 'nearest nothing within 5 m')
    for reading, fault in (((10.0, math.nan), 'no I2C reply'),
                           ((10.0, -math.inf), 'closer than 2 cm'),
                           ((9.0, 1.0), 'silent')):
        passed, detail = check_ultrasonic({**CLEAR, 'rear_left': reading}, 10.1)
        assert not passed and detail.startswith('rear_left') and fault in detail
    passed, detail = check_ultrasonic({c: CLEAR[c] for c in list(CLEAR)[:3]}, 10.1)
    assert not passed and detail == 'rear_right no data'


def test_lidar():
    assert check_lidar([1.0] * 300 + [math.inf] * 60, 0.15, 12.0, 0.2)[0]
    assert not check_lidar(None, 0, 0, 0)[0]
    assert not check_lidar([1.0] * 360, 0.15, 12.0, 2.0)[0]   # stale
    assert not check_lidar([math.inf] * 300 + [1.0] * 60, 0.15, 12.0, 0.2)[0]


def still(n=100, gyro=(0.001, -0.002, 0.003), accel=(0.1, -0.1, GRAVITY)):
    return [gyro] * n, [accel] * n


def test_imu():
    passed, detail, offset = check_imu(*still(), 2.0)
    assert passed and offset == pytest.approx(0.003)
    assert not check_imu([], [], 2.0)[0]
    assert not check_imu(*still(n=40), 2.0)[0]                           # 20 Hz
    assert 'downwards' in check_imu(*still(accel=(0, 0, -GRAVITY)), 2.0)[1]
    assert not check_imu(*still(accel=(0, 0, 0.8 * GRAVITY)), 2.0)[0]
    assert 'offset' in check_imu(*still(gyro=(0, 0, math.radians(4))), 2.0)[1]


def test_motor_driver():
    assert check_motor_driver(0, 'motors enabled', 0.5) == (True, 'motors enabled')
    assert check_motor_driver(2, 'fault: left over load', 0.5) == (False, 'fault: left over load')
    assert not check_motor_driver(1, 'motors disabled', 0.5)[0]
    assert not check_motor_driver(0, 'motors enabled', 5.0)[0]
    assert 'enable_motors' in check_motor_driver(None, '', 0.0)[1]


def test_wheel_yaw_of_a_5_deg_turn():
    # Turning 5 deg on the spot moves each wheel 0.0873 * 0.1872 = 16.3 mm: 14.3 deg of wheel.
    wheel = math.radians(5) * SEPARATION / 2 / RADIUS
    assert math.degrees(wheel) == pytest.approx(14.29, abs=0.01)
    assert wheel_yaw(-wheel, wheel, RADIUS, SEPARATION) == pytest.approx(math.radians(5))


def leg(direction, gyro_share=1.0, left=None, right=None):
    wheel = math.radians(5) * SEPARATION / 2 / RADIUS
    left = -direction * wheel if left is None else left
    right = direction * wheel if right is None else right
    yaw = wheel_yaw(left, right, RADIUS, SEPARATION)
    return check_turn(direction, left, right, yaw, yaw * gyro_share)


def test_turn():
    assert leg(1) == (True, 'wheels +5.0 deg, gyro +5.0 deg')
    assert leg(-1)[0]
    assert leg(1, gyro_share=1.15)[0]
    assert 'differ' in leg(1, gyro_share=0.7)[1]
    assert leg(1, gyro_share=-1.0)[0] is False                  # gyro sign wrong
    assert 'left wheel did not turn' in leg(1, left=0.0)[1]
    assert 'right wheel turned the wrong way' in leg(1, right=-0.25)[1]
    yaw = wheel_yaw(-0.25, 0.25, RADIUS, SEPARATION)
    detail = check_turn(1, -0.25, 0.25, yaw, None)[1]
    assert detail.endswith('gyro not compared (IMU check failed)')
