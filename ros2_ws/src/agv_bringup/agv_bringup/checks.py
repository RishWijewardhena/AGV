"""Pass rules for the start-up self-test (no ROS, so they can be checked offline).

Each function takes what the self_test node recorded and returns ``(passed, detail)``: the
measured values when the check passes, or why it failed.
"""

import math

GRAVITY = 9.80665              # m/s^2
MTS160_MIN_RATE = 50.0         # Hz received; the driver publishes /mts160/track at 100 Hz
ULTRASONIC_MAX_AGE = 0.30      # s, the same limit obstacle_stop uses
LIDAR_MAX_AGE = 1.0            # s; the A1M8 scans at about 5.5 Hz
LIDAR_MIN_VALID = 0.3          # share of a scan's beams that must return a range
IMU_MIN_RATE = 25.0            # Hz received; the driver publishes /imu at 50 Hz
GRAVITY_TOLERANCE = 0.10       # share of 1 g
GYRO_MAX_OFFSET = math.radians(3.0)    # rad/s, the BMI160 datasheet's zero-rate offset
TURN_TOLERANCE = 0.20          # share by which gyro and wheels may differ (scale uncalibrated)
BATTERY_MAX_AGE = 3.0          # s; jk_bms publishes /battery once a second


def check_battery(latest, now, min_voltage):
    """``latest``: (receive time, voltage, percentage 0-1, temperature, healthy) of the newest
    /battery message, or ``None``. Below ``min_voltage`` the robot must not move."""
    if latest is None:
        return False, 'no data on /battery: BMS not connected (jk_bms /diagnostics says why)'
    stamp, voltage, percentage, temperature, healthy = latest
    if now - stamp > BATTERY_MAX_AGE:
        return False, f'/battery silent for {now - stamp:.0f} s'
    detail = f'{voltage:.2f} V, {percentage * 100:.0f} %'
    if not math.isnan(temperature):
        detail += f', {temperature:.1f} C'
    if not healthy:
        return False, detail + ': BMS alarm (the code is on jk_bms /diagnostics)'
    if voltage < min_voltage:
        return False, detail + f': below {min_voltage:.1f} V, charge the battery'
    return True, detail


def check_mts160(strengths, window, require_tape=True):
    """``strengths``: the strength of every /mts160/track message seen in ``window`` s."""
    if not strengths:
        return False, 'no data on /mts160/track: CAN link or sensor silent'
    rate = len(strengths) / window
    if rate < MTS160_MIN_RATE:
        return False, f'{rate:.0f} Hz on /mts160/track, expected about 100'
    if require_tape and min(strengths) == 0:
        share = strengths.count(0) / len(strengths)
        return False, f'no tape under the sensor in {share:.0%} of readings'
    return True, f'{rate:.0f} Hz, strength {min(strengths)} to {max(strengths)}'


def check_ultrasonic(latest, now):
    """``latest``: corner -> (receive time, range) of the newest reading from each sensor."""
    faults = []
    for corner in ('front_left', 'front_right', 'rear_left', 'rear_right'):
        if corner not in latest:
            faults.append(f'{corner} no data')
            continue
        stamp, distance = latest[corner]
        if now - stamp > ULTRASONIC_MAX_AGE:
            faults.append(f'{corner} silent for {now - stamp:.1f} s')
        elif math.isnan(distance):
            faults.append(f'{corner} no I2C reply')
        elif distance == -math.inf:
            faults.append(f'{corner} blocked (closer than 2 cm)')
    if faults:
        return False, ', '.join(faults)
    return True, 'nearest ' + nearest_text(latest)


def nearest_text(latest):
    distance = min(d for _, d in latest.values())
    return 'nothing within 5 m' if distance == math.inf else f'{distance:.2f} m'


def check_lidar(ranges, range_min, range_max, age):
    """The newest /scan (``None`` if none) and its age in seconds."""
    if ranges is None:
        return False, 'no data on /scan'
    if age > LIDAR_MAX_AGE:
        return False, f'/scan silent for {age:.1f} s'
    if not ranges:
        return False, 'empty scan'
    valid = sum(range_min <= r <= range_max for r in ranges) / len(ranges)
    if valid < LIDAR_MIN_VALID:
        return False, f'only {valid:.0%} of {len(ranges)} beams return a range'
    return True, f'{valid:.0%} of {len(ranges)} beams return a range'


def check_imu(gyro, accel, window):
    """``gyro``, ``accel``: (x, y, z) per /imu message seen in ``window`` s, robot still.

    Returns ``(passed, detail, z_offset)``; the gyro's z offset (rad/s) is removed in the turn.
    """
    if not gyro:
        return False, 'no data on /imu', 0.0
    rate = len(gyro) / window
    offset = [sum(axis) / len(axis) for axis in zip(*gyro)]
    mean_accel = [sum(axis) / len(axis) for axis in zip(*accel)]
    g = math.sqrt(sum(a * a for a in mean_accel)) / GRAVITY
    if rate < IMU_MIN_RATE:
        return False, f'{rate:.0f} Hz on /imu, expected about 50', offset[2]
    if abs(g - 1) > GRAVITY_TOLERANCE:
        return False, f'gravity reads {g:.2f} g', offset[2]
    if mean_accel[2] < 0:
        return False, 'gravity reads downwards: flip upside_down in bmi160.yaml', offset[2]
    worst = max(abs(o) for o in offset)
    if worst > GYRO_MAX_OFFSET:
        return False, f'gyro offset {math.degrees(worst):.1f} deg/s (robot moving?)', offset[2]
    return True, (f'{rate:.0f} Hz, gravity {g:.2f} g, '
                  f'gyro offset {math.degrees(worst):.2f} deg/s'), offset[2]


def check_motor_driver(level, message, age):
    """The newest ``zlac8015d: Motor driver`` diagnostic (level ``None`` if none)."""
    if level is None:
        return False, 'no /diagnostics from zlac8015d (started with enable_motors:=true?)'
    if age > 3.0:
        return False, f'zlac8015d diagnostics silent for {age:.0f} s'
    if level != 0:                           # DiagnosticStatus.OK
        return False, message
    return True, message


def wheel_yaw(left, right, wheel_radius, wheel_separation):
    """Heading change (rad, + = left) from the wheel angle changes (rad, + = forward)."""
    return (right - left) * wheel_radius / wheel_separation


def check_turn(direction, left, right, wheel, gyro):
    """One leg of the turn: ``direction`` +1 left or -1 right, wheel angle changes (rad),
    and the heading change from the wheels and from the gyro (rad). ``gyro`` is None when the
    IMU check failed, so only the wheels are checked.
    """
    faults = []
    for side, turned, expected in (('left', left, -direction), ('right', right, direction)):
        if abs(turned) < math.radians(5):
            faults.append(f'{side} wheel did not turn (encoder {math.degrees(turned):+.1f} deg)')
        elif turned * expected < 0:
            faults.append(f'{side} wheel turned the wrong way')
    if faults:
        return False, ', '.join(faults)
    detail = f'wheels {math.degrees(wheel):+.1f} deg'
    if gyro is None:
        return True, detail + ', gyro not compared (IMU check failed)'
    detail += f', gyro {math.degrees(gyro):+.1f} deg'
    if abs(gyro / wheel - 1) > TURN_TOLERANCE:
        return False, detail + ': they differ by more than 20 %'
    return True, detail
