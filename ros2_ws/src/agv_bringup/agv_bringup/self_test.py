"""Start-up self-test of the AGV's sensors and drive.

Node ``self_test``. It only listens to the drivers' topics (each device keeps one owner):

- ``battery``: a fresh ``/battery`` from ``jk_bms`` at ``min_battery_voltage`` or more, no BMS
  alarm. It waits up to ``battery_wait`` s for the first one (Bluetooth connects slowly);
- ``mts160``: ``/mts160/track`` at about 100 Hz, with tape under the sensor;
- ``ultrasonic``: a fresh reading from all four ``/ultrasonic/<corner>``, none NaN or -inf;
- ``lidar``: a fresh ``/scan`` with enough beams returning a range;
- ``imu``: ``/imu`` at about 50 Hz, gravity 1 g upwards, gyro offsets within the datasheet;
- ``motor_driver``: ``zlac8015d``'s ``/diagnostics`` OK (enabled, no fault);
- ``turn`` (``move_wheels``): turns ``turn_deg`` left and back through ``/cmd_vel_raw``, so
  ``obstacle_stop`` still guards it, and never after a failed battery check. Both wheels
  must turn the right way, and the gyro must agree with the wheels within 20 %.

The robot must stand still during the first ``window`` seconds, and the follower must not be
driving. It runs once ``start_delay`` s after start-up (``run_at_start``) and on every goal of
the ``/self_test/run`` action. Each report is latched on ``/self_test/report``; a failed one
sounds the buzzer for ``buzzer_time`` s.
"""

import math
import threading
import time
from collections import deque

import rclpy
from agv_interfaces.action import SelfTest
from agv_interfaces.msg import Check, SelfTestReport
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from naviq_msgs.msg import TrackDetection
from rclpy.action import ActionServer, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan, Range

from agv_bringup.checks import (check_battery, check_imu, check_lidar, check_motor_driver,
                                check_mts160, check_turn, check_ultrasonic, wheel_yaw)

PARAMETERS = {
    'run_at_start': True,
    'start_delay': 5.0,          # s for the drivers to come up
    'move_wheels': True,         # the start-up run includes the turn
    'window': 2.0,               # s of data for each check, robot still
    'require_tape': True,        # the robot starts on the tape
    'min_battery_voltage': 21.0,  # V (3.0 V per cell of the 7S pack): below it, fail
    'battery_wait': 90.0,        # s for the first /battery: one 30 s link attempt and a retry
    'turn_deg': 5.0,             # each leg of the turn
    'turn_rate': 0.3,            # rad/s
    'turn_timeout': 3.0,         # s per leg
    'clearance': 0.40,           # m: no turn with an ultrasonic reading closer than this
    'buzzer_pin': 25,            # BCM GPIO of relay K3 (check_relays.py); -1 = no buzzer
    'buzzer_time': 2.0,          # s
    'left_joint': 'left_wheel_joint',
    'right_joint': 'right_wheel_joint',
    'wheel_radius': Parameter.Type.DOUBLE,       # robot geometry: no defaults
    'wheel_separation': Parameter.Type.DOUBLE,
}
CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')
MOTOR_STATUS = 'zlac8015d: Motor driver'


class SelfTestNode(Node):

    def __init__(self, **kwargs):
        super().__init__('self_test', **kwargs)
        for name, value in PARAMETERS.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in PARAMETERS}

        self.lock = threading.Lock()         # the data below, written by the subscriptions
        self.mts160 = deque(maxlen=2000)     # (time, strength)
        self.imu = deque(maxlen=2000)        # (time, gyro, accel)
        self.ranges = {}                     # corner -> (time, range)
        self.scan = None                     # (time, ranges, range_min, range_max)
        self.motor = None                    # (time, level, message)
        self.battery = None                  # (time, voltage, percentage, temperature, healthy)
        self.joints = None                   # (left, right) wheel angles, rad
        self.gyro_yaw = None                 # integrated during a turn leg, else None
        self.gyro_offset = 0.0
        self.last_imu = None
        self.busy = threading.Lock()         # one run at a time

        group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.report_pub = self.create_publisher(SelfTestReport, '/self_test/report', latched)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        sensor = qos_profile_sensor_data
        self.create_subscription(TrackDetection, '/mts160/track', self.on_track, sensor,
                                 callback_group=group)
        self.create_subscription(Imu, '/imu', self.on_imu, sensor, callback_group=group)
        self.create_subscription(LaserScan, '/scan', self.on_scan, sensor, callback_group=group)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics, 10,
                                 callback_group=group)
        self.create_subscription(BatteryState, '/battery', self.on_battery, 10,
                                 callback_group=group)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10,
                                 callback_group=group)
        for corner in CORNERS:
            self.create_subscription(Range, f'/ultrasonic/{corner}',
                                     lambda m, c=corner: self.on_range(c, m), sensor,
                                     callback_group=group)
        ActionServer(self, SelfTest, '/self_test/run', self.execute,
                     goal_callback=self.on_goal, callback_group=group)
        self.buzzer = self.make_buzzer()
        if self.p['run_at_start']:
            self.start_timer = self.create_timer(self.p['start_delay'], self.on_start,
                                                 callback_group=group)

    def make_buzzer(self):
        if self.p['buzzer_pin'] < 0:
            return None
        try:
            from gpiozero import OutputDevice     # here, so the node runs on a PC
            return OutputDevice(self.p['buzzer_pin'], initial_value=False)
        except Exception as error:               # no gpiozero, or not a Pi
            self.get_logger().warn(f'no buzzer: {error}')
            return None

    # Recording -----------------------------------------------------------------------------

    def on_track(self, message):
        with self.lock:
            self.mts160.append((time.monotonic(), message.strength))

    def on_imu(self, message):
        gyro = (message.angular_velocity.x, message.angular_velocity.y,
                message.angular_velocity.z)
        accel = (message.linear_acceleration.x, message.linear_acceleration.y,
                 message.linear_acceleration.z)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        with self.lock:
            self.imu.append((time.monotonic(), gyro, accel))
            if self.gyro_yaw is not None and self.last_imu is not None:
                dt = stamp - self.last_imu
                if 0 < dt < 0.1:                 # skip gaps and clock jumps
                    self.gyro_yaw += (gyro[2] - self.gyro_offset) * dt
            self.last_imu = stamp

    def on_range(self, corner, message):
        with self.lock:
            self.ranges[corner] = (time.monotonic(), message.range)

    def on_scan(self, message):
        with self.lock:
            self.scan = (time.monotonic(), list(message.ranges), message.range_min,
                         message.range_max)

    def on_diagnostics(self, message):
        for status in message.status:
            if status.name == MOTOR_STATUS:
                with self.lock:
                    self.motor = (time.monotonic(), status.level[0], status.message)

    def on_battery(self, message):
        healthy = message.power_supply_health == BatteryState.POWER_SUPPLY_HEALTH_GOOD
        with self.lock:
            self.battery = (time.monotonic(), message.voltage, message.percentage,
                            message.temperature, healthy)

    def on_joints(self, message):
        try:
            left = message.position[message.name.index(self.p['left_joint'])]
            right = message.position[message.name.index(self.p['right_joint'])]
        except (ValueError, IndexError):
            return
        with self.lock:
            self.joints = (left, right)

    # Running -------------------------------------------------------------------------------

    def on_start(self):
        self.start_timer.cancel()
        if self.busy.acquire(blocking=False):
            try:
                self.run(self.p['move_wheels'], lambda check: None)
            finally:
                self.busy.release()

    def on_goal(self, goal):
        return GoalResponse.REJECT if self.busy.locked() else GoalResponse.ACCEPT

    def execute(self, goal_handle):
        result = SelfTest.Result()
        if not self.busy.acquire(blocking=False):
            goal_handle.abort()
            return result
        try:
            def feedback(check):
                goal_handle.publish_feedback(SelfTest.Feedback(check=check))
            result.report = self.run(goal_handle.request.move_wheels, feedback)
        finally:
            self.busy.release()
        goal_handle.succeed()
        return result

    def run(self, move_wheels, feedback):
        self.get_logger().info('self-test: keep the robot still')
        checks = []
        deadline = time.monotonic() + self.p['battery_wait']
        while self.battery is None and time.monotonic() < deadline:   # BLE connects slowly
            time.sleep(0.2)

        def add(part, passed, detail):
            check = Check(part=part, passed=passed, detail=detail)
            checks.append(check)
            feedback(check)
            if passed:
                self.get_logger().info(f'{part}: PASS - {detail}')
            else:
                self.get_logger().error(f'{part}: FAIL - {detail}')
            return passed

        start = time.monotonic()
        time.sleep(self.p['window'])
        now = time.monotonic()
        window = now - start
        with self.lock:
            strengths = [s for t, s in self.mts160 if t >= start]
            imu = [(g, a) for t, g, a in self.imu if t >= start]
            ranges = dict(self.ranges)
            scan, motor, battery = self.scan, self.motor, self.battery

        battery_ok = add('battery', *check_battery(battery, now,
                                                   self.p['min_battery_voltage']))
        add('mts160', *check_mts160(strengths, window, self.p['require_tape']))
        ultrasonic_ok = add('ultrasonic', *check_ultrasonic(ranges, now))
        if scan is None:
            lidar_ok = add('lidar', *check_lidar(None, 0.0, 0.0, 0.0))
        else:
            lidar_ok = add('lidar', *check_lidar(scan[1], scan[2], scan[3], now - scan[0]))
        imu_ok, detail, offset = check_imu([g for g, _ in imu], [a for _, a in imu], window)
        add('imu', imu_ok, detail)
        if motor is None:
            motor_ok = add('motor_driver', *check_motor_driver(None, '', 0.0))
        else:
            motor_ok = add('motor_driver', *check_motor_driver(motor[1], motor[2],
                                                               now - motor[0]))

        if move_wheels:
            nearest = min((d for _, d in ranges.values()), default=0.0)
            if not battery_ok:
                add('turn', False, 'skipped: the battery check failed')
            elif not motor_ok:
                add('turn', False, 'skipped: the motor driver is not ready')
            elif not (ultrasonic_ok and lidar_ok):
                add('turn', False, 'skipped: obstacle_stop holds while a sensor is faulty')
            elif nearest < self.p['clearance']:
                add('turn', False, f'skipped: something {nearest:.2f} m away, needs '
                                   f'{self.p["clearance"]:.2f} m clear')
            else:
                add('turn', *self.turn(offset if imu_ok else None))

        report = SelfTestReport(stamp=self.get_clock().now().to_msg(),
                                passed=all(c.passed for c in checks), checks=checks)
        self.report_pub.publish(report)
        if report.passed:
            self.get_logger().info('self-test PASSED')
        else:
            self.get_logger().error('self-test FAILED')
            self.sound_buzzer()
        return report

    def turn(self, gyro_offset):
        """Turn left by turn_deg and back; ``gyro_offset`` None = compare without the gyro."""
        legs = []
        for direction in (1, -1):
            passed, detail = self.turn_leg(direction, gyro_offset)
            legs.append((passed, ('out: ' if direction > 0 else 'back: ') + detail))
        return all(p for p, _ in legs), '; '.join(d for _, d in legs)

    def turn_leg(self, direction, gyro_offset):
        with self.lock:
            if self.joints is None:
                return False, 'no joint_states from zlac8015d'
            start = self.joints
            self.gyro_offset = gyro_offset or 0.0
            self.gyro_yaw = 0.0 if gyro_offset is not None else None
        target = math.radians(self.p['turn_deg'])
        command = Twist()
        command.angular.z = direction * self.p['turn_rate']
        deadline = time.monotonic() + self.p['turn_timeout']
        reached = False
        while time.monotonic() < deadline:
            with self.lock:
                left, right = (now - then for now, then in zip(self.joints, start))
            if abs(self.wheel_yaw(left, right)) >= target:
                reached = True
                break
            self.cmd_pub.publish(command)
            time.sleep(0.05)
        self.cmd_pub.publish(Twist())
        time.sleep(0.5)                      # let it stop; the gyro sees the whole turn
        with self.lock:
            left, right = (now - then for now, then in zip(self.joints, start))
            gyro, self.gyro_yaw = self.gyro_yaw, None
        wheel = self.wheel_yaw(left, right)
        passed, detail = check_turn(direction, left, right, wheel, gyro)
        if not reached:
            return False, (f'did not reach {self.p["turn_deg"]:.0f} deg in '
                           f'{self.p["turn_timeout"]:.0f} s (obstacle_stop holding?): {detail}')
        return passed, detail

    def wheel_yaw(self, left, right):
        return wheel_yaw(left, right, self.p['wheel_radius'], self.p['wheel_separation'])

    def sound_buzzer(self):
        if self.buzzer is not None:
            self.buzzer.on()
            time.sleep(self.p['buzzer_time'])
            self.buzzer.off()

    def destroy_node(self):
        if self.buzzer is not None:
            self.buzzer.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SelfTestNode()
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
