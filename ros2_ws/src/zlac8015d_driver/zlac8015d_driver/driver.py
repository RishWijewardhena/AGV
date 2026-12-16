"""ROS 2 driver node for the ZLAC8015D V4 hub-motor driver over Modbus RTU (RS485).

Node ``zlac8015d``, the only owner of the serial port. Each cycle is two requests:
one read of the driver's status, published as ``joint_states``, and one write of both
wheel speeds from ``cmd_vel``. Services: ``~/enable`` (std_srvs/SetBool) and
``~/clear_faults`` (std_srvs/Trigger). Status on ``/diagnostics``.

Safety:
- a ``cmd_vel`` older than ``command_timeout`` drives zero;
- the driver stops the motors by itself if this node stops talking (``comm_timeout_ms``);
- a driver fault disables the motors until ``~/clear_faults`` and ``~/enable`` are called;
- a lost link disables the motors if it still can and closes the port. There is no
  reconnection: fix the cause and restart the node.
"""

import math
import time

import diagnostic_updater
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger

from .kinematics import counts_to_rad, rpm_to_rad_s, wheel_rpm
from .modbus import Zlac8015d, fault_text

PARAMETERS = {
    'port': '/dev/zlac',                          # stable name from the udev rule (README)
    'baudrate': 115200,
    'node_id': 1,                                 # Modbus address of the driver
    'wheel_radius': Parameter.Type.DOUBLE,        # robot geometry: no defaults
    'wheel_separation': Parameter.Type.DOUBLE,
    'counts_per_rev': Parameter.Type.INTEGER,
    'left_direction': 0,      # motor speed sign that turns this wheel forward: +1 or -1
    'right_direction': 0,
    'max_rpm': 10,            # wheel speed limit (r/min)
    'command_timeout': 0.3,   # s without a fresh cmd_vel -> zero speed
    'rate': 50.0,             # cycles per second
    'accel_ms': 500,          # driver ramps: ms for each speed change, whatever its size
    'decel_ms': 500,
    'comm_timeout_ms': 500,   # driver watchdog: no request for this long stops the motors
    'left_joint': 'left_wheel_joint',
    'right_joint': 'right_wheel_joint',
}
LINK_ERRORS = 3               # failed cycles in a row that end the link


class Zlac8015dDriver(Node):

    def __init__(self, bus=None, **kwargs):
        super().__init__('zlac8015d', **kwargs)
        fixed = ParameterDescriptor(read_only=True)      # changes need a restart
        for name, value in PARAMETERS.items():
            self.declare_parameter(name, value, fixed)

        def p(name):
            return self.get_parameter(name).value
        self.radius, self.separation = p('wheel_radius'), p('wheel_separation')
        self.cpr, self.max_rpm, self.timeout = p('counts_per_rev'), p('max_rpm'), p('command_timeout')
        self.directions = (p('left_direction'), p('right_direction'))
        self.joints = [p('left_joint'), p('right_joint')]
        if any(d not in (-1, 1) for d in self.directions):
            raise ValueError('set left_direction and right_direction to +1 or -1 (README, bench check)')
        if min(self.radius, self.separation, self.cpr, self.timeout, p('rate')) <= 0:
            raise ValueError('wheel_radius, wheel_separation, counts_per_rev, command_timeout '
                             'and rate must be positive')
        if not 1 <= self.max_rpm <= 1000:
            raise ValueError('max_rpm must be 1 to 1000')
        if not 200 <= p('comm_timeout_ms') <= 1000:
            raise ValueError('comm_timeout_ms must be 200 to 1000 (manual recommendation)')

        self.bus = bus or Zlac8015d.open(p('port'), p('baudrate'), p('node_id'))
        try:
            self.bus.configure(p('comm_timeout_ms'), p('accel_ms'), p('decel_ms'))
            lines = self.bus.encoder_lines()
            if any(4 * n != self.cpr for n in lines):
                raise ValueError(f'the driver has {lines} encoder lines (left, right), so '
                                 f'{4 * lines[0]} counts per revolution, but counts_per_rev is {self.cpr}')
            self.last = self.bus.feedback()
        except Exception:
            self.bus.close()
            raise

        self.enabled = False
        self.command = None       # (linear, angular, monotonic time received)
        self.errors = 0           # failed cycles in a row
        self.failed_requests = 0
        self.link_error = ''
        self.cycles, self.slowest, self.since = 0, 0.0, time.monotonic()   # for diagnostics

        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_service(SetBool, '~/enable', self.on_enable)
        self.create_service(Trigger, '~/clear_faults', self.on_clear_faults)
        self.updater = diagnostic_updater.Updater(self, period=1.0)
        self.updater.setHardwareID(f"zlac8015d {p('port')} node {p('node_id')}")
        self.updater.add('Motor driver', self.diagnose)
        # Wall time, even if use_sim_time is set by mistake.
        self.create_timer(1 / p('rate'), self.cycle, clock=Clock(clock_type=ClockType.STEADY_TIME))

        if any(self.last.faults):
            self.get_logger().error(f'driver fault at start-up ({self.fault_summary()}): motors '
                                    'stay disabled. Fix the cause, then call ~/clear_faults and ~/enable.')
        else:
            self.set_enabled(True)
            self.get_logger().warn('motors ENABLED at zero speed, waiting for cmd_vel')

    def on_cmd(self, msg):
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.command = (msg.linear.x, msg.angular.z, time.monotonic())
        else:
            self.command = None
            self.get_logger().error('ignored a cmd_vel that is not finite', throttle_duration_sec=1.0)

    def cycle(self):
        if self.bus is None:
            return
        start = time.monotonic()
        try:
            self.last = self.bus.feedback()
            self.publish_joints()
            if self.enabled and any(self.last.faults):
                self.set_enabled(False)
                self.get_logger().error(f'driver fault, motors disabled: {self.fault_summary()}. '
                                        'Fix the cause, then call ~/clear_faults and ~/enable.')
            if self.enabled:
                self.bus.set_rpm(*self.target_rpm(start))
        except Exception as exc:
            self.failed_requests += 1
            self.errors += 1
            if self.errors >= LINK_ERRORS:
                self.lose_link(exc)
            return
        self.errors = 0
        self.cycles += 1
        self.slowest = max(self.slowest, time.monotonic() - start)

    def target_rpm(self, now):
        """Signed motor speeds (whole r/min, the register's unit) for the latest command."""
        if self.command is None or now - self.command[2] > self.timeout:
            return 0, 0
        wheels = wheel_rpm(*self.command[:2], self.radius, self.separation, self.max_rpm)
        return tuple(round(d * w) for d, w in zip(self.directions, wheels))

    def publish_joints(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joints
        msg.position = [counts_to_rad(d * c, self.cpr) for d, c in zip(self.directions, self.last.counts)]
        msg.velocity = [d * rpm_to_rad_s(r) for d, r in zip(self.directions, self.last.rpm)]
        self.joint_pub.publish(msg)

    def set_enabled(self, on):
        self.command = None       # never resume an old command
        if not on:
            self.enabled = False
            self.bus.disable()
            return
        self.bus.set_rpm(0, 0)
        self.bus.enable()
        self.enabled = True

    def on_enable(self, request, response):
        try:
            if self.bus is None:
                raise IOError(f'link lost ({self.link_error}); restart the node')
            if request.data and any(self.bus.feedback().faults):
                raise IOError(f'driver fault ({self.fault_summary()}); call ~/clear_faults first')
            self.set_enabled(request.data)
            response.success = True
            response.message = 'motors enabled' if request.data else 'motors disabled'
        except Exception as exc:
            response.message = str(exc)
        self.get_logger().info(f'~/enable {request.data}: {response.message}')
        return response

    def on_clear_faults(self, request, response):
        try:
            if self.bus is None:
                raise IOError(f'link lost ({self.link_error}); restart the node')
            self.bus.clear_alarm()
            self.last = self.bus.feedback()
            response.success = not any(self.last.faults)
            response.message = ('no faults; call ~/enable to drive' if response.success
                                else f'faults remain: {self.fault_summary()}')
        except Exception as exc:
            response.message = str(exc)
        self.get_logger().info(f'~/clear_faults: {response.message}')
        return response

    def fault_summary(self):
        left, right = self.last.faults
        return f'left {fault_text(left)}, right {fault_text(right)}'

    def lose_link(self, error):
        self.link_error = str(error)
        self.get_logger().error(f'link to the driver lost: {error}. The driver watchdog stops the '
                                'motors; fix the cause and restart the node.')
        self.release()

    def release(self):
        """Disable the motors and close the port, each tried even if the other fails."""
        bus, self.bus = self.bus, None
        self.enabled = False
        self.command = None
        if bus is None:
            return
        for action in (bus.disable, bus.close):
            try:
                action()
            except Exception as exc:
                self.get_logger().error(f'{action.__name__} not confirmed: {exc}')

    def diagnose(self, stat):
        now = time.monotonic()
        rate = self.cycles / (now - self.since)
        slowest = self.slowest
        self.cycles, self.slowest, self.since = 0, 0.0, now
        if self.bus is None:
            stat.summary(DiagnosticStatus.ERROR, f'link lost: {self.link_error}')
        elif any(self.last.faults):
            stat.summary(DiagnosticStatus.ERROR, f'fault: {self.fault_summary()}')
        elif not self.enabled:
            stat.summary(DiagnosticStatus.WARN, 'motors disabled')
        else:
            stat.summary(DiagnosticStatus.OK, 'motors enabled')
        stat.add('cycle rate (Hz)', f'{rate:.1f}')
        stat.add('slowest cycle (ms)', f'{slowest * 1000:.1f}')
        stat.add('failed requests', str(self.failed_requests))
        for i, side in enumerate(('left', 'right')):
            stat.add(f'{side} fault', fault_text(self.last.faults[i]))
            stat.add(f'{side} current (A)', f'{self.last.current[i]:.1f}')
            stat.add(f'{side} motor temperature (degC)', str(self.last.motor_temp[i]))
        stat.add('driver temperature (degC)', f'{self.last.driver_temp:.1f}')
        return stat

    def destroy_node(self):
        self.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Zlac8015dDriver()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()      # disables the motors on Ctrl-C too
        rclpy.try_shutdown()
