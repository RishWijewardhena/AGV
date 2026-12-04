"""Shared stop-and-wait controller for real or simulated Range readings."""

import math
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from sensor_msgs.msg import LaserScan

NAMES =('front_left', 'front_right', 'rear_left', 'rear_right')
SOURCES=NAMES+('lidar_front',)

# Which readings can stop each kind of motion. The lidar only checks ahead of the bumper;
# a spin swings both ends of the body round, so it needs all of them.
GROUPS = {
    'forward': ('front_left', 'front_right', 'lidar_front'),
    'reverse': ('rear_left', 'rear_right'),
    'spin': SOURCES,
}

# Gate settings; ObstacleStop declares each as a parameter with these defaults.
GATE_DEFAULTS = {
    'stop_distance': 0.40,       # m: any reading this close or closer stops the robot
    'clear_distance': 0.55,      # m: release only when every reading is at least this far
    'clear_time': 0.50,          # s: ...for this long
    'ultrasonic_timeout': 0.30,  # s: an older ultrasonic reading counts as missing
    'lidar_timeout': 0.50,       # s: an older scan counts as missing
}


def motion(command):
    """The GROUPS key for a Twist, or None when it asks for no motion."""
    if command.linear.x > 0:
        return 'forward'
    if command.linear.x < 0:
        return 'reverse'
    if command.angular.z != 0:
        return 'spin'
    return None

def front_gap(ranges,angle_min,angle_increment,range_min,range_max,lidar_x,bumper_x,half_width):
    """
    Disatnce from the bumper to the closest scan point in the corridor
    """

    gap=math.inf

    for i,r in enumerate(ranges):

        #skip inf/NAN and out of range returns
        if math.isinf(r) or math.isnan(r) or r<range_min or r>range_max:
            continue

        a=angle_min+i*angle_increment
        #convert the(r,a) into base_link x
        x=r*math.cos(a)+lidar_x
        y=r*math.sin(a)

        #keep the only points ahead of the bumper and inside |y| <=half_width
        if x > bumper_x and abs(y) <= half_width:
            gap = min(gap, x - bumper_x)

    return gap

class StopGate:
    """Decide, for each kind of motion, whether the readings permit it.

    Each GROUPS entry has its own stop/clear state, so a held direction does not hold the
    others. Missing or stale data from any sensor stops every motion: it means a fault.
    """

    def __init__(self, stop_distance=GATE_DEFAULTS['stop_distance'],
                 clear_distance=GATE_DEFAULTS['clear_distance'],
                 clear_time=GATE_DEFAULTS['clear_time'],
                 ultrasonic_timeout=GATE_DEFAULTS['ultrasonic_timeout'],
                 lidar_timeout=GATE_DEFAULTS['lidar_timeout']):
        if not 0 < stop_distance < clear_distance:
            raise ValueError('need 0 < stop_distance < clear_distance, '
                             f'got {stop_distance} and {clear_distance}')
        if clear_time < 0 or ultrasonic_timeout <= 0 or lidar_timeout <= 0:
            raise ValueError('clear_time must be >= 0 and the timeouts > 0')
        self.stop_distance = stop_distance
        self.clear_distance = clear_distance
        self.clear_time = clear_time
        self.max_age = {name: ultrasonic_timeout for name in NAMES}
        self.max_age['lidar_front'] = lidar_timeout
        self.readings ={}
        self.blocked = dict.fromkeys(GROUPS, True)
        self.clear_since = dict.fromkeys(GROUPS)

    def update(self, name, distance,stamp):
        self.readings[name] = (distance,stamp)

        if distance is None or distance <= self.stop_distance:
            for group, names in GROUPS.items():
                if name in names:
                    self.blocked[group] = True
                    self.clear_since[group] = None

    def missing(self, now):
        """Sources with no reading, a NaN reading (None) or a stale one."""
        return [name for name in SOURCES
                if name not in self.readings
                or self.readings[name][0] is None
                or not 0 <= now - self.readings[name][1] <= self.max_age[name]]

    def closest(self, group):
        """(name, distance) of the nearest reading that can stop this motion."""
        return min(((name, self.readings[name][0]) for name in GROUPS[group]
                    if name in self.readings and self.readings[name][0] is not None),
                   key=lambda item: item[1], default=(None, None))

    def refresh(self, now):
        """Update every group's state; return {group: held}."""
        faulty = bool(self.missing(now))

        for group, names in GROUPS.items():
            distances = [] if faulty else [self.readings[n][0] for n in names]

            if faulty or any(d <= self.stop_distance for d in distances):
                self.blocked[group] = True
                self.clear_since[group] = None
            elif self.blocked[group]:
                if all(d >= self.clear_distance for d in distances):
                    if self.clear_since[group] is None or now < self.clear_since[group]:
                        self.clear_since[group] = now

                    if now - self.clear_since[group] >= self.clear_time:
                        self.blocked[group] = False
                else:
                    self.clear_since[group] = None

        return dict(self.blocked)


class ObstacleStop(Node):
    ''' ROS2 node that subscribes to the ultrasonic sensor readings and publishes a stop command if an obstacle is detected. '''

    def __init__(self):
        super().__init__('obstacle_stop')

        for name, value in GATE_DEFAULTS.items():
            self.declare_parameter(name, value)
        self.gate = StopGate(**{name: self.get_parameter(name).value for name in GATE_DEFAULTS})
        self.get_logger().info(
            f'stop at {self.gate.stop_distance:.2f} m, clear at {self.gate.clear_distance:.2f} m '
            f'for {self.gate.clear_time:.2f} s')
        self.command = None
        self.command_time = None
        self.previous_missing = None
        self.previous_blocked = {}   # forward/reverse state last logged
        self.previous_command = None # (motion, held) last logged

        self.declare_parameter('lidar_x', Parameter.Type.DOUBLE)   # from agv_description geometry
        self.declare_parameter('bumper_x', Parameter.Type.DOUBLE)
        self.declare_parameter('half_width', 0.28)  # half the body width (0.23 m) plus a margin
        self.lidar_x, self.bumper_x, self.half_width = (
            self.get_parameter(name).value for name in ('lidar_x', 'bumper_x', 'half_width'))

        self.publisher =self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Twist , '/cmd_vel_raw',self.on_command,10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

        self.range_subscriptions =[]

        for name in NAMES:
            subscription = self.create_subscription(Range, f'/ultrasonic/{name}',lambda message, sensor=name: self.on_range(message ,sensor), qos_profile_sensor_data)
            
            self.range_subscriptions.append(subscription)

        self.create_timer(0.02,self.tick) # 50Hz


    def seconds(self):
        """ Return the current time in seconds. """
        return self.get_clock().now().nanoseconds * 1e-9

    def on_command(self, message):

        if (math.isfinite(message.linear.x) and math.isfinite(message.angular.z)):
            self.command = message
            self.command_time = self.seconds()

        else:
            self.command = None
            self.command_time = None

    def on_scan(self, message):
        gap= front_gap(message.ranges,message.angle_min,message.angle_increment,message.range_min,message.range_max,
                       self.lidar_x,self.bumper_x,self.half_width)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        self.gate.update('lidar_front', gap, stamp)


    def on_range(self, message, name):
            distance = float(message.range)

            limits_valid = (
                math.isfinite(message.min_range)
                and math.isfinite(message.max_range)
                and 0 <= message.min_range < message.max_range
            )

            if not limits_valid or math.isnan(distance):
                distance = None
            elif math.isfinite(distance):
                if not message.min_range <= distance <= message.max_range:
                    distance = None

            # +inf means no return; -inf means too close and causes a stop.
            stamp = (
                message.header.stamp.sec
                + message.header.stamp.nanosec * 1e-9
            )
            self.gate.update(name, distance, stamp)

    def tick(self):
        now = self.seconds()

        command_fresh = (
            self.command is not None
            and self.command_time is not None
            and 0 <= now - self.command_time <= 0.30
        )
        wanted = motion(self.command) if command_fresh else None
        # Refresh every direction each tick, so a direction that has been clear long
        # enough passes at once when the command switches to it.
        blocked = self.gate.refresh(now)

        output = Twist()

        if wanted is not None and not blocked[wanted]:
            output = self.command

        self.publisher.publish(output)
        self.log_changes(now, wanted, blocked)

    def log_changes(self, now, wanted, blocked):
        missing = self.gate.missing(now)
        if missing != self.previous_missing:
            if missing:
                self.get_logger().warning(f'no fresh data from {", ".join(missing)}: HOLD')
            else:
                self.get_logger().info('all sensors reporting')
            self.previous_missing = missing

        # Obstacle state per direction, logged whether or not a command is coming in. Spin is
        # held whenever either of these is, so it is not logged on its own. While data is
        # missing the warning above says why everything is held.
        if not missing:
            for group in ('forward', 'reverse'):
                if blocked[group] != self.previous_blocked.get(group):
                    if blocked[group]:
                        self.get_logger().info(f'HOLD {group}: {self.hold_reason(group)}')
                    else:
                        self.get_logger().info(f'CLEAR {group}')
                    self.previous_blocked[group] = blocked[group]

        # Whether a drive command is being passed on or held back.
        command = (wanted, wanted is not None and blocked[wanted])
        if wanted is not None and command != self.previous_command:
            self.get_logger().info(f'{wanted} command {"held" if command[1] else "passed"}')
        self.previous_command = command

    def hold_reason(self, group):
        name, distance = self.gate.closest(group)
        if distance <= self.gate.stop_distance:
            return f'{name} {distance:.2f} m'
        return (f'waiting for {self.gate.clear_distance:.2f} m clear for '
                f'{self.gate.clear_time:.2f} s (nearest {name} {distance:.2f} m)')

def main():
    # Ctrl-C raises KeyboardInterrupt without shutting ROS down first, so the final zero
    # command below can still be published.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ObstacleStop()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    finally:
        node.publisher.publish(Twist())
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

if __name__== "__main__":
    main()
