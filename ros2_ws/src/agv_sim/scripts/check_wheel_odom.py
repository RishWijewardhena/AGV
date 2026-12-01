"""Print how far /wheel/odom drifts from Gazebo's true pose.

Run while gazebo.launch.py is running:
    python3 src/agv_sim/scripts/check_wheel_odom.py --ros-args -p use_sim_time:=true
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Check(Node):

    def __init__(self):
        super().__init__('check_wheel_odom')
        self.truth = None        # latest true (x, y, th)
        self.origin = None       # true pose when wheel odometry was at zero
        self.odom = None         # latest wheel odometry (x, y, th)
        self.path = 0.0          # true distance driven (m)
        self.worst = 0.0
        self.create_subscription(TFMessage, '/gazebo/ground_truth', self.on_truth, 10)
        self.create_subscription(Odometry, '/wheel/odom', self.on_odom, 10)
        self.create_timer(2.0, self.report)

    def on_truth(self, msg):
        for t in msg.transforms:
            if t.child_frame_id == 'agv':
                p = (t.transform.translation.x, t.transform.translation.y,
                     yaw(t.transform.rotation))
                if self.truth is not None:
                    self.path += math.hypot(p[0] - self.truth[0], p[1] - self.truth[1])
                self.truth = p

    def on_odom(self, msg):
        if self.truth is None:
            return
        if self.origin is None:
            self.origin = self.truth   # wheel odometry starts at (0, 0, 0) here
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     yaw(msg.pose.pose.orientation))

    def report(self):
        if self.odom is None:
            self.get_logger().info('waiting for /gazebo/ground_truth and /wheel/odom')
            return
        # express the wheel pose in the world, starting from the true start pose
        ox, oy, oth = self.origin
        x, y, th = self.odom
        wx = ox + x * math.cos(oth) - y * math.sin(oth)
        wy = oy + x * math.sin(oth) + y * math.cos(oth)
        tx, ty, tth = self.truth
        err = math.hypot(wx - tx, wy - ty)
        self.worst = max(self.worst, err)
        pct = 100 * err / self.path if self.path > 0.5 else 0.0
        self.get_logger().info(
            f'driven {self.path:6.2f} m | error {err * 100:5.1f} cm ({pct:4.2f} %) | '
            f'heading {math.degrees(wrap(th + oth - tth)):+5.1f} deg | worst {self.worst * 100:5.1f} cm')


def main():
    rclpy.init()
    rclpy.spin(Check())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
