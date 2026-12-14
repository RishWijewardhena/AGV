"""Bridge between the AGV's ROS topics and the dashboard's MQTT broker.

Node ``mqtt_bridge``, the only program on the robot that talks to the broker. Topics start with
``<company>/<location>/agv_<agv_id>/``:

- ``online``: ``true`` while connected, ``false`` when the bridge stops or the link drops (the
  broker sends the last will). Retained.
- ``initial_test/<part>``: one JSON message per self-test check from ``/self_test/report``,
  ``{"result": "pass"|"fail", "detail": ..., "time": ...}``, retained with QoS 1 so a
  dashboard that connects later still sees the last result. A part missing from the newest
  report (the turn when ``move_wheels`` was false) has its old retained message cleared.

The site settings (company, location, AGV id, broker) come from a per-robot YAML file passed
as ``robot.launch.py site:=<file>``; the broker's username and password come from the env file
named in ``credentials`` (``MQTT_USERNAME=...`` and ``MQTT_PASSWORD=...`` lines), kept out of
git. Uses paho-mqtt 1.6 (Ubuntu 24.04's python3-paho-mqtt).
"""

import json
import os
import threading
from datetime import datetime, timezone

import paho.mqtt.client as mqtt
import rclpy
from agv_interfaces.msg import SelfTestReport
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

PARAMETERS = {
    'company': '',
    'location': '',
    'agv_id': 0,
    'host': '',
    'port': 1883,              # 8883 with tls
    'tls': False,
    'ca_file': '',             # the broker's CA certificate; empty = the system's CAs
    'credentials': '',         # env file with MQTT_USERNAME and MQTT_PASSWORD; empty = none
}
# Self-test part -> MQTT topic name under initial_test/ (the dashboard's names).
PART_TOPICS = {
    'mts160': 'mts_160',
    'ultrasonic': 'ultrasonic_sensors',
    'lidar': 'lidar',
    'imu': 'imu',
    'motor_driver': 'motor_driver',
    'turn': 'encoders',
}
QOS = 1


def read_credentials(path):
    """(username, password) from KEY=VALUE lines; blank lines and # comments are skipped."""
    values = {}
    with open(os.path.expanduser(path)) as file:
        for line in file:
            line = line.strip()
            if line and not line.startswith('#'):
                key, _, value = line.partition('=')
                values[key.strip()] = value.strip().strip('"\'')
    if 'MQTT_USERNAME' not in values:
        raise ValueError(f'{path} has no MQTT_USERNAME line')
    return values['MQTT_USERNAME'], values.get('MQTT_PASSWORD')


def report_messages(report):
    """(topic suffix, payload) for each part: JSON for parts in the report, '' to clear."""
    time = datetime.fromtimestamp(report.stamp.sec + report.stamp.nanosec * 1e-9,
                                  timezone.utc).isoformat(timespec='seconds')
    checks = {check.part: check for check in report.checks}
    messages = []
    for part, topic in PART_TOPICS.items():
        check = checks.get(part)
        payload = '' if check is None else json.dumps(
            {'result': 'pass' if check.passed else 'fail', 'detail': check.detail,
             'time': time})
        messages.append((f'initial_test/{topic}', payload))
    return messages


class MqttBridge(Node):

    def __init__(self, client=None, **kwargs):
        super().__init__('mqtt_bridge', **kwargs)
        fixed = ParameterDescriptor(read_only=True)      # changes need a restart
        for name, value in PARAMETERS.items():
            self.declare_parameter(name, value, fixed)
        p = {name: self.get_parameter(name).value for name in PARAMETERS}
        missing = [name for name in ('company', 'location', 'host') if not p[name]]
        if missing or p['agv_id'] <= 0:
            raise ValueError(f'set company, location, agv_id (> 0) and host in the site file '
                             f'(missing: {", ".join(missing) or "agv_id"})')
        self.prefix = f"{p['company']}/{p['location']}/agv_{p['agv_id']}/"
        self.lock = threading.Lock()
        self.report = None                   # the newest report, sent again on reconnect

        if client is None:
            client = mqtt.Client(client_id=f"{p['company']}-{p['location']}-agv_{p['agv_id']}")
        self.client = client
        if p['credentials']:
            client.username_pw_set(*read_credentials(p['credentials']))
        if p['tls']:
            client.tls_set(ca_certs=os.path.expanduser(p['ca_file']) or None)
        client.will_set(self.prefix + 'online', 'false', qos=QOS, retain=True)
        client.on_connect = self.on_connect
        client.on_disconnect = self.on_disconnect
        client.on_connect_fail = self.on_connect_fail
        client.reconnect_delay_set(min_delay=1, max_delay=30)
        self.address = f"{p['host']}:{p['port']}"
        client.connect_async(p['host'], p['port'], keepalive=10)
        client.loop_start()                  # its own thread; reconnects by itself
        self.get_logger().info(f'broker {self.address}, topics {self.prefix}#')

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(SelfTestReport, '/self_test/report', self.on_report, latched)

    def on_connect(self, client, userdata, flags, rc):
        if rc != 0:
            self.get_logger().error(f'broker refused the connection: {mqtt.connack_string(rc)}')
            return
        self.get_logger().info('connected to the broker')
        self.publish('online', 'true')
        with self.lock:
            report = self.report
        if report is not None:
            self.send_report(report)

    def on_connect_fail(self, client, userdata):
        self.get_logger().warn(f'cannot reach the broker at {self.address}; retrying',
                               throttle_duration_sec=30.0)

    def on_disconnect(self, client, userdata, rc):
        if rc != 0:
            self.get_logger().warn(f'lost the broker ({mqtt.error_string(rc)}); reconnecting')

    def on_report(self, report):
        with self.lock:
            self.report = report
        if self.client.is_connected():
            self.send_report(report)

    def send_report(self, report):
        for topic, payload in report_messages(report):
            self.publish(topic, payload)

    def publish(self, topic, payload):
        return self.client.publish(self.prefix + topic, payload, qos=QOS, retain=True)

    def destroy_node(self):
        if self.client.is_connected():
            self.publish('online', 'false').wait_for_publish(timeout=2.0)
        self.client.disconnect()
        self.client.loop_stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MqttBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
