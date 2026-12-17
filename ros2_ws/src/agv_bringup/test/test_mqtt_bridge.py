"""The MQTT bridge's messages and settings, with a fake MQTT client: no broker."""

import json
import math

import pytest

pytest.importorskip('paho.mqtt.client')  # python3-paho-mqtt

import rclpy  # noqa: E402
from agv_interfaces.msg import Check, SelfTestReport  # noqa: E402
from builtin_interfaces.msg import Time  # noqa: E402
from sensor_msgs.msg import BatteryState  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

from agv_bringup.mqtt_bridge import (MqttBridge, battery_message, read_credentials,  # noqa: E402
                                     report_messages)

SITE = {'company': 'acme', 'location': 'plant1', 'agv_id': 2, 'host': 'broker.local'}


def report(*checks):
    return SelfTestReport(stamp=Time(sec=1797240000), passed=all(c[1] for c in checks),
                          checks=[Check(part=p, passed=ok, detail=d) for p, ok, d in checks])


def test_report_messages():
    messages = dict(report_messages(report(('mts160', True, '98 Hz'),
                                           ('turn', False, 'left wheel did not turn'))))
    assert json.loads(messages['initial_test/mts_160']) == {
        'result': 'pass', 'detail': '98 Hz', 'time': '2026-12-14T09:20:00+00:00'}
    assert json.loads(messages['initial_test/encoders'])['result'] == 'fail'
    assert messages['initial_test/lidar'] == ''          # not in this report: cleared
    assert messages['initial_test/battery'] == ''
    assert len(messages) == 7


def battery(voltage=28.207, temperature=25.3, health=BatteryState.POWER_SUPPLY_HEALTH_GOOD):
    msg = BatteryState(voltage=voltage, current=-0.388, charge=13.43, percentage=0.9,
                       temperature=temperature, power_supply_health=health,
                       power_supply_status=BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
    msg.header.stamp = Time(sec=1797240000)
    return msg


def test_battery_message():
    assert json.loads(battery_message(battery())) == {
        'voltage': 28.21, 'current': -0.39, 'percentage': 90, 'remaining_ah': 13.43,
        'temperature': 25.3, 'status': 'discharging', 'health': 'good',
        'time': '2026-12-14T09:20:00+00:00'}
    alarm = json.loads(battery_message(battery(
        temperature=math.nan, health=BatteryState.POWER_SUPPLY_HEALTH_UNSPEC_FAILURE)))
    assert alarm['temperature'] is None and alarm['health'] == 'alarm'


def test_read_credentials(tmp_path):
    path = tmp_path / 'mqtt.env'
    path.write_text('# broker login\nMQTT_USERNAME=agv2\n\nMQTT_PASSWORD="s3 cret"\n')
    assert read_credentials(str(path)) == ('agv2', 's3 cret')
    path.write_text('MQTT_PASSWORD=x\n')
    with pytest.raises(ValueError):
        read_credentials(str(path))


class FakeInfo:
    def wait_for_publish(self, timeout=None):
        pass


class FakeClient:
    def __init__(self):
        self.published = []      # (topic, payload, qos, retain)
        self.connected = False
        self.will = None

    def username_pw_set(self, username, password):
        self.login = (username, password)

    def tls_set(self, ca_certs=None):
        self.ca = ca_certs

    def will_set(self, topic, payload, qos, retain):
        self.will = (topic, payload, qos, retain)

    def reconnect_delay_set(self, min_delay, max_delay):
        pass

    def connect_async(self, host, port, keepalive):
        self.address = (host, port)

    def loop_start(self):
        pass

    def loop_stop(self):
        pass

    def is_connected(self):
        return self.connected

    def publish(self, topic, payload, qos, retain):
        self.published.append((topic, payload, qos, retain))
        return FakeInfo()

    def disconnect(self):
        self.connected = False


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def make(client, **settings):
    return MqttBridge(client=client, parameter_overrides=[
        Parameter(k, value=v) for k, v in {**SITE, **settings}.items()])


def test_will_and_online():
    client = FakeClient()
    node = make(client)
    assert client.will == ('acme/plant1/agv_2/online', 'false', 1, True)
    assert client.address == ('broker.local', 1883)
    client.connected = True
    node.on_connect(client, None, {}, 0)
    assert client.published == [('acme/plant1/agv_2/online', 'true', 1, True)]
    client.published.clear()
    node.destroy_node()
    assert client.published == [('acme/plant1/agv_2/online', 'false', 1, True)]


def test_report_waits_for_the_broker_then_is_sent():
    client = FakeClient()
    node = make(client)
    node.on_report(report(('lidar', True, 'ok')))
    assert client.published == []               # not connected yet
    client.connected = True
    node.on_connect(client, None, {}, 0)
    topics = {t: (p, q, r) for t, p, q, r in client.published}
    assert json.loads(topics['acme/plant1/agv_2/initial_test/lidar'][0])['result'] == 'pass'
    assert all(q == 1 and r for _, q, r in topics.values())
    node.destroy_node()


def test_refused_connection_publishes_nothing():
    client = FakeClient()
    node = make(client)
    node.on_connect(client, None, {}, 5)          # not authorised
    assert client.published == []
    node.destroy_node()


@pytest.mark.parametrize('settings', [{'company': ''}, {'host': ''}, {'agv_id': 0}])
def test_missing_site_settings_are_refused(settings):
    with pytest.raises(ValueError):
        make(FakeClient(), **settings)


def test_battery_goes_out_once_per_period_and_only_when_new():
    client = FakeClient()
    node = make(client)
    node.on_battery(battery())
    node.send_battery()
    assert client.published == []               # not connected: dropped, a newer one follows
    client.connected = True
    node.on_battery(battery(voltage=28.1))
    node.on_battery(battery(voltage=28.0))
    node.send_battery()
    node.send_battery()                         # nothing new since
    ((topic, payload, qos, retain),) = client.published
    assert topic == 'acme/plant1/agv_2/battery' and qos == 1 and retain
    assert json.loads(payload)['voltage'] == 28.0
    node.destroy_node()
