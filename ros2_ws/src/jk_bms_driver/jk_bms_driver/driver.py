"""ROS 2 node for the JK smart BMS over Bluetooth Low Energy.

Node ``jk_bms``, the only owner of the BMS's Bluetooth link: the BMS takes one connection, so
stop the bench monitor and close the JK phone app first. ``jk_bms.BmsWorker`` reads the BMS once
a second in a background thread and reconnects by itself; this node publishes each reading as
``sensor_msgs/BatteryState`` on ``battery`` and the BMS status on ``/diagnostics``.

Only fresh readings are published, stamped when they arrive, so a consumer can tell their age.
``/diagnostics`` turns to ERROR after ``stale_after`` s without a reading. Shutting the node
down disconnects from the BMS.
"""

import math
import queue
import time

import diagnostic_updater
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from .jk_bms import BmsWorker, DISCONNECT_WAIT_S

PARAMETERS = {
    'address': '',                      # the BMS's Bluetooth address: required unless demo
    'demo': False,                      # made-up readings instead of a BMS
    'stale_after': 5.0,                 # s without a reading -> ERROR on /diagnostics
    'connect_timeout': 30.0,            # s per Bluetooth link attempt; it retries at once
}
IDLE_A = 0.05                           # |current| below this: neither charging nor discharging


def battery_state(d, serial=''):
    """One reading from jk_bms.decode_cells as a BatteryState (header left empty)."""
    msg = BatteryState()
    msg.voltage = float(d['voltage'])
    msg.current = float(d['current'])           # JK and ROS: negative when discharging
    probes = [t for name, t in d['temps'] if not name.startswith('MOSFET')]   # on the cells
    msg.temperature = float(max(probes)) if probes else math.nan
    msg.charge = float(d['remaining_ah'])
    msg.capacity = math.nan                     # the BMS reports no measured full capacity
    msg.design_capacity = float(d['capacity_ah'])
    msg.percentage = d['soc'] / 100
    if d['current'] > IDLE_A:
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
    elif d['current'] < -IDLE_A:
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
    elif d['soc'] >= 100:
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_FULL
    else:
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING
    msg.power_supply_health = (BatteryState.POWER_SUPPLY_HEALTH_GOOD if d['problem_code'] == 0
                               else BatteryState.POWER_SUPPLY_HEALTH_UNSPEC_FAILURE)
    msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
    msg.present = True
    msg.cell_voltage = [float(v) for v in d['cells']]
    msg.serial_number = serial
    return msg


class JkBmsDriver(Node):

    def __init__(self, worker=None, **kwargs):
        super().__init__('jk_bms', **kwargs)
        fixed = ParameterDescriptor(read_only=True)      # changes need a restart
        for name, value in PARAMETERS.items():
            self.declare_parameter(name, value, fixed)

        def p(name):
            return self.get_parameter(name).value
        self.address, demo, self.stale_after = p('address'), p('demo'), p('stale_after')
        if not (self.address or demo):
            raise ValueError('set address to the BMS Bluetooth address '
                             '(scripts/bms_monitor.py --scan lists it), or demo:=true')
        if min(self.stale_after, p('connect_timeout')) <= 0:
            raise ValueError('stale_after and connect_timeout must be positive')

        self.status = ('starting', 'starting')   # (state, text) from the worker
        self.info = {}                           # model, firmware, serial
        self.last, self.last_time = None, None   # latest reading, monotonic time it arrived
        self.readings = 0

        self.pub = self.create_publisher(BatteryState, 'battery', 10)
        self.updater = diagnostic_updater.Updater(self, period=1.0)
        self.updater.setHardwareID(f"jk_bms {self.address or 'demo'}")
        self.updater.add('Battery (JK BMS)', self.diagnose)
        self.create_timer(0.1, self.poll)
        self.worker = worker or BmsWorker(queue.Queue(), self.address or None, demo,
                                          p('connect_timeout'))
        self.worker.start()

    def poll(self):
        """Publish what the Bluetooth thread has read since the last call."""
        while True:
            try:
                kind, data = self.worker.q.get_nowait()
            except queue.Empty:
                return
            if kind == 'reading':
                msg = battery_state(data, self.info.get('serial', ''))
                msg.header.stamp = self.get_clock().now().to_msg()
                self.pub.publish(msg)
                self.last, self.last_time = data, time.monotonic()
                self.readings += 1
            elif kind == 'info':
                self.info = data
                self.get_logger().info(f"BMS {data['model']} '{data['name']}', firmware "
                                       f"{data['sw_version']}, serial {data['serial']}")
            else:
                self.on_status(*data)

    def on_status(self, state, text):
        self.status = (state, text)
        if state == 'live':
            self.get_logger().info(text)
        elif state == 'offline':
            self.get_logger().warning(text, throttle_duration_sec=30.0)
        else:
            self.get_logger().debug(text)

    def diagnose(self, stat):
        d = self.last
        age = None if self.last_time is None else time.monotonic() - self.last_time
        if age is None or age > self.stale_after:
            since = 'no reading yet' if age is None else f'no reading for {age:.0f} s'
            stat.summary(DiagnosticStatus.ERROR, f'{since}: {self.status[1]}')
        elif d['problem_code']:
            stat.summary(DiagnosticStatus.ERROR, f"BMS alarm 0x{d['problem_code']:04X}")
        elif not (d['chg_mosfet'] and d['dsg_mosfet']):
            off = [name for name, key in (('charge', 'chg_mosfet'), ('discharge', 'dsg_mosfet'))
                   if not d[key]]
            stat.summary(DiagnosticStatus.WARN, f"{' and '.join(off)} MOSFET off")
        else:
            stat.summary(DiagnosticStatus.OK, f"{d['voltage']:.2f} V, {d['soc']} %")
        stat.add('connection', self.status[1])
        stat.add('readings', str(self.readings))
        for key in ('model', 'sw_version', 'serial'):
            if key in self.info:
                stat.add(key, self.info[key])
        if d is None:
            return stat
        stat.add('last reading age (s)', f'{age:.1f}')
        stat.add('voltage (V)', f"{d['voltage']:.3f}")
        stat.add('current (A)', f"{d['current']:.3f}")
        stat.add('state of charge (%)', str(d['soc']))
        stat.add('remaining (Ah)', f"{d['remaining_ah']:.2f} of {d['capacity_ah']}")
        if d['cells']:
            stat.add('cells (V)', f"{min(d['cells']):.3f} to {max(d['cells']):.3f}, "
                                  f"spread {d['delta_v'] * 1000:.0f} mV")
        for name, t in d['temps']:
            stat.add(f'{name} (degC)', f'{t:.1f}')
        stat.add('charge / discharge MOSFET',
                 f"{'on' if d['chg_mosfet'] else 'off'} / {'on' if d['dsg_mosfet'] else 'off'}")
        stat.add('balancer', f"{'on' if d['balancer'] else 'off'}, {d['balance_current']:.3f} A")
        stat.add('alarm code', f"0x{d['problem_code']:04X}")
        stat.add('cycles / health (%)', f"{d['cycles']} / {d['soh']}")
        return stat

    def destroy_node(self):
        self.worker.stop()
        self.worker.join(DISCONNECT_WAIT_S)      # disconnect, or BlueZ may keep the BMS linked
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = JkBmsDriver()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()      # disconnects from the BMS on Ctrl-C too
        rclpy.try_shutdown()
