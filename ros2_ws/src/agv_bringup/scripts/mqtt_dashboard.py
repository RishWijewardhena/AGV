#!/usr/bin/env python3
"""A small test dashboard for the AGV's MQTT messages (no ROS; testing only).

    python3 mqtt_dashboard.py --host localhost --user agv1      # asks for the password

Subscribes to everything (``#``), like ``mosquitto_sub -t '#' -v``. Each AGV that publishes
``<company>/<location>/agv_<id>/...`` gets a panel with its online state, battery and latest
self-test results; the raw messages scroll at the bottom. Needs python3-paho-mqtt and a desktop.
"""

import argparse
import getpass
import json
import queue
import tkinter as tk
from datetime import datetime
from tkinter import ttk

import paho.mqtt.client as mqtt

PARTS = ('battery', 'mts_160', 'ultrasonic_sensors', 'lidar', 'imu', 'motor_driver', 'encoders')
GREEN, RED, GREY = '#1a7f37', '#cf222e', '#6e7781'
RAW_LINES = 100


class Dashboard:

    def __init__(self, root, client, address):
        self.root, self.client = root, client
        self.messages = queue.Queue()        # filled by paho's thread, read by Tk's
        self.agvs = {}                       # prefix -> (online, battery labels, results table)
        root.title('AGV MQTT test dashboard')
        top = ttk.Frame(root, padding=6)
        top.pack(fill='x')
        ttk.Label(top, text=f'Broker {address}').pack(side='left')
        self.broker = tk.Label(top, text='connecting...', fg=GREY)
        self.broker.pack(side='left', padx=10)
        self.panels = ttk.Frame(root, padding=6)
        self.panels.pack(fill='both', expand=True)
        ttk.Label(root, text='Raw messages').pack(anchor='w', padx=6)
        self.raw = tk.Text(root, height=10, width=110, state='disabled')
        self.raw.pack(fill='both', expand=True, padx=6, pady=(0, 6))

        client.on_connect = lambda c, u, f, rc: self.messages.put(('connect', rc))
        client.on_disconnect = lambda c, u, rc: self.messages.put(('disconnect', rc))
        client.on_message = lambda c, u, m: self.messages.put(
            ('message', (m.topic, m.payload.decode(errors='replace'))))
        root.after(100, self.poll)

    def poll(self):
        while not self.messages.empty():
            kind, value = self.messages.get()
            if kind == 'connect':
                if value == 0:
                    self.client.subscribe('#')
                    self.broker.config(text='connected', fg=GREEN)
                else:
                    self.broker.config(text=mqtt.connack_string(value), fg=RED)
            elif kind == 'disconnect':
                self.broker.config(text='disconnected, retrying', fg=RED)
            else:
                self.show(*value)
        self.root.after(100, self.poll)

    def show(self, topic, payload):
        self.raw.config(state='normal')
        self.raw.insert('end', f'{topic} {payload or "(null)"}\n')
        self.raw.delete('1.0', f'end-{RAW_LINES + 1}l')
        self.raw.see('end')
        self.raw.config(state='disabled')

        prefix, _, rest = topic.rpartition('/agv_')
        agv, _, key = rest.partition('/')
        if not prefix or not agv:
            return
        online, battery, table = self.panel(f'{prefix}/agv_{agv}')
        if key == 'online':
            up = payload == 'true'
            online.config(text='ONLINE' if up else 'OFFLINE', fg=GREEN if up else RED)
        elif key == 'battery':
            try:
                b = json.loads(payload)
                time = datetime.fromisoformat(b['time']).astimezone().strftime('%H:%M:%S')
                battery.config(text=f"Battery {b['voltage']} V, {b['percentage']:.0f} %, "
                                    f"{b['current']} A, {b['status']}, {b['health']} ({time})",
                               fg=GREEN if b['health'] == 'good' else RED)
            except (ValueError, KeyError, TypeError):
                battery.config(text=f'Battery ? {payload}', fg=GREY)
        elif key.startswith('initial_test/'):
            part = key.split('/', 1)[1]
            if not table.exists(part):
                table.insert('', 'end', iid=part, values=(part, '-', '', ''))
            if not payload:
                table.item(part, values=(part, '-', '', ''), tags=())
                return
            try:
                result = json.loads(payload)
                time = datetime.fromisoformat(result['time']).astimezone().strftime('%H:%M:%S')
                passed = result['result'] == 'pass'
                table.item(part, values=(part, 'PASS' if passed else 'FAIL',
                                         result['detail'], time),
                           tags=('pass' if passed else 'fail',))
            except (ValueError, KeyError, TypeError):
                table.item(part, values=(part, '?', payload, ''), tags=())

    def panel(self, name):
        if name not in self.agvs:
            frame = ttk.LabelFrame(self.panels, text=name, padding=6)
            frame.pack(fill='x', pady=4)
            online = tk.Label(frame, text='?', fg=GREY, font=('TkDefaultFont', 11, 'bold'))
            online.pack(anchor='w')
            battery = tk.Label(frame, text='Battery ?', fg=GREY)
            battery.pack(anchor='w')
            table = ttk.Treeview(frame, columns=('part', 'result', 'detail', 'time'),
                                 show='headings', height=len(PARTS))
            for column, width in (('part', 150), ('result', 60), ('detail', 420),
                                  ('time', 80)):
                table.heading(column, text=column.capitalize())
                table.column(column, width=width, anchor='w')
            table.tag_configure('pass', foreground=GREEN)
            table.tag_configure('fail', foreground=RED)
            for part in PARTS:
                table.insert('', 'end', iid=part, values=(part, '-', '', ''))
            table.pack(fill='x')
            self.agvs[name] = (online, battery, table)
        return self.agvs[name]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--host', default='localhost')
    parser.add_argument('--port', type=int, default=1883)
    parser.add_argument('--user', help='broker username; leave out for no login')
    parser.add_argument('--password', help='asked for if --user is given without it')
    args = parser.parse_args()

    client = mqtt.Client()
    if args.user:
        client.username_pw_set(args.user, args.password or getpass.getpass('MQTT password: '))
    root = tk.Tk()
    Dashboard(root, client, f'{args.host}:{args.port}')
    client.reconnect_delay_set(min_delay=1, max_delay=10)
    client.connect_async(args.host, args.port, keepalive=10)
    client.loop_start()
    try:
        root.mainloop()
    finally:
        client.loop_stop()
        client.disconnect()


if __name__ == '__main__':
    main()
