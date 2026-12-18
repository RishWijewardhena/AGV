#!/usr/bin/env python3
"""Check the I/O board relays: the linear actuator H-bridge and the buzzer (no ROS).

    python3 check_relays.py            # needs a desktop (VNC), not a plain SSH session

K1 (GPIO24) drives actuator wire M+ and K2 (GPIO23) drives M-: K1 alone moves the actuators in
direction A, K2 alone in direction B, both off stops them. K3 (GPIO25) switches the 12 V buzzer.
The actuators move only while a direction button is held, and stop after MAX_RUN seconds anyway.
Reversing switches both relays off and waits REVERSE_GAP before the other one comes on.
Closing the window or Ctrl-C switches every relay off. Board: PCB/README.md (its GPIO table
still lists the earlier pins 23/22/24).
"""

import signal
import time
import tkinter as tk

from gpiozero import OutputDevice

M_PLUS, M_MINUS, BUZZER = 24, 23, 25  # BCM GPIO numbers of K1, K2, K3 (as wired)
REVERSE_GAP = 0.1                      # s with both actuator relays off before a direction starts
MAX_RUN = 15.0                         # s; a held button stops after this
BEEP = 0.5                             # s
POLL_MS = 200                          # lamp refresh; also lets Python see Ctrl-C
ON, OFF = '#2e7d32', '#9e9e9e'


class RelayPanel:
    def __init__(self, root):
        self.root = root
        self.relays = {name: OutputDevice(pin, initial_value=False)
                       for name, pin in (('K1  M+', M_PLUS), ('K2  M-', M_MINUS),
                                         ('K3  buzzer', BUZZER))}
        self.k1, self.k2, self.k3 = self.relays.values()
        self.directions = {'A': self.k1, 'B': self.k2}
        self.stopped_at = 0.0
        self.start_job = self.timeout_job = self.beep_job = None

        root.title('AGV relay check')
        actuator = tk.LabelFrame(root, text='Linear actuators (hold to move)', padx=8, pady=8)
        actuator.pack(fill='x', padx=8, pady=8)
        for column, direction in enumerate(self.directions):
            button = tk.Button(actuator, text=f'Direction {direction}', width=14, height=3)
            button.grid(row=0, column=column, padx=4)
            button.bind('<ButtonPress-1>', lambda _, d=direction: self.move(d))
            button.bind('<ButtonRelease-1>', lambda _: self.stop())
        tk.Button(actuator, text='STOP', width=14, height=3, bg='#c62828', fg='white',
                  command=self.stop).grid(row=0, column=2, padx=4)

        buzzer = tk.LabelFrame(root, text='Buzzer', padx=8, pady=8)
        buzzer.pack(fill='x', padx=8)
        tk.Button(buzzer, text='On / off', width=14, command=self.toggle_buzzer).pack(side='left')
        tk.Button(buzzer, text=f'Beep {BEEP} s', width=14,
                  command=self.beep).pack(side='left', padx=8)

        lamps = tk.Frame(root, padx=8, pady=8)
        lamps.pack(fill='x')
        self.lamps = {name: tk.Label(lamps, text=name, width=12, fg='white')
                      for name in self.relays}
        for lamp in self.lamps.values():
            lamp.pack(side='left', padx=4)
        self.status = tk.Label(root, anchor='w', padx=8, pady=4)
        self.status.pack(fill='x')
        self.poll()

    def cancel(self, job):
        if job is not None:
            self.root.after_cancel(job)

    def move(self, direction):
        """Start one direction once both relays have been off for REVERSE_GAP."""
        self.stop()
        wait = max(0.0, REVERSE_GAP - (time.monotonic() - self.stopped_at))
        self.start_job = self.root.after(round(wait * 1000), self.directions[direction].on)
        self.timeout_job = self.root.after(round((wait + MAX_RUN) * 1000), self.stop)

    def stop(self):
        self.cancel(self.start_job)
        self.cancel(self.timeout_job)
        self.start_job = self.timeout_job = None
        if self.k1.value or self.k2.value:
            self.stopped_at = time.monotonic()
        self.k1.off()
        self.k2.off()

    def toggle_buzzer(self):
        self.cancel(self.beep_job)
        self.beep_job = None
        self.k3.toggle()

    def beep(self):
        self.cancel(self.beep_job)
        self.k3.on()
        self.beep_job = self.root.after(round(BEEP * 1000), self.k3.off)

    def poll(self):
        for name, relay in self.relays.items():
            self.lamps[name].config(bg=ON if relay.value else OFF)
        moving = [d for d, relay in self.directions.items() if relay.value]
        self.status.config(text=f'moving: direction {moving[0]}' if moving
                           else 'actuators stopped')
        self.root.after(POLL_MS, self.poll)

    def close(self):
        self.stop()
        for relay in self.relays.values():
            relay.off()
            relay.close()


def main():
    root = tk.Tk()
    panel = RelayPanel(root)
    root.protocol('WM_DELETE_WINDOW', root.quit)
    signal.signal(signal.SIGINT, lambda *_: root.quit())
    try:
        root.mainloop()
    finally:
        panel.close()
        root.destroy()


if __name__ == '__main__':
    main()
