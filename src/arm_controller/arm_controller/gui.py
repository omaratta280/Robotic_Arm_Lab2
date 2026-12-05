"""Tkinter control GUI: 4 joint sliders -> /arm_controller/joint_trajectory.

Features: commanded angle read-outs (deg and rad), measured angle from /joint_states
(Gazebo feedback), Home button, predefined test positions, selectable move duration,
optional "send while dragging", and a connection read-out (number of subscribers on
the trajectory topic: 1 = Gazebo controller only, 2 = Gazebo + serial bridge).
Needs:  sudo apt install python3-tk
"""
import math
import sys
import time

try:
    import tkinter as tk
    from tkinter import ttk
except ImportError:  # pragma: no cover
    sys.exit('arm_gui needs Tk:  sudo apt install python3-tk')

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from arm_controller.common import (JOINT_LIMITS, JOINT_NAMES, PRESETS, TOPIC,
                                   make_trajectory)


class GuiNode(Node):
    def __init__(self):
        super().__init__('arm_gui')
        self.pub = self.create_publisher(JointTrajectory, TOPIC, 10)
        self.measured = {}   # joint name -> rad, from /joint_states (Gazebo)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)

    def _on_joint_states(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.measured[name] = pos

    def send(self, positions_rad, duration_s):
        self.pub.publish(make_trajectory(positions_rad, duration_s))


class ArmGui:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        root.title('Arm control  ->  ' + TOPIC)
        root.protocol('WM_DELETE_WINDOW', self.close)

        self.vars = {}       # joint -> DoubleVar (degrees)
        self.labels = {}     # joint -> Label
        self.meas_labels = {}  # joint -> Label (measured angle from /joint_states)
        self.conn = tk.StringVar(value='')
        self._last_live = 0.0
        self.live = tk.BooleanVar(value=False)
        self.duration = tk.DoubleVar(value=2.0)
        self.status = tk.StringVar(value='Ready. Move sliders, then release (or press Send).')

        frame = ttk.Frame(root, padding=10)
        frame.grid(sticky='nsew')

        for row, name in enumerate(JOINT_NAMES):
            lo, hi = JOINT_LIMITS[name]
            var = tk.DoubleVar(value=0.0)
            self.vars[name] = var
            ttk.Label(frame, text=name, width=8).grid(row=row, column=0, sticky='w')
            scale = tk.Scale(
                frame, from_=round(math.degrees(lo), 1), to=round(math.degrees(hi), 1),
                orient=tk.HORIZONTAL, resolution=1, length=380, showvalue=False,
                variable=var, command=lambda _v, n=name: self._on_slide(n))
            scale.grid(row=row, column=1, padx=6)
            scale.bind('<ButtonRelease-1>', lambda _e: self.send_current())
            scale.bind('<KeyRelease>', lambda _e: self.send_current())
            lbl = ttk.Label(frame, text='', width=22)
            lbl.grid(row=row, column=2, sticky='w')
            self.labels[name] = lbl
            meas = ttk.Label(frame, text='sim: --', width=14, foreground='#2a6')
            meas.grid(row=row, column=3, sticky='w')
            self.meas_labels[name] = meas
            self._update_label(name)

        opts = ttk.Frame(frame)
        opts.grid(row=4, column=0, columnspan=4, pady=(10, 4), sticky='w')
        ttk.Label(opts, text='Move time (s):').pack(side=tk.LEFT)
        ttk.Spinbox(opts, from_=0.2, to=10.0, increment=0.2, width=5,
                    textvariable=self.duration).pack(side=tk.LEFT, padx=(4, 14))
        ttk.Checkbutton(opts, text='Send while dragging', variable=self.live).pack(side=tk.LEFT)
        ttk.Button(opts, text='Send', command=self.send_current).pack(side=tk.LEFT, padx=14)
        ttk.Button(opts, text='HOME', command=lambda: self.go_to('Home')).pack(side=tk.LEFT)

        presets = ttk.LabelFrame(frame, text='Test positions', padding=6)
        presets.grid(row=5, column=0, columnspan=4, sticky='ew', pady=6)
        for i, name in enumerate(PRESETS):
            ttk.Button(presets, text=name,
                       command=lambda n=name: self.go_to(n)).grid(
                row=i // 4, column=i % 4, padx=3, pady=3, sticky='ew')

        ttk.Label(frame, textvariable=self.status, foreground='#555').grid(
            row=6, column=0, columnspan=4, sticky='w')
        ttk.Label(frame, textvariable=self.conn, foreground='#555').grid(
            row=7, column=0, columnspan=4, sticky='w')

        self._spin()
        self._refresh()

    # ---- helpers -------------------------------------------------------
    def _update_label(self, name):
        if name not in self.labels:
            return
        deg = self.vars[name].get()
        self.labels[name].config(text=f'{deg:6.1f} deg  ({math.radians(deg):6.3f} rad)')

    def _on_slide(self, name):
        self._update_label(name)
        # "send while dragging" is throttled to 10 messages/s
        if self.live.get() and time.monotonic() - self._last_live >= 0.1:
            self._last_live = time.monotonic()
            self.send_current()

    def current_positions_rad(self):
        return [math.radians(self.vars[n].get()) for n in JOINT_NAMES]

    def send_current(self):
        dur = self._duration()
        self.node.send(self.current_positions_rad(), dur)
        self.status.set('Sent: ' + ', '.join(
            f'{n}={self.vars[n].get():.0f} deg' for n in JOINT_NAMES) + f'  in {dur:.1f}s')

    def go_to(self, preset):
        for name, rad in zip(JOINT_NAMES, PRESETS[preset]):
            self.vars[name].set(round(math.degrees(rad), 1))
            self._update_label(name)
        self.send_current()
        self.status.set(f'Preset "{preset}" sent.')

    def _duration(self):
        try:
            return max(0.2, float(self.duration.get()))
        except (tk.TclError, ValueError):
            return 2.0

    def _spin(self):
        if rclpy.ok():
            for _ in range(20):                      # drain pending callbacks
                rclpy.spin_once(self.node, timeout_sec=0.0)
            self.root.after(20, self._spin)

    def _refresh(self):
        """5 Hz: measured joint angles and number of subscribers on the topic."""
        for name in JOINT_NAMES:
            if name in self.node.measured:
                self.meas_labels[name].config(
                    text=f'sim: {math.degrees(self.node.measured[name]):6.1f} deg')
        subs = self.node.pub.get_subscription_count()
        hint = {0: 'nothing is listening - start the simulation',
                1: 'one listener (simulation OR bridge)',
                2: 'simulation + serial bridge'}.get(subs, 'several listeners')
        self.conn.set(f'{TOPIC}: {subs} subscriber(s) - {hint}')
        if rclpy.ok():
            self.root.after(200, self._refresh)

    def close(self):
        self.root.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = GuiNode()
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(f'arm_gui: cannot open a window ({exc}). Run it from the desktop session.')
    ArmGui(root, node)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
