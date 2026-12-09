#!/usr/bin/env python3
"""Real-time GCS live plotter for experimental_tools (runs on the PC, ROS_DOMAIN_ID=0).

Subscribes to /usv5/experiment/data (published at 30 Hz by sta_experiment.py) and displays 4 live subplots
with fixed scales and full experiment history from t = 0:
  1. Position Error: e_x, e_y [m]
  2. Heading Error: e_psi [rad]
  3. Sliding Errors: s_u, s_v, s_r
  4. Applied Control Actions: tau_u, tau_v, tau_r

Usage (on the PC):
  ros2 run experimental_tools live_plotter.py t1            # time axis = duration of t1 in experiments.yaml (t1 | t2 | t3)
  ros2 run experimental_tools live_plotter.py 60            # or an explicit time axis [s]
  (without argument: 90 s; the axis grows if the run lasts longer)
"""
import os
import sys
import threading
from collections import deque

import matplotlib as mpl
import matplotlib.animation as animation
import matplotlib.pyplot as plt
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class LivePlotterNode(Node):
    def __init__(self, max_pts=15000):
        super().__init__('live_plotter')
        self.lock = threading.Lock()
        self.cols = {}
        self.t = deque(maxlen=max_pts)
        self.ex = deque(maxlen=max_pts)
        self.ey = deque(maxlen=max_pts)
        self.epsi = deque(maxlen=max_pts)
        self.su = deque(maxlen=max_pts)
        self.sv = deque(maxlen=max_pts)
        self.sr = deque(maxlen=max_pts)
        self.tu = deque(maxlen=max_pts)
        self.tv = deque(maxlen=max_pts)
        self.tr = deque(maxlen=max_pts)
        self.create_subscription(Float64MultiArray, '/usv5/experiment/data', self._cb, 20)
        self.get_logger().info('Live plotter listening on /usv5/experiment/data ...')

    def _clear(self):
        for q in (self.t, self.ex, self.ey, self.epsi, self.su, self.sv, self.sr, self.tu, self.tv, self.tr):
            q.clear()

    def _cb(self, msg: Float64MultiArray):
        if msg.layout.dim and not self.cols:
            names = msg.layout.dim[0].label.split(',')
            self.cols = {k: i for i, k in enumerate(names)}
        data = msg.data
        if len(data) < 25:
            return
        idx = self.cols
        ti = float(data[idx.get('t', 0)])
        ex = float(data[idx.get('ex', 10)])
        ey = float(data[idx.get('ey', 11)])
        epsi = float(data[idx.get('epsi', 12)])
        su = float(data[idx.get('su', 13)])
        sv = float(data[idx.get('sv', 14)])
        sr = float(data[idx.get('sr', 15)])
        tu = float(data[idx.get('Tu', 22)])
        tv = float(data[idx.get('Tv', 23)])
        tr = float(data[idx.get('Tr', 24)])

        with self.lock:
            if self.t and ti < self.t[-1] - 0.5:
                self._clear()
            self.t.append(ti)
            self.ex.append(ex)
            self.ey.append(ey)
            self.epsi.append(epsi)
            self.su.append(su)
            self.sv.append(sv)
            self.sr.append(sr)
            self.tu.append(tu)
            self.tv.append(tv)
            self.tr.append(tr)


def window_from_arg(arg: str) -> float:
    """Time axis [s]: a number, or the name of an experiment of experiments.yaml (its duration, else its period)."""
    if not arg:
        return 90.0
    try:
        return float(arg)
    except ValueError:
        pass
    try:
        from experimental_tools import usv
        exp = usv.load_config()['experiments'][arg.lower()]
        return float(exp.get('duration', exp.get('period', 90.0)))
    except Exception as e:  # noqa: BLE001
        print(f'live_plotter: cannot read the duration of {arg} ({e}); using 90 s')
        return 90.0


def main():
    os.environ.setdefault('ROS_DOMAIN_ID', '0')
    t_window = window_from_arg(sys.argv[1] if len(sys.argv) > 1 else '')

    rclpy.init()
    node = LivePlotterNode()
    spin_thread = threading.Thread(target=lambda: _spin(node), daemon=True)
    spin_thread.start()

    plt.style.use('seaborn-v0_8-whitegrid')
    mpl.rcParams.update({
        'font.family': 'serif',
        'mathtext.fontset': 'cm',
        'axes.titlesize': 14,
        'axes.labelsize': 12.5,
        'legend.fontsize': 14,
        'legend.frameon': True,
        'legend.framealpha': 0.9,
        'xtick.labelsize': 11,
        'ytick.labelsize': 11,
    })

    dpi = 200
    fig, axes = plt.subplots(2, 2, figsize=(9.68, 5.41), dpi=dpi)
    fig.canvas.manager.set_window_title('PlaDyPos Live Telemetry')
    try:
        fig.canvas.manager.resize(1936, 1082)
    except Exception:
        pass

    ax_pos, ax_psi = axes[0, 0], axes[0, 1]
    ax_vel, ax_tau = axes[1, 0], axes[1, 1]

    l_ex, = ax_pos.plot([], [], lw=1.6, label=r'$e_x$')
    l_ey, = ax_pos.plot([], [], lw=1.6, label=r'$e_y$')
    ax_pos.axhline(0, color='gray', lw=0.6)
    ax_pos.set_title('Position Error')
    ax_pos.set_ylabel(r'$[\mathrm{m}]$')
    ax_pos.set_xlabel(r'$t\ [\mathrm{s}]$')
    ax_pos.set_xlim(0.0, t_window)
    ax_pos.set_ylim(-0.55, 0.55)
    ax_pos.legend(loc='upper right')

    l_psi, = ax_psi.plot([], [], color='tab:green', lw=1.6, label=r'$e_\psi$')
    ax_psi.axhline(0, color='gray', lw=0.6)
    ax_psi.set_title('Heading Error')
    ax_psi.set_ylabel(r'$[\mathrm{rad}]$')
    ax_psi.set_xlabel(r'$t\ [\mathrm{s}]$')
    ax_psi.set_xlim(0.0, t_window)
    ax_psi.set_ylim(-0.5, 0.5)
    ax_psi.legend(loc='upper right')

    l_su, = ax_vel.plot([], [], lw=1.5, label=r'$s_u$')
    l_sv, = ax_vel.plot([], [], lw=1.5, label=r'$s_v$')
    l_sr, = ax_vel.plot([], [], lw=1.5, label=r'$s_r$')
    ax_vel.axhline(0, color='gray', lw=0.6)
    ax_vel.set_title('Sliding Errors')
    ax_vel.set_ylabel(r'$[\mathrm{m/s},\ \mathrm{rad/s}]$')
    ax_vel.set_xlabel(r'$t\ [\mathrm{s}]$')
    ax_vel.set_xlim(0.0, t_window)
    ax_vel.set_ylim(-0.5, 0.5)
    ax_vel.legend(loc='upper right')

    l_tu, = ax_tau.plot([], [], lw=1.5, label=r'$\tau_u$')
    l_tv, = ax_tau.plot([], [], lw=1.5, label=r'$\tau_v$')
    l_tr, = ax_tau.plot([], [], lw=1.5, label=r'$\tau_r$')
    ax_tau.axhline(0, color='gray', lw=0.6)
    ax_tau.set_title('Applied Control Actions')
    ax_tau.set_ylabel(r'$[\mathrm{N},\ \mathrm{N{\cdot}m}]$')
    ax_tau.set_xlabel(r'$t\ [\mathrm{s}]$')
    ax_tau.set_xlim(0.0, t_window)
    ax_tau.set_ylim(-12.0, 12.0)
    ax_tau.legend(loc='upper right')

    def update(_frame):
        with node.lock:
            if len(node.t) < 2:
                return ()
            t = list(node.t)
            ex, ey = list(node.ex), list(node.ey)
            epsi = list(node.epsi)
            su, sv, sr = list(node.su), list(node.sv), list(node.sr)
            tu, tv, tr = list(node.tu), list(node.tv), list(node.tr)

        l_ex.set_data(t, ex); l_ey.set_data(t, ey)
        l_psi.set_data(t, epsi)
        l_su.set_data(t, su); l_sv.set_data(t, sv); l_sr.set_data(t, sr)
        l_tu.set_data(t, tu); l_tv.set_data(t, tv); l_tr.set_data(t, tr)

        # Keep full history from t = 0; only expand right edge if run exceeds t_window
        if t[-1] > t_window:
            xmax = t[-1] + 5.0
            for ax in (ax_pos, ax_psi, ax_vel, ax_tau):
                ax.set_xlim(0.0, xmax)
        return (l_ex, l_ey, l_psi, l_su, l_sv, l_sr, l_tu, l_tv, l_tr)

    _ani = animation.FuncAnimation(fig, update, interval=80, blit=False, cache_frame_data=False)
    plt.tight_layout()
    try:
        plt.show()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _spin(node):
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
