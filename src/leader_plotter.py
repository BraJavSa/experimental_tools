#!/usr/bin/env python3
"""Live plotter of the leader-follower experiment (runs on the PC, ROS_DOMAIN_ID=0).

Subscribes to /usv5/experiment/data (published at 30 Hz by leader_experiment.py) and shows
  1. Tracking Error: e_x, e_y [m], e_psi [rad]
  2. Control Actions: tau_u, tau_v, tau_r
  3. Leader and Reference Position: x_a, y_a of the BlueROV2 (dashed) and x_d, y_d of the third-order filter
  4. Sliding Errors: s_u, s_v, s_r

Usage (on the PC):
  ros2 run experimental_tools leader_plotter.py          # time axis 120 s (grows if the run lasts longer)
  ros2 run experimental_tools leader_plotter.py 300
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

BLUE, RED, GREEN = '#3A7FC4', '#D7262E', '#2BA84A'
KEYS = ['t', 'xd', 'yd', 'xa', 'ya', 'ex', 'ey', 'epsi', 'su', 'sv', 'sr', 'Tu', 'Tv', 'Tr']


class LeaderPlotterNode(Node):
    def __init__(self, max_pts=40000):
        super().__init__('leader_plotter')
        self.lock = threading.Lock()
        self.cols = {}
        self.q = {k: deque(maxlen=max_pts) for k in KEYS}
        self.create_subscription(Float64MultiArray, '/usv5/experiment/data', self._cb, 20)
        self.get_logger().info('Leader plotter listening on /usv5/experiment/data ...')

    def _cb(self, msg):
        if msg.layout.dim:
            names = msg.layout.dim[0].label.split(',')
            if 'xa' not in names:
                self.get_logger().warn('data without leader columns (not leader_experiment.py)', throttle_duration_sec=5.0)
                return
            self.cols = {k: i for i, k in enumerate(names)}
        if not self.cols:
            return
        row = {k: float(msg.data[self.cols[k]]) for k in KEYS}
        with self.lock:
            if self.q['t'] and row['t'] < self.q['t'][-1] - 0.5:     # new run
                for d in self.q.values():
                    d.clear()
            for k in KEYS:
                self.q[k].append(row[k])


def main():
    os.environ.setdefault('ROS_DOMAIN_ID', '0')
    W = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0
    rclpy.init()
    node = LeaderPlotterNode()
    threading.Thread(target=lambda: _spin(node), daemon=True).start()

    from experimental_tools import usv
    cfg = usv.load_config()
    ar = cfg['pool']['arena']

    plt.style.use('seaborn-v0_8-whitegrid')
    mpl.rcParams.update({'font.family': 'serif', 'mathtext.fontset': 'cm', 'axes.titlesize': 14,
                         'axes.labelsize': 12.5, 'legend.fontsize': 12, 'legend.frameon': True,
                         'legend.framealpha': 0.9, 'xtick.labelsize': 11, 'ytick.labelsize': 11})
    fig, axes = plt.subplots(2, 2, figsize=(9.68, 5.41), dpi=200)
    fig.canvas.manager.set_window_title('PlaDyPos Leader-Follower Live Telemetry')
    try:
        fig.canvas.manager.resize(1936, 1082)
    except Exception:
        pass
    ax_err, ax_tau = axes[0, 0], axes[0, 1]
    ax_p, ax_h = axes[1, 0], axes[1, 1]

    def time_axis(ax, title, ylabel, ylim=None):
        ax.axhline(0, color='gray', lw=0.6)
        ax.set_title(title); ax.set_ylabel(ylabel); ax.set_xlabel(r'$t\ [\mathrm{s}]$')
        ax.set_xlim(0.0, W)
        if ylim:
            ax.set_ylim(*ylim)

    l_ex, = ax_err.plot([], [], color=BLUE, lw=1.6, label=r'$e_x$')
    l_ey, = ax_err.plot([], [], color=RED, lw=1.6, label=r'$e_y$')
    l_psi, = ax_err.plot([], [], color=GREEN, lw=1.6, label=r'$e_\psi$')
    time_axis(ax_err, 'Tracking Error', r'$[\mathrm{m},\ \mathrm{rad}]$', (-0.6, 0.6))
    ax_err.legend(loc='upper right', ncol=3)

    l_tu, = ax_tau.plot([], [], color=BLUE, lw=1.5, label=r'$\tau_u$')
    l_tv, = ax_tau.plot([], [], color=RED, lw=1.5, label=r'$\tau_v$')
    l_tr, = ax_tau.plot([], [], color=GREEN, lw=1.5, label=r'$\tau_r$')
    time_axis(ax_tau, 'Control Actions', r'$[\mathrm{N},\ \mathrm{N{\cdot}m}]$', (-25.0, 25.0))
    ax_tau.legend(loc='upper right', ncol=3)

    l_xa, = ax_p.plot([], [], color=BLUE, lw=1.2, ls='--', label=r'$x_a$')
    l_xd, = ax_p.plot([], [], color=BLUE, lw=1.6, label=r'$x_d$')
    l_ya, = ax_p.plot([], [], color=RED, lw=1.2, ls='--', label=r'$y_a$')
    l_yd, = ax_p.plot([], [], color=RED, lw=1.6, label=r'$y_d$')
    time_axis(ax_p, 'Leader and Reference Position', r'$[\mathrm{m}]$', (min(ar[0], ar[2]) - 0.5, max(ar[1], ar[3]) + 0.5))
    ax_p.legend(loc='lower right', ncol=2)

    l_su, = ax_h.plot([], [], color=BLUE, lw=1.5, label=r'$s_u$')
    l_sv, = ax_h.plot([], [], color=RED, lw=1.5, label=r'$s_v$')
    l_sr, = ax_h.plot([], [], color=GREEN, lw=1.5, label=r'$s_r$')
    time_axis(ax_h, 'Sliding Errors', r'$[\mathrm{m/s},\ \mathrm{rad/s}]$', (-0.5, 0.5))
    ax_h.legend(loc='upper right', ncol=3)

    def update(_frame):
        with node.lock:
            if len(node.q['t']) < 2:
                return ()
            d = {k: list(v) for k, v in node.q.items()}
        t = d['t']
        l_ex.set_data(t, d['ex']); l_ey.set_data(t, d['ey']); l_psi.set_data(t, d['epsi'])
        l_tu.set_data(t, d['Tu']); l_tv.set_data(t, d['Tv']); l_tr.set_data(t, d['Tr'])
        l_xa.set_data(t, d['xa']); l_xd.set_data(t, d['xd']); l_ya.set_data(t, d['ya']); l_yd.set_data(t, d['yd'])
        l_su.set_data(t, d['su']); l_sv.set_data(t, d['sv']); l_sr.set_data(t, d['sr'])
        # error and sliding axes grow to the largest value seen (e.g. the initial error) and never shrink
        for ax, keys, base in ((ax_err, ('ex', 'ey', 'epsi'), 0.6), (ax_h, ('su', 'sv', 'sr'), 0.5)):
            m = max(max(abs(v) for v in d[k]) for k in keys)
            lim = max(base, 1.1 * m, ax.get_ylim()[1])
            if lim > ax.get_ylim()[1]:
                ax.set_ylim(-lim, lim)
        if t[-1] > W:
            for ax in (ax_err, ax_tau, ax_p, ax_h):
                ax.set_xlim(0.0, t[-1] + 5.0)
        return ()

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
