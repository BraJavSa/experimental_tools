#!/usr/bin/env python3
"""Live plotter of the leader-follower experiment (runs on the PC, ROS_DOMAIN_ID=0).

Subscribes to /usv5/experiment/data (published at 30 Hz by leader_experiment.py) and shows
  1. Trajectory: leader (BlueROV2 projected), filtered reference and USV in the pool frame
  2. Position Error: e_x, e_y [m]
  3. Heading Error: e_psi [rad]
  4. Control Actions: tau_u, tau_v, tau_r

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
KEYS = ['t', 'x', 'y', 'xd', 'yd', 'xa', 'ya', 'ex', 'ey', 'epsi', 'Tu', 'Tv', 'Tr']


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
    ax_xy, ax_pos = axes[0, 0], axes[0, 1]
    ax_psi, ax_tau = axes[1, 0], axes[1, 1]

    ax_xy.plot([ar[0], ar[1], ar[1], ar[0], ar[0]], [ar[2], ar[2], ar[3], ar[3], ar[2]], color='gray', lw=0.8)
    l_a, = ax_xy.plot([], [], color=GREEN, lw=1.2, ls=':', label='Leader')
    l_d, = ax_xy.plot([], [], color=RED, lw=1.4, ls='--', label='Reference')
    l_u, = ax_xy.plot([], [], color=BLUE, lw=1.6, label='USV')
    ax_xy.set_title('Trajectory')
    ax_xy.set_xlabel(r'$x\ [\mathrm{m}]$'); ax_xy.set_ylabel(r'$y\ [\mathrm{m}]$')
    ax_xy.set_xlim(ar[0] - 0.5, ar[1] + 0.5); ax_xy.set_ylim(ar[2] - 0.5, ar[3] + 0.5)
    ax_xy.set_aspect('equal', adjustable='box')
    ax_xy.legend(loc='upper right')

    def time_axis(ax, title, ylabel, ylim):
        ax.axhline(0, color='gray', lw=0.6)
        ax.set_title(title); ax.set_ylabel(ylabel); ax.set_xlabel(r'$t\ [\mathrm{s}]$')
        ax.set_xlim(0.0, W); ax.set_ylim(*ylim)

    l_ex, = ax_pos.plot([], [], color=BLUE, lw=1.6, label=r'$e_x$')
    l_ey, = ax_pos.plot([], [], color=RED, lw=1.6, label=r'$e_y$')
    time_axis(ax_pos, 'Position Error', r'$[\mathrm{m}]$', (-0.6, 0.6))
    ax_pos.legend(loc='upper right')
    l_psi, = ax_psi.plot([], [], color=GREEN, lw=1.6, label=r'$e_\psi$')
    time_axis(ax_psi, 'Heading Error', r'$[\mathrm{rad}]$', (-0.6, 0.6))
    ax_psi.legend(loc='upper right')
    l_tu, = ax_tau.plot([], [], color=BLUE, lw=1.5, label=r'$\tau_u$')
    l_tv, = ax_tau.plot([], [], color=RED, lw=1.5, label=r'$\tau_v$')
    l_tr, = ax_tau.plot([], [], color=GREEN, lw=1.5, label=r'$\tau_r$')
    time_axis(ax_tau, 'Control Actions', r'$[\mathrm{N},\ \mathrm{N{\cdot}m}]$', (-25.0, 25.0))
    ax_tau.legend(loc='upper right')

    def update(_frame):
        with node.lock:
            if len(node.q['t']) < 2:
                return ()
            d = {k: list(v) for k, v in node.q.items()}
        t = d['t']
        l_a.set_data(d['xa'], d['ya']); l_d.set_data(d['xd'], d['yd']); l_u.set_data(d['x'], d['y'])
        l_ex.set_data(t, d['ex']); l_ey.set_data(t, d['ey'])
        l_psi.set_data(t, d['epsi'])
        l_tu.set_data(t, d['Tu']); l_tv.set_data(t, d['Tv']); l_tr.set_data(t, d['Tr'])
        if t[-1] > W:
            for ax in (ax_pos, ax_psi, ax_tau):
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
