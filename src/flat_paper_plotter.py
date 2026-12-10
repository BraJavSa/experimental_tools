#!/usr/bin/env python3
"""Live plotter of the flatness paper (full_actuated_flatness_planning) for the pool scenarios sc1-sc4.

Six live subplots with the full history from t = 0 (same window size and style as live_plotter.py):
  1. Tracking error ||e_p|| with the replanning band delta and the replannings
  2. Heading psi (drawn as it is measured) over the whole heading reference psi_d of the plan (dotted, from its start)
  3. Thruster commands mu (RF, LF, RB, LB) with their limits
  4. Norm of the reference jerk with the replannings
  5. MPC and replanning times against the control period
  6. Disturbance estimated by the observer (body frame)

It subscribes to /usv5/experiment/data (the CSV row of flat_experiment.py at 30 Hz) and /usv5/experiment/plan_heading.
The time axis ends when the experiment does: end of the active plan (column t_end) + hold_after. The path is
recorded from RViz.

  ros2 run experimental_tools flat_paper_plotter.py                     (on the PC, ROS_DOMAIN_ID 0)
  ros2 run experimental_tools flat_paper_plotter.py --csv <run>/case_2_traj.csv     (recorded run, without ROS)
"""
import argparse
import os
import sys
import threading
from collections import deque

import numpy as np
import matplotlib as mpl
import matplotlib.animation as animation
import matplotlib.pyplot as plt

PERIOD_MS = 1000.0 / 30.0
THR_NAMES = ('RF', 'LF', 'RB', 'LB')
KEYS = ('t', 'x', 'y', 'xr', 'yr', 'psi', 'psir', 'mu1', 'mu2', 'mu3', 'mu4', 'jxr', 'jyr', 'mpc_ms', 'replan',
        'replan_ms', 'dhx', 'dhy', 'dhr', 't_end')
COLUMNS = ['t', 'x', 'y', 'psi', 'u', 'v', 'r', 'f1', 'f2', 'f3', 'f4', 'xr', 'yr', 'psir', 'exact', 'dhx', 'dhy',
           'dwx', 'dwy', 'jxr', 'jyr', 'tffu', 'tffv', 'tffr', 'tu', 'tv', 'tr',
           'mu1', 'mu2', 'mu3', 'mu4', 'vxr', 'vyr', 'rr', 'dhr', 'mpc_ms', 'replan', 'replan_ms', 'dev', 'psi_dl', 't_end']


class Store:
    """Rows of the experiment (thread safe)."""

    def __init__(self, n=20000):
        self.lock = threading.Lock()
        self.rows = deque(maxlen=n)
        self.idx = {k: i for i, k in enumerate(COLUMNS)}
        self.psi_plan = None                 # (t, psi) of the heading reference of the active plan

    def set_psi_plan(self, t, psi):
        with self.lock:
            t, psi = np.asarray(t, float), np.asarray(psi, float)
            if self.psi_plan is not None and len(t) and t[0] > self.psi_plan[0][0]:   # replanning: keep the part before
                k = self.psi_plan[0] < t[0]
                t, psi = np.r_[self.psi_plan[0][k], t], np.r_[self.psi_plan[1][k], psi]
            self.psi_plan = (t, psi)

    def add(self, row, names=None):
        with self.lock:
            if names and names != list(self.idx):
                self.idx = {k: i for i, k in enumerate(names)}
            if self.rows and row[0] < self.rows[-1][0] - 0.5:     # a new experiment started: clear
                self.rows.clear()
                self.psi_plan = None
            self.rows.append(row)

    def snapshot(self):
        with self.lock:
            if len(self.rows) < 2:
                return None, self.psi_plan
            R = np.array(self.rows, float)
            return {k: R[:, self.idx[k]] for k in KEYS if k in self.idx and self.idx[k] < R.shape[1]}, self.psi_plan


def ros_source(store, topic, topic_psi):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Float64MultiArray

    class Listener(Node):
        def __init__(self):
            super().__init__('flat_paper_plotter')
            self.create_subscription(Float64MultiArray, topic, self.cb, 50)
            self.create_subscription(Float64MultiArray, topic_psi, self.psi_cb, QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
            self.get_logger().info(f'flat paper plotter listening on {topic} ...')

        def cb(self, msg):
            names = msg.layout.dim[0].label.split(',') if msg.layout.dim and msg.layout.dim[0].label else None
            if names and 'mpc_ms' not in names:          # not a flatness experiment (sta / openloop)
                return
            store.add(list(msg.data), names)

        def psi_cb(self, msg):
            v = np.asarray(msg.data, float)
            if len(v) >= 2:
                n = len(v) // 2
                store.set_psi_plan(v[:n], v[n:2 * n])

    rclpy.init(args=None)
    node = Listener()

    def spin():
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    threading.Thread(target=spin, daemon=True).start()
    return node


def csv_source(store, path, speed):
    """Replays a recorded case_<n>_traj.csv (speed x real time; 0 = whole run at once)."""
    import csv
    import time
    with open(path) as f:
        rd = csv.reader(f)
        names = next(rd)
        rows = [[float(v) for v in r] for r in rd if r]
    it, ip = names.index('t'), names.index('psir')
    store.set_psi_plan([r[it] for r in rows], [r[ip] for r in rows])
    if speed <= 0:
        for r in rows:
            store.add(r, names)
        return

    def feed():
        t0 = time.monotonic()
        for r in rows:
            while time.monotonic() - t0 < r[0] / speed:
                time.sleep(0.005)
            store.add(r, names)
    threading.Thread(target=feed, daemon=True).start()


def main():
    argv = sys.argv[1:]
    try:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(sys.argv)[1:]
    except Exception:
        pass
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('duration', nargs='?', type=float, default=0.0,
                    help='initial time axis [s] (default: duration of the initial plan, from the data)')
    ap.add_argument('--tube', type=float, default=0.20, help='replanning band delta [m] (flat_options tube)')
    ap.add_argument('--topic', default='/usv5/experiment/data')
    ap.add_argument('--topic_psi', default='/usv5/experiment/plan_heading')
    ap.add_argument('--csv', default='', help='recorded case_<n>_traj.csv instead of the live topic')
    ap.add_argument('--speed', type=float, default=0.0, help='replay speed of --csv (0: whole run at once)')
    ap.add_argument('--save', default='', help='save the figure to this file when the window is closed')
    a = ap.parse_args(argv)
    os.environ.setdefault('ROS_DOMAIN_ID', '0')
    t_window = a.duration or 120.0          # until the first row gives the duration of the initial plan
    axis = {'set': a.duration > 0}
    try:
        from experimental_tools import usv
        hold_after = float(usv.load_config().get('flat_options', {}).get('hold_after', 5.0))
    except Exception:
        hold_after = 5.0

    store = Store()
    node = None
    if a.csv:
        csv_source(store, a.csv, a.speed)
    else:
        node = ros_source(store, a.topic, a.topic_psi)

    # same style, figure size and window size as live_plotter.py
    plt.style.use('seaborn-v0_8-whitegrid')
    mpl.rcParams.update({
        'font.family': 'serif',
        'mathtext.fontset': 'cm',
        'axes.titlesize': 14,
        'axes.labelsize': 12.5,
        'legend.fontsize': 8.5,
        'legend.frameon': True,
        'legend.framealpha': 0.9,
        'xtick.labelsize': 11,
        'ytick.labelsize': 11,
    })
    dpi = 200
    fig, axes = plt.subplots(2, 3, figsize=(9.68, 5.41), dpi=dpi)
    fig.canvas.manager.set_window_title('PlaDyPos Flatness Live Telemetry')
    try:
        fig.canvas.manager.resize(1936, 1082)
    except Exception:
        pass
    ax_err, ax_psi, ax_mu = axes[0]
    ax_jk, ax_ms, ax_d = axes[1]

    l_err, = ax_err.plot([], [], lw=1.6, label=r'$\|\mathbf{e}_p\|$')
    ax_err.axhline(100 * a.tube, color='tab:red', ls='--', lw=1.2, label=rf'$\delta$')
    ax_err.set_title('Tracking Error')
    ax_err.set_ylabel(r'$[\mathrm{cm}]$')
    ax_err.set_ylim(0.0, 100 * a.tube * 1.25)
    ax_err.legend(loc='upper right', ncol=2)

    l_psi, = ax_psi.plot([], [], lw=1.6, label=r'$\psi$')
    l_psir, = ax_psi.plot([], [], color='k', ls=':', lw=1.6, label=r'$\psi_d$')
    ax_psi.set_title('Heading')
    ax_psi.set_ylabel(r'$[\mathrm{deg}]$')
    ax_psi.legend(loc='lower right', ncol=2)

    l_mu = [ax_mu.plot([], [], lw=1.2, label=n)[0] for n in THR_NAMES]
    for yl in (-1.0, 1.0):
        ax_mu.axhline(yl, color='gray', lw=0.8, ls=':')
    ax_mu.set_title('Thruster Commands')
    ax_mu.set_ylabel(r'$\mu$')
    ax_mu.set_ylim(-1.1, 1.35)
    ax_mu.legend(loc='upper right', ncol=4, columnspacing=0.8, handlelength=1.2)

    l_jk, = ax_jk.plot([], [], color='tab:purple', lw=1.5)
    ax_jk.set_title('Reference Jerk')
    ax_jk.set_ylabel(r'$\|\dddot{\mathbf{p}}_{\mathrm{ref}}\|\ [\mathrm{m/s^3}]$')

    l_ms, = ax_ms.plot([], [], color='tab:cyan', lw=1.0, label='MPC')
    l_rp, = ax_ms.plot([], [], 'v', color='tab:red', ms=6, label='replan')
    ax_ms.axhline(PERIOD_MS, color='k', ls='--', lw=1.0, label='period')
    ax_ms.set_title('Computation Time')
    ax_ms.set_ylabel(r'$[\mathrm{ms}]$')
    ax_ms.set_ylim(0.0, PERIOD_MS * 1.15)
    ax_ms.legend(loc='center right', ncol=1)

    l_d = [ax_d.plot([], [], lw=1.5, label=lab)[0] for lab in (r'$\hat d_u$', r'$\hat d_v$', r'$\hat d_r$')]
    ax_d.axhline(0, color='gray', lw=0.6)
    ax_d.set_title('Estimated Disturbance')
    ax_d.set_ylabel(r'$[\mathrm{N},\ \mathrm{N{\cdot}m}]$')
    ax_d.set_ylim(-1.5, 1.5)
    ax_d.legend(loc='upper right', ncol=3)

    all_axes = (ax_err, ax_psi, ax_mu, ax_jk, ax_ms, ax_d)
    for ax in all_axes:
        ax.set_xlim(0.0, t_window)
        ax.set_xlabel(r'$t\ [\mathrm{s}]$')
    replan_lines = []

    def update(_frame):
        d, psi_plan = store.snapshot()
        if psi_plan is not None and len(psi_plan[0]):
            l_psir.set_data(psi_plan[0], np.degrees(psi_plan[1]))
        if d is None:
            return ()
        t = d['t']
        nonlocal t_window
        if not axis['set'] and 't_end' in d and np.any(d['t_end'] > 0):
            # end of the experiment = end of the active plan + hold_after (flat_experiment stops there); follows replans
            t_exp = float(d['t_end'][d['t_end'] > 0][-1]) + hold_after
            if abs(t_exp - t_window) > 0.5:
                t_window = t_exp
                for ax in all_axes:
                    ax.set_xlim(0.0, max(t_window, t[-1]))
        e = 100 * np.hypot(d['x'] - d['xr'], d['y'] - d['yr'])
        l_err.set_data(t, e)
        if e.max() > ax_err.get_ylim()[1]:
            ax_err.set_ylim(0.0, e.max() * 1.1)
        p = np.degrees(d['psi'])
        l_psi.set_data(t, p)
        pr = np.degrees(psi_plan[1]) if psi_plan is not None and len(psi_plan[1]) else np.degrees(d['psir'])
        ax_psi.set_ylim(min(p.min(), pr.min()) - 10, max(p.max(), pr.max()) + 10)
        for i in range(4):
            l_mu[i].set_data(t, d[f'mu{i + 1}'])
        jk = np.hypot(d['jxr'], d['jyr'])
        l_jk.set_data(t, jk)
        ax_jk.set_ylim(0.0, max(1e-3, float(jk.max())) * 1.15)
        l_ms.set_data(t, d['mpc_ms'])
        rp = d['replan'] != 0
        l_rp.set_data(t[rp], np.minimum(d['replan_ms'][rp], PERIOD_MS * 1.1))
        if d['mpc_ms'].max() > ax_ms.get_ylim()[1]:
            ax_ms.set_ylim(0.0, d['mpc_ms'].max() * 1.1)
        for j, k in enumerate(('dhx', 'dhy', 'dhr')):
            l_d[j].set_data(t, d[k])
        m = max(1.5, float(np.abs(np.r_[d['dhx'], d['dhy'], d['dhr']]).max()) * 1.15)
        ax_d.set_ylim(-m, m)
        ok = np.nonzero(d['replan'] == 1)[0]          # accepted replannings: dotted lines on error and jerk
        while len(replan_lines) < 2 * len(ok):
            tr = t[ok[len(replan_lines) // 2]]
            replan_lines.append(ax_err.axvline(tr, color='gray', ls=':', lw=1.0))
            replan_lines.append(ax_jk.axvline(tr, color='gray', ls=':', lw=1.0))
        # keep the full history from t = 0; only expand the right edge if the run exceeds t_window
        if t[-1] > t_window:
            for ax in all_axes:
                ax.set_xlim(0.0, t[-1] + 5.0)
        return ()

    _ani = animation.FuncAnimation(fig, update, interval=80, blit=False, cache_frame_data=False)
    plt.tight_layout()
    update(0)
    try:
        plt.show()
    finally:
        if a.save:
            update(0)
            fig.savefig(a.save, dpi=dpi)
        if node is not None:
            import rclpy
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
