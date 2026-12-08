#!/usr/bin/env python3
"""Open-loop test of the flat map: figure eight in the pool, no controller and no replanning.

The forces of the flat output tau = Psi_tau(sigma_ref, dsigma_ref, ddsigma_ref) are allocated to the thrusters (rule of
the controller), converted to commands with the thrust curve and sent at 30 Hz. The odometry is only recorded.
Start it at rest in the start pose (go_to_start.launch.py experiment:=openloop).

  ros2 launch experimental_tools experiment.launch.py experiment:=openloop

CSV (pool frame): openloop.csv with t, x, y, psi, u, v, r, xr, yr, psir, f1..f4 [N], mu1..mu4, tffu, tffv, tffr.
The measured run is compared with the reference by full_actuated_flatness_planning/tools/flat_openloop_8.py --real.
"""
import math
import time
from pathlib import Path

import numpy as np
from rclpy.node import Node

from experimental_tools import usv
from experimental_tools.ros_io import IO, run, write_csv

COLUMNS = ['t', 'x', 'y', 'psi', 'u', 'v', 'r', 'xr', 'yr', 'psir', 'f1', 'f2', 'f3', 'f4',
           'mu1', 'mu2', 'mu3', 'mu4', 'tffu', 'tffv', 'tffr']


class OpenLoop(Node):
    def __init__(self):
        super().__init__('openloop_8')
        self.declare_parameter('experiment', 'openloop')
        self.declare_parameter('config', '')
        self.declare_parameter('out_dir', '')
        self.cfg = usv.load_config(self.get_parameter('config').value)
        self.name = self.get_parameter('experiment').value
        e = self.cfg['experiments'][self.name]
        out = self.get_parameter('out_dir').value
        self.out = Path(out) if out else usv.results_dir(self.cfg, self.name)
        self.out.mkdir(parents=True, exist_ok=True)
        self.dt = 1.0 / 30.0
        self.t, self.S, self.dS, self.ddS, self.F, self.MU, self.TAU = usv.openloop_schedule(e, self.dt)
        self.io = IO(self, self.cfg, COLUMNS)
        self.io.add_pool(self.cfg['pool']['arena'])
        self.io.add_line('reference', self.S[:2].T, (0.1, 0.1, 0.1, 0.9))
        self.io.add_pose('start', self.S[0, 0], self.S[1, 0], self.S[2, 0], (0.1, 0.8, 0.2, 1.0))
        self.io.publish_markers()
        self.create_timer(1.0, self.io.publish_markers)
        self.rows = []
        self.t0 = None
        self.finished = False
        self.psi_u = None
        self.create_timer(self.dt, self.tick)
        chi = max((lambda f: (f.max() - f.min()) / (usv.T_MAX - usv.T_MIN))(usv.BP @ self.TAU[:, k]) for k in range(len(self.t)))
        self.get_logger().info(f'figure eight: {self.t[-1]:.0f} s, maximum thrust ratio {chi:.2f}; output {self.out}')

    def tick(self):
        if self.finished or self.io.odom is None:
            return
        age = self.io.odom_age()
        if age > self.cfg['odom_abort']:
            self.get_logger().error('no odometry: experiment aborted')
            self.finished = True
            return
        x, y, psi, vx, vy, r = self.io.odom
        if self.t0 is None and not self.io.ready():
            return
        if self.t0 is None:
            d = math.hypot(x - self.S[0, 0], y - self.S[1, 0])
            dp = math.degrees(usv.wrap(psi - self.S[2, 0]))
            self.get_logger().info(f'start: {100 * d:.1f} cm and {dp:.1f} deg from the start pose')
            if d > 0.15 or abs(dp) > 10:
                self.get_logger().warn('the vehicle is far from the start pose (go_to_start first)')
            self.t0 = time.monotonic()
            self.psi_u = psi
        t = time.monotonic() - self.t0
        k = int(round(t / self.dt))
        if k >= len(self.t):
            self.get_logger().info('figure eight finished')
            self.finished = True
            return
        x0, x1, y0, y1 = self.cfg['pool']['arena']
        ws = self.cfg['pool']['wall_stop']
        if min(x - x0, x1 - x, y - y0, y1 - y) < ws:
            self.get_logger().error('too close to a wall: experiment stopped')
            self.finished = True
            return
        mu = self.MU[:, k]
        if age > self.cfg['odom_timeout']:
            self.get_logger().warn('odometry delayed', throttle_duration_sec=1.0)   # open loop: the commands go on
        self.io.command(mu)
        d = psi - usv.wrap(self.psi_u)
        self.psi_u += usv.wrap(d)
        S, dS = self.S[:, k], self.dS[:, k]
        self.io.reference(S[0], S[1], S[2], dS[0], dS[1], dS[2])
        u, v, rr = self.io.nu
        row = [t, x, y, self.psi_u, u, v, rr, S[0], S[1], S[2], *self.F[:, k], *mu, *self.TAU[:, k]]
        self.rows.append(row)
        self.io.data(row)

    def save(self):
        if self.rows:
            write_csv(self.out / 'openloop.csv', COLUMNS, self.rows)
            self.get_logger().info(f'saved {len(self.rows)} samples in {self.out / "openloop.csv"}')
            self.rows = []


def main():
    run(OpenLoop)


if __name__ == '__main__':
    main()
