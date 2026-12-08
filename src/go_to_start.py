#!/usr/bin/env python3
"""Takes the vehicle to the start pose of an experiment and holds it there.

Inverse dynamics (the flat map evaluated at the measured state) with a PD + slow integral on a smooth straight-line
reference: tau = Psi_tau(sigma, dsigma, a_ref + Kd (dsigma_ref - dsigma) + Kp (sigma_ref - sigma) + Ki int e).
When the error stays below the tolerance it prints IN POSITION: then stop it (Ctrl+C) and launch the experiment.

  ros2 launch experimental_tools go_to_start.launch.py experiment:=sc1      (openloop | sc1 | sc2 | sc3 | sc4)
"""
import math
import time

import numpy as np
from rclpy.node import Node

from experimental_tools import usv
from experimental_tools.ros_io import IO, run


def start_pose(exp):
    if exp['type'] == 'openloop':
        return exp['center'][0], exp['center'][1], math.atan2(2 * exp['Ay'], exp['Ax'])
    if exp['type'] == 'sta':
        return usv.sta_start_pose(exp)
    return exp['waypoints'][0][0], exp['waypoints'][0][1], exp.get('start_psi', 0.0)


def quintic(x):
    """s, ds/dx, d2s/dx2 of the rest-to-rest quintic on x in [0, 1]."""
    x = min(max(x, 0.0), 1.0)
    return x ** 3 * (10 - 15 * x + 6 * x * x), 30 * x * x * (1 - x) ** 2, 60 * x * (1 - x) * (1 - 2 * x)


class GoToStart(Node):
    def __init__(self):
        super().__init__('go_to_start')
        self.declare_parameter('experiment', 'sc1')
        self.declare_parameter('config', '')
        self.cfg = usv.load_config(self.get_parameter('config').value)
        name = self.get_parameter('experiment').value
        exp = self.cfg['experiments'][name]
        self.g = self.cfg['go_to_start']
        self.target = start_pose(exp)
        self.io = IO(self, self.cfg)
        self.io.add_pool(self.cfg['pool']['arena'])
        self.io.add_pose('start', *self.target, (0.1, 0.8, 0.2, 1.0))
        if exp['type'] == 'flat':
            self.io.add_obstacles(exp)
            self.io.add_points('waypoints', exp['waypoints'], (0.1, 0.6, 0.2, 1.0))
        elif exp['type'] == 'sta':
            dur = float(exp.get('duration', exp['period']))
            pts = [usv.sta_trajectory(exp, s)[0][:2] for s in np.linspace(0.0, dur, 241)]
            self.io.add_line('reference', pts, (0.1, 0.1, 0.1, 0.9))
        self.io.publish_markers()
        self.ref0 = None
        self.Iw = np.zeros(2)
        self.t0 = None
        self.t_ok = None
        self.announced = False
        self.dt = 1.0 / 30.0
        self.create_timer(self.dt, self.tick)
        self.create_timer(1.0, self.io.publish_markers)
        x, y, p = self.target
        self.get_logger().info(f'{name}: start pose (pool frame) x={x:.3f} m, y={y:.3f} m, psi={math.degrees(p):.1f} deg')

    def reference(self, t):
        x0, y0, p0, T = self.ref0
        xt, yt, pt = self.target
        s, ds, dds = quintic(t / T)
        dp = usv.wrap(pt - p0)
        return (np.array([x0 + s * (xt - x0), y0 + s * (yt - y0), p0 + s * dp]),
                np.array([xt - x0, yt - y0, dp]) * ds / T, np.array([xt - x0, yt - y0, dp]) * dds / T ** 2)

    def tick(self):
        if self.io.odom is None:
            return
        if self.io.odom_age() > self.cfg['odom_timeout']:
            self.io.zero()
            self.get_logger().warn('no odometry: thrusters stopped', throttle_duration_sec=1.0)
            return
        x, y, psi, vx, vy, r = self.io.odom
        g = self.g
        if self.ref0 is None and not self.io.ready():
            return
        if self.ref0 is None:   # straight line and heading turn with a common duration
            d = math.hypot(self.target[0] - x, self.target[1] - y)
            dp = abs(usv.wrap(self.target[2] - psi))
            T = max(3.0, 1.875 * d / g['speed'], 1.875 * dp / g['yaw_rate'])
            self.ref0 = (x, y, psi, T)
            self.t0 = time.monotonic()
            self.get_logger().info(f'distance {d:.2f} m, turn {math.degrees(dp):.0f} deg, reference of {T:.0f} s')
        t = time.monotonic() - self.t0
        S, dS, ddS = self.reference(t)
        e = np.array([S[0] - x, S[1] - y])
        epsi = usv.wrap(S[2] - psi)
        if np.hypot(*e) < 0.3:
            self.Iw = np.clip(self.Iw + e * self.dt, -0.5, 0.5)
        wn, wp = g['wn'], g['wn_psi']
        a = np.array([ddS[0] + 2 * wn * (dS[0] - vx) + wn ** 2 * e[0] + g['ki'] * self.Iw[0],
                      ddS[1] + 2 * wn * (dS[1] - vy) + wn ** 2 * e[1] + g['ki'] * self.Iw[1],
                      ddS[2] + 2 * wp * (dS[2] - r) + wp ** 2 * epsi])
        tau, _ = usv.flat_map(psi, dS, a)
        # thrust limit: scale tau until the spread of the thrusts fits in kappa (Tmax - Tmin)
        f0 = usv.BP @ tau
        spread = f0.max() - f0.min()
        lim = g['kappa'] * (usv.T_MAX - usv.T_MIN)
        if spread > lim:
            tau = tau * lim / spread
        f, _ = usv.allocate(tau)
        mu = [usv.mu_from_thrust(v) for v in f]
        self.io.command(mu)
        self.io.reference(S[0], S[1], S[2], dS[0], dS[1], dS[2])
        # in position?
        xt, yt, pt = self.target
        ok = (math.hypot(xt - x, yt - y) < g['tol_pos'] and abs(usv.wrap(pt - psi)) < math.radians(g['tol_psi_deg'])
              and math.hypot(vx, vy) < g['tol_vel'] and t > self.ref0[3])
        if ok:
            self.t_ok = self.t_ok or time.monotonic()
            if not self.announced and time.monotonic() - self.t_ok > g['settle']:
                self.announced = True
                self.get_logger().info('IN POSITION: stop this launch (Ctrl+C) and launch the experiment')
        else:
            self.t_ok = None
            if self.announced:
                self.announced = False
                self.get_logger().warn('left the start pose, correcting')
        self.get_logger().info(f'error {100 * math.hypot(xt - x, yt - y):.1f} cm, {math.degrees(usv.wrap(pt - psi)):.1f} deg',
                               throttle_duration_sec=2.0)


def main():
    run(GoToStart)


if __name__ == '__main__':
    main()
