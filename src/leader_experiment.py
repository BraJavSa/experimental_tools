#!/usr/bin/env python3
"""Leader-follower experiment: PlaDyPos follows the pose of the BlueROV2 projected onto the surface (STA-SMC).

The pose of the leader (nav_msgs/Odometry on the topic of the experiment, /blueROV/odom/reference, same odom frame as
the USV odometry) is held between samples and each component (heading unwrapped) is filtered by the third-order
reference model of the paper (smc_full_actuated, Leader Reference),

  eta_d''' + (2 zeta + 1) wn eta_d'' + (2 zeta + 1) wn^2 eta_d' + wn^3 eta_d = wn^3 eta_a,

whose states give eta_d, deta_d, ddeta_d for the same STAController as t1-t3. The filter starts at the pose of the USV,
so the reference moves smoothly from the USV to the leader. The leader position is clamped to the arena of the pool.
Without leader samples for `leader_timeout` s the filter keeps the last sample (the USV holds that pose).

  ros2 launch experimental_tools experiment.launch.py experiment:=lf

CSV output (<out_dir>/traj_LF.csv, pool frame, not centred): the 29 columns of sta_experiment.py plus the raw leader
pose xa, ya, psia.
"""
import math
import time
from pathlib import Path

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.node import Node

from experimental_tools import usv
from experimental_tools.ros_io import IO, run, write_csv

COLUMNS = ['t', 'x', 'y', 'psi', 'u', 'v', 'r', 'xd', 'yd', 'psid', 'ex', 'ey', 'epsi',
           'su', 'sv', 'sr', 'wu', 'wv', 'wr', 'du', 'dv', 'dr', 'Tu', 'Tv', 'Tr', 'mu1', 'mu2', 'mu3', 'mu4',
           'xa', 'ya', 'psia']


class ReferenceModel:
    """Third-order filter per component: states (eta_d, deta_d, ddeta_d), driven by the held leader pose."""

    def __init__(self, zeta, wn, substeps=10):
        self.a2 = (2.0 * zeta + 1.0) * wn
        self.a1 = (2.0 * zeta + 1.0) * wn ** 2
        self.a0 = wn ** 3
        self.n = int(substeps)
        self.x = None                       # 3 x 3: rows eta, deta, ddeta; columns x, y, psi

    def reset(self, eta0):
        self.x = np.zeros((3, 3))
        self.x[0] = eta0

    def step(self, eta_a, dt):
        h = dt / self.n
        for _ in range(self.n):             # semi-implicit Euler (stable for wn h << 1)
            jerk = self.a0 * (eta_a - self.x[0]) - self.a1 * self.x[1] - self.a2 * self.x[2]
            self.x[2] += h * jerk
            self.x[1] += h * self.x[2]
            self.x[0] += h * self.x[1]
        return self.x[0].copy(), self.x[1].copy(), self.x[2].copy()


class LeaderExperiment(Node):
    def __init__(self):
        super().__init__('leader_experiment')
        self.declare_parameter('experiment', 'lf')
        self.declare_parameter('config', '')
        self.declare_parameter('out_dir', '')
        self.cfg = usv.load_config(self.get_parameter('config').value)
        self.name = self.get_parameter('experiment').value
        self.exp = self.cfg['experiments'][self.name]
        self.tag = str(self.exp.get('tag', self.name.upper()))
        out = self.get_parameter('out_dir').value
        self.out = Path(out) if out else usv.results_dir(self.cfg, self.name)
        self.out.mkdir(parents=True, exist_ok=True)

        self.duration = float(self.exp.get('duration', 0.0))           # <= 0: until Ctrl+C
        self.timeout = float(self.exp.get('leader_timeout', 1.0))
        self.arena = self.cfg['pool']['arena']
        self.dt = 1.0 / 30.0
        self.ctrl = usv.STAController(self.cfg.get('sta_options', {}))
        self.zeta, self.wn = float(self.exp.get('zeta', 1.0)), float(self.exp.get('wn', 1.0))
        self.ref = ReferenceModel(self.zeta, self.wn)

        self.io = IO(self, self.cfg, COLUMNS)
        self.io.add_pool(self.arena)
        self.io.publish_markers()
        self.create_timer(1.0, self.io.publish_markers)

        self.leader = None                  # (x, y, psi) pool frame, psi unwrapped
        self.t_leader = None
        topic = self.exp.get('leader_topic', '/blueROV/odom/reference')
        self.create_subscription(Odometry, topic, self._leader_cb, 10)

        self.rows = []
        self.t0 = None
        self.prev_t = None
        self.psi_u = None
        self.finished = False
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(f'{self.name} ({self.tag}): leader {topic}, zeta {self.zeta}, wn {self.wn} rad/s, '
                               f'duration {"Ctrl+C" if self.duration <= 0 else f"{self.duration:.0f} s"}; '
                               f'output {self.out}')

    def _leader_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        x, y, psi = self.io.pf.to_pool(p.x, p.y, usv.yaw_of(q))
        x0, x1, y0, y1 = self.arena
        if not (x0 <= x <= x1 and y0 <= y <= y1):
            self.get_logger().warn('leader outside the arena: reference clamped to its border', throttle_duration_sec=2.0)
        x, y = min(max(x, x0), x1), min(max(y, y0), y1)
        ref_psi = self.leader[2] if self.leader is not None else (self.io.odom[2] if self.io.odom else 0.0)
        psi = ref_psi + usv.wrap(psi - ref_psi)                           # unwrapped
        self.leader = (x, y, psi)
        self.t_leader = time.monotonic()

    def tick(self):
        if self.finished or self.io.odom is None:
            return
        age = self.io.odom_age()
        if age > self.cfg['odom_timeout']:
            self.io.zero()
            self.get_logger().warn('no odometry: thrusters stopped', throttle_duration_sec=1.0)
            if age > self.cfg['odom_abort']:
                self.get_logger().error('no odometry: experiment aborted')
                self.finished = True
            return
        if self.leader is None:
            self.io.zero()
            self.get_logger().warn('waiting for the leader pose', throttle_duration_sec=2.0)
            return

        x, y, psi, _, _, _ = self.io.odom
        u, v, r = self.io.nu
        now = time.monotonic()

        if self.t0 is None and not self.io.ready():
            return
        if self.t0 is None:
            self.t0 = self.prev_t = now
            self.psi_u = psi
            lpsi = self.leader[2]
            self.ref.reset(np.array([x, y, lpsi + usv.wrap(psi - lpsi)]))   # filter starts at the USV pose
            self.ctrl.reset()
            d = math.hypot(x - self.leader[0], y - self.leader[1])
            self.get_logger().info(f'start: leader {100 * d:.0f} cm away')

        t = now - self.t0
        if 0.0 < self.duration < t:
            self.get_logger().info(f'{self.tag} finished')
            self.finished = True
            return
        if now - self.t_leader > self.timeout:
            self.get_logger().warn(f'no leader pose for {now - self.t_leader:.1f} s: holding the last one',
                                   throttle_duration_sec=2.0)

        dt_step = self.dt if self.prev_t == now else min(max(now - self.prev_t, 1e-3), 0.1)
        self.prev_t = now
        self.psi_u += usv.wrap(psi - usv.wrap(self.psi_u))

        etad, detad, ddetad = self.ref.step(np.array(self.leader), dt_step)
        mu, _, tau_actual, e, s, w_used = self.ctrl.step((x, y, psi), (u, v, r), etad, detad, ddetad, dt_step)
        self.io.command(mu)
        self.io.reference(etad[0], etad[1], etad[2], detad[0], detad[1], detad[2])

        xa, ya, pa = self.leader
        row = [t, x, y, self.psi_u, u, v, r, etad[0], etad[1], etad[2], e[0], e[1], e[2],
               s[0], s[1], s[2], w_used[0], w_used[1], w_used[2], 0.0, 0.0, 0.0,
               tau_actual[0], tau_actual[1], tau_actual[2], mu[0], mu[1], mu[2], mu[3], xa, ya, pa]
        self.rows.append(row)
        self.io.data(row)

    def save(self):
        if not self.rows:
            return
        csv_path = self.out / f'traj_{self.tag}.csv'
        write_csv(csv_path, COLUMNS, self.rows)
        R = np.array(self.rows)
        ep = np.hypot(R[:, 10], R[:, 11])
        self.get_logger().info(f'saved {len(self.rows)} samples in {csv_path} | pos RMSE '
                               f'{100.0 * float(np.sqrt(np.mean(ep ** 2))):.2f} cm, heading RMSE '
                               f'{math.degrees(float(np.sqrt(np.mean(R[:, 12] ** 2)))):.2f} deg, '
                               f'|mu| max {float(np.abs(R[:, 25:29]).max()):.2f}')
        self.rows = []


def main():
    run(LeaderExperiment)


if __name__ == '__main__':
    main()
