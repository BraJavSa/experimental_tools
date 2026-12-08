#!/usr/bin/env python3
"""Super-Twisting SMC trajectory tracking in the pool (t1, t2, t3).

Implements the 3-DOF Super-Twisting Sliding Mode Controller of smc_full_actuated (one surface per DOF in the body frame)
for trajectories T1 (circle), T2 (figure eight) and T3 (Lissajous 2:3). Take the vehicle to the start pose first:

  ros2 launch experimental_tools go_to_start.launch.py experiment:=t1
  ros2 launch experimental_tools experiment.launch.py experiment:=t1

CSV output (<out_dir>/traj_T<n>.csv, centered at the trajectory center, same 29 columns as smc_full_actuated/tools/sta_sim.py):
  t,x,y,psi,u,v,r,xd,yd,psid,ex,ey,epsi,su,sv,sr,wu,wv,wr,du,dv,dr,Tu,Tv,Tr,mu1,mu2,mu3,mu4
"""
import math
import time
from pathlib import Path

import numpy as np
from rclpy.node import Node

from experimental_tools import usv
from experimental_tools.ros_io import IO, run, write_csv

COLUMNS = ['t', 'x', 'y', 'psi', 'u', 'v', 'r', 'xd', 'yd', 'psid', 'ex', 'ey', 'epsi',
           'su', 'sv', 'sr', 'wu', 'wv', 'wr', 'du', 'dv', 'dr', 'Tu', 'Tv', 'Tr', 'mu1', 'mu2', 'mu3', 'mu4']


class STAExperiment(Node):
    def __init__(self):
        super().__init__('sta_experiment')
        self.declare_parameter('experiment', 't1')
        self.declare_parameter('config', '')
        self.declare_parameter('out_dir', '')
        self.cfg = usv.load_config(self.get_parameter('config').value)
        self.name = self.get_parameter('experiment').value
        self.exp = self.cfg['experiments'][self.name]
        self.tag = str(self.exp.get('tag', self.name.upper()))
        out = self.get_parameter('out_dir').value
        self.out = Path(out) if out else usv.results_dir(self.cfg, self.name)
        self.out.mkdir(parents=True, exist_ok=True)

        self.cx, self.cy = float(self.exp['center'][0]), float(self.exp['center'][1])
        self.duration = float(self.exp.get('duration', self.exp['period']))
        self.dt = 1.0 / 30.0
        self.ctrl = usv.STAController(self.cfg.get('sta_options', {}))

        self.io = IO(self, self.cfg, COLUMNS)
        self.io.add_pool(self.cfg['pool']['arena'])
        pts = [usv.sta_trajectory(self.exp, s)[0][:2] for s in np.linspace(0.0, self.duration, 241)]
        self.io.add_line('reference', pts, (0.1, 0.1, 0.1, 0.9))
        self.io.add_pose('start', *usv.sta_start_pose(self.exp), (0.1, 0.8, 0.2, 1.0))
        self.io.plan(pts)
        self.io.publish_markers()
        self.create_timer(1.0, self.io.publish_markers)

        self.rows = []
        self.t0 = None
        self.prev_t = None
        self.psi_u = None
        self.finished = False
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(f'{self.name} ({self.tag}, {self.exp["shape"]}): {self.duration:.0f} s; output {self.out}')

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

        x, y, psi, _, _, _ = self.io.odom
        u, v, r = self.io.nu
        now = time.monotonic()

        if self.t0 is None and not self.io.ready():
            return
        if self.t0 is None:
            sx, sy, spsi = usv.sta_start_pose(self.exp)
            d = math.hypot(x - sx, y - sy)
            dp = math.degrees(usv.wrap(psi - spsi))
            self.get_logger().info(f'start: {100 * d:.1f} cm and {dp:.1f} deg from the start pose')
            if d > 0.25 or abs(dp) > 15.0:
                self.get_logger().warn('the vehicle is far from the start pose (run go_to_start first)')
            self.t0 = now
            self.prev_t = now
            self.psi_u = psi
            self.ctrl.reset()

        t = now - self.t0
        if t > self.duration:
            self.get_logger().info(f'{self.tag} finished')
            self.finished = True
            return

        dt_step = self.dt if self.prev_t == now else min(max(now - self.prev_t, 1e-3), 0.1)
        self.prev_t = now

        # Unwrap heading continuously for CSV logging
        self.psi_u += usv.wrap(psi - usv.wrap(self.psi_u))

        etad, detad, ddetad = usv.sta_trajectory(self.exp, t)
        mu, _, tau_actual, e, s, w_used = self.ctrl.step(
            (x, y, psi), (u, v, r), etad, detad, ddetad, dt_step
        )
        self.io.command(mu)
        self.io.reference(etad[0], etad[1], etad[2], detad[0], detad[1], detad[2])

        # Log centered coordinates (x - cx, y - cy) matching smc_full_actuated/tools/sta_sim.py
        row = [
            t, x - self.cx, y - self.cy, self.psi_u, u, v, r,
            etad[0] - self.cx, etad[1] - self.cy, etad[2],
            e[0], e[1], e[2],
            s[0], s[1], s[2],
            w_used[0], w_used[1], w_used[2],
            0.0, 0.0, 0.0,
            tau_actual[0], tau_actual[1], tau_actual[2],
            mu[0], mu[1], mu[2], mu[3],
        ]
        self.rows.append(row)
        self.io.data(row)

    def save(self):
        if not self.rows:
            return
        csv_path = self.out / f'traj_{self.tag}.csv'
        write_csv(csv_path, COLUMNS, self.rows)
        R = np.array(self.rows)
        ep = np.hypot(R[:, 10], R[:, 11])
        ss = R[:, 0] > 20.0
        if np.any(ss):
            rmse_cm = 100.0 * float(np.sqrt(np.mean(ep[ss] ** 2)))
            max_cm = 100.0 * float(ep[ss].max())
            hrmse_deg = math.degrees(float(np.sqrt(np.mean(R[ss, 12] ** 2))))
            self.get_logger().info(
                f'saved {len(self.rows)} samples in {csv_path} | '
                f'ss pos RMSE {rmse_cm:.2f} cm (max {max_cm:.2f} cm), '
                f'heading RMSE {hrmse_deg:.2f} deg, |mu| max {float(np.abs(R[:, 25:29]).max()):.2f}'
            )
        else:
            self.get_logger().info(f'saved {len(self.rows)} samples in {csv_path}')
        self.rows = []


def main():
    run(STAExperiment)


if __name__ == '__main__':
    main()
