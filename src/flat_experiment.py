#!/usr/bin/env python3
"""Flatness-based planning and tracking in the pool (sc1-sc4).

The planner (minimum-jerk QP in the safe corridor of the virtual obstacles) and the tracking loop (FMPC, flatness-based
observer, event-triggered replanning, online heading adjustment) are those of full_actuated_flatness_planning
(library flat_core), with the options of the simulated cases. The initial plan starts from the measured pose, so take
the vehicle to the start pose first (go_to_start.launch.py experiment:=sc1).

  ros2 launch experimental_tools experiment.launch.py experiment:=sc1

Output folder (pool frame, same files and columns as closed_loop_sim plus t_end, the end time of the active plan, so
the tools of the paper read it directly):
  case_<n>_traj.csv, case_<n>_replan.csv, case_<n>_timing.csv, case_<n>_plans.csv, case_<n>_obstacles.csv,
  case_<n>_corridor.csv, case_<n>_summary.csv
"""
import math
import time
from pathlib import Path

import numpy as np
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from experimental_tools import usv
from experimental_tools.ros_io import IO, LATCHED, run, write_csv, obstacle_clearance

COLUMNS = ['t', 'x', 'y', 'psi', 'u', 'v', 'r', 'f1', 'f2', 'f3', 'f4', 'xr', 'yr', 'psir', 'exact', 'dhx', 'dhy',
           'dwx', 'dwy', 'jxr', 'jyr', 'tffu', 'tffv', 'tffr', 'tu', 'tv', 'tr',
           'mu1', 'mu2', 'mu3', 'mu4', 'vxr', 'vyr', 'rr', 'dhr', 'mpc_ms', 'replan', 'replan_ms', 'dev', 'psi_dl', 't_end']


class FlatExperiment(Node):
    def __init__(self):
        super().__init__('flat_experiment')
        self.declare_parameter('experiment', 'sc1')
        self.declare_parameter('config', '')
        self.declare_parameter('out_dir', '')
        self.declare_parameter('max_start_dist', 0.30)
        self.declare_parameter('vfrac', -1.0)     # > 0: overrides flat_options vfrac (fraction of the top surge speed)
        self.cfg = usv.load_config(self.get_parameter('config').value)
        self.name = self.get_parameter('experiment').value
        self.exp = self.cfg['experiments'][self.name]
        self.case = self.exp.get('case', 0)
        out = self.get_parameter('out_dir').value
        self.out = Path(out) if out else usv.results_dir(self.cfg, self.name)
        self.out.mkdir(parents=True, exist_ok=True)
        self.opt = dict(self.cfg.get('flat_options', {}))
        self.opt.update(self.exp.get('flat_options', {}))      # options of this experiment
        vf = float(self.get_parameter('vfrac').value)
        if vf > 0.0:
            self.opt['vfrac'] = vf
        self.get_logger().info(f"vfrac = {self.opt.get('vfrac', 0.0)} (fraction of the top surge speed for the initial durations)")
        self.poi = self.exp.get('poi')                          # heading looks at this point (x, y) of the pool frame
        if self.poi:
            self.opt.update(poi=1, poi_x=self.poi[0], poi_y=self.poi[1])
        self.core = usv.FlatCore(self.exp, self.cfg['pool']['arena'], self.opt)
        self.io = IO(self, self.cfg, COLUMNS)
        # heading reference of the active plan for flat_paper_plotter.py: [t_0, ..., t_n, psi_0, ..., psi_n]
        self.psi_pub = self.create_publisher(Float64MultiArray, self.cfg['topics'].get('plan_heading', '/usv5/experiment/plan_heading'), LATCHED)
        self.io.add_pool(self.cfg['pool']['arena'])
        self.io.add_obstacles(self.exp, inflate=self.opt.get('rr', 0.5) + self.opt.get('margin', 0.15))
        self.io.add_points('waypoints', self.exp['waypoints'], (0.1, 0.6, 0.2, 1.0))
        if self.poi:
            self.io.add_points('point_of_interest', [self.poi], (0.9, 0.1, 0.6, 1.0), size=0.20)
        self.io.publish_markers()
        self.create_timer(1.0, self.io.publish_markers)
        self.dt = 1.0 / 30.0
        self.t0 = None
        self.finished = False
        self.version = 0
        self.plan_done = False
        self.rows, self.replans, self.timing, self.plans = [], [], [], []
        self.info0 = None
        self.t_stale = None
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(f'{self.name}: {len(self.exp["waypoints"])} waypoints, '
                               f'{len(self.exp.get("circles", [])) + len(self.exp.get("rectangles", []))} obstacles; output {self.out}')

    def start(self):
        x, y, psi = self.io.odom[:3]
        w0 = self.exp['waypoints'][0]
        d = math.hypot(x - w0[0], y - w0[1])
        if d > self.get_parameter('max_start_dist').value:
            self.get_logger().error(f'the vehicle is {d:.2f} m from the start: run go_to_start first')
            self.finished = True
            return
        ok, info = self.core.start(x, y, psi)
        if not ok:
            self.get_logger().error(self.core.message())
            self.finished = True
            return
        self.info0 = info
        self.get_logger().info(f'initial plan: {info[0]:.1f} s, {info[1]:.1f} ms (start {100 * d:.1f} cm from the waypoint)')
        self.t0 = time.monotonic()

    def tick(self):
        if self.finished or self.io.odom is None:
            return
        if self.t0 is None and not self.io.ready():
            return
        if self.t0 is None:
            self.start()
            if self.t0 is None:
                return
        t = time.monotonic() - self.t0
        age = self.io.odom_age()
        if age > self.cfg['odom_timeout']:
            self.io.zero()
            self.get_logger().warn('no odometry: thrusters stopped', throttle_duration_sec=1.0)
            if age > self.cfg['odom_abort']:
                self.get_logger().error('no odometry: experiment aborted')
                self.finished = True
            return
        x, y, psi, vx, vy, r = self.io.odom
        out = self.core.step(t, x, y, psi, vx, vy, r)
        mu = out[21:25]
        self.io.command(mu)
        # ---- logging (same columns as closed_loop_sim) and topics
        u, v, rb = self.io.nu
        row = [t, x, y, out[35], u, v, rb, *out[17:21], out[0], out[1], out[2], out[34], out[25], out[26], 0.0, 0.0,
               out[9], out[10], *out[11:14], *out[14:17], *mu, out[3], out[4], out[5], out[27], out[28], out[30], out[31],
               out[32], out[36], out[39]]
        self.rows.append(row)
        self.io.data(row)
        self.io.reference(out[0], out[1], out[2], out[3], out[4], out[5])
        self.timing.append((t, out[28]))
        if out[30] != 0:
            self.replans.append((t, int(out[30] == 1), out[31], out[32]))
            if out[30] == 1:
                self.get_logger().info(f'replanned in {out[31]:.1f} ms (deviation {100 * out[32]:.0f} cm)')
            elif out[30] == -1:
                self.get_logger().warn(self.core.message())
        if int(out[38]) != self.version:
            self.version = int(out[38])
            pts = self.core.plan_points()
            self.io.plan(pts)
            tp, pp = self.core.psi_ref()
            self.psi_pub.publish(Float64MultiArray(data=[float(v) for v in np.r_[tp, pp]]))
            self.plans += [(t, px, py) for px, py in pts[::2]]
            if self.version == 1:
                self.io.add_line('initial_plan', pts, (0.3, 0.3, 0.3, 0.6), 0.015)
                self.io.publish_markers()
        if not self.plan_done and t >= out[39] > 0:
            self.plan_done = True
            self.get_logger().info(f'plan finished at {t:.1f} s: holding the last waypoint for '
                                   f'{self.opt.get("hold_after", 15.0):.0f} s, then the experiment saves and stops')
        if out[37] > 0:
            self.get_logger().info('experiment finished')
            self.finished = True

    def save(self):
        if not self.rows:
            return
        p = self.out / f'case_{self.case}'
        R = np.array(self.rows)
        write_csv(f'{p}_traj.csv', COLUMNS, self.rows)
        write_csv(f'{p}_replan.csv', ['t', 'ok', 'ms_total', 'dev'], self.replans)
        write_csv(f'{p}_timing.csv', ['t', 'mpc_ms'], self.timing)
        write_csv(f'{p}_plans.csv', ['t_act', 'x', 'y'], self.plans)
        obs = []
        for i, (cx, cy, rad) in enumerate(self.exp.get('circles', [])):
            obs.append((i, rad, cx, cy))
        k0 = len(self.exp.get('circles', []))
        for j, (cx, cy, a, b, th) in enumerate(self.exp.get('rectangles', [])):
            c, s = math.cos(th), math.sin(th)
            for uu, vv in ((-a / 2, -b / 2), (a / 2, -b / 2), (a / 2, b / 2), (-a / 2, b / 2)):
                obs.append((k0 + j, 0.0, cx + c * uu - s * vv, cy + s * uu + c * vv))
        write_csv(f'{p}_obstacles.csv', ['id', 'R', 'vx', 'vy'], obs)
        write_csv(f'{p}_corridor.csv', ['seg', 'nx', 'ny', 'b'], self.core.corridor().tolist())
        ok = [rp for rp in self.replans if rp[1] == 1 or rp[1] == 0]
        ms = [rp[2] for rp in ok if rp[2] > 0]
        clear = min((obstacle_clearance(self.exp, xx, yy) for xx, yy in R[:, 1:3]), default=math.inf)
        err = np.hypot(R[:, 1] - R[:, 11], R[:, 2] - R[:, 12])
        summ = [('plan_initial_ms', self.info0[1]), ('plan_T_s', self.info0[0]),
                ('mpc_mean_ms', float(np.mean(R[:, 35]))), ('mpc_p95_ms', float(np.percentile(R[:, 35], 95))),
                ('mpc_max_ms', float(np.max(R[:, 35]))), ('control_period_ms', 1e3 * self.dt),
                ('replan_n', len(ms)), ('replan_ok', sum(1 for rp in self.replans if rp[1] == 1)),
                ('replan_fail', sum(1 for rp in self.replans if rp[1] == 0 and rp[2] > 0)),
                ('replan_mean_ms', float(np.mean(ms)) if ms else 0.0), ('replan_max_ms', float(np.max(ms)) if ms else 0.0),
                ('dev_max_m', float(np.max(R[:, 38]))), ('track_err_max_m', float(np.max(err))),
                ('hull_min_m', clear - self.opt.get('rr', 0.5) if math.isfinite(clear) else 0.0), ('t_end_s', float(R[-1, 0]))]
        if self.poi:   # pointing error after the initial turn (first 10 s excluded), as closed_loop_sim
            m = R[:, 0] >= 10.0
            e = np.abs((np.arctan2(self.poi[1] - R[m, 2], self.poi[0] - R[m, 1]) - R[m, 3] + np.pi) % (2 * np.pi) - np.pi)
            if e.size:
                summ += [('poi_err_mean_deg', float(np.degrees(e.mean()))), ('poi_err_max_deg', float(np.degrees(e.max())))]
        write_csv(f'{p}_summary.csv', ['key', 'value'], summ)
        self.get_logger().info(f'saved {len(self.rows)} samples in {self.out}')
        self.rows = []


def main():
    run(FlatExperiment)


if __name__ == '__main__':
    main()
