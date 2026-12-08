# experimental_tools

Pool experiments with PlaDyPos. `pladypos` runs the vehicle (Arduino, IMU, cameras, Zenoh). This package runs the
experiments: it takes the vehicle to the start pose, runs the experiment, and records it.

## Install (on the vehicle and on the PC)

For `openloop` and Super-Twisting SMC (`t1`–`t3`), only `pladypos` and `experimental_tools` are needed (no CasADi or
planning repository required):

```bash
cd ~/ros2_ws/src
git clone https://github.com/BraJavSa/pladypos
git clone https://github.com/BraJavSa/experimental_tools
cd ~/ros2_ws && colcon build --packages-select pladypos experimental_tools && source install/setup.bash
```

For the flatness planning experiments (`sc1`–`sc4`), also install CasADi (`pip install --user casadi`, add
`--break-system-packages` on Ubuntu 24.04) and place `full_actuated_flatness_planning` in `~/ros2_ws/src` before
building. Without them the package still builds cleanly with `openloop` and `t1`–`t3` available.

## Experiments

Detailed documentation of the NED/FRD frames, the 6-state Fossen model-based EKF (`direct_usv_fusion.py`), and the
passive Super-Twisting SMC (`sta_experiment.py`) is in
[docs/state_estimation_and_control.md](docs/state_estimation_and_control.md).

| Name | Content |
|---|---|
| `openloop` | figure eight; the flat-output forces are applied at 30 Hz without a controller |
| `sc1` | planning and tracking without obstacles |
| `sc2` | sc1 with five virtual obstacles |
| `sc3` | sc2 with pushes at random instants (the operator pushes the vehicle) |
| `sc4` | sc2 with the heading looking at a fixed point (paper case 7; middle of the left edge of the workspace) |
| `t1` | Super-Twisting SMC (`smc_full_actuated` T1): circle with oscillating heading (150 s) |
| `t2` | Super-Twisting SMC (`smc_full_actuated` T2): figure eight with one slow heading turn (200 s) |
| `t3` | Super-Twisting SMC (`smc_full_actuated` T3): Lissajous 2:3 with oscillating heading (360 s) |

Everything is defined in `config/experiments.yaml`. Coordinates are in the pool frame: origin at corner P4, with x
along the bottom wall. The workspace covers 90 % of the area seen by the camera. The scenario of the paper is mapped
onto that workspace; the pool holds four of the five obstacles of the paper, at 70 % of their size (with the five, two
enlarged obstacles overlap and there is no corridor), and the plans run at 0.20-0.25 m/s. The planner and the controller of `sc1`–`sc4` use the model of
the vehicle (`pladypos/model_identification`, thrust $k\mu|\mu|$): `flat_core` is built with `-DUSV_PLADYPOS_POOL`,
which selects it in `full_actuated_flatness_planning/src/usv_model.hpp` (the simulations of that repository keep
their model). They are virtual: the planner avoids them, and they are added to the video in
post-production. Their positions are in the CSV `case_<n>_obstacles.csv`.

## In the pool

1. Start `pladypos` as usual (USER_GUIDE): core and Zenoh on the vehicle, and the camera server.
2. On the vehicle, go to the start pose:
   ```bash
   ros2 launch experimental_tools go_to_start.launch.py experiment:=sc2
   ```
   This uses an inverse-dynamics position controller on a smooth straight-line reference. When it prints
   `IN POSITION`, stop it with Ctrl+C.
3. On the vehicle, run the experiment:
   ```bash
   ros2 launch experimental_tools experiment.launch.py experiment:=sc2
   ```
   It ends by itself; Ctrl+C stops the thrusters. A single folder `~/experiments/sc2_<date>/` holds:
   - the CSVs, with the same files and columns as `closed_loop_sim` (`case_<n>_traj.csv`, ...; for `openloop` the
     file is `openloop.csv`; for `t1`–`t3` the file is `traj_T1.csv`–`traj_T3.csv`, compatible with
     `smc_full_actuated/tools/plot_sim.py`);
   - `bag/`, a rosbag with the odometry, IMU, thruster commands, reference, plan, markers and the data row of every
     period.
4. On the PC, watch it live in RViz: `ros2 launch experimental_tools view.launch.py`. It shows the model of the real
   vehicle (odometry), the translucent model of the reference at the current time, the whole active plan (updated
   when it replans), the initial plan, the obstacles and the pool.

Every experiment node waits until the `serial_bridge_node` is subscribed to `/usv5/pwm_out` and then sends zero
commands with `autonomous_active` for 1 s before its clock starts (`actuator_nodes`, `warmup` in the YAML). The
commands of a node that has just started are lost until the bridge discovers it: in T1 and T3 the motors did not spin
for 2.5-3 s while the reference was already moving.

## Afterwards (on the PC)

```bash
scp -r usv5:~/experiments/sc2_<date> ~/experiments/
ros2 launch experimental_tools replay.launch.py bag:=~/experiments/sc2_<date>/bag      # replay in RViz
ros2 run experimental_tools bag_to_csv.py ~/experiments/sc2_<date>/bag                  # CSV from the bag if needed
```

## Test without the vehicle

`ros2 launch experimental_tools sim.launch.py` starts a simulated vehicle (nominal model, the same topics as the real
one) and RViz. Steps 2 and 3 are then run as in the pool.
