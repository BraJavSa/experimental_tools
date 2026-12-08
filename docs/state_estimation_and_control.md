# State Estimation (Fossen EKF) & Control (Passive STA-SMC)

Technical reference of the localization filter (`pladypos/src/python_nodes/direct_usv_fusion.py` running on `rawfie`) and
the Super-Twisting Sliding Mode Controller (`experimental_tools/experimental_tools/usv.py` + `src/sta_experiment.py`
running on `usv5`).

---

## 1. Coordinate Conventions (NED / FRD)

Everything across sensors, estimation, allocation and control follows the standard marine convention (Fossen):

| Frame | Axes | Positive rotation |
|---|---|---|
| Inertial (`odom` & pool frame) — **NED** | $+x$ North/forward, $+y$ East/right, $+z$ Down | $+\psi$ clockwise (turning right) |
| Body (`usv5_odom` / `real/base_link`) — **FRD** | $+x$ Forward, $+y$ Right (starboard), $+z$ Down | $+r$ clockwise (turning right) |

- **Camera → `odom`:** the overhead camera optical frame already has $+z$ pointing down into the pool ($+x$ right in
  image, $+y$ down in image), so `camera -> odom` is a pure translation $(0, 0, +5.1\ \text{m})$ with identity rotation.
- **AprilTag → FRD body:** $R_{\text{ned,frd}} = R_{\text{cam,tag}} R_x(\pi)$, giving quaternion
  $(w, x, y, z) \mapsto (-x, w, z, -y)$ and rejecting inverted detections ($z_{\text{dot}} \le 0$).
- **IMU (`driver_imu.py` + `imu_filter_madgwick`):** native FRD (`az ≈ -1 g` at rest, $+g_z$ clockwise) with
  `world_frame: 'ned'`.
- **Thruster matrix $B$ (FRD, order `RF, LF, RB, LB`):**
  - `RF`: $(+0.325, +0.325)$, $\alpha = -45^\circ$, moment arm $-0.4596\ \text{m}$
  - `LF`: $(+0.325, -0.325)$, $\alpha = +45^\circ$, moment arm $+0.4596\ \text{m}$
  - `RB`: $(-0.325, +0.325)$, $\alpha = -135^\circ$, moment arm $+0.4596\ \text{m}$
  - `LB`: $(-0.325, -0.325)$, $\alpha = +135^\circ$, moment arm $-0.4596\ \text{m}$

---

## 2. 7-State Fossen Model-Based EKF (`direct_usv_fusion.py` on `rawfie`)

### Sensors and what each one gives
| Source | Rate | Measures | Quality (identification and validation bags, Dec 2026) |
|---|---|---|---|
| Overhead camera + AprilTag (`/usv5/visual_odom`) | 25 Hz | $x, y, \psi$ | white noise 2 mm and 0.005–0.008 rad; arrives **~0.09 s** after the image (detection); dropouts of 0.2–1 s |
| Gyroscope (`/usv5/imu/data`) | 100 Hz | $r + b_r$ | white noise 0.002–0.007 rad/s; bias $b_r$ drifts between −0.06 and +0.05 rad/s **within** a run (random walk $2$–$3\times10^{-5}$ (rad/s)$^2$/s) |
| Thruster commands (`/usv5/pwm_out`) + model | 30 Hz | $\dot\nu$ | identified model (`pladypos/model_identification`): acceleration error PSD $\approx 1\times10^{-3}$ (u, v) and $0.04$ (r) |

Not used: the IMU quaternion yaw (magnetometer, does not follow the gyro) and the accelerometer ($a_x, a_y$ carry
3–6 times more gravity from hull pitch and roll than real acceleration near 0.4 Hz).

### Why this fusion
- **Model in the prediction.** The camera alone gives velocity only by differentiation (noisy, and frozen during
  dropouts). The identified model driven by the commands predicts $\nu$ between frames and through dropouts. With the
  new identification (thrust $f = k_\pm\mu|\mu|$, low-command experiments) the model is accurate in the operating
  range, so the velocity process noise is set from the measured model error ($q_{vel} = 0.002$, twice the measured
  PSD) instead of the previous 0.12, which had been needed only because the old model (identified at full command)
  was 3–4 times wrong in damping at low commands (`damping_scale`/`ff_damping` patches, now removed).
- **Gyro for the heading, camera for its bias.** The heading follows the integrated gyro; the camera heading only
  removes the slowly drifting bias, which is a state ($b_r$, $q_{bias}$ from the measured random walk).
- **Delayed camera innovation.** The tag pose is ~0.09 s old. Using it as current makes the estimate lag the vehicle
  (heading error ~$r\cdot 0.09$). The innovation is computed against the estimate stored at the image time and applied
  to the current state (state history of ~1 s): $\tilde z = z_{cam} - h(\hat x(t_{img}))$, $\hat x(t) \leftarrow
  \hat x(t) + K\tilde z$. The delay is measured per frame (image stamp, same clock as the filter). This is stable only
  with a low gain: with the old tuning ($q_{vel}$ 0.12) the same correction is unstable even with the right delay
  (position error 12 cm in the replay), while with the new one it tolerates an assumed delay 0.04 s too long and
  diverges at 0.08 s too long (a shorter assumed delay is always safe). This is probably why the earlier 12-state
  delayed variant (`direct_usv_fusion_delayed.py`, high gain, not used) oscillated in the water.

### State vector & dynamics
$$x = \begin{bmatrix} x & y & \psi & u & v & r & b_r \end{bmatrix}^T, \qquad
\dot{\eta} = J(\psi)\nu, \quad M\dot{\nu} + C(\nu)\nu + D(\nu)\nu = B f(\mu), \quad \dot b_r = w_b$$
with $f_i = k_+\mu_i|\mu_i|$ ($\mu_i\ge 0$), $k_-\mu_i|\mu_i|$ ($\mu_i<0$), $k_+ = 8.49$ N, $k_- = 4.22$ N, and the
parameters of `pladypos/config/model_params.json`. Prediction at 30 Hz and at every measurement with the exact
$\Delta t$; $\tau = 0$ if `/usv5/pwm_out` is silent for > 0.5 s. Covariance: $F = I + \frac{\partial f}{\partial x}\Delta t$,
$P \leftarrow FPF^T + Q\Delta t$.

### Noise parameters (ROS parameters)
| | value | from |
|---|---|---|
| `q_pos` | $5\times10^{-4}$ | position process noise (small: the position follows the velocity) |
| `q_psi` | $1\times10^{-4}$ | heading follows the integrated gyro |
| `q_vel` | $0.002$ | 2 × measured model acceleration error PSD (u, v) |
| `q_r` | $0.04$ | measured model error PSD (r) |
| `q_bias` | $3\times10^{-5}$ | measured gyro bias random walk |
| `r_cam_pos` | $0.010$ m | 5 × camera white noise (tag and tilt errors are correlated) |
| `r_cam_psi` | $0.010$ rad | camera heading noise |
| `r_gyro` | $0.007$ rad/s | gyro white noise |
| `camera_delay_comp`, `camera_delay_sec` | true, 0.09 s | per-frame delay from the image stamp; 0.09 s if the stamp is invalid |
| `bias_gate`, `bias_persist` | 3σ, 1 sample | gyro innovation beyond the gate (the model predicts r) is a bias step: the bias variance is inflated so the step goes to $b_r$, not to $r$ |

Camera lost for > 1.5 s: prediction stops and the estimate is no longer published (the controller stops the
thrusters); re-initialization on the next tag. Jumps > 1.2 m in one frame are rejected.

### Gyro bias steps (T1 run 5)
In T1 run 5 the gyro offset jumped by 0.05–0.1 rad/s at a few instants and stayed (the torque reacts only afterwards,
so the vehicle did not turn). With a slow bias ($q_{bias}$ from the random walk) the step went into $r$: spike in the
estimated yaw rate, torque spike of the controller, heading excursions up to 0.1 rad while the camera brought the bias
back. Since the model predicts $r$, a gyro innovation beyond 3σ is a bias step: $P_{b_r b_r} \mathrel{+}= \tilde z^2$
before the update. Replay with injected steps (0.05–0.1 rad/s): yaw-rate error 0.020 → 0.013 rad/s (validation) and
0.013 → 0.009 rad/s (identification); no change without steps.

### Output, camera loss and IMU faults (T1-T3 and sc1, Dec 2026)
From the bags of T1-T3 (they record the raw tag pose `/usv5/camera_pose`, so the filter is replayed offline; the
replay reproduces the recorded odometry within 1 mm):
- **Planar output.** The orientation carried the roll/pitch of the IMU filter (10-15 deg in T1, up to 140 deg in T3)
  and the vehicle shook in RViz. The pose is now yaw only, in `/usv5/odometry/filtered` and in the TF
  `odom -> usv5_odom`, with the covariance of the filter.
- **Fixed rate.** It published on its 30 Hz timer and on every camera frame (intervals of 14-47 ms). It now publishes
  only at `publish_rate` (50 Hz). On a uniform grid the estimate jitters 1.4-2.7 mm above 1 Hz (camera 1.5-2.2 mm),
  so the tuning is kept.
- **Camera loss.** It froze and stopped publishing after 1.5 s, so the controller stopped the thrusters. It now
  keeps predicting with the model, the commands and the gyro for `visual_timeout_sec` (3 s) and keeps publishing; then
  it stops and re-initializes at the next tag. Replay with removed camera intervals (T1, T2): 1.5-2 cm after 1 s, 3-5 cm
  after 2 s, 7-9 cm after 3 s.
- **IMU faults.** In T3 the IMU stream was corrupted for the whole run (accelerometer without gravity on z, pitch rate
  -17 rad/s, yaw rate flat) and the filter used it: the estimated yaw rate correlated 0.23 with the camera. Samples
  with |a| farther than 2 m/s^2 from gravity, |a_z| < 7 m/s^2 or roll/pitch rates above 1.5 rad/s are now ignored
  (camera + model only, with an error in the log). Replay of T3: yaw-rate error 0.12 -> 0.038 rad/s, heading error
  0.032 -> 0.011 rad.

### Offline evaluation (replay of the bags)
`direct_usv_fusion.FossenEKF` replayed on the identification and validation bags (vehicle clock) and compared with a
zero-phase reconstruction of the true motion (camera with its delay removed, heading from the integrated gyro
corrected by the camera below 0.15 Hz). The replay of the deployed configuration reproduces the odometry recorded on the
vehicle (1.24 vs 1.25 cm), so the replay is representative. RMS errors:

| configuration | run | position | heading | $u$ | $v$ | $r$ |
|---|---|---|---|---|---|---|
| deployed (old model, `damping_scale`, $q_{vel}$ 0.12) | identification | 1.25 cm | 0.032 rad | 0.014 m/s | 0.009 m/s | 0.012 rad/s |
| new model and noise, no delay compensation | identification | 1.25 cm | 0.031 rad | 0.012 m/s | 0.008 m/s | 0.010 rad/s |
| **new model and noise, delay compensation (0.10 s)** | identification | **0.32 cm** | **0.005 rad** | 0.012 m/s | 0.008 m/s | 0.007 rad/s |
| deployed | validation | 1.19 cm | 0.028 rad | 0.015 m/s | 0.017 m/s | 0.020 rad/s |
| new model and noise, no delay compensation | validation | 1.14 cm | 0.028 rad | 0.016 m/s | 0.015 m/s | 0.012 rad/s |
| **new model and noise, delay compensation (0.10 s)** | validation | **0.62 cm** | **0.006 rad** | 0.016 m/s | 0.015 m/s | 0.009 rad/s |

Most of the previous position and heading error was the camera delay, not noise. Sensitivity to the assumed delay
(validation): 0.06 s 0.61 cm / 0.010 rad, 0.08 s 0.55 cm / 0.005 rad, 0.12 s 0.94 cm / 0.012 rad, 0.14 s 1.75 cm /
0.018 rad, 0.18 s diverges. On `rawfie` the delay is measured per frame from the image stamp, so the assumed delay
equals the real one.

### Text for the paper (summary)
The pose of PlaDyPos is estimated by an extended Kalman filter that fuses the AprilTag pose from the overhead camera
(25 Hz, about 90 ms of processing delay), the yaw rate of the gyroscope (100 Hz) and the identified model driven by the
thruster commands. The state contains the pose, the body velocities and the gyroscope bias, which drifts by up to
0.1 rad/s during a run. The process noise of the velocities is taken from the acceleration error of the identified
model, and the camera innovation is computed against the estimate at the time of the image and applied to the current
state, which removes the lag due to the camera delay.

**Applied commands.** In T1 and T3 the commands were on `pwm_out` for 2.4-2.7 s before the motors spun (IMU vibration flat, camera at rest), and the model "accelerated" the vehicle to 0.15 m/s while the camera saw 0.02 m/s. Both runs show the experiment node stalled 0.36-0.46 s right before the motors started, which points to the DDS discovery between the new node and `serial_bridge_node` finishing late. The fusion now feeds the model with `/usv5/motor_feedback` (what the Arduino writes to the ESCs, 30 Hz) and falls back to `pwm_out` when there is no feedback. In the T1 replay the estimated speed stays at 0.02 m/s until the motors start. The experiments record `motor_feedback` and warn when it differs from the commands for more than 0.5 s.

Measured against the raw camera, the EKF position has no lag (0-10 ms) and the velocity lags 0.2-0.3 s. Raising `q_vel` cuts that lag by only 40 ms and doubles the velocity noise, so the tuning was kept.

**Camera corrections spread over 0.3 s** (`correction_blend`). Away from camera gaps the output already moves less than the camera (1.1-1.4 mm against 1.8-2.2 mm above 1.5 Hz); the visible "vibration" were the corrections when the camera comes back after a gap (T1: 22 gaps > 0.15 s in 84 s, steps up to 74 mm in one 20 ms sample). The filter is corrected at once, but the published state converges to it with a 0.3 s time constant; the predicted motion passes without delay. T1/T2 replay: vibration above 1.5 Hz 4.1/1.9 -> 1.3/0.5 mm, largest step 74/33 -> 9/5 mm, error against the camera 5.4/2.5 -> 7.0/3.7 mm. `correction_blend:=0` restores the former output.

**Model of the estimation.** The fusion reads its own model, `pladypos/config/estimation_model.json` (its defaults are the same values), and no longer `model_params.json`, which stays the model of the controllers. It is the best approximation of the motion, not a physical model: theta and the thrust curves with free exponents fitted together, f = 3.98 mu^1.19 forward and 3.00 |mu|^1.29 N reverse, min(m11, m22) = 25 kg. In the T1/T2 replay, with camera: position 14.1/4.0 mm and velocity 23.8/13.6 mm/s (stage 2: 16.3/6.6 mm, 27.6/17.2 mm/s); without camera after 3 s: 4.6/4.5 cm (stage 2: 8.8/7.2; physical stage 3 with k mu|mu|: 9.7/8.8). T1 and T2 were part of the fit. `identify.py` writes this file after each identification (the physical model, k mu|mu|, goes to `model.json`). The identification itself does not use this output: it works on the raw camera pose and the gyro.

## 3. Passive Super-Twisting SMC (`usv.py` + `sta_experiment.py` on `usv5`)

### Control Law (Fossen / Slotine–Li Passive Form)
Given reference $(\eta_d, \dot{\eta}_d, \ddot{\eta}_d)$ in the pool frame:
$$e = \eta_d - \eta, \qquad \varepsilon = J(\psi)^T e, \qquad \nu_d = J(\psi)^T \dot{\eta}_d + \Lambda \varepsilon, \qquad s = \nu - \nu_d$$
$$\dot{\nu}_d = J(\psi)^T \ddot{\eta}_d - S(r) J(\psi)^T \dot{\eta}_d + \Lambda \dot{\varepsilon}$$
$$\gamma = \dot{\nu}_d - K_1 |s|^{1/2} \tanh(s / \phi_s) + w, \qquad \dot{w} = -K_2 \tanh(s / \phi_s)$$
$$\tau = M \gamma + C(\nu)\nu_d + D(\nu)\nu_d$$

**Why $C(\nu)\nu_d + D(\nu)\nu_d$ instead of $C(\nu)\nu + D(\nu)\nu$?**
Evaluating damping at $\nu_d$ instead of $\nu$ leaves the natural hydrodynamic drag $-D(\nu)s$ on the closed-loop error
dynamics, guaranteeing passivity and preventing negative effective damping / runaway yaw spin when the modeled damping
($N_r / m_{33} \approx 1.67\ \text{s}^{-1}$) exceeds the real damping or under sensor lag.

### Practical Safeguards
- **Gentle force filter:** $\tau \leftarrow (1 - \alpha)\tau_{\text{prev}} + \alpha \tau$ (`tau_alpha = 0.22`).
- **Continuous minimum-norm allocation:** $f = \operatorname{clip}(B^+ \tau, T_{\min}, T_{\max})$ without discontinuous
  null-space deadzone jumping (eliminates 5 Hz thruster zero-crossing chatter).
- **Proportional spread scaling & conditional anti-windup:** scales $\tau$ proportionally if thrust spread exceeds
  $\kappa (T_{\max} - T_{\min})$ (`kappa = 0.90`) and pauses $w$ integration while saturated.

### Tuned Parameters (`config/experiments.yaml`)
- `lam`: `[0.55, 0.50, 1.00]`
- `k1`: `[0.16, 0.14, 0.45]`
- `k2`: `[0.045, 0.040, 0.15]`
- `w_max`: `[0.25, 0.25, 0.80]`
- `phi_s`: `0.09`, `kappa`: `0.90`, `tau_alpha`: `0.22`

### Model
Identified model and thrust model of `pladypos/model_identification` (Dec 2026, low-command experiments;
`experimental_tools/usv.py`). It replaces the model identified at full command, for which the controller needed
`ff_damping` [0.30, 0.30, 0.25] and the filter `damping_scale` (the integral term cancelled 69-83 % of the damping
feedforward in T1); both patches are removed.
- Trajectories (camera `.202`, centered at `[3.376, 3.360]`): `t1` (circle, 85 s), `t2` (figure-8, 115 s), `t3`
  (Lissajous 2:3, 200 s).
