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
