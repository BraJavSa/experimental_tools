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

### Why a model-based EKF with online gyro bias?
Overhead camera streams can experience brief ~200–300 ms hiccups every few seconds, and the IMU gyro can exhibit
slow bias shifts ($\sim 0.08\ \text{rad/s}$). With finite-difference velocity estimates, hiccups inject velocity spikes,
and an unmodeled gyro bias tricks the sliding surface $s_r = r - (r_d + \lambda_r e_\psi)$ into holding a steady
heading offset. The 7-state EKF bridges camera dropouts smoothly using the real vehicle dynamics and estimates the
gyro yaw-rate bias $b_r$ online from camera heading.

### State Vector & Dynamics
$$x = \begin{bmatrix} x & y & \psi & u & v & r & b_r \end{bmatrix}^T$$

- **Prediction (30 Hz + on every measurement with exact $\Delta t$):**
  $$\dot{\eta} = J(\psi)\nu, \qquad M\dot{\nu} + C(\nu)\nu + D(\nu)\nu = \tau(\mu), \qquad \dot{b}_r = 0$$
  where $\tau(\mu) = B f(\mu)$ maps the live thruster commands `/usv5/pwm_out` through the asymmetric Richards thrust
  curve (`thrusters_config.json`) and identified 9-parameter Fossen model (`model_params.json`). If `/usv5/pwm_out` is
  silent for $> 0.5\ \text{s}$, $\tau = 0$ is used (natural water damping).
- **Covariance propagation:** analytical Jacobian $F = I + \frac{\partial f}{\partial x}\Delta t$,
  $P \leftarrow F P F^T + Q \Delta t$ with
  $Q = \operatorname{diag}(q_{pos},\ q_{pos},\ q_{psi},\ q_{vel},\ q_{vel},\ 0.25,\ q_{bias})$ (ROS parameters):
  `q_pos` 0.0005, `q_psi` 0.0001, `q_vel` 0.12, `q_bias` 0.0005 (first T1 run: 0.002, 0.002, 0.12, 0.005);
  `damping_scale` `[0.30, 0.30, 0.25]` scales the identified damping (see section 3).
  The heading follows the integrated gyro (it matches the camera heading within 0.004–0.014 rad over a run once the
  bias is removed) and the camera corrects it; the position is smoothed mildly. `q_vel` stays high: a model-weighted
  velocity lags 45° instead of 25° at 0.4 Hz, which is where the vehicle oscillated in runs 2 and 3.
- **Dropout protection:** if visual odometry is absent for $> 1.5\ \text{s}$, prediction pauses (no unbounded
  dead-reckoning drift) and re-initializes cleanly on the next valid tag detection.

### Measurement Updates (Joseph Form)
1. **IMU (`/usv5/imu/data`, 100 Hz):** measures $z_{\text{imu}} = r + b_r$ with $R_r = 0.015^2\ (\text{rad/s})^2$;
   online bias estimation reduces real gyro bias residuals from $-0.083\ \text{rad/s}$ to $-0.0001\ \text{rad/s}$.
2. **Overhead AprilTag (`/usv5/visual_odom`, 25 Hz):** updates $[x, y, \psi]^T$ with
   $R_{\text{cam}} = \operatorname{diag}(r_{pos}^2,\ r_{pos}^2,\ r_{psi}^2)$ with `r_cam_pos` 0.020 and `r_cam_psi` 0.030 (first run: 0.015, 0.025) and wrapped angle innovation
   $\operatorname{wrap}(\psi_{\text{cam}} - \psi)$. Single-frame jumps $> 1.2\ \text{m}$ are rejected as outliers.

Offline validation on real pool data with injected 300 ms camera dropouts every 2 s:
- Runtime: **0.048 ms/step**
- Position RMSE across dropouts: **0.54 cm**
- Peak sway velocity glitches reduced from **0.765 m/s → 0.248 m/s**

---

### Delayed-fusion variant (experimental, `direct_usv_fusion_delayed.py`, not deployed)
12 states (adds the model disturbance $d$ and accelerometer biases), camera fused at the image stamp with rewind and
replay. T1 runs in Dec 2026:

| run | filter | $\phi_s$ | pos RMS | along-track mean | heading RMS | gyro 0.6–2 Hz |
|---|---|---|---|---|---|---|
| 1 | 7-state (this section) | 0.09 | 6.2 cm | −4.1 cm | 0.014 rad | 0.022 rad/s |
| 2 | delayed | 0.06 | 4.9 cm | −1.2 cm | 0.016 rad | 0.034 rad/s |
| 3 | delayed | 0.09 | 6.1 cm | −1.4 cm | 0.041 rad | 0.087 rad/s |

It removed the along-track bias but the vehicle oscillated (0.4 Hz in surge, ~1 Hz in yaw; the gyro confirms the
motion), which the closed-loop simulation does not reproduce. Back to the 7-state filter until the camera topic is
recorded. Findings that hold for both filters:
- the AprilTag pose arrives ~80–90 ms after the image (heading lag of the 7-state estimate vs the integrated gyro);
- the gyro bias changes between runs (≈0 in run 2, −0.05 rad/s in run 3) and $b_r$ tracks it;
- the IMU yaw does not follow the gyro (magnetometer), and $a_x, a_y$ carry 3–6 times more gravity (hull pitch and
  roll) than real acceleration near 0.4 Hz;
- without tag for > 1.5 s the estimate freezes; it is no longer published then, so the controller stops the thrusters
  (run 3: 1.5 s gap, 11 cm jump on re-acquisition while the controller pushed on the frozen pose).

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
- `ff_damping`: `[0.30, 0.30, 0.25]`: scale of the damping feedforward $D(\nu)J^\top\dot\eta_d$ only (the feedback part
  $D(\nu)\Lambda\varepsilon$ and the gains are unchanged); `[1, 1, 1]` = identified model.

### Model mismatch at low thrust (T1, Dec 2026)
The model was identified with the thrusters at full command ($|\mu| = 1$); in T1 they work at $|\mu| \approx 0.1$–$0.4$.
With $s \approx 0$ the integral term satisfies $M w \approx (c - 1) D(\nu)\nu_{ff}$: a fit over four runs gives
$c = 0.29, 0.27, 0.21$ (u, v, r; $R^2$ 0.81–0.99), i.e. the vehicle needs 20–30 % of the identified damping
(or, equivalently in steady state, more thrust than the curve gives). Consequences: $w$, a slow body-frame
integrator, had to hold ~3 N that rotate relative to the hull, so $s$ stayed at ~0.019 m/s across the path (constant
cross-track error 3.3 cm); and the EKF, with the same damping, predicted too little speed (vehicle ~4 cm ahead).
Corrections: `ff_damping` here and `damping_scale` `[0.30, 0.30, 0.25]` in `direct_usv_fusion.py`. In the closed-loop
simulation with a plant at 20–50 % of the damping (or 2–3.5× the thrust) the position RMS drops from 5.5–7.9 cm to
1.2–2.5 cm; each correction alone gives about half of that. A new identification at low commands would replace both.
- Trajectories (camera `.202`, centered at `[3.376, 3.360]`): `t1` (circle, 85 s), `t2` (figure-8, 115 s), `t3`
  (Lissajous 2:3, 200 s).
