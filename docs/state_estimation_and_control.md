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
  $Q = \operatorname{diag}(0.002,\ 0.002,\ 0.002,\ 0.12,\ 0.12,\ 0.25,\ 0.005)$.
- **Dropout protection:** if visual odometry is absent for $> 1.5\ \text{s}$, prediction pauses (no unbounded
  dead-reckoning drift) and re-initializes cleanly on the next valid tag detection.

### Measurement Updates (Joseph Form)
1. **IMU (`/usv5/imu/data`, 100 Hz):** measures $z_{\text{imu}} = r + b_r$ with $R_r = 0.015^2\ (\text{rad/s})^2$;
   online bias estimation reduces real gyro bias residuals from $-0.083\ \text{rad/s}$ to $-0.0001\ \text{rad/s}$.
2. **Overhead AprilTag (`/usv5/visual_odom`, 25 Hz):** updates $[x, y, \psi]^T$ with
   $R_{\text{cam}} = \operatorname{diag}(0.015^2,\ 0.015^2,\ 0.025^2)$ and wrapped angle innovation
   $\operatorname{wrap}(\psi_{\text{cam}} - \psi)$. Single-frame jumps $> 1.2\ \text{m}$ are rejected as outliers.

Offline validation on real pool data with injected 300 ms camera dropouts every 2 s:
- Runtime: **0.048 ms/step**
- Position RMSE across dropouts: **0.54 cm**
- Peak sway velocity glitches reduced from **0.765 m/s → 0.248 m/s**

---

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
- Trajectories (camera `.202`, centered at `[3.376, 3.360]`): `t1` (circle, 85 s), `t2` (figure-8, 115 s), `t3`
  (Lissajous 2:3, 200 s).
