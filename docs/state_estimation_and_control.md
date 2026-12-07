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

## 2. 12-State Fossen Model-Based EKF with delayed camera fusion (`direct_usv_fusion.py` on `rawfie`)

### Why
The model and the gyro predict the motion; the camera only corrects it. Two effects seen in T1 (Dec 2026) motivate
the design:
- **Camera latency.** The AprilTag pose arrives about 90 ms after the image. Fused at its arrival time, it pulls the
  estimate back along the path in every frame (corrections of 1–16 mm per step at 0.145 m/s).
- **Model mismatch.** The camera corrections pushed the estimate forward by 0.013 m/s on average: the vehicle moves
  faster than the identified model predicts. The STA drives $s = \hat\nu - \nu_d \to 0$ with that biased velocity and
  keeps a position error of bias$/\lambda$; in T1 the vehicle ran 4.1 cm ahead of the reference on average.

### State Vector & Dynamics
$$x = \begin{bmatrix} x & y & \psi & u & v & r & b_r & d_u & d_v & d_r & b_{ax} & b_{ay} \end{bmatrix}^T$$

- **Prediction (sub-steps $\le$ 20 ms):**
  $$\dot{\eta} = J(\psi)\nu, \qquad M\dot{\nu} + C(\nu)\nu + D(\nu)\nu = \tau(\mu) + M d, \qquad \dot{b}_r = 0, \qquad \dot d = 0$$
  $\tau(\mu) = B f(\mu)$ from `/usv5/pwm_out` through the Richards thrust curve; $\tau = 0$ if the PWM is silent for
  $> 0.5$ s. $d$ (random walk, $|d| \le (0.6, 0.6, 1.5)$) absorbs model mismatch, current and tether forces.
- $Q = \operatorname{diag}(10^{-4}, 10^{-4}, 10^{-4}, q_{vel}, q_{vel}, 0.02, 2\cdot10^{-4}, q_{dist}, q_{dist}, 10 q_{dist}, 2\cdot10^{-5}, 2\cdot10^{-5})$
  with the ROS parameters `q_vel` = `q_dist` = 0.004: velocities follow the model (observer ~0.75 Hz) and $d$ adapts
  in a few seconds. `q_vel:=0.03 q_dist:=0.0003` gives a camera-weighted velocity (observer ~1.1 Hz) and a slow $d$.
- **Dropout protection:** without camera for $> 1.5$ s the prediction pauses and re-initializes on the next tag
  (keeping $b_r$).

### Measurement Updates (Joseph Form)
1. **Gyro (`/usv5/imu/data`):** $z = r + b_r$, $R_r = 0.01^2$. The IMU orientation gives roll/pitch only (its yaw
   does not follow the gyro in the pool, magnetometer).
   **Accelerometer** (`use_accel`, off): $z = (\dot u - rv,\ \dot v + ru) + b_a$ against the model accelerations
   $+ d$. In T1 the hull pitch and roll put 3–6 times more gravity than real acceleration into $a_x, a_y$ near
   0.4 Hz, so it needs gravity compensation before it can be used.
2. **AprilTag (`/usv5/visual_odom`):** $[x, y, \psi]$, $R_{\text{cam}} = \operatorname{diag}(0.010^2, 0.010^2, 0.020^2)$,
   jump gate 1.2 m. The pose is fused **at the instant of the image**: `visual_tag_estimator.py` stamps it with the
   image header; the filter rewinds to that instant (history of 1 s), fuses, and replays the gyro and thrust inputs
   received since then. If the stamp is not within $[0, 0.6]$ s of the arrival, arrival $-$ `camera_delay` (0.08 s)
   is used. Every 10 s the node logs the camera rate, the measured delay, $b_r$ and $d$.

Second T1 run (new EKF, $\phi_s = 0.06$): the along-track bias went from −4.1 to −1.2 cm and the position RMS from
6.2 to 4.9 cm, but a 0.4 Hz oscillation appeared in surge and yaw (gyro: $r$ amplitude 0.008 → 0.022 rad/s), with RF
and RB crossing zero every cycle. The yaw-rate estimate is the gyro in both filters, so the larger controller gain of
$\phi_s = 0.06$ is the main suspect: $\phi_s$ is back to 0.09. The simulation below does not reproduce that
oscillation.

Closed-loop simulation of T1 (plant 15 % more thrust and 20 % less damping than the model, current, camera 25 Hz with
55 % detections and 60–120 ms delay, gyro bias 0.02 rad/s), same STA gains:

| | old EKF | new EKF |
|---|---|---|
| position estimate error | 16 mm | 4.5 mm |
| velocity noise (u, v) | 0.010, 0.013 m/s | 0.004, 0.005 m/s |
| along-track mean error | −3.8 cm | −1.1 cm (−0.7 with $\phi_s = 0.06$) |
| tracking RMS | 4.5 cm | 2.6 cm (2.0 with $\phi_s = 0.06$) |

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
