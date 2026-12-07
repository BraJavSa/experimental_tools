"""Model of PlaDyPos, thruster allocation and thrust curve, pool frame and configuration of the experiments.

The model, the allocation rule and the thrust curve are the same as in full_actuated_flatness_planning/src/usv_model.hpp
(stage 2 of the identification, pladypos/config/model_params.json and thrusters_config.json).
Thruster order everywhere in this package: RF, LF, RB, LB (right front, left front, right back, left back).
"""
import ctypes
import math
import os
from pathlib import Path

import numpy as np
import yaml

# ---------------------------------------------------------------- model (positive damping coefficients)
PAR = dict(m11=28.944808, m22=38.524132, m33=1.759612, Xu=33.579519, Xuu=0.855104,
           Yv=20.406021, Yvv=15.347214, Nr=2.930326, Nrr=0.348654)
T_MAX, T_MIN = 8.349216, -4.180447          # thrust at mu = +-1 [N]
DEADZONE, THR_MIN = 0.01, 0.15               # |mu| < DEADZONE and |f| < THR_MIN give no thrust
RPOS = dict(A=1e-06, K=500.0, B=2.069822, v=0.100673, C=1.383623, M=1e-05)
RNEG = dict(A=-8.000065, K=-1e-05, B=3.501379, v=0.911514, C=0.961836, M=-1.0)
# FRD body frame (+x forward, +y right, +z down, +r clockwise): RF, LF, RB, LB
THR = [(0.325, 0.325, -45.0), (0.325, -0.325, 45.0), (-0.325, 0.325, -135.0), (-0.325, -0.325, 135.0)]
NAMES = ['RF', 'LF', 'RB', 'LB']
B = np.array([[math.cos(math.radians(a)), math.sin(math.radians(a)),
               x * math.sin(math.radians(a)) - y * math.cos(math.radians(a))] for x, y, a in THR]).T
BP = np.linalg.pinv(B)
M = np.array([PAR['m11'], PAR['m22'], PAR['m33']])


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _richards(mu, p):
    return p['A'] + (p['K'] - p['A']) / (p['C'] + math.exp(-p['B'] * (mu - p['M']))) ** (1.0 / p['v'])


def _richards_inv(T, p):
    return p['M'] - math.log(((p['K'] - p['A']) / (T - p['A'])) ** p['v'] - p['C']) / p['B']


def thrust_from_mu(mu):
    T = _richards(mu, RPOS) if mu > DEADZONE else (_richards(mu, RNEG) if mu < -DEADZONE else 0.0)
    return min(T_MAX, max(T_MIN, T))


def mu_from_thrust(f):
    if f >= THR_MIN:
        f = min(max(f, _richards(DEADZONE, RPOS)), T_MAX)
        m = _richards_inv(f, RPOS) if f < _richards(1.0, RPOS) else 1.0
    elif f <= -THR_MIN:
        f = max(min(f, _richards(-DEADZONE, RNEG) - 1e-9), T_MIN)
        m = _richards_inv(f, RNEG)
    else:
        m = 0.0
    return min(1.0, max(-1.0, m))


def allocate(tau, lam_max=0.5, eps=1e-3):
    """f = B+ tau + lambda 1 (null space): inside the limits and, if possible, out of the dead zone (usv_model.hpp)."""
    f0 = BP @ np.asarray(tau, float)
    lo, hi = T_MIN - f0.min(), T_MAX - f0.max()
    if lo > hi:
        return np.clip(f0 + 0.5 * (lo + hi), T_MIN, T_MAX), False
    base = min(max(0.0, lo), hi)
    best = None
    for lam in {base} | {THR_MIN + eps - v for v in f0} | {-THR_MIN - eps - v for v in f0}:
        if lam < lo or lam > hi or abs(lam - base) > lam_max:
            continue
        f = f0 + lam
        key = (int(np.sum((np.abs(f) > 1e-4) & (np.abs(f) < THR_MIN))), abs(lam - base))
        if best is None or key < best[0]:
            best = (key, lam)
    return f0 + best[1], True


def flat_map(psi, ds, dds):
    """sigma = (x, y, psi): (psi, dsigma, ddsigma) -> tau (body), nu."""
    c, s = math.cos(psi), math.sin(psi)
    u, v, r = ds[0] * c + ds[1] * s, -ds[0] * s + ds[1] * c, ds[2]
    du, dv, dr = dds[0] * c + dds[1] * s + r * v, -dds[0] * s + dds[1] * c - r * u, dds[2]
    P = PAR
    tau = np.array([P['m11'] * du - P['m22'] * v * r + (P['Xu'] + P['Xuu'] * abs(u)) * u,
                    P['m22'] * dv + P['m11'] * u * r + (P['Yv'] + P['Yvv'] * abs(v)) * v,
                    P['m33'] * dr + (P['m22'] - P['m11']) * u * v + (P['Nr'] + P['Nrr'] * abs(r)) * r])
    return tau, np.array([u, v, r])


def damping(nu):
    """C(nu) nu + D(nu) nu (body)."""
    u, v, r = nu
    P = PAR
    return np.array([-P['m22'] * v * r + (P['Xu'] + P['Xuu'] * abs(u)) * u,
                     P['m11'] * u * r + (P['Yv'] + P['Yvv'] * abs(v)) * v,
                     (P['m22'] - P['m11']) * u * v + (P['Nr'] + P['Nrr'] * abs(r)) * r])


def damping_passive(nu, nud):
    """C(nu) nu_d + D(nu) nu_d (Fossen / Slotine-Li passive form): keeps natural water damping stabilizing s."""
    u, v, r = nu
    ud, vd, rd = nud
    P = PAR
    return np.array([-P['m22'] * v * rd + (P['Xu'] + P['Xuu'] * abs(u)) * ud,
                     P['m11'] * u * rd + (P['Yv'] + P['Yvv'] * abs(v)) * vd,
                     (P['m22'] - P['m11']) * u * vd + (P['Nr'] + P['Nrr'] * abs(r)) * rd])


def damping_linear_part(nu, x):
    """D(nu) x (body): the damping matrix of the model evaluated at nu, applied to x."""
    u, v, r = nu
    P = PAR
    return np.array([(P['Xu'] + P['Xuu'] * abs(u)) * x[0],
                     (P['Yv'] + P['Yvv'] * abs(v)) * x[1],
                     (P['Nr'] + P['Nrr'] * abs(r)) * x[2]])


def nu_dot(nu, tau):
    return (np.asarray(tau, float) - damping(nu)) / M


# ---------------------------------------------------------------- configuration
def share_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('experimental_tools'))
    except Exception:
        return Path(__file__).resolve().parent.parent


def load_config(path=''):
    path = Path(path) if path else share_dir() / 'config' / 'experiments.yaml'
    with open(path) as f:
        return yaml.safe_load(f)


class PoolFrame:
    """Pool frame: origin and axes of the pool (x along the bottom wall), the frame of the experiments and of the CSVs.
    p_odom = o + R(th) p_pool,  psi_odom = psi_pool + th."""

    def __init__(self, cfg):
        fr = cfg['pool']['frame']
        self.o = np.array(fr['origin'], float)
        self.th = math.radians(fr['yaw_deg'])
        self.c, self.s = math.cos(self.th), math.sin(self.th)

    def to_pool(self, x, y, psi=0.0):
        dx, dy = x - self.o[0], y - self.o[1]
        return self.c * dx + self.s * dy, -self.s * dx + self.c * dy, wrap(psi - self.th)

    def to_odom(self, x, y, psi=0.0):
        return self.o[0] + self.c * x - self.s * y, self.o[1] + self.s * x + self.c * y, psi + self.th

    def vec_to_pool(self, vx, vy):
        return self.c * vx + self.s * vy, -self.s * vx + self.c * vy

    def vec_to_odom(self, vx, vy):
        return self.c * vx - self.s * vy, self.s * vx + self.c * vy


def channel_order(cfg):
    """Index in (RF, LF, RB, LB) of the thruster wired to each Arduino channel 1..4 (pladypos motor_mapping.yaml)."""
    mapping = cfg.get('motor_mapping', {1: 'RF', 2: 'LF', 3: 'RB', 4: 'LB'})
    alias = {'FR': 'RF', 'FL': 'LF', 'BR': 'RB', 'BL': 'LB'}
    order = []
    for ch in range(1, 5):
        name = str(mapping[ch]).upper()
        name = alias.get(name, name)
        order.append(NAMES.index(name))
    return order


def to_channels(cfg, mu):
    """Commands in thruster order (RF, LF, RB, LB) -> list in Arduino channel order (/usv5/pwm_out)."""
    return [float(mu[i]) for i in channel_order(cfg)]


def from_channels(cfg, data):
    out = [0.0] * 4
    for ch, i in enumerate(channel_order(cfg)):
        out[i] = float(data[ch])
    return out


def results_dir(cfg, name):
    from datetime import datetime
    root = Path(os.path.expanduser(cfg.get('output_dir', '~/experiments')))
    d = root / f'{name}_{datetime.now().strftime("%Y%m%d_%H%M%S")}'
    d.mkdir(parents=True, exist_ok=True)
    return d


# ---------------------------------------------------------------- flat_core (planner + FMPC, C interface)
class FlatCore:
    NOUT = 40

    def __init__(self, exp, arena, options=None, lib=''):
        if not lib:
            from ament_index_python.packages import get_package_prefix
            lib = os.path.join(get_package_prefix('experimental_tools'), 'lib', 'experimental_tools', 'libflat_core.so')
        self.L = ctypes.CDLL(lib)
        D, I, P = ctypes.c_double, ctypes.c_int, ctypes.c_void_p
        dp = ctypes.POINTER(ctypes.c_double)
        self.L.fc_create.restype = P
        self.L.fc_create.argtypes = [dp, I, dp, I, dp, I, dp]
        self.L.fc_set.argtypes = [P, ctypes.c_char_p, D]
        self.L.fc_start.argtypes = [P, D, D, D, dp]
        self.L.fc_step.argtypes = [P, D, dp, dp]
        self.L.fc_plan_points.argtypes = [P, D, dp, I]
        self.L.fc_corridor.argtypes = [P, dp, I]
        self.L.fc_message.argtypes = [P]
        self.L.fc_message.restype = ctypes.c_char_p
        self.L.fc_destroy.argtypes = [P]

        def arr(rows, n):
            a = np.ascontiguousarray(np.array(rows, float).reshape(-1, n) if rows else np.zeros((0, n)))
            return a, a.ctypes.data_as(dp), a.shape[0]
        self._keep = []
        wp, pw, nw = arr(exp['waypoints'], 2)
        ci, pc, nc = arr(exp.get('circles', []), 3)
        re, pr, nr = arr(exp.get('rectangles', []), 5)
        ar = np.ascontiguousarray(np.array(arena, float))
        self._keep += [wp, ci, re, ar]
        self.h = self.L.fc_create(pw, nw, pc, nc, pr, nr, ar.ctypes.data_as(dp))
        for k, v in (options or {}).items():
            if not self.L.fc_set(self.h, k.encode(), float(v)):
                raise KeyError(f'unknown flat_core option {k}')
        self._dp = dp
        self.out = np.zeros(self.NOUT)
        self.meas = np.zeros(6)

    def start(self, x, y, psi):
        info = np.zeros(3)
        ok = self.L.fc_start(self.h, x, y, psi, info.ctypes.data_as(self._dp))
        return bool(ok), info

    def step(self, t, x, y, psi, vx, vy, r):
        self.meas[:] = (x, y, psi, vx, vy, r)
        self.L.fc_step(self.h, t, self.meas.ctypes.data_as(self._dp), self.out.ctypes.data_as(self._dp))
        return self.out

    def plan_points(self, ds=0.25, max_pts=4000):
        buf = np.zeros(2 * max_pts)
        n = self.L.fc_plan_points(self.h, ds, buf.ctypes.data_as(self._dp), max_pts)
        return buf[:2 * n].reshape(-1, 2)

    def corridor(self, max_rows=2000):
        buf = np.zeros(4 * max_rows)
        n = self.L.fc_corridor(self.h, buf.ctypes.data_as(self._dp), max_rows)
        return buf[:4 * n].reshape(-1, 4)

    def message(self):
        return self.L.fc_message(self.h).decode()

    def __del__(self):
        try:
            self.L.fc_destroy(self.h)
        except Exception:
            pass


# ---------------------------------------------------------------- open-loop figure eight (tools/flat_openloop_8.py)
def figure_eight(xc, yc, Ax, Ay, period, laps, ramp, dt):
    """Gerono lemniscate x = xc + Ax sin(th), y = yc + Ay sin(2 th) with quintic start and stop ramps; heading along
    the tangent. Returns t, sigma (3 x n), dsigma, ddsigma."""
    w = 2 * np.pi / period
    Tr = ramp
    Tc = laps * period - Tr
    T = Tc + 2 * Tr
    t = np.arange(0.0, T + 1e-9, dt)

    def rmp(x):
        return x ** 3 * (10 - 15 * x + 6 * x ** 2)

    def g(tt):
        return np.where(tt < Tr, rmp(np.clip(tt / Tr, 0, 1)), np.where(tt > Tr + Tc, rmp(np.clip((T - tt) / Tr, 0, 1)), 1.0))
    fine = np.linspace(0, T, int(T / 1e-3) + 1)
    thd_f = w * g(fine)
    th_f = np.concatenate([[0.0], np.cumsum(0.5 * (thd_f[1:] + thd_f[:-1]) * np.diff(fine))])
    th = np.interp(t, fine, th_f)
    thd = w * g(t)
    thdd = np.gradient(thd, t)
    x1, x2, x3 = Ax * np.cos(th), -Ax * np.sin(th), -Ax * np.cos(th)
    y1, y2, y3 = 2 * Ay * np.cos(2 * th), -4 * Ay * np.sin(2 * th), -8 * Ay * np.cos(2 * th)
    x, y = xc + Ax * np.sin(th), yc + Ay * np.sin(2 * th)
    dx, dy = x1 * thd, y1 * thd
    ddx, ddy = x2 * thd ** 2 + x1 * thdd, y2 * thd ** 2 + y1 * thdd
    psi = np.unwrap(np.arctan2(y1, x1))
    n2 = x1 ** 2 + y1 ** 2
    k1 = (x1 * y2 - y1 * x2) / n2
    k2 = (x1 * y3 - y1 * x3) / n2 - 2 * (x1 * y2 - y1 * x2) * (x1 * x2 + y1 * y2) / n2 ** 2
    dpsi, ddpsi = k1 * thd, k2 * thd ** 2 + k1 * thdd
    return t, np.vstack([x, y, psi]), np.vstack([dx, dy, dpsi]), np.vstack([ddx, ddy, ddpsi])


def openloop_schedule(e, dt=1.0 / 30.0):
    """Commands of the open-loop test: flat map -> allocation -> thrust curve. Returns t, S, dS, ddS, F (thrust that
    the command produces), MU (commands), TAU (planned forces)."""
    t, S, dS, ddS = figure_eight(e['center'][0], e['center'][1], e['Ax'], e['Ay'], e['period'], e['laps'], e['ramp'], dt)
    n = len(t)
    F, MU, TAU = np.zeros((4, n)), np.zeros((4, n)), np.zeros((3, n))
    for k in range(n):
        TAU[:, k], _ = flat_map(S[2, k], dS[:, k], ddS[:, k])
        f, _ = allocate(TAU[:, k])
        MU[:, k] = [mu_from_thrust(v) for v in f]
        F[:, k] = [thrust_from_mu(m) for m in MU[:, k]]
    return t, S, dS, ddS, F, MU, TAU


# ---------------------------------------------------------------- Super-Twisting SMC (smc_full_actuated: T1..T3)
def sta_trajectory(exp, t):
    """Analytic reference eta_d, deta_d, ddeta_d in the pool frame for STA-SMC experiments (T1, T2, T3)."""
    cx, cy = float(exp['center'][0]), float(exp['center'][1])
    Ax, Ay = float(exp['Ax']), float(exp['Ay'])
    T = float(exp['period'])
    w = 2.0 * math.pi / T
    shape = str(exp['shape']).lower()

    if shape == 'circle':                       # T1: circle, heading oscillating slowly
        R = Ay
        x = cx + R * math.cos(w * t)
        dx = -R * w * math.sin(w * t)
        ddx = -R * (w ** 2) * math.cos(w * t)
        y = cy + R * math.sin(w * t)
        dy = R * w * math.cos(w * t)
        ddy = -R * (w ** 2) * math.sin(w * t)
        Ap = float(exp.get('psi_amp', math.pi / 4.0))
        wp = 2.0 * math.pi / float(exp.get('psi_period', 60.0))
        p = Ap * math.sin(wp * t)
        dp = Ap * wp * math.cos(wp * t)
        ddp = -Ap * (wp ** 2) * math.sin(wp * t)
    elif shape == 'figure8':                    # T2: figure eight, one slow heading turn per lap
        x = cx + Ax * math.sin(w * t)
        dx = Ax * w * math.cos(w * t)
        ddx = -Ax * (w ** 2) * math.sin(w * t)
        y = cy + Ay * math.sin(2.0 * w * t)
        dy = 2.0 * Ay * w * math.cos(2.0 * w * t)
        ddy = -4.0 * Ay * (w ** 2) * math.sin(2.0 * w * t)
        p, dp, ddp = w * t, w, 0.0
    elif shape == 'lissajous':                  # T3: Lissajous 2:3, heading oscillating slowly
        x = cx + Ax * math.sin(2.0 * w * t)
        dx = 2.0 * Ax * w * math.cos(2.0 * w * t)
        ddx = -4.0 * Ax * (w ** 2) * math.sin(2.0 * w * t)
        y = cy + Ay * math.sin(3.0 * w * t)
        dy = 3.0 * Ay * w * math.cos(3.0 * w * t)
        ddy = -9.0 * Ay * (w ** 2) * math.sin(3.0 * w * t)
        Ap = float(exp.get('psi_amp', math.pi / 3.0))
        p = Ap * math.sin(w * t)
        dp = Ap * w * math.cos(w * t)
        ddp = -Ap * (w ** 2) * math.sin(w * t)
    else:
        raise ValueError(f'unknown STA trajectory shape: {shape}')

    return (np.array([x, y, p], dtype=float),
            np.array([dx, dy, dp], dtype=float),
            np.array([ddx, ddy, ddp], dtype=float))


def sta_start_pose(exp):
    """Start pose (x, y, psi) in the pool frame for an STA experiment: eta_d(0) + start_offset."""
    eta0, _, _ = sta_trajectory(exp, 0.0)
    off = exp.get('start_offset', [0.0, 0.0, 0.0])
    return float(eta0[0] + off[0]), float(eta0[1] + off[1]), wrap(float(eta0[2] + off[2]))


class STAController:
    """Super-Twisting Sliding Mode Controller (one surface per DOF in the body frame).

    e = eta_d - eta (heading wrapped),  eps = J^T e,  nu_d = J^T deta_d + Lambda eps,  s = nu - nu_d
    gamma = dnu_d - K1 |s|^(1/2) sgn(s) + w,   dw = -K2 sgn(s),   tau = M gamma + C(nu) nu + D(nu) nu
    Uses optional smooth boundary layer tanh(s / phi_s), proportional thrust scaling, and conditional anti-windup
    for robustness against real-world camera velocity lag (~300 ms) and thruster dynamics.
    """

    def __init__(self, opt=None):
        opt = opt or {}
        self.lam = np.asarray(opt.get('lam', [0.55, 0.50, 1.00]), dtype=float)
        self.k1 = np.asarray(opt.get('k1', [0.16, 0.14, 0.45]), dtype=float)
        self.k2 = np.asarray(opt.get('k2', [0.045, 0.040, 0.15]), dtype=float)
        self.w_max = np.asarray(opt.get('w_max', [0.25, 0.25, 0.80]), dtype=float)
        self.phi_s = float(opt.get('phi_s', 0.09))
        self.kappa = float(opt.get('kappa', 0.90))
        self.tau_alpha = float(opt.get('tau_alpha', 0.22))
        # scale of the damping feedforward D(nu) J^T deta_d (the feedback part D(nu) Lambda eps is not scaled).
        # T1 (Dec 2026): w cancelled 69-83 % of that feedforward in every axis and run, i.e. at these low commands the
        # vehicle needs 20-30 % of the identified damping (model identified at full thrust only).
        self.ff_damping = np.asarray(opt.get('ff_damping', [1.0, 1.0, 1.0]), dtype=float)
        self.w = np.zeros(3, dtype=float)
        self.tau_filt = None

    def reset(self):
        self.w[:] = 0.0
        self.tau_filt = None

    def step(self, eta, nu, eta_d, deta_d, ddeta_d, dt):
        """Compute one control step. Returns mu (4,), f_actual (4,), tau_actual (3,), e (3,), s (3,), w_used (3,)."""
        eta = np.asarray(eta, dtype=float)
        nu = np.asarray(nu, dtype=float)
        e = np.asarray(eta_d, dtype=float) - eta
        e[2] = wrap(e[2])

        c, sp = math.cos(eta[2]), math.sin(eta[2])
        J = np.array([[c, -sp, 0.0], [sp, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)
        Jt = J.T
        r = nu[2]
        S = np.array([[0.0, -r, 0.0], [r, 0.0, 0.0], [0.0, 0.0, 0.0]], dtype=float)

        eps = Jt @ e
        nud = Jt @ deta_d + self.lam * eps
        s = nu - nud
        edot = deta_d - J @ nu
        epsdot = Jt @ edot - S @ eps
        dnud = Jt @ ddeta_d - S @ (Jt @ deta_d) + self.lam * epsdot

        sgn = np.tanh(s / self.phi_s) if self.phi_s > 0.0 else np.sign(s)
        w_used = self.w.copy()
        gamma = dnud - self.k1 * (np.sqrt(np.abs(s)) * sgn) + w_used
        nu_ff = Jt @ deta_d
        tau = M * gamma + damping_passive(nu, nud) - damping_linear_part(nu, (1.0 - self.ff_damping) * nu_ff)

        # Gentle low-pass on generalized forces to suppress 0.6 Hz velocity-noise jitter
        if 0.0 < self.tau_alpha < 1.0:
            self.tau_filt = tau.copy() if self.tau_filt is None else (
                (1.0 - self.tau_alpha) * self.tau_filt + self.tau_alpha * tau
            )
            tau = self.tau_filt.copy()

        # Proportional thrust-spread limiting preserves force direction under saturation
        f0 = BP @ tau
        spread = float(f0.max() - f0.min())
        lim = self.kappa * (T_MAX - T_MIN)
        scaled = spread > lim
        if scaled:
            tau = tau * (lim / spread)

        # Smooth minimum-norm allocation (no discontinuous deadzone-jumping lambda flips)
        f0 = BP @ tau
        f_cmd = np.clip(f0, T_MIN, T_MAX)
        ok_alloc = bool(np.all((f0 >= T_MIN) & (f0 <= T_MAX)))
        mu = np.array([mu_from_thrust(v) for v in f_cmd], dtype=float)
        f_actual = np.array([thrust_from_mu(m) for m in mu], dtype=float)
        tau_actual = B @ f_actual

        # Conditional integration (anti-windup): pause w update when saturated
        is_sat = scaled or (not ok_alloc) or bool(np.any(np.abs(mu) >= 0.98))
        if not is_sat:
            self.w = np.clip(self.w - self.k2 * sgn * dt, -self.w_max, self.w_max)
        return mu, f_actual, tau_actual, e, s, w_used
