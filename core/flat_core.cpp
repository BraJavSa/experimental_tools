// flat_core: the planner (QP in the safe corridor) and the tracking loop (FMPC + flatness-based observer +
// event-triggered replanning + online heading adjustment) of full_actuated_flatness_planning, driven by MEASUREMENTS.
//
// It is the loop of src/closed_loop_sim.cpp of that repository with the same default options (cases 1-3 and the point of
// interest of case 7), without the
// simulated plant: every control period the caller gives the measured pose and velocity, and receives the thrusts.
//
// It is built as a shared library with a plain C interface (loaded from Python with ctypes), because the CasADi pip
// wheel uses the old C++ ABI (_GLIBCXX_USE_CXX11_ABI=0) and cannot share C++ objects with rclcpp / rclpy.
#include "planner.hpp"
#include "usv_model.hpp"
#include "mpc.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

using namespace usvqp;
using namespace usv;

namespace {

struct Opt {   // defaults of closed_loop_sim (cases 1-3)
  double tube = 0.20, minint = 1.0, delay = 0.10;          // replanning trigger [m], minimum interval [s], anchor delay [s]
  double qp = 2.0, qv = 0.5, rw = 1.0, qpsi = 0.2, vpsi = 0.08, kappa = 1.0; int Nmpc = 30;
  double l1 = 4.0, l2 = 4.0;                               // flatness-based observer (poles of s^2 + l1 s + l2)
  double chi_max = 0.70, psi_chimax = 0.60, vnom = 0.37, rampa = 0.04, rampw = 0.0; int scp = 2, rampsplit = 1;
  int psiadj = 1, pdist = 0;
  double rr = 0.50, margin = 0.15;
  double hold_after = 15.0;                                // the experiment ends this long after the end of the plan [s]
  // time budget of one replanning (stops the retries that stretch the durations when thrust is short). closed_loop_sim:
  // 20 ms on the laptop; one retry takes ~30 ms on the vehicle (sc2, Dec 2026), so 20 ms allowed only the first try
  double replan_ms = 20.0;
  int poi = 0; double poi_x = 0.0, poi_y = 0.0;            // heading looks at a fixed point (closed_loop_sim --poi x,y)
  // heading weight of the FMPC: closed_loop_sim uses (plan speed / vpsi)^2 (free heading when the plan is slow or has
  // ended). In the pool the yaw model is poor and the free heading drifted (sc1, Dec 2026: 0.9 rad after the end).
  double wpsi_min = 0.0;                                   // lower bound of the weight (0: as closed_loop_sim)
  int hold_end = 0;                                        // 1: full weight on the final heading after the end
  // where the plan nearly stops (|v| < 0.04 m/s, sharp corners) the heading of the velocity is held and then jumps
  // (sc2 in the pool: 2 rad at waypoint 3); psi_blend > 0 replaces the hold by a quintic transition from the heading
  // psi_blend seconds before the slow interval to the heading psi_blend seconds after it (0: as closed_loop_sim)
  double psi_blend = 0.0;
  // last leg (towards the final waypoint): the heading of the velocity is ill-defined while the plan slows down to
  // stop, so it is replaced by a fixed heading, the direction from the second-to-last to the last waypoint, computed
  // once in fc_start and never recomputed (also after replanning); quintic transition at the start of the leg
  int psi_last = 0; int last_wp = -1; double psi_end = 0.0;
  // vfrac > 0: the nominal speed of the initial durations is vfrac x the top surge speed of the model at the thruster
  // limits (vnom is then ignored); the plan is stretched only if it asks for more thrust than chi_max allows
  double vfrac = 0.0;
};

struct PsiRef {   // heading reference sampled at 30 Hz (same as closed_loop_sim)
  double t0 = 0, dt = 1.0 / 30; std::vector<double> s, d1, d2;
  double eval(double t, int d) const {
    if (s.empty()) return 0.0;
    double x = (t - t0) / dt; if (x < 0) x = 0; double xm = double(s.size() - 1); if (x > xm) x = xm;
    size_t i = std::min(size_t(x), s.size() - 2 > 0 ? s.size() - 2 : 0); double f = x - double(i); const auto& v = d == 0 ? s : (d == 1 ? d1 : d2);
    if (d > 0 && t > t0 + xm * dt) return 0.0;
    return v[i] * (1 - f) + v[std::min(i + 1, v.size() - 1)] * f;
  }
};

// heading of the velocity of the plan with analytic derivatives, held where |v| < 0.04 m/s, joined to the current
// heading reference by a quintic transition of blendT seconds (closed_loop_sim, 'rumbo' mode)
// point of interest (closed_loop_sim --poi): psi = atan2(poi - p(t)) along the plan (goal after its end), unwrapped,
// blended from the current heading; derivatives by finite differences
PsiRef build_psi_poi(const Plan& A, double ts, double psi_now, double blendT, double px, double py) {
  PsiRef R; R.t0 = ts; const double dt = R.dt; double tend = A.t0 + A.total() + 25.0;
  int n = int((tend - ts) / dt) + 2; R.s.assign(n, psi_now); R.d1.assign(n, 0.0); R.d2.assign(n, 0.0);
  for (int i = 0; i < n; ++i) {
    double tt = ts + i * dt - A.t0; Vec2 p = tt >= A.total() ? A.eval(A.total(), 0) : A.eval(std::max(0.0, tt), 0);
    double h = std::atan2(py - p[1], px - p[0]);
    if (i == 0) h += 2 * M_PI * std::round((psi_now - h) / (2 * M_PI)); else { double d = h - R.s[i - 1]; h = R.s[i - 1] + (d - 2 * M_PI * std::round(d / (2 * M_PI))); }
    R.s[i] = h;
  }
  const double d0 = psi_now - R.s[0];
  for (int i = 0; i < n; ++i) { double x = std::min(1.0, i * dt / blendT); double sm = x * x * x * (10 - 15 * x + 6 * x * x); R.s[i] += d0 * (1 - sm); }
  for (int i = 0; i < n; ++i) { int a = std::max(0, i - 1), b = std::min(n - 1, i + 1); R.d1[i] = (R.s[b] - R.s[a]) / ((b - a) * dt); }
  for (int i = 0; i < n; ++i) { int a = std::max(0, i - 1), b = std::min(n - 1, i + 1); R.d2[i] = (R.d1[b] - R.d1[a]) / ((b - a) * dt); }
  return R;
}

PsiRef build_psi(const Plan& A, double ts, double psi_now, double blendT, const Opt& o) {
  if (o.poi) return build_psi_poi(A, ts, psi_now, blendT, o.poi_x, o.poi_y);
  const double gap_blend = o.psi_blend;
  PsiRef R; R.t0 = ts; const double dt = R.dt; double tend = A.t0 + A.total() + 25.0;
  int n = int((tend - ts) / dt) + 2; R.s.assign(n, psi_now); R.d1.assign(n, 0.0); R.d2.assign(n, 0.0);
  std::vector<double> h(n, 0.0), hr(n, 0.0), hrd(n, 0.0); std::vector<char> ok(n, 0); int j0 = -1;
  for (int i = 0; i < n; ++i) {
    double tt = ts + i * dt - A.t0; if (tt > A.total()) break;
    Vec2 v = A.eval(std::max(0.0, tt), 1), a = A.eval(std::max(0.0, tt), 2), jk = A.eval(std::max(0.0, tt), 3);
    const double sp2 = v[0] * v[0] + v[1] * v[1];
    if (sp2 > 0.04 * 0.04) {
      ok[i] = 1; h[i] = std::atan2(v[1], v[0]); if (j0 < 0) j0 = i;
      const double cr = v[0] * a[1] - v[1] * a[0], va = v[0] * a[0] + v[1] * a[1];
      hr[i] = cr / sp2; hrd[i] = (v[0] * jk[1] - v[1] * jk[0]) / sp2 - 2.0 * cr * va / (sp2 * sp2);
    }
  }
  if (j0 < 0) return R;
  for (int i = 0; i < j0; ++i) h[i] = h[j0];
  for (int i = 1; i < n; ++i) { if (!ok[i] && i > j0) h[i] = h[i - 1]; else if (i > j0 || i < j0) { double d = h[i] - h[i - 1]; d -= 2 * M_PI * std::round(d / (2 * M_PI)); h[i] = h[i - 1] + d; } }
  { double k = std::round((psi_now - h[0]) / (2 * M_PI)); for (auto& x : h) x += 2 * M_PI * k; }
  for (int i = 0; i < n; ++i) { R.s[i] = h[i]; R.d1[i] = ok[i] ? hr[i] : 0.0; R.d2[i] = ok[i] ? hrd[i] : 0.0; }
  if (gap_blend > 0.0) {   // slow intervals between two moving parts: quintic transition instead of hold + jump
    const int w = int(gap_blend / dt);
    for (int i = j0 + 1; i < n; ++i) {
      if (ok[i] || !ok[i - 1]) continue;
      int e = i; while (e < n && !ok[e]) ++e;
      if (e >= n) break;                                   // slow until the end of the plan: keep the hold
      const int a = std::max(j0, i - 1 - w), b = std::min(n - 1, e + w);
      const double ha = R.s[a], hb = R.s[b], T = (b - a) * dt;
      for (int k = a; k <= b; ++k) {
        const double x = (k - a) * dt / T, sm = x * x * x * (10 - 15 * x + 6 * x * x);
        R.s[k] = ha + (hb - ha) * sm;
        R.d1[k] = (hb - ha) * 30 * x * x * (1 - x) * (1 - x) / T;
        R.d2[k] = (hb - ha) * 60 * x * (1 - x) * (1 - 2 * x) / (T * T);
      }
      i = b;
    }
  }
  if (o.psi_last && o.last_wp > 0) {   // fixed heading on the last leg
    double tl = 0.0; size_t k = 0;
    for (; k < A.T.size() && A.wp[k] < o.last_wp; ++k) tl += A.T[k];
    if (k < A.T.size()) {
      const int il = std::max(0, int(std::ceil((A.t0 + tl - ts) / dt - 1e-9)));
      if (il < n) {
        const double hl = R.s[il];
        const double he = o.psi_end + 2 * M_PI * std::round((hl - o.psi_end) / (2 * M_PI));
        const double Tb = std::min(o.psi_blend > 0.0 ? o.psi_blend : 2.0, 0.5 * (A.total() - tl));
        const int nb = il == 0 ? 0 : std::max(1, int(Tb / dt));
        for (int i = il; i < n; ++i) {
          const int j = i - il;
          if (j < nb) {
            const double T = nb * dt, x = double(j) / nb, sm = x * x * x * (10 - 15 * x + 6 * x * x);
            R.s[i] = hl + (he - hl) * sm;
            R.d1[i] = (he - hl) * 30 * x * x * (1 - x) * (1 - x) / T;
            R.d2[i] = (he - hl) * 60 * x * (1 - x) * (1 - 2 * x) / (T * T);
          } else { R.s[i] = he; R.d1[i] = 0.0; R.d2[i] = 0.0; }
        }
      }
    }
  }
  const double d0 = psi_now - R.s[0];
  for (int i = 0; i < n; ++i) {
    const double t = i * dt; if (t >= blendT) break;
    const double x = t / blendT, sm = x * x * x * (10 - 15 * x + 6 * x * x);
    const double dsm = 30 * x * x * (1 - x) * (1 - x) / blendT, ddsm = 60 * x * (1 - x) * (1 - 2 * x) / (blendT * blendT);
    R.s[i] += d0 * (1 - sm); R.d1[i] -= d0 * dsm; R.d2[i] -= d0 * ddsm;
  }
  return R;
}

double ms_since(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

struct Core {
  Opt o; Params prm; std::vector<Obstacle> obs; std::vector<Vec2> W;
  std::unique_ptr<Planner> pl; std::unique_ptr<usvmpc::FlatMPC> mpc; usvmpc::Params mp; Alloc AL;
  Plan A, Pn; PsiRef psi, psiN; bool pend = false; double t_act = 0, last_replan = -1e9, psi_dl = 0.0;
  bool started = false; double psi_meas = 0.0, umax = 0.0;  // unwrapped measured heading; top surge speed (vfrac)
  V3 sdh{0, 0, 0}, dsg{0, 0, 0}, dhat{0, 0, 0}; bool obs_init = false;
  int plan_version = 0; std::string msg;
};

}  // namespace

extern "C" {

// ---------------------------------------------------------------- creation
// wp: n_wp x 2 (the first waypoint is replaced by the measured start in fc_start); circ: n_circ x 3 (x, y, R);
// rect: n_rect x 5 (cx, cy, a, b, theta [rad], absolute orientation of side a); arena: xmin, xmax, ymin, ymax.
void* fc_create(const double* wp, int n_wp, const double* circ, int n_circ, const double* rect, int n_rect, const double* arena) {
  auto* c = new Core();
  for (int i = 0; i < n_wp; ++i) c->W.push_back({wp[2 * i], wp[2 * i + 1]});
  for (int i = 0; i < n_circ; ++i) c->obs.push_back({circ[3 * i], circ[3 * i + 1], circ[3 * i + 2]});
  for (int i = 0; i < n_rect; ++i) {
    const double* r = rect + 5 * i; const double cs = std::cos(r[4]), sn = std::sin(r[4]);
    Obstacle o{r[0], r[1], 0.0};
    for (auto [u, v] : {std::pair{-r[2] / 2, -r[3] / 2}, std::pair{r[2] / 2, -r[3] / 2}, std::pair{r[2] / 2, r[3] / 2}, std::pair{-r[2] / 2, r[3] / 2}})
      o.V.push_back({r[0] + cs * u - sn * v, r[1] + sn * u + cs * v});
    c->obs.push_back(o);
  }
  c->prm.xmin = arena[0]; c->prm.xmax = arena[1]; c->prm.ymin = arena[2]; c->prm.ymax = arena[3];
  return c;
}

// options by name (before fc_start); returns 0 if the name is unknown
int fc_set(void* h, const char* key, double v) {
  auto* c = static_cast<Core*>(h); auto& o = c->o; const std::string k(key);
  if (k == "tube") o.tube = v; else if (k == "minint") o.minint = v; else if (k == "delay") o.delay = v;
  else if (k == "qp") o.qp = v; else if (k == "qv") o.qv = v; else if (k == "rw") o.rw = v; else if (k == "qpsi") o.qpsi = v;
  else if (k == "vpsi") o.vpsi = v; else if (k == "kappa") o.kappa = v; else if (k == "Nmpc") o.Nmpc = int(v);
  else if (k == "l1") o.l1 = v; else if (k == "l2") o.l2 = v; else if (k == "chi_max") o.chi_max = v;
  else if (k == "psi_chimax") o.psi_chimax = v; else if (k == "vnom") o.vnom = v; else if (k == "psiadj") o.psiadj = int(v);
  else if (k == "rr") o.rr = v; else if (k == "margin") o.margin = v; else if (k == "hold_after") o.hold_after = v;
  else if (k == "poi") o.poi = int(v); else if (k == "poi_x") o.poi_x = v; else if (k == "poi_y") o.poi_y = v;
  else if (k == "wpsi_min") o.wpsi_min = v; else if (k == "hold_end") o.hold_end = int(v);
  else if (k == "psi_blend") o.psi_blend = v;
  else if (k == "psi_last") o.psi_last = int(v);
  else if (k == "vfrac") o.vfrac = v;
  else if (k == "replan_ms") o.replan_ms = v;
  else return 0;
  return 1;
}

void fc_destroy(void* h) { delete static_cast<Core*>(h); }

const char* fc_message(void* h) { return static_cast<Core*>(h)->msg.c_str(); }

// ---------------------------------------------------------------- start: initial plan from the measured pose (at rest)
// returns 1 if a plan was found; info[0] = plan duration [s], info[1] = solve time [ms], info[2] = time scale
int fc_start(void* h, double x, double y, double psi, double* info) {
  auto* c = static_cast<Core*>(h); auto& o = c->o;
  c->W[0] = {x, y};
  if (c->W.size() >= 2) {   // fixed heading of the last leg (psi_last), from the waypoints, computed once
    const Vec2& p1 = c->W[c->W.size() - 2]; const Vec2& p2 = c->W.back();
    o.last_wp = int(c->W.size()) - 1; o.psi_end = std::atan2(p2[1] - p1[1], p2[0] - p1[0]);
  }
  double vnom = o.vnom;
  if (o.vfrac > 0.0) {
    // top surge speed: largest u whose damping force (Xu + Xuu |u|) u is realizable, chi = spread of B+ tau / range <= 1
    auto chi_u = [&](double u) {
      const double tx = (PAR_A.Xu + PAR_A.Xuu * std::abs(u)) * u; double mn = 1e18, mx = -1e18;
      for (int q = 0; q < 4; ++q) { const double f = c->AL.Bp[q][0] * tx; mn = std::min(mn, f); mx = std::max(mx, f); }
      return (mx - mn) / (T_MAX - T_MIN);
    };
    double lo = 0.0, hi = 5.0;
    for (int i = 0; i < 60; ++i) { const double m = 0.5 * (lo + hi); (chi_u(m) <= 1.0 ? lo : hi) = m; }
    c->umax = lo; vnom = o.vfrac * lo;
  }
  c->prm.solver = "proxqp"; c->prm.chi_max = o.chi_max; c->prm.vnom = vnom; c->prm.scp_iters = o.scp;
  c->prm.ramp_w = o.rampw; c->prm.ramp_split = o.rampsplit; c->prm.ramp_a = o.rampa; c->prm.rr = o.rr; c->prm.margin = o.margin;
  c->prm.replan_ms = o.replan_ms;
  c->pl = std::make_unique<Planner>(c->prm, c->obs, c->W);
  c->mp = usvmpc::Params(); c->mp.N = o.Nmpc; c->mp.dt = 1.0 / 30.0; c->mp.qp = o.qp; c->mp.qv = o.qv; c->mp.r = o.rw;
  c->mp.solver = "proxqp"; c->mp.qpsi = o.qpsi; c->mp.kappa = o.kappa;
  c->mpc = std::make_unique<usvmpc::FlatMPC>(c->mp, PAR_A);
  State s0{{x, y}, {0, 0}, {0, 0}};
  SolveInfo i0 = c->pl->plan_initial(s0, 0.0, c->A);
  info[0] = i0.ok ? c->A.total() : 0.0; info[1] = i0.ms_total; info[2] = i0.t_scale;
  if (!i0.ok) { c->msg = "initial plan failed: " + i0.msg; return 0; }
  c->psi_meas = psi; c->psi = build_psi(c->A, 0.0, psi, 8.0, o);
  c->started = true; c->plan_version = 1;
  c->msg = o.vfrac > 0.0 ? "ok (top surge speed " + std::to_string(c->umax) + " m/s, vnom " + std::to_string(vnom) + " m/s)" : "ok";
  return 1;
}

// ---------------------------------------------------------------- one control period
// meas: x, y, psi (any wrap), vx, vy (world), r   at experiment time t [s] (t = 0 at fc_start)
// out (FC_NOUT = 40):
//  0-2 sigma_ref (x, y, psi)   3-5 dsigma_ref   6-8 ddsigma_ref   9-10 jerk_ref (x, y)
//  11-13 tau_ff (planned forces)   14-16 tau applied (after allocation and thrust curve)   17-20 thrust f1..f4 [N]
//  21-24 command mu1..mu4 (thruster order RF, LF, RB, LB of the vehicle, FRD)   25-27 d_hat (body)   28 mpc ms   29 mpc ok
//  30 replan (0 none, 1 accepted, -1 failed, 2 skipped)   31 replan ms   32 deviation [m]   33 plan swapped now
//  34 exact allocation   35 psi (unwrapped measured)   36 heading offset psi_dl   37 done (1 after plan end + hold_after)
//  38 plan version   39 plan end time [s]
int fc_step(void* h, double t, const double* meas, double* out) {
  auto* c = static_cast<Core*>(h); auto& o = c->o; auto& A = c->A; const auto& W = c->W;
  std::fill(out, out + 40, 0.0);
  if (!c->started) return 0;
  const double dt = 1.0 / 30.0;
  { double d = meas[2] - c->psi_meas; d -= 2 * M_PI * std::round(d / (2 * M_PI)); c->psi_meas += d; }
  const V3 eta{meas[0], meas[1], c->psi_meas};
  const double c0 = std::cos(eta[2]), s0 = std::sin(eta[2]);
  const V3 nu{c0 * meas[3] + s0 * meas[4], -s0 * meas[3] + c0 * meas[4], meas[5]};
  // ---- activate the pending plan
  if (c->pend && t >= c->t_act - 1e-9) { A = c->Pn; c->psi = c->psiN; c->pend = false; c->mpc->reset(); ++c->plan_version; out[33] = 1; }
  // ---- event-triggered replanning (deviation from the active plan > tube)
  const Vec2 pm{eta[0], eta[1]};
  double dev_now;
  { double tt0 = t - A.t0; Vec2 rp0 = tt0 >= A.total() ? W.back() : A.eval(tt0, 0); dev_now = std::hypot(pm[0] - rp0[0], pm[1] - rp0[1]); }
  out[32] = dev_now;
  if (dev_now > o.tube && t - c->last_replan >= o.minint && !c->pend) {
    c->last_replan = t;
    double ta_ = t + o.delay, el = ta_ - A.t0;
    int kc = -1; double acc = 0, rem = 0;
    for (size_t k = 0; k < A.T.size(); ++k) { if (el < acc + A.T[k]) { kc = (int)k; rem = acc + A.T[k] - el; break; } acc += A.T[k]; }
    { double remleg = rem; for (size_t k = kc + 1; kc >= 0 && k < A.T.size() && A.wp[k] == A.wp[kc]; ++k) remleg += A.T[k]; rem = remleg; }
    if (kc < 0 || rem < 1.5) out[30] = 2;
    else {
      State sp; Vec2 a0 = A.eval(t - A.t0, 0), a1 = A.eval(ta_ - A.t0, 0), v1 = A.eval(ta_ - A.t0, 1), q1 = A.eval(ta_ - A.t0, 2);
      for (int i = 0; i < 2; ++i) { sp.p[i] = pm[i] + (a1[i] - a0[i]); sp.v[i] = v1[i]; sp.a[i] = q1[i]; }
      std::vector<double> T; T.push_back(rem);
      for (size_t k = kc + 1; k < A.T.size(); ++k) { if (A.wp[k] == A.wp[kc]) continue; if (A.wp[k] == A.wp[k - 1]) T.back() += A.T[k]; else T.push_back(A.T[k]); }
      std::array<double, 3> dist{c0 * c->dhat[0] - s0 * c->dhat[1], s0 * c->dhat[0] + c0 * c->dhat[1], c->dhat[2]};
      if (!o.pdist) dist = {0, 0, 0};
      Plan Pnew; SolveInfo si = c->pl->plan(sp, A.wp[kc], ta_, &A, T, Pnew, 8, dist);
      out[31] = si.ms_total;
      if (si.ok) { c->Pn = Pnew; c->Pn.t0 = ta_; c->pend = true; c->t_act = ta_; c->psiN = build_psi(c->Pn, ta_, c->psi.eval(ta_, 0), 4.0, o); out[30] = 1; }
      else { out[30] = -1; c->msg = "replan failed: " + si.msg; }
    }
  }
  // ---- reference of the active plan
  const double tt = t - A.t0;
  Vec2 rp = A.eval(tt, 0), rv = A.eval(tt, 1), ra = A.eval(tt, 2), rj = A.eval(tt, 3);
  if (tt >= A.total()) { rp = W.back(); rv = {0, 0}; ra = {0, 0}; rj = {0, 0}; }
  double psir = c->psi.eval(t, 0); const double rr_ = c->psi.eval(t, 1), rdr = c->psi.eval(t, 2);
  // ---- online heading adjustment (closed_loop_sim, --psiadj 1)
  double w_thr = 0.0;
  if (o.psiadj && !o.poi) {   // (closed_loop_sim: no online adjustment with a point of interest)
    const double dwx = c0 * c->dhat[0] - s0 * c->dhat[1], dwy = s0 * c->dhat[0] + c0 * c->dhat[1];
    auto chi_of = [&](double ps) {
      V3 nu_, nud_, tf; flat_map(PAR_A, ps, {rv[0], rv[1], rr_}, {ra[0], ra[1], rdr}, nu_, nud_, tf);
      const double cp = std::cos(ps), sp = std::sin(ps);
      tf[0] -= cp * dwx + sp * dwy; tf[1] -= -sp * dwx + cp * dwy; tf[2] -= c->dhat[2];
      double mn = 1e18, mx = -1e18;
      for (int q = 0; q < 4; ++q) { double f = 0; for (int r = 0; r < 3; ++r) f += c->AL.Bp[q][r] * tf[r]; mn = std::min(mn, f); mx = std::max(mx, f); }
      return (mx - mn) / (T_MAX - T_MIN);
    };
    double best = c->psi_dl, bestJ = 1e18;
    for (int g = -36; g < 36; ++g) {
      const double d = g * 5.0 * M_PI / 180.0, chi = chi_of(psir + d);
      const double J = (chi <= o.psi_chimax ? 0.0 : 10.0 + chi) + (1 - std::cos(d)) + 0.2 * (1 - std::cos(d - c->psi_dl));
      if (J < bestJ) { bestJ = J; best = d; }
    }
    double e = best - c->psi_dl; e -= 2 * M_PI * std::round(e / (2 * M_PI));
    c->psi_dl += std::max(-0.15 * dt, std::min(0.15 * dt, e * dt / 2.0));
    w_thr = chi_of(eta[2]) > o.psi_chimax ? c->mp.qp / std::max(1e-9, c->mp.qpsi) : 0.0;
  }
  psir += c->psi_dl;
  V3 nur, nudr, tau_ff; flat_map(PAR_A, psir, {rv[0], rv[1], rr_}, {ra[0], ra[1], rdr}, nur, nudr, tau_ff);
  // ---- FMPC
  usvmpc::Ref R; R.s.resize(o.Nmpc + 1); R.ds.resize(o.Nmpc + 1); R.dds.resize(o.Nmpc + 1); R.wpsi.resize(o.Nmpc + 1);
  for (int k = 0; k <= o.Nmpc; ++k) {
    const double tk = t + k * dt, ttk = tk - A.t0;
    Vec2 p0 = ttk >= A.total() ? W.back() : A.eval(ttk, 0), v0 = A.eval(ttk, 1), a0 = A.eval(ttk, 2);
    R.s[k] = {p0[0], p0[1], c->psi.eval(tk, 0) + c->psi_dl}; R.ds[k] = {v0[0], v0[1], c->psi.eval(tk, 1)}; R.dds[k] = {a0[0], a0[1], c->psi.eval(tk, 2)};
    const double sp = ttk >= A.total() ? 0.0 : std::hypot(v0[0], v0[1]);
    R.wpsi[k] = o.poi || (o.hold_end && ttk >= A.total()) ? 1.0 : std::max({w_thr, o.wpsi_min, std::min(1.0, (sp / o.vpsi) * (sp / o.vpsi))});
  }
  const V3 sig{eta[0], eta[1], eta[2]}, dsig{meas[3], meas[4], meas[5]};
  usvmpc::Result mr = c->mpc->solve(R, sig, dsig, c->dhat);
  V3 nu_c, nud_c, tau_c; flat_map(PAR_A, eta[2], dsig, mr.dds_cmd, nu_c, nud_c, tau_c);
  V3 tau; for (int i = 0; i < 3; ++i) tau[i] = tau_c[i] - c->dhat[i];
  bool exact; V4 fc = c->AL.allocate(tau, &exact);
  V4 mu, fr; for (int i = 0; i < 4; ++i) { mu[i] = mu_from_thrust(fc[i]); fr[i] = thrust_from_mu(mu[i]); }
  const V3 tr = c->AL.tau_of(fr);
  // ---- flatness-based observer (on the measured velocity and the applied forces)
  {
    const V3 vm{meas[3], meas[4], meas[5]};
    if (!c->obs_init) { c->sdh = vm; c->obs_init = true; }
    const V3 nb = nu_dot(PAR_A, nu, tr);
    const V3 wap{c0 * (nb[0] - nu[2] * nu[1]) - s0 * (nb[1] + nu[2] * nu[0]), s0 * (nb[0] - nu[2] * nu[1]) + c0 * (nb[1] + nu[2] * nu[0]), nb[2]};
    for (int i = 0; i < 3; ++i) { const double e = vm[i] - c->sdh[i]; c->sdh[i] += dt * (wap[i] + c->dsg[i] + o.l1 * e); c->dsg[i] += dt * o.l2 * e; }
    c->dhat = {PAR_A.m11 * (c0 * c->dsg[0] + s0 * c->dsg[1]), PAR_A.m22 * (-s0 * c->dsg[0] + c0 * c->dsg[1]), PAR_A.m33 * c->dsg[2]};
  }
  // ---- outputs
  const double o_[] = {rp[0], rp[1], psir, rv[0], rv[1], rr_, ra[0], ra[1], rdr, rj[0], rj[1], tau_ff[0], tau_ff[1], tau_ff[2], tr[0], tr[1], tr[2]};
  std::copy(std::begin(o_), std::end(o_), out);
  // Alloc (usv_model.hpp) places the thrusters in FLU axes (+y left); the pool frame and the vehicle are NED / FRD
  // (+y right), so its thrusters 0..3 are LF, RF, LB, RB of the vehicle: reorder to RF, LF, RB, LB
  // (with the order of Alloc the sway force and the yaw torque change sign and the vehicle spins).
  static constexpr int FRD_ORDER[4] = {1, 0, 3, 2};
  for (int i = 0; i < 4; ++i) { out[17 + i] = fr[FRD_ORDER[i]]; out[21 + i] = mu[FRD_ORDER[i]]; }
  for (int i = 0; i < 3; ++i) out[25 + i] = c->dhat[i];
  out[28] = mr.ms; out[29] = mr.ok; out[34] = exact; out[35] = eta[2]; out[36] = c->psi_dl;
  const double t_end = A.t0 + A.total();
  out[37] = t > t_end + o.hold_after ? 1.0 : 0.0; out[38] = c->plan_version; out[39] = t_end;
  return 1;
}

// samples (x, y) of the active plan every ds seconds; returns the number of points written (at most max_pts)
int fc_plan_points(void* h, double ds, double* xy, int max_pts) {
  auto* c = static_cast<Core*>(h); const Plan& A = c->A; int n = 0;
  if (!c->started) return 0;
  for (double u = 0; n < max_pts; u += ds) {
    const Vec2 p = A.eval(std::min(u, A.total()), 0); xy[2 * n] = p[0]; xy[2 * n + 1] = p[1]; ++n;
    if (u >= A.total()) break;
  }
  return n;
}
double fc_plan_t0(void* h) { return static_cast<Core*>(h)->A.t0; }

// heading reference of the active plan (without the online offset psi_dl), sampled every dt seconds of experiment time
// from the start of the plan to its end; t and psi receive at most max_pts values; returns the number written
int fc_psi_ref(void* h, double dt, double* t, double* psi, int max_pts) {
  auto* c = static_cast<Core*>(h); const Plan& A = c->A; int n = 0;
  if (!c->started) return 0;
  const double t_end = A.t0 + A.total();
  for (double tt = A.t0; n < max_pts; tt += dt) {
    const double te = std::min(tt, t_end);
    t[n] = te; psi[n] = c->psi.eval(te, 0); ++n;
    if (tt >= t_end) break;
  }
  return n;
}

// safe corridor: one row per half-plane (seg, nx, ny, b) with nx x + ny y >= b; returns the number of rows
int fc_corridor(void* h, double* rows, int max_rows) {
  auto* c = static_cast<Core*>(h); int n = 0; if (!c->pl) return 0;
  const auto& C = c->pl->corridor();
  for (size_t i = 0; i < C.size(); ++i) for (const auto& hh : C[i].H) {
    if (n >= max_rows) return n;
    rows[4 * n] = double(i); rows[4 * n + 1] = hh.nx; rows[4 * n + 2] = hh.ny; rows[4 * n + 3] = hh.b; ++n;
  }
  return n;
}

}  // extern "C"
