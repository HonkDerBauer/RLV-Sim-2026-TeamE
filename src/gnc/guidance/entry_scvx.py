"""Optimization-based entry-burn guidance: free-final-time SCvx with drag.

Replaces the heuristic entry burn (full retro thrust from a fixed ignition altitude to a fixed
cutoff speed) on the post-flip descent. From the estimated state the law plans, by successive
convexification (SCvx), the whole remaining entry segment down to the landing handover altitude:

    coast  ->  entry burn (3 engines)  ->  engine-off aerodynamic descent  ->  h = h_handover

and chooses ignition, cutoff and thrust direction itself. The plan is re-solved every
``replan_s`` seconds, so it is closed-loop on the navigation estimate.

Optimal-control problem (3-DOF point mass, flat ground, inverse-square vertical gravity, nominal
atmosphere, Mach-dependent drag; time normalized to tau in [0, 1] with free duration s)::

    max   m(1)                                       (minimum propellant)
    s.t.  dx/dtau = s f(x, T, Gamma)                 (ZOH thrust on N intervals)
          ||T_k|| <= Gamma_k <= T_max                (lossless-style magnitude slack; the
                                                      throttle floor is relaxed, see below)
          e_k . T_k >= cos(theta_max) Gamma_k        (thrust within theta_max of retrograde)
          q(x_k) <= q_max                            (dynamic-pressure limit, the burn's purpose)
          h(1) = h_handover,  ||v(1)|| <= v_handover_max
          m(1) >= m_reserve                          (landing propellant reserve)
          IP(x(1)) = aim                             (drag-ballistic impact point on the ship)

Non-convex parts (drag, 1/m, gravity, q, IP, free time) are linearized about the previous
iterate; virtual control and slack keep every subproblem feasible, and a quadratic trust-region
penalty keeps iterates where the linearization holds. The thrust lower bound (throttle floor)
is non-convex; it is relaxed to Gamma >= 0 and enforced at execution: an interval with a
sub-floor average thrust is flown at full thrust for the same impulse (pulse placed next to the
neighbouring burning interval), so a burn starts/stops inside an interval.

Truth isolation: the law reads only ``x_hat`` and nominal constants (nominal atmosphere,
nominal drag table, nominal thrust/Isp).
"""

from __future__ import annotations

import time

import cvxpy as cp
import numpy as np

from core.interfaces import Phase
from gnc.guidance.base import attitude_command, thrust_aligned_quat, thrust_command, upright_quat
from gnc.guidance.flip_coast import pointing_from

G0 = 9.80665
# State scaling (r [m], v [m/s], m [kg]) and control scaling (thrust [N]) for conditioning.
_DX = np.array([1e4, 1e4, 1e4, 1e3, 1e3, 1e3, 1e4])
_DU = 1e6
_DS = 100.0


# --------------------------------------------------------------------------------------------- #
# Vectorized nominal models
# --------------------------------------------------------------------------------------------- #
def atmosphere_vec(model: str, rho0: float, scale_height: float, delta_t: float = 0.0):
    """Vectorized nominal ``(rho, a)(h)`` matching ``gnc.build._nominal_atmosphere``."""
    if model == "vacuum":
        return lambda h: (np.zeros_like(h), np.full_like(h, 340.3))
    if model == "exp":

        def exp_atm(h):
            hs = np.maximum(h, 0.0)
            temp = np.where(hs <= 11000.0, 288.15 - 0.0065 * hs, 216.65)
            return rho0 * np.exp(-hs / scale_height), np.sqrt(1.4 * 287.05 * temp)

        return exp_atm
    if model != "ussa_poly":
        raise ValueError(f"unknown atmosphere model {model!r}")
    h_base = np.array([0.0, 11000.0, 20000.0, 32000.0, 47000.0, 51000.0, 71000.0])
    lapse = np.array([-0.0065, 0.0, 0.001, 0.0028, 0.0, -0.0028, -0.002])
    t_base = np.array([288.15, 216.65, 216.65, 228.65, 270.65, 270.65, 214.65])
    p_base = np.array([101325.0, 22632.06, 5474.889, 868.0187, 110.9063, 66.93887, 3.956420])
    g0, r_air, r_e = 9.80665, 287.05287, 6356766.0

    def ussa(h):
        hg = np.maximum(np.asarray(h, float), 0.0)
        hgp = r_e * hg / (r_e + hg)
        idx = np.clip(np.searchsorted(h_base, hgp, side="right") - 1, 0, 6)
        hb, li, tb, pb = h_base[idx], lapse[idx], t_base[idx], p_base[idx]
        dh = hgp - hb
        temp = tb + li * dh
        iso = np.abs(li) < 1e-12
        with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
            p_iso = pb * np.exp(-g0 * dh / (r_air * tb))
            p_grad = pb * np.maximum(temp / tb, 1e-6) ** (-g0 / (li * r_air + 1e-30))
        pres = np.where(iso, p_iso, p_grad)
        temp_act = np.maximum(temp + delta_t, 1.0)
        return pres / (r_air * temp_act), np.sqrt(1.4 * r_air * temp_act)

    return ussa


def drag_area_table(params, drag_scale: float = 1.0):
    """Nominal Cd*S over Mach for the engine-first booster (same model as ``ScvxGuidance``)."""
    mach = np.asarray(params.aero.mach_grid, dtype=float)
    area = float(params.geom.s_ref) * np.asarray(params.aero.cd_table, dtype=float)[-1]
    if float(params.aero.fin_incremental) <= 0.5:
        transonic = 1.0 + 2.0 * np.exp(
            -((mach - float(params.aero.fin_transonic_mach)) / 0.15) ** 2
        )
        area = area + (
            int(params.aero.n_fins)
            * float(params.aero.fin_area)
            * float(params.aero.fin_cd0)
            * transonic
        )
    return mach, float(drag_scale) * area


class EntryModel:
    """3-DOF point mass: x = [r_ned(3), v_ned(3), m], u = [T_ned(3), Gamma]."""

    def __init__(self, mu, r_earth, atmosphere, mach_grid, cda_grid, isp):
        self.mu, self.r_earth = float(mu), float(r_earth)
        self.atm = atmosphere
        self.mach, self.cda = np.asarray(mach_grid, float), np.asarray(cda_grid, float)
        self.c = 1.0 / (float(isp) * G0)

    def f(self, x, u):
        x, u = np.atleast_2d(x), np.atleast_2d(u)
        v, m = x[:, 3:6], np.maximum(x[:, 6], 1.0)
        h = -x[:, 2]
        rho, a = self.atm(h)
        sp = np.linalg.norm(v, axis=1)
        cda = np.interp(sp / a, self.mach, self.cda)
        acc = (-0.5 * rho * cda * sp)[:, None] * v / m[:, None] + u[:, :3] / m[:, None]
        acc[:, 2] += self.mu / (self.r_earth + h) ** 2
        return np.column_stack([v, acc, -self.c * u[:, 3]])

    def jac(self, x, u):
        """A = df/dx (central differences, batched), B = df/du (analytic)."""
        x, u = np.atleast_2d(x), np.atleast_2d(u)
        n = x.shape[0]
        step = np.array([1.0, 1.0, 1.0, 0.01, 0.01, 0.01, 1.0])
        xp = np.repeat(x[None], 14, axis=0)
        for j in range(7):
            xp[2 * j, :, j] += step[j]
            xp[2 * j + 1, :, j] -= step[j]
        fx = self.f(xp.reshape(-1, 7), np.tile(u, (14, 1))).reshape(14, n, 7)
        A = np.empty((n, 7, 7))
        for j in range(7):
            A[:, :, j] = (fx[2 * j] - fx[2 * j + 1]) / (2.0 * step[j])
        B = np.zeros((n, 7, 4))
        inv_m = 1.0 / np.maximum(x[:, 6], 1.0)
        for i in range(3):
            B[:, 3 + i, i] = inv_m
        B[:, 6, 3] = -self.c
        return A, B

    def qbar(self, x):
        """Dynamic pressure [Pa]."""
        x = np.atleast_2d(x)
        rho, _ = self.atm(-x[:, 2])
        return 0.5 * rho * np.sum(x[:, 3:6] ** 2, axis=1)

    def heating(self, x):
        """Stagnation heat-rate proxy sqrt(rho) |v|^3 (Sutton-Graves without the nose constant)."""
        x = np.atleast_2d(x)
        rho, _ = self.atm(-x[:, 2])
        return np.sqrt(rho) * np.linalg.norm(x[:, 3:6], axis=1) ** 3

    @staticmethod
    def path_grad(fun, x):
        """Gradient of a path function w.r.t. the state (central differences in r_z and v)."""
        x = np.atleast_2d(x)
        g = np.zeros((x.shape[0], 7))
        for j, step in ((2, 1.0), (3, 0.01), (4, 0.01), (5, 0.01)):
            xp, xm = x.copy(), x.copy()
            xp[:, j] += step
            xm[:, j] -= step
            g[:, j] = (fun(xp) - fun(xm)) / (2.0 * step)
        return g

    def rk4(self, x, u, dt):
        k1 = self.f(x, u)
        k2 = self.f(x + 0.5 * dt * k1, u)
        k3 = self.f(x + 0.5 * dt * k2, u)
        k4 = self.f(x + dt * k3, u)
        return x + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)

    def impact_point(self, x, dt=0.5, t_max=400.0):
        """Engine-off drag-ballistic ground impact (N, E) of each row of ``x`` (batched)."""
        x = np.array(np.atleast_2d(x), float)
        n = x.shape[0]
        out = np.full((n, 2), np.nan)
        alive = np.ones(n, bool)
        u = np.zeros((n, 4))
        t = 0.0
        while alive.any() and t < t_max:
            xn = self.rk4(x[alive], u[alive], dt)
            hit = xn[:, 2] >= 0.0
            if hit.any():
                idx = np.flatnonzero(alive)[hit]
                x0, x1 = x[idx], xn[hit]
                w = (-x0[:, 2] / np.maximum(x1[:, 2] - x0[:, 2], 1e-9))[:, None]
                out[idx] = (x0[:, :2] + w * (x1[:, :2] - x0[:, :2]))
                alive[idx] = False
            x[np.flatnonzero(alive)] = xn[~hit]
            t += dt
        return out

    def impact_jacobian(self, x):
        """d IP / d x (2 x 7) by central differences."""
        x = np.asarray(x, float)
        step = np.array([10.0, 10.0, 10.0, 0.5, 0.5, 0.5, 10.0])
        batch = np.repeat(x[None], 15, axis=0)
        for j in range(7):
            batch[1 + 2 * j, j] += step[j]
            batch[2 + 2 * j, j] -= step[j]
        ip = self.impact_point(batch)
        J = np.column_stack([(ip[1 + 2 * j] - ip[2 + 2 * j]) / (2 * step[j]) for j in range(7)])
        return ip[0], J


# --------------------------------------------------------------------------------------------- #
# SCvx solver
# --------------------------------------------------------------------------------------------- #
class EntryScvx:
    """Free-final-time SCvx for the entry segment (parametrized CVXPY problem, compiled once).

    Penalized trust region with the standard SCvx acceptance test: a step is accepted when the
    nonlinear cost (true multiple-shooting defects, true impact point, true path-constraint
    violation) drops by at least 10 % of the reduction the convex model predicted; otherwise
    the trust weight grows and the step is retried. Converged when the predicted reduction is
    below ``tol``.
    """

    def __init__(
        self,
        model: EntryModel,
        n_nodes: int,
        thrust_max: float,
        theta_max_deg: float,
        h_final: float,
        v_final_max: float | None,
        m_reserve: float,
        q_max: float | None = None,
        heat_max: float | None = None,
        aim_ne=(0.0, 0.0),
        iters: int = 25,
        n_sub: int = 4,
        w_nu: float = 1.0e3,
        w_ip: float = 10.0,
        w_path: float = 10.0,
        w_tr: float = 1.0,
        tol: float = 1.0e-3,
        s_bounds=(10.0, 600.0),
    ):
        self.model, self.N = model, int(n_nodes)
        self.t_max = float(thrust_max)
        self.cos_th = float(np.cos(np.deg2rad(theta_max_deg)))
        self.h_f = float(h_final)
        self.v_f_max = None if v_final_max is None else float(v_final_max)
        self.m_res = float(m_reserve)
        self.paths = []
        if q_max is not None:
            self.paths.append((model.qbar, float(q_max)))
        if heat_max is not None:
            self.paths.append((model.heating, float(heat_max)))
        self.aim = np.asarray(aim_ne, float)
        self.iters, self.n_sub, self.tol = int(iters), int(n_sub), float(tol)
        self.s_bounds = (float(s_bounds[0]), float(s_bounds[1]))
        self.w = dict(nu=w_nu, ip=w_ip, path=w_path)
        self.w_tr0 = float(w_tr)
        self._build()

    # ---------------------------------------------------------------- problem
    def _build(self):
        N = self.N
        self.p_A = [cp.Parameter((7, 7)) for _ in range(N)]
        self.p_B = [cp.Parameter((7, 4)) for _ in range(N)]
        self.p_S = cp.Parameter((N, 7))
        self.p_z = cp.Parameter((N, 7))
        self.p_x0 = cp.Parameter(7)
        self.p_e = cp.Parameter((N, 3))  # retrograde unit vectors of the reference
        self.p_xr = cp.Parameter((N + 1, 7))
        self.p_ur = cp.Parameter((N, 4))
        self.p_sr = cp.Parameter()
        self.p_Jip = cp.Parameter((2, 7))
        self.p_cip = cp.Parameter(2)
        self.p_G = [cp.Parameter((N + 1, 7)) for _ in self.paths]
        self.p_c = [cp.Parameter(N + 1) for _ in self.paths]
        self.p_sw = cp.Parameter(nonneg=True)  # sqrt of the trust weight (keeps the problem DPP)
        self.p_mask = cp.Parameter(N, nonneg=True)  # 1 inside the single burn window, else 0

        X = cp.Variable((N + 1, 7))
        U = cp.Variable((N, 4))
        s = cp.Variable()
        nu = cp.Variable((N, 7))
        sl_ip = cp.Variable(2)
        sl_p = [cp.Variable(N + 1, nonneg=True) for _ in self.paths]
        cons = [X[0] == self.p_x0]
        for k in range(N):
            cons.append(
                X[k + 1] == self.p_A[k] @ X[k] + self.p_B[k] @ U[k]
                + self.p_S[k] * s + self.p_z[k] + nu[k]
            )
            cons += [
                cp.norm(U[k, :3]) <= U[k, 3],
                U[k, 3] <= self.t_max / _DU * self.p_mask[k],
                self.p_e[k] @ U[k, :3] >= self.cos_th * U[k, 3],
            ]
        cons += [
            X[N, 2] == -self.h_f / _DX[2],
            X[N, 6] >= self.m_res / _DX[6],
            self.p_Jip @ X[N] + self.p_cip == sl_ip,
            s >= self.s_bounds[0] / _DS,
            s <= self.s_bounds[1] / _DS,
        ]
        if self.v_f_max is not None:
            cons.append(cp.norm(X[N, 3:6]) <= self.v_f_max / _DX[3])
        lin = -X[N, 6] + self.w["nu"] * cp.sum(cp.abs(nu)) + self.w["ip"] * cp.norm1(sl_ip)
        for G, c, sl in zip(self.p_G, self.p_c, sl_p, strict=True):
            cons.append(cp.sum(cp.multiply(G, X), axis=1) + c <= sl)
            lin = lin + self.w["path"] * cp.sum(sl)
        # p_xr, p_ur, p_sr hold sqrt(w_tr) * reference so every product is parameter x variable
        tr = (
            cp.sum_squares(self.p_sw * X - self.p_xr) + cp.sum_squares(self.p_sw * U - self.p_ur)
            + cp.square(self.p_sw * s - self.p_sr)
        )
        self.lin_cost = lin
        self.prob = cp.Problem(cp.Minimize(lin + tr), cons)
        self.v = dict(X=X, U=U, s=s, nu=nu, sl_ip=sl_ip)

    # ---------------------------------------------------------------- discretization
    def _flow(self, x, Ur, s, with_sens):
        """RK4 over one normalized interval for every node (optionally with sensitivities)."""
        N, m = self.N, self.model
        h = 1.0 / (N * self.n_sub)
        if not with_sens:
            for _ in range(self.n_sub):
                x = m.rk4(x, Ur, h * s)
            return x
        Phi = np.repeat(np.eye(7)[None], N, axis=0)
        Bm = np.zeros((N, 7, 4))
        Sv = np.zeros((N, 7))

        def deriv(x, Phi, Bm, Sv):
            A, Bc = m.jac(x, Ur)
            fx = m.f(x, Ur)
            return (
                s * fx,
                s * A @ Phi,
                s * (A @ Bm + Bc),
                s * np.einsum("nij,nj->ni", A, Sv) + fx,
            )

        for _ in range(self.n_sub):
            k1 = deriv(x, Phi, Bm, Sv)
            k2 = deriv(*(a + 0.5 * h * b for a, b in zip((x, Phi, Bm, Sv), k1, strict=True)))
            k3 = deriv(*(a + 0.5 * h * b for a, b in zip((x, Phi, Bm, Sv), k2, strict=True)))
            k4 = deriv(*(a + h * b for a, b in zip((x, Phi, Bm, Sv), k3, strict=True)))
            x, Phi, Bm, Sv = (
                a + h / 6.0 * (b1 + 2 * b2 + 2 * b3 + b4)
                for a, b1, b2, b3, b4 in zip((x, Phi, Bm, Sv), k1, k2, k3, k4, strict=True)
            )
        return x, Phi, Bm, Sv

    def discretize(self, Xr, Ur, s):
        """Multiple-shooting ZOH discretization about (Xr, Ur, s) in physical units."""
        x, Phi, Bm, Sv = self._flow(Xr[:-1].copy(), Ur, s, True)
        z = x - np.einsum("nij,nj->ni", Phi, Xr[:-1]) - np.einsum("nij,nj->ni", Bm, Ur) - Sv * s
        return Phi, Bm, Sv, z, x

    def nonlinear_cost(self, X, U, s, x_prop=None):
        """Scaled nonlinear cost matching the convex objective (without the trust term)."""
        if x_prop is None:
            x_prop = self._flow(X[:-1].copy(), U, s, False)
        J = -X[-1, 6] / _DX[6]
        J += self.w["nu"] * float(np.sum(np.abs((x_prop - X[1:]) / _DX)))
        ip = self.model.impact_point(X[-1])[0]
        J += self.w["ip"] * float(np.sum(np.abs(ip - self.aim))) / 1e3
        for fun, lim in self.paths:
            J += self.w["path"] * float(np.sum(np.maximum(fun(X) / lim - 1.0, 0.0)))
        return J

    def rollout(self, x0, U, s):
        """Nonlinear single-shooting propagation of ZOH controls ``U`` (node states)."""
        N = self.N
        dt = s / (N * self.n_sub)
        X = np.empty((N + 1, 7))
        X[0] = x0
        x = np.asarray(x0, float)[None]
        for k in range(N):
            for _ in range(self.n_sub):
                x = self.model.rk4(x, U[k][None], dt)
            X[k + 1] = x[0]
        return X

    def _set_params(self, x0, Xr, Ur, sr, disc):
        N, Dx, Du = self.N, _DX, _DU
        A, B, S, z, _ = disc
        for k in range(N):
            self.p_A[k].value = (A[k] * Dx[None, :]) / Dx[:, None]
            self.p_B[k].value = B[k] * Du / Dx[:, None]
        self.p_S.value = S * _DS / Dx[None, :]
        self.p_z.value = z / Dx[None, :]
        self.p_x0.value = np.asarray(x0, float) / Dx
        vr = Xr[:-1, 3:6]
        self.p_e.value = -vr / np.maximum(np.linalg.norm(vr, axis=1, keepdims=True), 1e-6)
        self._ref_scaled = (Xr / Dx, Ur / Du, sr / _DS)
        ip0, J = self.model.impact_jacobian(Xr[-1])
        self.p_Jip.value = J * Dx[None, :] / 1e3  # IP residual in km
        self.p_cip.value = (ip0 - J @ Xr[-1] - self.aim) / 1e3
        for (fun, lim), G, c in zip(self.paths, self.p_G, self.p_c, strict=True):
            val, grad = fun(Xr), self.model.path_grad(fun, Xr)
            G.value = grad * Dx[None, :] / lim
            c.value = (val - np.sum(grad * Xr, axis=1)) / lim - 1.0

    # ---------------------------------------------------------------- solve
    def burn_window(self, U, grow=1, active=1e-2):
        """0/1 mask of the single contiguous burn window: hull of the burning intervals of
        ``U`` dilated by ``grow`` intervals (the window may move/grow one interval per iteration).
        An all-zero ``U`` gives an all-zero mask (no burn)."""
        on = np.flatnonzero(U[:, 3] / self.t_max > active)
        mask = np.zeros(self.N)
        if on.size:
            mask[max(on[0] - grow, 0): min(on[-1] + grow, self.N - 1) + 1] = 1.0
        return mask

    def solve(self, x0, Xr, Ur, sr, burn_allowed=True, burning_now=False):
        """SCvx iterations from the reference (Xr, Ur, sr). Returns a plan dict.

        Thrust is confined to one contiguous window around the reference burn (re-derived
        every iteration). ``burn_allowed=False`` forbids thrust (burn already over: no
        relight); ``burning_now`` pins the window start at the first interval."""
        started = time.perf_counter()
        Xr, Ur = np.array(Xr, float), np.array(Ur, float)
        Xr[0] = x0
        hist = []
        converged = False
        w_tr = self.w_tr0
        disc = self.discretize(Xr, Ur, sr)
        J_ref = self.nonlinear_cost(Xr, Ur, sr, disc[4])
        it = 0
        for _ in range(self.iters):
            it += 1
            self._set_params(x0, Xr, Ur, sr, disc)
            sw = float(np.sqrt(w_tr))
            self.p_sw.value = sw
            xs, us, ss = self._ref_scaled
            self.p_xr.value, self.p_ur.value, self.p_sr.value = sw * xs, sw * us, sw * ss
            mask = self.burn_window(Ur) if burn_allowed else np.zeros(self.N)
            if burning_now and burn_allowed:
                mask[: int(np.argmax(mask)) + 1] = 1.0 if mask.any() else 0.0
                mask[0] = 1.0
            self.p_mask.value = mask
            try:
                self.prob.solve(solver=cp.CLARABEL)
            except cp.error.SolverError:
                hist.append({"status": "solver_error"})
                w_tr *= 5.0
                continue
            if self.prob.status not in ("optimal", "optimal_inaccurate"):
                hist.append({"status": str(self.prob.status)})
                w_tr *= 5.0
                continue
            Xn = self.v["X"].value * _DX
            Un = self.v["U"].value * _DU
            sn = float(self.v["s"].value) * _DS
            L_new = float(self.lin_cost.value)
            pred = J_ref - L_new
            disc_n = self.discretize(Xn, Un, sn)
            J_new = self.nonlinear_cost(Xn, Un, sn, disc_n[4])
            act = J_ref - J_new
            ratio = act / pred if abs(pred) > 1e-12 else 1.0
            hist.append({"pred": pred, "act": act, "ratio": ratio, "w_tr": w_tr, "s": sn})
            if pred < self.tol:
                converged = True
                if act > -10 * self.tol:
                    Xr, Ur, sr, disc, J_ref = Xn, Un, sn, disc_n, J_new
                break
            if ratio < 0.1:
                w_tr *= 5.0  # reject: shrink the trust region
                continue
            Xr, Ur, sr, disc, J_ref = Xn, Un, sn, disc_n, J_new
            if ratio > 0.75:
                w_tr = max(w_tr * 0.3, 1e-3)
        # Nonlinear check: roll the controls out and measure the true terminal error.
        Ur = np.asarray(Ur)
        Ur[:, 3] = np.maximum(Ur[:, 3], np.linalg.norm(Ur[:, :3], axis=1))
        Xtrue = self.rollout(x0, Ur, sr)
        ip = self.model.impact_point(Xtrue[-1])[0]
        return {
            "X": Xr, "U": Ur, "s": float(sr), "X_true": Xtrue,
            "converged": converged, "iters": it, "hist": hist,
            "fuel_kg": float(x0[6] - Xtrue[-1, 6]),
            "ip_err_m": float(np.linalg.norm(ip - self.aim)),
            "h_err_m": float(-Xtrue[-1, 2] - self.h_f),
            "v_final_mps": float(np.linalg.norm(Xtrue[-1, 3:6])),
            "q_max_pa": float(np.max(self.model.qbar(Xtrue))),
            "heat_max": float(np.max(self.model.heating(Xtrue))),
            "wall_s": time.perf_counter() - started,
        }


# --------------------------------------------------------------------------------------------- #
# Guidance law
# --------------------------------------------------------------------------------------------- #
class EntryScvxGuidance:
    """Phase law for the whole entry segment (REENTRY_BURN phase until the landing handover)."""

    def __init__(
        self,
        model: EntryModel,
        active_engines,
        thrust_max: float,
        throttle_min: float,
        h_handover: float,
        *,
        n_nodes: int = 40,
        theta_max_deg: float = 5.0,
        v_handover_max: float | None = None,
        m_reserve: float = 0.0,
        q_max: float | None = None,
        heat_max: float | None = None,
        aim_ne=(0.0, 0.0),
        replan_s: float = 2.0,
        replan_stop_alt_m: float = 12500.0,
        attitude_lead_s: float = 8.0,
        fallback_ignition_alt_m: float = 60000.0,
        fallback_cutoff_speed_mps: float = 800.0,
        init_ignition_alts_m=(50000.0, 60000.0, 70000.0),
        init_cutoff_speed_mps: float = 900.0,
        iters: int = 25,
        trust_weight: float = 1.0,
        max_ip_err_m: float = 5000.0,
    ):
        self.model = model
        self.active = np.asarray(active_engines, float)
        self.t_max = float(thrust_max)
        self.thr_min = float(throttle_min)
        self.h_f = float(h_handover)
        self.replan_s = float(replan_s)
        self.replan_stop_alt = float(replan_stop_alt_m)
        self.lead_s = float(attitude_lead_s)
        self.fb_ign, self.fb_cut = float(fallback_ignition_alt_m), float(fallback_cutoff_speed_mps)
        self.init_igns = tuple(float(h) for h in init_ignition_alts_m)
        self.init_ign, self.init_cut = self.init_igns[0], float(init_cutoff_speed_mps)
        self.max_ip_err = float(max_ip_err_m)
        self.solver = EntryScvx(
            model, n_nodes, thrust_max, theta_max_deg, h_handover, v_handover_max,
            m_reserve, q_max, heat_max, aim_ne=aim_ne, iters=iters, w_tr=trust_weight,
        )
        self.N = int(n_nodes)
        self.solve_log: list[dict] = []

    def initial_memory(self):
        return {"entry": {"plan": None, "t_plan": None, "burning": False}}

    # ---------------------------------------------------------------- reference trajectories
    def _heuristic_controls(self, x, burning):
        """Retro burn below the init ignition altitude until the init cutoff speed."""
        v = x[3:6]
        sp = float(np.linalg.norm(v))
        h = -x[2]
        if burning and sp < self.init_cut:
            return np.zeros(4), False
        if burning or (h < self.init_ign and v[2] > 0.0 and sp > self.init_cut):
            return np.r_[-self.t_max * v / max(sp, 1e-6), self.t_max], True
        return np.zeros(4), False

    def _initial_guess(self, x0, prev=None, t_now=0.0):
        """Fine 3-DOF rollout to the handover altitude -> (Xr, Ur, s) on the SCvx grid.

        With a previous plan the controls are its (absolute-time) ZOH thrust; otherwise the
        heuristic retro burn. Coasts after the controls end until h = h_handover.
        """
        dt = 0.25
        xs, us = [np.asarray(x0, float)], []
        x, burning, t = np.asarray(x0, float), False, 0.0
        while -x[2] > self.h_f and t < 900.0:
            if prev is not None:
                u = self._plan_control(prev, t_now + t)
            else:
                u, burning = self._heuristic_controls(x, burning)
            if x[6] - self.solver.m_res < 50.0:
                u = np.zeros(4)
            x = self.model.rk4(x[None], u[None], dt)[0]
            xs.append(x)
            us.append(u)
            t += dt
        xs, us = np.asarray(xs), np.asarray(us)
        # trim the last step to the handover altitude
        h0, h1 = -xs[-2, 2], -xs[-1, 2]
        frac = np.clip((h0 - self.h_f) / max(h0 - h1, 1e-9), 0.0, 1.0)
        s = max(dt * (len(us) - 1 + frac), 1.0)
        tf = np.arange(len(xs)) * dt
        tf[-1] = s
        tk = np.linspace(0.0, s, self.N + 1)
        Xr = np.column_stack([np.interp(tk, tf, xs[:, j]) for j in range(7)])
        Ur = np.zeros((self.N, 4))
        tu = np.arange(len(us)) * dt
        for k in range(self.N):
            sel = (tu >= tk[k]) & (tu < tk[k + 1])
            if sel.any():
                Ur[k] = us[sel].mean(axis=0)
        Ur[:, 3] = np.maximum(Ur[:, 3], np.linalg.norm(Ur[:, :3], axis=1))
        return Xr, Ur, s

    # ---------------------------------------------------------------- plan execution
    @staticmethod
    def _interval(plan, t):
        dt = plan["s"] / len(plan["U"])
        tau = (t - plan["t0"]) / dt
        k = int(np.floor(tau))
        return k, tau - k, dt

    def _frac(self, plan, k):
        if k < 0 or k >= len(plan["U"]):
            return 0.0
        return float(plan["U"][k, 3]) / self.t_max

    def _plan_control(self, plan, t):
        """Executed thrust [T(3), Gamma] at time t (PWM for sub-floor interval averages)."""
        k, phase, _ = self._interval(plan, t)
        if k < 0 or k >= len(plan["U"]):
            return np.zeros(4)
        f = self._frac(plan, k)
        if f < 1e-3:
            return np.zeros(4)
        u = plan["U"][k]
        d = u[:3] / max(float(np.linalg.norm(u[:3])), 1e-9)
        if f >= self.thr_min:
            return np.r_[d * f * self.t_max, f * self.t_max]
        f_prev, f_next = self._frac(plan, k - 1), self._frac(plan, k + 1)
        later = any(self._frac(plan, j) > 1e-3 for j in range(k + 1, len(plan["U"])))
        if f_prev > 1e-3 and later:
            # inside the burn: stay lit at the throttle floor (one contiguous burn, no relight);
            # the small extra impulse is absorbed by the next re-plan
            return np.r_[d * self.thr_min * self.t_max, self.thr_min * self.t_max]
        if f_prev >= f_next and f_prev > 1e-3:
            on = phase < f  # continue the previous burn, cut off inside the interval
        elif f_next > 1e-3:
            on = phase > 1.0 - f  # ignite inside the interval, continue into the next
        else:
            on = abs(phase - 0.5) < 0.5 * f
        return np.r_[d * self.t_max, self.t_max] if on else np.zeros(4)

    def _next_burn_dir(self, plan, t):
        k, _, dt = self._interval(plan, t)
        n_lead = int(np.ceil(self.lead_s / dt)) + 1
        for j in range(max(k, 0), min(k + n_lead, len(plan["U"]))):
            if self._frac(plan, j) > 1e-3:
                return plan["U"][j, :3]
        return None

    # ---------------------------------------------------------------- planning
    def _accept(self, sol):
        return sol["ip_err_m"] < self.max_ip_err and abs(sol["h_err_m"]) < 2000.0

    def _replan(self, x0, t, prev, burn_allowed=True, burning_now=False):
        """Warm-started re-solve; the first plan is a multi-start over the initial ignition
        altitude (the burn timing is non-convex: several local optima), keeping the least fuel."""
        if prev is not None:
            Xr, Ur, s = self._initial_guess(x0, prev, t)
            if not burn_allowed:
                Ur = np.zeros_like(Ur)
            sol = self.solver.solve(x0, Xr, Ur, s, burn_allowed, burning_now)
            n_starts = 1
        else:
            sols = []
            for h_ign in self.init_igns:
                self.init_ign = h_ign
                sols.append(self.solver.solve(x0, *self._initial_guess(x0)))
            good = [c for c in sols if self._accept(c)] or sols
            sol = min(good, key=lambda c: c["fuel_kg"])
            sol = {**sol, "wall_s": sum(c["wall_s"] for c in sols)}
            n_starts = len(sols)
        ok = self._accept(sol)
        rec = {
            "t": float(t), "h_m": float(-x0[2]), "accepted": bool(ok), "starts": n_starts,
            **{k: sol[k] for k in ("converged", "iters", "fuel_kg", "ip_err_m", "h_err_m",
                                   "v_final_mps", "q_max_pa", "heat_max", "wall_s", "s")},
        }
        self.solve_log.append(rec)
        if not ok:
            return prev, rec
        return {"t0": float(t), "s": sol["s"], "U": sol["U"], "X": sol["X_true"]}, rec

    def _command(self, x_hat, t, mem):
        plan = mem.get("plan")
        q_bn = np.asarray(x_hat.q_bn, float)
        v = np.asarray(x_hat.v_ned, float)
        if plan is None:  # fallback: heuristic retro burn
            x = np.r_[np.asarray(x_hat.r_ned, float), v, float(x_hat.m)]
            sp = float(np.linalg.norm(v))
            fire = mem.get("burning", False) or (-x[2] < self.fb_ign and v[2] > 0.0)
            if sp < self.fb_cut:
                fire = False
            mem = {**mem, "burning": bool(fire)}
            u = np.r_[-self.t_max * v / max(sp, 1e-6), self.t_max] if fire else np.zeros(4)
        else:
            u = self._plan_control(plan, t)
            if mem.get("burn_done", False):
                u = np.zeros(4)  # single burn: no relight after cutoff
            elif u[3] == 0.0 and mem.get("fired", False):
                k, _, _ = self._interval(plan, t)
                nxt = [j for j in range(max(k, 0), len(plan["U"])) if self._frac(plan, j) > 1e-3]
                if nxt:  # gap inside the burn window: hold the floor instead of cutting off
                    d = plan["U"][nxt[0], :3]
                    d = d / max(float(np.linalg.norm(d)), 1e-9)
                    u = np.r_[d * self.thr_min * self.t_max, self.thr_min * self.t_max]
        if u[3] > 0.0:
            mem = {**mem, "fired": True}
            q_ref = thrust_aligned_quat(u[:3], np.pi / 2)
            return thrust_command(int(Phase.REENTRY_BURN), u[:3], q_ref, self.active), mem
        if mem.get("fired", False) and not mem.get("burn_done", False):
            mem = {**mem, "burn_done": True, "t_cutoff": float(t)}
        d = None if plan is None or mem.get("burn_done") else self._next_burn_dir(plan, t)
        target = d if d is not None else -v
        q_ref = pointing_from(q_bn, target) if np.linalg.norm(target) > 1.0 else upright_quat()
        return attitude_command(int(Phase.AERO_DESCENT), q_ref, np.zeros_like(self.active)), mem

    def __call__(self, x_hat, t, memory):
        mem = dict(memory.get("entry") or self.initial_memory()["entry"])
        x0 = np.r_[np.asarray(x_hat.r_ned, float), np.asarray(x_hat.v_ned, float), float(x_hat.m)]
        due = mem.get("t_plan") is None or (t - mem["t_plan"] >= self.replan_s - 1e-9)
        if due and -x0[2] > self.replan_stop_alt and not mem.get("burn_done", False):
            first = mem.get("plan") is None
            mem["plan"], rec = self._replan(
                x0, float(t), mem.get("plan"), burning_now=bool(mem.get("fired", False))
            )
            mem["t_plan"] = float(t)
            if first and mem["plan"] is not None:  # keep the first plan for post-flight plots
                rec = {**rec, "plan_t0": float(t), "plan_s": float(mem["plan"]["s"]),
                       "plan_X": np.asarray(mem["plan"]["X"]).tolist(),
                       "plan_U": np.asarray(mem["plan"]["U"]).tolist()}
            mem["entry_log"] = [*mem.get("entry_log", []), rec]
        cmd, mem = self._command(x_hat, float(t), mem)
        return cmd, {**memory, "entry": mem}

    def track(self, x_hat, t, memory):
        mem = dict(memory.get("entry") or self.initial_memory()["entry"])
        cmd, mem = self._command(x_hat, float(t), mem)
        return cmd, {**memory, "entry": mem}


def build_entry_guidance(cfg_entry, params, nominal, active_engines, h_handover, atmosphere_model,
                         gravity):
    """Factory from the ``gnc.scheduler.entry`` config node."""
    atm = atmosphere_vec(
        atmosphere_model, float(params.atmosphere.rho0), float(params.atmosphere.scale_height),
        float(getattr(params.atmosphere, "delta_T", 0.0)),
    )
    mach, cda = drag_area_table(params, float(cfg_entry.get("drag_scale", 1.0)))
    model = EntryModel(float(gravity.mu), float(gravity.radius), atm, mach, cda, nominal["isp"])
    thrust_max = float(np.sum(active_engines)) * float(nominal["thrust_vac"])
    g = cfg_entry.get
    return EntryScvxGuidance(
        model, active_engines, thrust_max, float(nominal["throttle_min"]), h_handover,
        n_nodes=int(g("nodes", 40)),
        theta_max_deg=float(g("theta_max_deg", 5.0)),
        v_handover_max=None if g("v_handover_max_mps") is None else float(g("v_handover_max_mps")),
        m_reserve=float(nominal["m_dry"]) + float(g("landing_reserve_kg", 6000.0)),
        q_max=None if g("q_max_pa") is None else float(g("q_max_pa")),
        heat_max=None if g("heat_max") is None else float(g("heat_max")),
        aim_ne=tuple(float(a) for a in g("aim_ne_m", [1646.0, -46.0])),
        replan_s=float(g("replan_s", 2.0)),
        replan_stop_alt_m=float(g("replan_stop_alt_m", 12500.0)),
        attitude_lead_s=float(g("attitude_lead_s", 8.0)),
        init_ignition_alts_m=tuple(g("init_ignition_alts_m", [50000.0, 60000.0, 70000.0])),
        init_cutoff_speed_mps=float(g("init_cutoff_speed_mps", 900.0)),
        iters=int(g("iters", 25)),
        trust_weight=float(g("trust_weight", 1.0)),
        max_ip_err_m=float(g("max_ip_err_m", 5000.0)),
    )
