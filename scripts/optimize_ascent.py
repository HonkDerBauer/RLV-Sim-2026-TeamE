"""Optimized open-loop ascent: minimum-propellant pitch/throttle program to the staging state.

The ascent of ``scenario=launch_to_landing`` is open loop (a prescribed actuator timetable). This
pre-flight optimizer chooses that timetable by direct shooting on the full 6-DOF simulator:

    decision p = [kick gimbal, kick start, bucket throttle, bucket start, bucket end, MECO time]
    maximize   m(t_MECO)                              (minimum ascent propellant)
    subject to |v(t_MECO)|            >= v*           (staging state for the upper stage:
               gamma(t_MECO)          =  gamma* +-tol  the nominal timetable's MECO state)
               h(t_MECO)              >= h*
               max_t q(t)             <= q_max        (max-Q structural limit)

solved with SLSQP; gradients by forward differences, evaluated in parallel worker processes.
The separation follows 5 s after MECO as in the nominal timetable. Writes

    configs/experiment/project3_l2l_opt.yaml   whole flight: optimized ascent + SCvx entry +
                                               ZEM/ZEV landing from 12 km
    report_assets/ascent_opt.json              nominal vs optimized program and staging state

Usage (about 5-10 minutes with 4 workers):
    python scripts/optimize_ascent.py [--workers 4] [--maxiter 15]
"""

from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "src"))

N_ENG = 9
NAMES = ["kick_gimbal_rad", "kick_start_s", "bucket_throttle", "bucket_start_s", "bucket_end_s",
         "meco_s"]
P_NOM = np.array([0.0035, 10.0, 0.8, 50.0, 74.0, 135.0])
LO = np.array([0.0015, 6.0, 0.6, 30.0, 55.0, 125.0])
HI = np.array([0.0060, 16.0, 1.0, 60.0, 95.0, 145.0])
SCALE = np.array([1e-3, 1.0, 0.1, 5.0, 5.0, 5.0])
FD_STEP = np.array([5e-5, 0.2, 0.01, 0.5, 0.5, 0.2])
KICK_LEN_S = 2.0
SEP_AFTER_MECO_S = 5.0


def inputs_for(p):
    """Prescribed ascent timetable for decision vector ``p`` (times on the 1 ms plant grid)."""
    kick, t_kick, thr, t_dn, t_up, t_meco = (float(x) for x in p)

    def tt(x):
        return round(float(x), 3)

    return [
        {"t": 0.0, "label": "ascent", "throttle": 1.0, "fin_deployment": 0.0},
        {"t": tt(t_kick), "label": "pitch_kick", "gimbal": [[kick, 0.0]] * N_ENG},
        {"t": tt(t_kick + KICK_LEN_S), "label": "gravity_turn", "gimbal": 0.0},
        {"t": tt(t_dn), "label": "throttle_down", "throttle": thr},
        {"t": tt(t_up), "label": "full_thrust", "throttle": 1.0},
        {"t": tt(t_meco), "label": "meco_coast", "throttle": 0.0},
        {"t": tt(t_meco + SEP_AFTER_MECO_S), "label": "separation", "separate": True,
         "fin_deployment": 1.0},
    ]


def _atmosphere():
    from gnc.guidance.entry_scvx import atmosphere_vec

    return atmosphere_vec("ussa_poly", 1.225, 8500.0)


def evaluate(p):
    """Fly the ascent for ``p``; return the staging state and the max dynamic pressure."""
    import run_guidance_campaign as C
    from omegaconf import open_dict

    from sim.run import run_configured

    p = np.asarray(p, float)
    if not (p[1] + KICK_LEN_S < p[3] < p[4] < p[5]):
        return {"ok": False}
    cfg = C._compose(["scenario=launch_to_landing"])
    with open_dict(cfg):
        cfg.scenario.inputs = inputs_for(p)
        cfg.scenario.horizon.t_max = round(float(p[5]) + SEP_AFTER_MECO_S + 0.5, 3)
    _, r = run_configured(cfg, record_telemetry=False)
    t, rr, v, m = (np.asarray(x) for x in (r.t, r.r_ned, r.v_ned, r.m))

    def at(arr, tq):
        return np.array([np.interp(tq, t, arr[:, j]) for j in range(arr.shape[1])])

    t_meco = float(p[5])
    v_m, r_m = at(v, t_meco), at(rr, t_meco)
    sp = float(np.linalg.norm(v_m))
    rho, _ = _atmosphere()(-rr[:, 2])
    q = 0.5 * rho * np.sum(v**2, axis=1)
    asc = t <= t_meco
    return {
        "ok": True,
        "m_meco": float(np.interp(t_meco, t, m)),
        "v": sp,
        "gamma_deg": float(np.rad2deg(np.arcsin(-v_m[2] / sp))),
        "h": float(-r_m[2]),
        "downrange_n": float(r_m[0]),
        "q_max": float(np.max(q[asc])),
        "t_q_max": float(t[asc][np.argmax(q[asc])]),
    }


class Problem:
    """SLSQP wrapper: one parallel batch (point + forward differences) per new iterate."""

    def __init__(self, pool, target, q_max, gamma_tol):
        self.pool, self.target, self.q_max, self.gamma_tol = pool, target, q_max, gamma_tol
        self.cache: dict = {}
        self.history: list = []

    def _batch(self, z):
        key = tuple(np.round(z, 10))
        if key in self.cache:
            return self.cache[key]
        p = np.clip(z * SCALE, LO, HI)
        pts = [p] + [p + np.eye(6)[i] * FD_STEP[i] for i in range(6)]
        res = self.pool.map(evaluate, pts)
        f0 = self._funcs(res[0])
        jac = {
            k: np.array([(self._funcs(res[i + 1])[k] - f0[k]) / FD_STEP[i] * SCALE[i]
                         for i in range(6)])
            for k in f0
        }
        self.cache[key] = (f0, jac, res[0])
        self.history.append({"p": p.tolist(), **res[0]})
        print(f"  eval {len(self.history):2d}: m_meco {res[0].get('m_meco', 0):.0f} kg  "
              f"v {res[0].get('v', 0):.1f}  gamma {res[0].get('gamma_deg', 0):.2f}  "
              f"h {res[0].get('h', 0) / 1e3:.2f} km  qmax {res[0].get('q_max', 0) / 1e3:.2f} kPa",
              flush=True)
        return self.cache[key]

    def _funcs(self, e):
        if not e.get("ok"):
            return {"obj": 1e3, "v": -1e3, "g_lo": -1e3, "g_hi": -1e3, "h": -1e3, "q": -1e3}
        tg = self.target
        return {
            "obj": -e["m_meco"] / 1e3,  # [t]
            "v": (e["v"] - tg["v"]) / 10.0,
            "g_lo": (e["gamma_deg"] - (tg["gamma_deg"] - self.gamma_tol)),
            "g_hi": ((tg["gamma_deg"] + self.gamma_tol) - e["gamma_deg"]),
            "h": (e["h"] - tg["h"]) / 1e3,
            "q": (self.q_max - e["q_max"]) / 1e3,
        }

    def fun(self, z):
        return self._batch(z)[0]["obj"]

    def jac(self, z):
        return self._batch(z)[1]["obj"]

    def cons(self):
        return [
            {"type": "ineq", "fun": (lambda z, k=k: self._batch(z)[0][k]),
             "jac": (lambda z, k=k: self._batch(z)[1][k])}
            for k in ("v", "g_lo", "g_hi", "h", "q")
        ]


def write_preset(p, path):
    lines = [
        "# @package _global_",
        "# Whole flight with optimization-based guidance before the landing (generated by",
        "# scripts/optimize_ascent.py; do not edit by hand):",
        "#   ascent  - minimum-propellant open-loop program to the nominal staging state",
        "#   entry   - SCvx entry burn + engine-off descent to 12 km, re-planned on the estimate",
        "#   landing - ZEM/ZEV from 12 km with a contact cutoff",
        "#   python scripts/run_single.py +experiment=project3_l2l_opt",
        "defaults:",
        "  - override /scenario: launch_to_landing",
        "",
        "gnc:",
        "  scheduler:",
        "    entry_law: scvx",
        "    reentry_start_altitude: 100000.0",
        "  guidance:",
        "    zemzev_contact_cutoff_alt_m: 0.15",
        "",
        "scenario:",
        "  inputs:",
    ]
    for row in inputs_for(p):
        items = ", ".join(f"{k}: {json.dumps(v)}" for k, v in row.items())
        lines.append(f"    - {{{items}}}")
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    from scipy.optimize import minimize

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--maxiter", type=int, default=15)
    ap.add_argument("--gamma-tol-deg", type=float, default=0.25)
    ap.add_argument("--q-max-pa", type=float, default=None,
                    help="max-Q limit (default: the nominal timetable's max-Q)")
    args = ap.parse_args()
    started = time.perf_counter()
    with mp.get_context("spawn").Pool(args.workers) as pool:
        nominal = pool.map(evaluate, [P_NOM])[0]
        target = {k: nominal[k] for k in ("v", "gamma_deg", "h")}
        q_max = float(args.q_max_pa or nominal["q_max"])
        print("nominal:", {k: round(v, 2) if isinstance(v, float) else v
                           for k, v in nominal.items()}, flush=True)
        prob = Problem(pool, target, q_max, args.gamma_tol_deg)
        res = minimize(
            prob.fun, P_NOM / SCALE, jac=prob.jac, constraints=prob.cons(),
            bounds=list(zip(LO / SCALE, HI / SCALE, strict=True)), method="SLSQP",
            options={"maxiter": args.maxiter, "ftol": 1e-4},
        )
        p_opt = np.clip(res.x * SCALE, LO, HI)
        best = pool.map(evaluate, [p_opt])[0]
    out = {
        "nominal_p": dict(zip(NAMES, P_NOM.tolist(), strict=True)),
        "optimized_p": dict(zip(NAMES, p_opt.tolist(), strict=True)),
        "nominal": nominal,
        "optimized": best,
        "target": target,
        "q_limit_pa": q_max,
        "gamma_tol_deg": args.gamma_tol_deg,
        "propellant_saved_kg": best["m_meco"] - nominal["m_meco"],
        "slsqp": {"success": bool(res.success), "message": str(res.message), "nit": int(res.nit)},
        "evaluations": len(prob.history),
        "wall_s": time.perf_counter() - started,
        "history": prob.history,
    }
    (ROOT / "report_assets" / "ascent_opt.json").write_text(json.dumps(out, indent=2),
                                                           encoding="utf-8")
    write_preset(p_opt, ROOT / "configs" / "experiment" / "project3_l2l_opt.yaml")
    print(json.dumps({k: out[k] for k in ("optimized_p", "optimized", "propellant_saved_kg",
                                          "slsqp", "wall_s")}, indent=2))


if __name__ == "__main__":
    main()
