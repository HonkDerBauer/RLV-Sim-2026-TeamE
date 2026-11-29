"""Project 3 guidance verification and robustness campaign.

Runs every guidance law over a fixed matrix of cases (nominal, initial-condition dispersion,
navigation faults, model mismatch, wind, delay) with fixed seeds. All runs use the Project 3
presets (``configs/experiment/project3_*.yaml``): pad landing, ESKF navigation on synthetic
sensors, so guidance only ever sees ``x_hat``.

Outputs (``results/guidance_campaign/<stamp>/`` unless ``--out`` is given):
    runs.csv            one row per run (KPIs, fuel, compute time, solver health)
    summary.json        per (law, case): success/soft rates and KPI statistics
    compute_times.json  per law: every guidance call's wall time [ms] (nominal + dispersion)
    histories/<law>__<case>__s<seed>.npz   full time histories (nominal, single-seed cases only)
    manifest.json       law presets, case overrides, seeds, git revision

Usage (repo root, venv active):
    python scripts/run_guidance_campaign.py                     # full matrix
    python scripts/run_guidance_campaign.py --quick             # 4 dispersion / 2 wind seeds
    python scripts/run_guidance_campaign.py --laws zemzev lcvx_fixed --cases nominal dispersion
"""

from __future__ import annotations

import os

os.environ.setdefault("OMP_NUM_THREADS", "1")

import argparse
import csv
import datetime as _dt
import json
import multiprocessing as mp
import subprocess
import sys
import time
import traceback
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CONFIG_DIR = str(ROOT / "configs")

# Law name -> preset overrides.
LAWS: dict[str, list[str]] = {
    "zemzev": ["+experiment=project3_zemzev"],
    "zemzev_opt": ["+experiment=project3_zemzev_optimal"],
    "lcvx_fixed": ["+experiment=project3_lcvx_fixed"],
    "lcvx_first": ["+experiment=project3_lcvx_first"],
    "lcvx_free": ["+experiment=project3_lcvx"],
    "scvx": ["+experiment=project3_scvx"],
}
DEFAULT_LAWS = list(LAWS)

# Evaluated dispersion envelope (1 sigma). The pdg default (50 m / 5 m/s) asks for lateral diverts
# outside the single-engine 15 deg tilt authority from 300 m (see
# docs/reference/launch_to_landing.md section 5.4), so the guidance comparison uses this
# documented, smaller envelope.
DISP = [
    "scenario.dispersion.enable=true",
    "scenario.dispersion.pos_sigma=[10.0,10.0,15.0]",
    "scenario.dispersion.vel_sigma=[1.0,1.0,2.0]",
]
NAV = "gnc.navigation."

# Case name -> (group, overrides, seeds key). Seeds key "single" = --single-seeds, "mc" = dispersion
# seeds, "wind" = wind seeds.
CASES: dict[str, tuple[str, list[str], str]] = {
    "nominal": ("nominal", [], "single"),
    "dispersion": ("dispersion", DISP, "mc"),
    # Navigation error (pdg touchdown is at ~17-18 s).
    "gnss_outage": (
        "navigation",
        [f"{NAV}gnss_outage_start=8.0", f"{NAV}gnss_outage_end=60.0"],
        "single",
    ),
    "gnss_outlier": ("navigation", [f"{NAV}gnss_outlier_times=[12.0]"], "single"),
    "gnss_outlier_gated": (
        "navigation",
        [f"{NAV}gnss_outlier_times=[12.0]", f"{NAV}gnss_gate_threshold=16.812"],
        "single",
    ),
    "imu_bias_x5": (
        "navigation",
        [f"{NAV}accel_bias=[0.125,-0.1,0.175]", f"{NAV}gyro_bias_deg=[0.025,-0.03,0.02]"],
        "single",
    ),
    "prior_offset": (
        "navigation",
        [
            f"{NAV}prior_position_offset=[15.0,-10.0,5.0]",
            f"{NAV}prior_velocity_offset=[1.0,0.0,-1.0]",
        ],
        "single",
    ),
    # Model mismatch (truth plant differs from the nominal planning model).
    "mass_est_+3pct": ("model", [f"{NAV}mass_estimate_bias_kg=900.0"], "single"),
    "mass_est_-3pct": ("model", [f"{NAV}mass_estimate_bias_kg=-900.0"], "single"),
    "thrust_-15pct": ("model", ["fault=engine_underperform"], "single"),
    "drag_+30pct": ("model", ["environment.atmosphere.density_scale=1.3"], "single"),
    "realistic_actuators": ("model", ["plant/actuator=realistic"], "single"),
    # Optional environment / timing.
    "wind_dryden": ("environment", ["environment/wind=dryden"], "wind"),
    "delay_2ticks": ("environment", ["gnc.delay_ticks=2"], "single"),
    # Sensitivity sweeps (thrust loss and mass-estimate error magnitude).
    **{
        f"thrust_-{p}pct": ("sensitivity", [f"fault.thrust_scale={1 - p / 100:.2f}"], "single")
        for p in (5, 10, 20, 25)
    },
    **{
        f"mass_est_{s:+d}pct": (
            "sensitivity",
            [f"{NAV}mass_estimate_bias_kg={s * 300.0}"],
            "single",
        )
        for s in (-6, -1, 1, 6)
    },
}


def _compose(overrides):
    from hydra import compose, initialize_config_dir
    from hydra.core.global_hydra import GlobalHydra

    GlobalHydra.instance().clear()
    with initialize_config_dir(version_base=None, config_dir=CONFIG_DIR):
        return compose(config_name="config", overrides=overrides)


def _tilt_deg(q_bn):
    """Angle between body +x and NED up for each quaternion row [w, x, y, z]."""
    q = np.asarray(q_bn, float)
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    # Body-x in NED = first column of C_nb (body->NED); its D component is 2(xz - wy).
    bx_d = 2.0 * (x * z - w * y)
    return np.rad2deg(np.arccos(np.clip(-bx_d, -1.0, 1.0)))


def _guidance_wall_ms(aux) -> list[float]:
    if "zemzev" in aux:
        return [float(r["wall_ms"]) for r in aux["zemzev"] if r.get("wall_ms") is not None]
    solver = aux.get("solver") or {}
    per = solver.get("per_solve") or []
    return [float(r["wall_ms"]) for r in per if r.get("wall_ms") is not None]


def _nav_error_at_end(result):
    nav = result.navigation
    if nav is None or len(nav.truth.t) == 0:
        return None, None
    dr = np.asarray(nav.truth.r_ned[-1]) - np.asarray(nav.estimate.r_ned[-1])
    dv = np.asarray(nav.truth.v_ned[-1]) - np.asarray(nav.estimate.v_ned[-1])
    return float(np.linalg.norm(dr)), float(np.linalg.norm(dv))


def _run_one(job: dict) -> dict:
    """Worker: compose, run, reduce to a KPI row (and optionally save histories)."""
    sys.path[:0] = [str(ROOT / "src")]
    from sim.run import run_configured

    row = {"law": job["law"], "case": job["case"], "group": job["group"], "seed": job["seed"]}
    t0 = time.perf_counter()
    try:
        cfg = _compose(job["overrides"] + [f"seed={job['seed']}"])
        _, r = run_configured(cfg, record_telemetry=True)
    except Exception as exc:  # a crashed run is a result, not a campaign abort
        row.update(error=f"{type(exc).__name__}: {exc}", traceback=traceback.format_exc(limit=3))
        return row
    contact = r.landing_class is not None
    m = np.asarray(r.m, float)
    tilt = _tilt_deg(r.q_bn)
    per_tick = r.aux.get("per_tick") or []
    thrust = np.array([float(p.get("thrust_mag", 0.0)) for p in per_tick]) if per_tick else None
    wall = _guidance_wall_ms(r.aux)
    solver = r.aux.get("solver") or {}
    nav_pos_err, nav_vel_err = _nav_error_at_end(r)
    row.update(
        landing_class=r.landing_class,
        success=bool(r.success),
        termination_reason=int(r.termination_reason),
        pos_err_m=float(r.landing_position_error) if contact else None,
        speed_mps=float(r.landing_speed) if contact else None,
        vz_mps=float(r.landing_speed_vertical) if contact else None,
        vh_mps=float(r.landing_speed_horizontal) if contact else None,
        tilt_td_deg=float(np.rad2deg(r.landing_tilt)) if contact else None,
        fuel_used_kg=float(m[0] - m[-1]),
        fuel_margin_kg=float(r.fuel_margin),
        t_touchdown_s=float(r.t[-1]),
        t_ignition_s=r.aux.get("t_ignition"),
        max_tilt_deg=float(np.max(tilt)),
        max_thrust_kN=None if thrust is None else float(np.max(thrust) / 1e3),
        nav_pos_err_end_m=nav_pos_err,
        nav_vel_err_end_mps=nav_vel_err,
        n_guidance_calls=len(wall),
        guidance_ms_mean=float(np.mean(wall)) if wall else None,
        guidance_ms_p95=float(np.percentile(wall, 95)) if wall else None,
        guidance_ms_max=float(np.max(wall)) if wall else None,
        n_solves=solver.get("n_solves"),
        n_solver_infeasible=solver.get("n_solver_infeasible"),
        n_postcheck_rejected=solver.get("n_postcheck_rejected_solves"),
        n_grid_fallback=solver.get("n_grid_fallback"),
        run_wall_s=time.perf_counter() - t0,
        _wall_ms=wall,
    )
    if job.get("history_path"):
        _save_history(job["history_path"], r, tilt)
    return row


def _save_history(path, r, tilt):
    per_tick = r.aux.get("per_tick") or []

    def pt(key, width=None):
        if not per_tick:
            return np.zeros((0,))
        vals = [p.get(key) for p in per_tick]
        return np.asarray(
            [v if v is not None else (np.zeros(width) if width else np.nan) for v in vals], float
        )

    arrays = dict(
        t=np.asarray(r.t),
        r_ned=np.asarray(r.r_ned),
        v_ned=np.asarray(r.v_ned),
        q_bn=np.asarray(r.q_bn),
        m=np.asarray(r.m),
        phase=np.asarray(r.phase),
        tilt_deg=tilt,
        tick_t=pt("t"),
        thrust_mag=pt("thrust_mag"),
        throttle_eff=pt("throttle_eff"),
        mdot=pt("mdot"),
    )
    if r.navigation is not None and len(r.navigation.estimate.t):
        nav = r.navigation
        arrays["nav_t"] = np.asarray(nav.estimate.t, float)
        arrays["nav_r_hat"] = np.asarray(nav.estimate.r_ned, float)
        arrays["nav_v_hat"] = np.asarray(nav.estimate.v_ned, float)
        arrays["nav_r_true"] = np.asarray(nav.truth.r_ned, float)
        arrays["nav_v_true"] = np.asarray(nav.truth.v_ned, float)
    zz = r.aux.get("zemzev")
    if zz:
        keys = ("tgo", "zem", "zev", "a_cmd", "a_sat")
        burn = [z for z in zz if all(z.get(k) is not None for k in keys)]
        arrays["zz_t"] = np.asarray([z["t"] for z in burn], float)
        arrays["zz_tgo"] = np.asarray([z["tgo"] for z in burn], float)
        arrays["zz_zem"] = np.asarray([z["zem"] for z in burn], float).reshape(-1, 3)
        arrays["zz_zev"] = np.asarray([z["zev"] for z in burn], float).reshape(-1, 3)
        arrays["zz_a_cmd"] = np.asarray([z["a_cmd"] for z in burn], float).reshape(-1, 3)
        arrays["zz_a_sat"] = np.asarray([z["a_sat"] for z in burn], float).reshape(-1, 3)
    np.savez_compressed(path, **arrays)


def _stats(x):
    x = np.asarray([v for v in x if v is not None and np.isfinite(v)], float)
    if x.size == 0:
        return None
    return {
        "n": int(x.size),
        "mean": float(np.mean(x)),
        "std": float(np.std(x)),
        "p50": float(np.percentile(x, 50)),
        "p95": float(np.percentile(x, 95)),
        "max": float(np.max(x)),
    }


def summarize(rows):
    out = {}
    for row in rows:
        out.setdefault(row["law"], {}).setdefault(row["case"], []).append(row)
    summary = {}
    for law, cases in out.items():
        summary[law] = {}
        for case, rs in cases.items():
            ok = [r for r in rs if "error" not in r]
            summary[law][case] = {
                "group": rs[0]["group"],
                "n_runs": len(rs),
                "n_errors": len(rs) - len(ok),
                "success_rate": float(np.mean([r["success"] for r in ok])) if ok else None,
                "soft_rate": float(np.mean([r["landing_class"] == "soft" for r in ok]))
                if ok
                else None,
                "classes": {
                    c: sum(r["landing_class"] == c for r in ok)
                    for c in ("soft", "hard", "crash", None)
                },
                **{
                    key: _stats([r.get(key) for r in ok])
                    for key in (
                        "pos_err_m",
                        "speed_mps",
                        "vz_mps",
                        "vh_mps",
                        "tilt_td_deg",
                        "fuel_used_kg",
                        "max_tilt_deg",
                        "guidance_ms_mean",
                    )
                },
            }
    return summary


def _git_rev():
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    except Exception:
        return None


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--laws", nargs="+", default=DEFAULT_LAWS, choices=list(LAWS))
    ap.add_argument("--cases", nargs="+", default=list(CASES), choices=list(CASES))
    ap.add_argument("--mc-seeds", type=int, default=24, help="dispersion seeds")
    ap.add_argument("--wind-seeds", type=int, default=8)
    ap.add_argument(
        "--no-gate", action="store_true", help="disable the landing gate (comparison campaign)"
    )
    ap.add_argument("--single-seeds", type=int, default=5, help="seeds per non-MC case")
    ap.add_argument("--quick", action="store_true", help="4 dispersion and 2 wind seeds")
    ap.add_argument("--workers", type=int, default=max(1, min(8, (os.cpu_count() or 2) - 1)))
    ap.add_argument("--seed0", type=int, default=0)
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args(argv)
    if args.quick:
        args.mc_seeds, args.wind_seeds, args.single_seeds = 4, 2, 1

    stamp = _dt.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    out = args.out or ROOT / "results" / "guidance_campaign" / stamp
    (out / "histories").mkdir(parents=True, exist_ok=True)
    n_seeds = {"single": args.single_seeds, "mc": args.mc_seeds, "wind": args.wind_seeds}

    jobs = []
    for law in args.laws:
        for case in args.cases:
            group, overrides, key = CASES[case]
            for i in range(n_seeds[key]):
                seed = args.seed0 + i
                gate = []
                if args.no_gate:
                    gkey = "zemzev" if law.startswith("zemzev") else "convex"
                    gate = [f"gnc.guidance.{gkey}_gate_alt_m=null"]
                job = dict(
                    law=law,
                    case=case,
                    group=group,
                    seed=seed,
                    overrides=LAWS[law] + overrides + gate,
                )
                if key == "single" and i == 0:
                    job["history_path"] = str(out / "histories" / f"{law}__{case}__s{seed}.npz")
                jobs.append(job)
    print(f"{len(jobs)} runs, {args.workers} workers -> {out}", flush=True)

    rows = []
    t0 = time.perf_counter()
    ctx = mp.get_context("spawn")
    with ctx.Pool(args.workers) as pool:
        for k, row in enumerate(pool.imap_unordered(_run_one, jobs), 1):
            rows.append(row)
            tag = row.get("landing_class") or row.get("error", "?")[:60]
            print(
                f"[{k:4d}/{len(jobs)}] {row['law']:<11} {row['case']:<20} s{row['seed']:<3} {tag}",
                flush=True,
            )
    rows.sort(key=lambda r: (args.laws.index(r["law"]), args.cases.index(r["case"]), r["seed"]))

    compute = {}
    for r in rows:
        if r["case"] in ("nominal", "dispersion"):
            compute.setdefault(r["law"], []).extend(r.get("_wall_ms") or [])
    (out / "compute_times.json").write_text(json.dumps(compute))
    fields = [k for k in rows[0] if not k.startswith("_")]
    for r in rows:
        fields += [k for k in r if k not in fields and not k.startswith("_")]
    with (out / "runs.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    summary = summarize(rows)
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    manifest = {
        "laws": {k: LAWS[k] for k in args.laws},
        "cases": {k: CASES[k] for k in args.cases},
        "seeds": {"seed0": args.seed0, **n_seeds},
        "landing_gate": not args.no_gate,
        "git_rev": _git_rev(),
        "wall_s": time.perf_counter() - t0,
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2))

    print(
        f"\n{'law':<11} {'case':<20} {'n':>3} {'succ':>5} {'soft':>5} "
        f"{'pos p95':>8} {'v p95':>7} {'fuel':>7}"
    )
    for law, cases in summary.items():
        for case, s in cases.items():
            p = s["pos_err_m"] or {}
            v = s["speed_mps"] or {}
            fu = s["fuel_used_kg"] or {}
            sr = "-" if s["success_rate"] is None else f"{s['success_rate']:.2f}"
            so = "-" if s["soft_rate"] is None else f"{s['soft_rate']:.2f}"
            print(
                f"{law:<11} {case:<20} {s['n_runs']:>3} {sr:>5} {so:>5} "
                f"{p.get('p95', np.nan):8.2f} {v.get('p95', np.nan):7.2f} "
                f"{fu.get('mean', np.nan):7.0f}"
            )
    print(f"output: {out}")


if __name__ == "__main__":
    main()
