"""Whole-flight comparison (liftoff -> droneship): ZEM/ZEV vs LCvx vs SCvx landing guidance.

Runs the three configurations (truth navigation, the scenario default) and writes into
``report_assets/``:
    guidance_full_flight.pdf/png      altitude, speed, descent thrust and propellant histories
    guidance_full_flight_table.tex    touchdown KPIs and propellant per law
    guidance_full_flight.json         the same numbers

From the repository root (about 1.5 minutes with three worker processes):
    .venv/Scripts/python report_assets/generate_full_flight.py
"""

from __future__ import annotations

import json
import multiprocessing as mp
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "scripts"))

RUNS = {
    "zemzev": ("ZEM/ZEV (3-0-1)", ["scenario=launch_to_landing"], "#257de0", "-"),
    "lcvx": ("LCvx (3-0-3-1)", ["+experiment=project3_l2l_lcvx"], "#00b894", "--"),
    "scvx": ("SCvx (3-0-3-1)", ["+experiment=project3_l2l_scvx"], "#6a4ce2", ":"),
}


def _run(key):
    import run_guidance_campaign as C

    from sim.run import run_configured

    _, r = run_configured(C._compose(RUNS[key][1]), record_telemetry=False)
    per_tick = r.aux.get("per_tick") or []
    contact = r.landing_class is not None
    phase = np.asarray(r.phase)
    m = np.asarray(r.m)
    i_sep = int(np.argmax(phase < 100)) if np.any(phase < 100) else 0
    return key, {
        "t": np.asarray(r.t).tolist(),
        "alt": (-np.asarray(r.r_ned)[:, 2]).tolist(),
        "speed": np.linalg.norm(np.asarray(r.v_ned), axis=1).tolist(),
        "m": m.tolist(),
        "tick_t": [p["t"] for p in per_tick],
        "thrust": [p.get("thrust_mag", 0.0) for p in per_tick],
        "kpi": {
            "landing_class": r.landing_class,
            "miss_m": float(r.landing_position_error) if contact else None,
            "speed_mps": float(r.landing_speed) if contact else None,
            "vz_mps": float(r.landing_speed_vertical) if contact else None,
            "tilt_deg": float(np.rad2deg(r.landing_tilt)) if contact else None,
            "t_touchdown_s": float(r.t[-1]),
            "propellant_left_kg": float(r.fuel_margin),
            "descent_propellant_kg": float(m[i_sep] - m[-1]),
        },
    }


def main():
    with mp.get_context("spawn").Pool(3) as pool:
        data = dict(pool.map(_run, list(RUNS)))

    fig, ax = plt.subplots(2, 2, figsize=(7.2, 5.2))
    for key, (label, _, color, ls) in RUNS.items():
        d = data[key]
        t = np.asarray(d["t"])
        kw = dict(color=color, ls=ls, label=label)
        ax[0, 0].plot(t, np.asarray(d["alt"]) / 1e3, **kw)
        ax[0, 1].plot(t, d["speed"], **kw)
        tt, th = np.asarray(d["tick_t"]), np.asarray(d["thrust"]) / 1e3
        sel = tt >= 440
        ax[1, 0].plot(tt[sel], th[sel], **kw)
        ax[1, 1].plot(t[t >= 440], np.asarray(d["m"])[t >= 440] / 1e3, **kw)
    ax[0, 0].set(title="Altitude", xlabel="Time [s]", ylabel="Altitude [km]")
    ax[0, 1].set(title="Speed", xlabel="Time [s]", ylabel="Speed [m/s]")
    ax[1, 0].set(title="Thrust, descent (t > 440 s)", xlabel="Time [s]", ylabel="Thrust [kN]")
    ax[1, 1].set(title="Vehicle mass, descent (t > 440 s)", xlabel="Time [s]", ylabel="Mass [t]")
    for a in ax.flat:
        a.grid(True, color="#e3e3e3", lw=0.6)
        a.spines[["top", "right"]].set_visible(False)
    ax[0, 0].legend(frameon=False, fontsize=7.5)
    fig.tight_layout()
    for ext in ("pdf", "png"):
        fig.savefig(OUT / f"guidance_full_flight.{ext}", bbox_inches="tight", dpi=200)
    plt.close(fig)

    kpis = {key: data[key]["kpi"] for key in RUNS}
    (OUT / "guidance_full_flight.json").write_text(json.dumps(kpis, indent=2), encoding="utf-8")

    def f(x, nd=1):
        return "--" if x is None else f"{x:.{nd}f}"

    lines = [
        r"\begin{tabular}{lcrrrrr}",
        r"\toprule",
        r"Landing guidance & Class & Miss [m] & $|v|$ [m/s] & Tilt [deg] & "
        r"Descent prop.\ [kg] & Left [kg] \\",
        r"\midrule",
    ]
    for key, (label, *_rest) in RUNS.items():
        k = kpis[key]
        lines.append(
            f"{label} & {k['landing_class']} & {f(k['miss_m'])} & {f(k['speed_mps'], 2)} & "
            f"{f(k['tilt_deg'])} & {f(k['descent_propellant_kg'], 0)} & "
            f"{f(k['propellant_left_kg'], 0)} " + "\\\\"
        )
    lines += [r"\bottomrule", r"\end{tabular}"]
    (OUT / "guidance_full_flight_table.tex").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps(kpis, indent=2))


if __name__ == "__main__":
    main()
