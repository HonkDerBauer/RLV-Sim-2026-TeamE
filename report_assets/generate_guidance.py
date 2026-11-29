"""Project 3 guidance figures, tables and metrics from a guidance campaign.

The campaign (``scripts/run_guidance_campaign.py``) runs the simulator; this script only reads
its outputs and never re-runs a simulation. From the repository root:

    .venv/Scripts/python scripts/run_guidance_campaign.py --out results/guidance_campaign/latest
    .venv/Scripts/python report_assets/generate_guidance.py
    .venv/Scripts/python report_assets/generate_guidance.py --campaign <dir>

Writes into ``report_assets/``:
    guidance_trajectory.pdf/png      3D path, ground track, altitude and speed histories (nominal)
    guidance_thrust.pdf/png          thrust magnitude, tilt and glide-slope angle with limits
    guidance_zemzev.pdf/png          ZEM, ZEV, t_go and commanded vs achievable acceleration
    guidance_navigation.pdf/png      navigation error seen by guidance (nominal, ESKF)
    guidance_dispersion.pdf/png      Monte Carlo touchdown miss vs speed, fuel distribution
    guidance_robustness.pdf/png      soft-landing rate per law and case (heat table)
    guidance_sensitivity.pdf/png     soft rate / touchdown speed vs thrust loss and mass error
    guidance_compute.pdf/png         wall time per guidance call, per law
    guidance_nominal_table.tex       nominal KPIs per law
    guidance_robustness_table.tex    success / soft rate and p95 KPIs per law and case
    guidance_gate_table.tex          soft landings without -> with the landing gate
    guidance_metrics.json            everything above as numbers + campaign manifest
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent

# Fixed law order and colors (reference categorical palette, slots 1-5, never cycled).
LAW_ORDER = ["zemzev", "zemzev_opt", "lcvx_fixed", "lcvx_first", "lcvx_free", "scvx"]
LAW_LABEL = {
    "zemzev": "ZEM/ZEV (fixed $t_f$)",
    "zemzev_opt": "ZEM/ZEV (optimal $t_{go}$)",
    "lcvx_fixed": "LCvx (fixed $t_f$)",
    "lcvx_first": "LCvx (free $t_f$, early ign.)",
    "lcvx_free": "LCvx (free $t_f$, late ign.)",
    "scvx": "SCvx (late ign.)",
}
LAW_PLAIN = {
    k: v.replace("$", "").replace("_{go}", "_go").replace("_f", "_f") for k, v in LAW_LABEL.items()
}
COLOR = {
    "zemzev": "#257de0",
    "zemzev_opt": "#f47230",
    "lcvx_fixed": "#00b894",
    "lcvx_first": "#f2a600",
    "lcvx_free": "#ee7fac",
    "scvx": "#6a4ce2",
}
STYLE = {
    "zemzev": "-",
    "zemzev_opt": "--",
    "lcvx_fixed": "-",
    "lcvx_first": "-.",
    "lcvx_free": "--",
    "scvx": ":",
}
CASE_LABEL = {
    "nominal": "Nominal",
    "dispersion": "IC dispersion (MC)",
    "gnss_outage": "GNSS outage from 8 s",
    "gnss_outlier": "GNSS outlier (no gate)",
    "gnss_outlier_gated": "GNSS outlier (NIS gate)",
    "imu_bias_x5": "IMU bias x5",
    "prior_offset": "Nav prior offset",
    "mass_est_+3pct": "Mass estimate +3%",
    "mass_est_-3pct": "Mass estimate -3%",
    "thrust_-15pct": "Thrust -15%",
    "drag_+30pct": "Air density +30%",
    "realistic_actuators": "Realistic actuators",
    "wind_dryden": "Dryden wind (MC)",
    "delay_2ticks": "GNC delay 40 ms",
}

plt.rcParams.update(
    {
        "font.size": 9,
        "axes.titlesize": 9,
        "axes.labelsize": 9,
        "legend.fontsize": 7.5,
        "axes.grid": True,
        "grid.color": "#e3e3e3",
        "grid.linewidth": 0.6,
        "axes.edgecolor": "#9c9c9c",
        "axes.spines.top": False,
        "axes.spines.right": False,
        "lines.linewidth": 1.6,
        "savefig.dpi": 200,
    }
)


def save(fig, name):
    fig.savefig(OUT / f"{name}.pdf", bbox_inches="tight")
    fig.savefig(OUT / f"{name}.png", bbox_inches="tight")
    plt.close(fig)
    print(f"wrote {name}.pdf/png")


def load_rows(path):
    num = {
        "seed",
        "termination_reason",
        "n_guidance_calls",
        "n_solves",
        "n_solver_infeasible",
        "n_postcheck_rejected",
        "n_grid_fallback",
    }
    rows = []
    with path.open(encoding="utf-8") as f:
        for r in csv.DictReader(f):
            out = {}
            for k, v in r.items():
                if v in ("", "None"):
                    out[k] = None
                elif k in ("law", "case", "group", "landing_class", "error", "traceback"):
                    out[k] = v
                elif k == "success":
                    out[k] = v == "True"
                else:
                    try:
                        out[k] = int(float(v)) if k in num else float(v)
                    except ValueError:
                        out[k] = v
            rows.append(out)
    return rows


def thrust_limits():
    """Nominal single-engine sea-level thrust bounds [kN] and the tilt / glide-slope limits."""
    import yaml

    eng = yaml.safe_load((ROOT / "configs/plant/vehicle/falcon9_stage1.yaml").read_text())[
        "engines"
    ]
    t_vac = float(np.atleast_1d(eng["thrust_vac"])[0])
    t_min = float(np.atleast_1d(eng["throttle_min"])[0])
    a_e = float(np.atleast_1d(eng["nozzle_exit_area"])[0])
    debit = 101325.0 * a_e
    guid = yaml.safe_load((ROOT / "configs/gnc/guidance/lcvx.yaml").read_text())
    return {
        "t_max_kN": (t_vac - debit) / 1e3,
        "t_min_kN": (t_min * t_vac - debit) / 1e3,
        "tilt_max_deg": float(guid["attitude_tilt_max_deg"]),
        "glideslope_deg": float(guid["convex_glideslope_deg"]),
    }


def histories(camp, case="nominal", seed=0):
    out = {}
    for law in LAW_ORDER:
        p = camp / "histories" / f"{law}__{case}__s{seed}.npz"
        if p.exists():
            with np.load(p) as d:
                out[law] = {k: d[k] for k in d.files}
    return out


def fig_trajectory(h):
    fig = plt.figure(figsize=(7.2, 5.6))
    ax3 = fig.add_subplot(2, 2, 1, projection="3d")
    ax_gt = fig.add_subplot(2, 2, 2)
    ax_h = fig.add_subplot(2, 2, 3)
    ax_v = fig.add_subplot(2, 2, 4)
    for law, d in h.items():
        r, v, t = d["r_ned"], d["v_ned"], d["t"]
        kw = dict(color=COLOR[law], ls=STYLE[law], label=LAW_LABEL[law])
        ax3.plot(r[:, 1], r[:, 0], -r[:, 2], **kw)
        ax_gt.plot(r[:, 1], r[:, 0], **kw)
        ax_h.plot(t, -r[:, 2], **kw)
        ax_v.plot(t, v[:, 2], **kw)
        ax_v.plot(t, np.hypot(v[:, 0], v[:, 1]), color=COLOR[law], ls=STYLE[law], lw=0.9, alpha=0.6)
    ax3.set_xlabel("East [m]")
    ax3.set_ylabel("North [m]")
    ax3.set_zlabel("Altitude [m]")
    ax3.set_title("3D trajectory")
    ax_gt.plot(0, 0, marker="x", color="#3d3d3d", ms=8)
    ax_gt.set_xlabel("East [m]")
    ax_gt.set_ylabel("North [m]")
    ax_gt.set_title("Ground track (x = pad)")
    ax_h.set_xlabel("Time [s]")
    ax_h.set_ylabel("Altitude [m]")
    ax_h.set_title("Altitude")
    ax_v.set_xlabel("Time [s]")
    ax_v.set_ylabel("Velocity [m/s]")
    ax_v.set_title("Sink rate $v_D$ (thick), horizontal speed (thin)")
    handles, labels = ax_h.get_legend_handles_labels()
    fig.legend(
        handles, labels, loc="lower center", ncol=3, frameon=False, bbox_to_anchor=(0.5, -0.04)
    )
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    save(fig, "guidance_trajectory")


def fig_thrust(h, lim):
    fig, axes = plt.subplots(3, 1, figsize=(7.2, 6.4), sharex=True)
    for law, d in h.items():
        kw = dict(color=COLOR[law], ls=STYLE[law], label=LAW_LABEL[law])
        if d["thrust_mag"].size:
            axes[0].plot(d["tick_t"], d["thrust_mag"] / 1e3, **kw)
        axes[1].plot(d["t"], d["tilt_deg"], **kw)
        r = d["r_ned"]
        horiz = np.hypot(r[:, 0], r[:, 1])
        gs = np.rad2deg(np.arctan2(-r[:, 2], np.maximum(horiz, 1e-9)))
        mask = -r[:, 2] > 2.0
        axes[2].plot(d["t"][mask], gs[mask], **kw)
    for y, txt in ((lim["t_max_kN"], "$T_{max}$"), (lim["t_min_kN"], "$T_{min}$")):
        axes[0].axhline(y, color="#3d3d3d", lw=0.9, ls=(0, (4, 3)))
        axes[0].text(0.2, y, txt, va="bottom", fontsize=7.5, color="#3d3d3d")
    axes[0].set_ylabel("Thrust [kN]")
    axes[0].set_title("Thrust magnitude (sea-level bounds, single engine; 0 = coast)")
    axes[1].axhline(lim["tilt_max_deg"], color="#3d3d3d", lw=0.9, ls=(0, (4, 3)))
    axes[1].set_ylabel("Body tilt [deg]")
    axes[1].set_title(f"Tilt from vertical (limit {lim['tilt_max_deg']:.0f} deg)")
    axes[2].axhline(lim["glideslope_deg"], color="#3d3d3d", lw=0.9, ls=(0, (4, 3)))
    axes[2].set_ylabel("Glide-slope angle [deg]")
    axes[2].set_ylim(0, 92)
    axes[2].set_title(
        "Elevation of the vehicle seen from the pad "
        f"(convex constraint >= {lim['glideslope_deg']:.0f} deg)"
    )
    axes[2].set_xlabel("Time [s]")
    axes[0].legend(ncol=3, frameon=False, loc="upper right")
    fig.tight_layout()
    save(fig, "guidance_thrust")


def fig_zemzev(h):
    laws = [law for law in ("zemzev", "zemzev_opt") if law in h and "zz_t" in h[law]]
    if not laws:
        return
    fig, axes = plt.subplots(2, 2, figsize=(7.2, 5.0), sharex=True)
    for law in laws:
        d = h[law]
        t = d["zz_t"]
        kw = dict(color=COLOR[law], ls=STYLE[law])
        axes[0, 0].plot(t, -d["zz_zem"][:, 2], label=f"{LAW_PLAIN[law]}: up", **kw)
        axes[0, 0].plot(t, np.hypot(d["zz_zem"][:, 0], d["zz_zem"][:, 1]), lw=0.9, alpha=0.7, **kw)
        axes[0, 1].plot(t, -d["zz_zev"][:, 2], **kw)
        axes[0, 1].plot(t, np.hypot(d["zz_zev"][:, 0], d["zz_zev"][:, 1]), lw=0.9, alpha=0.7, **kw)
        axes[1, 0].plot(t, d["zz_tgo"], label=LAW_PLAIN[law], **kw)
        axes[1, 1].plot(t, np.linalg.norm(d["zz_a_cmd"], axis=1), **kw)
        axes[1, 1].plot(t, np.linalg.norm(d["zz_a_sat"], axis=1), lw=0.9, alpha=0.7, **kw)
    axes[0, 0].set_title("ZEM [m]: vertical (thick), lateral (thin)")
    axes[0, 1].set_title("ZEV [m/s]: vertical (thick), lateral (thin)")
    axes[1, 0].set_title("Time-to-go [s]")
    axes[1, 1].set_title("|a| commanded (thick) vs after saturation (thin) [m/s$^2$]")
    for ax in axes[1]:
        ax.set_xlabel("Time [s]")
    axes[1, 0].legend(frameon=False)
    fig.tight_layout()
    save(fig, "guidance_zemzev")


def fig_navigation(h):
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 2.8), sharex=True)
    for law, d in h.items():
        if "nav_t" not in d:
            continue
        kw = dict(color=COLOR[law], ls=STYLE[law], label=LAW_LABEL[law])
        axes[0].plot(d["nav_t"], np.linalg.norm(d["nav_r_hat"] - d["nav_r_true"], axis=1), **kw)
        axes[1].plot(d["nav_t"], np.linalg.norm(d["nav_v_hat"] - d["nav_v_true"], axis=1), **kw)
    axes[0].set_title("|position estimate error| [m]")
    axes[1].set_title("|velocity estimate error| [m/s]")
    for ax in axes:
        ax.set_xlabel("Time [s]")
    axes[0].legend(frameon=False, fontsize=7)
    fig.tight_layout()
    save(fig, "guidance_navigation")


def fig_dispersion(rows, laws):
    mc = [r for r in rows if r["case"] == "dispersion" and r.get("pos_err_m") is not None]
    if not mc:
        return
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.0))
    markers = {
        "zemzev": "o",
        "zemzev_opt": "s",
        "lcvx_fixed": "^",
        "lcvx_first": "P",
        "lcvx_free": "D",
        "scvx": "v",
    }
    for law in laws:
        rs = [r for r in mc if r["law"] == law]
        if not rs:
            continue
        axes[0].scatter(
            [r["pos_err_m"] for r in rs],
            [r["speed_mps"] for r in rs],
            s=26,
            marker=markers.get(law, "o"),
            color=COLOR[law],
            edgecolor="white",
            linewidth=0.8,
            label=LAW_LABEL[law],
            zorder=3,
        )
    axes[0].axvline(10.0, color="#3d3d3d", lw=0.9, ls=(0, (4, 3)))
    axes[0].axhline(2.0, color="#3d3d3d", lw=0.9, ls=(0, (4, 3)))
    axes[0].set_xscale("symlog", linthresh=1.0)
    axes[0].set_xlabel("Touchdown miss distance [m]")
    axes[0].set_ylabel("Touchdown speed [m/s]")
    axes[0].set_title("IC dispersion: touchdown (limits: 10 m, soft sink 2 m/s)")
    axes[0].legend(frameon=False, fontsize=6.5)
    data = [[r["fuel_used_kg"] for r in mc if r["law"] == law] for law in laws]
    keep = [i for i, d in enumerate(data) if d]
    bp = axes[1].boxplot([data[i] for i in keep], patch_artist=True, widths=0.55)
    for patch, i in zip(bp["boxes"], keep, strict=True):
        patch.set_facecolor(COLOR[laws[i]])
        patch.set_edgecolor("#3d3d3d")
    for med in bp["medians"]:
        med.set_color("#191919")
    axes[1].set_xticks(
        range(1, len(keep) + 1), [LAW_PLAIN[laws[i]] for i in keep], rotation=25, ha="right"
    )
    axes[1].set_ylabel("Propellant used [kg]")
    axes[1].set_title("IC dispersion: propellant used")
    fig.tight_layout()
    save(fig, "guidance_dispersion")


def fig_robustness(summary, laws, cases):
    mat = np.full((len(cases), len(laws)), np.nan)
    for j, law in enumerate(laws):
        for i, case in enumerate(cases):
            s = summary.get(law, {}).get(case)
            if s and s["soft_rate"] is not None:
                mat[i, j] = s["soft_rate"]
    fig, ax = plt.subplots(figsize=(6.6, 0.32 * len(cases) + 1.2))
    from matplotlib.colors import LinearSegmentedColormap

    cmap = LinearSegmentedColormap.from_list(
        "seq_blue", ["#f4f8fd", "#84b9f3", "#2370cd", "#0e3d7e"]
    )
    ax.imshow(mat, cmap=cmap, vmin=0, vmax=1, aspect="auto")
    for i in range(len(cases)):
        for j in range(len(laws)):
            s = summary.get(laws[j], {}).get(cases[i])
            if s is None:
                continue
            txt = "-" if np.isnan(mat[i, j]) else f"{mat[i, j]:.0%}"
            ax.text(
                j,
                i,
                txt,
                ha="center",
                va="center",
                fontsize=7,
                color="white" if mat[i, j] > 0.55 else "#191919",
            )
    ax.set_xticks(range(len(laws)), [LAW_PLAIN[law] for law in laws], rotation=20, ha="right")
    n_runs = [
        next((summary[law][c]["n_runs"] for law in laws if c in summary.get(law, {})), 0)
        for c in cases
    ]
    ax.set_yticks(
        range(len(cases)),
        [f"{CASE_LABEL.get(c, c)} (n={n})" for c, n in zip(cases, n_runs, strict=True)],
    )
    ax.grid(False)
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.set_title("Soft-landing rate (sink <= 2 m/s, lateral <= 1 m/s, within limits)")
    fig.tight_layout()
    save(fig, "guidance_robustness")


THRUST_SWEEP = [
    (0, "nominal"),
    (5, "thrust_-5pct"),
    (10, "thrust_-10pct"),
    (15, "thrust_-15pct"),
    (20, "thrust_-20pct"),
    (25, "thrust_-25pct"),
]
MASS_SWEEP = [
    (-6, "mass_est_-6pct"),
    (-3, "mass_est_-3pct"),
    (-1, "mass_est_-1pct"),
    (0, "nominal"),
    (1, "mass_est_+1pct"),
    (3, "mass_est_+3pct"),
    (6, "mass_est_+6pct"),
]
SENSITIVITY_CASES = {c for _, c in THRUST_SWEEP + MASS_SWEEP} - {
    "nominal",
    "thrust_-15pct",
    "mass_est_+3pct",
    "mass_est_-3pct",
}


def fig_sensitivity(rows, laws):
    """Soft-landing rate and mean touchdown speed vs thrust loss and mass-estimate error."""
    fig, axes = plt.subplots(2, 2, figsize=(7.2, 5.0), sharex="col")
    for col, (sweep, xlabel) in enumerate(
        ((THRUST_SWEEP, "Engine thrust loss [%]"), (MASS_SWEEP, "Mass-estimate error [%]"))
    ):
        for law in laws:
            xs, soft, speed = [], [], []
            for x, case in sweep:
                rs = [
                    r for r in rows if r["law"] == law and r["case"] == case and not r.get("error")
                ]
                if not rs:
                    continue
                xs.append(x)
                soft.append(np.mean([r["landing_class"] == "soft" for r in rs]))
                sp = [r["speed_mps"] for r in rs if r["speed_mps"] is not None]
                speed.append(np.mean(sp) if sp else np.nan)
            kw = dict(color=COLOR[law], ls=STYLE[law], marker="o", ms=4, label=LAW_LABEL[law])
            axes[0, col].plot(xs, soft, **kw)
            axes[1, col].plot(xs, speed, **kw)
        axes[0, col].set_ylim(-0.05, 1.05)
        axes[0, col].set_ylabel("Soft-landing rate")
        axes[1, col].set_ylabel("Mean touchdown speed [m/s]")
        axes[1, col].set_yscale("log")
        axes[1, col].axhline(2.0, color="#3d3d3d", lw=0.9, ls=(0, (4, 3)))
        axes[1, col].set_xlabel(xlabel)
    axes[0, 0].set_title("Thrust shortfall (truth plant only)")
    axes[0, 1].set_title("Error in the mass estimate x_hat.m")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(
        handles, labels, loc="lower center", ncol=3, frameon=False, bbox_to_anchor=(0.5, -0.05)
    )
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    save(fig, "guidance_sensitivity")


def fig_compute(compute, laws):
    data = [(law, np.asarray(compute.get(law, []), float)) for law in laws if compute.get(law)]
    if not data:
        return
    fig, ax = plt.subplots(figsize=(6.0, 2.8))
    bp = ax.boxplot(
        [d for _, d in data],
        orientation="horizontal",
        patch_artist=True,
        widths=0.55,
        showfliers=True,
    )
    for patch, (law, _) in zip(bp["boxes"], data, strict=True):
        patch.set_facecolor(COLOR[law])
        patch.set_edgecolor("#3d3d3d")
    for med in bp["medians"]:
        med.set_color("#191919")
    ax.set_xscale("log")
    ax.set_yticks(range(1, len(data) + 1), [LAW_PLAIN[law] for law, _ in data])
    for x, txt in ((20.0, "control period 20 ms"), (1000.0, "guidance period 1 s")):
        ax.axvline(x, color="#3d3d3d", lw=0.9, ls=(0, (4, 3)))
        ax.text(x * 1.05, len(data) + 0.35, txt, fontsize=7, color="#3d3d3d")
    ax.set_xlabel(
        "Wall time [ms]: ZEM/ZEV per 50 Hz call; convex laws per conic solve "
        "(many solves per 1 Hz tick)"
    )
    ax.set_title("Guidance computation time (Python host, nominal + dispersion runs)")
    fig.tight_layout()
    save(fig, "guidance_compute")


def fmt(x, nd=2):
    return "--" if x is None else f"{x:.{nd}f}"


def tex_nominal(rows, laws):
    """Nominal case over all seeds: soft count, mean miss/speed, worst sink, mean propellant."""
    lines = [
        r"\begin{tabular}{lrrrrrrr}",
        r"\toprule",
        r"Law & Soft & Miss [m] & $|v|$ [m/s] & max $v_D$ [m/s] & Tilt [deg] & Prop. [kg] & "
        r"$t_{ign}$ [s] \\",
        r"\midrule",
    ]
    for law in laws:
        rs = [x for x in rows if x["law"] == law and x["case"] == "nominal" and not x.get("error")]
        if not rs:
            continue

        def mean(key, rs=rs):
            vals = [r[key] for r in rs if r.get(key) is not None]
            return float(np.mean(vals)) if vals else None

        soft = sum(r["landing_class"] == "soft" for r in rs)
        vz = [r["vz_mps"] for r in rs if r.get("vz_mps") is not None]
        lines.append(
            f"{LAW_LABEL[law]} & {soft}/{len(rs)} & {fmt(mean('pos_err_m'))} & "
            f"{fmt(mean('speed_mps'))} & {fmt(max(vz) if vz else None)} & "
            f"{fmt(mean('tilt_td_deg'), 1)} & {fmt(mean('fuel_used_kg'), 0)} & "
            f"{fmt(mean('t_ignition_s'), 1)} " + "\\\\"
        )
    lines += [r"\bottomrule", r"\end{tabular}"]
    (OUT / "guidance_nominal_table.tex").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("wrote guidance_nominal_table.tex")


def tex_robustness(summary, laws, cases):
    head = " & ".join(LAW_LABEL[law] for law in laws)
    lines = [
        r"\begin{tabular}{l" + "c" * len(laws) + "}",
        r"\toprule",
        f"Case & {head} \\\\",
        r"\midrule",
    ]
    for case in cases:
        cells = []
        for law in laws:
            s = summary.get(law, {}).get(case)
            if s is None or s["soft_rate"] is None:
                cells.append("--")
                continue
            p = (s.get("pos_err_m") or {}).get("p95" if s["n_runs"] > 1 else "mean")
            v = (s.get("speed_mps") or {}).get("p95" if s["n_runs"] > 1 else "mean")
            cells.append(f"{s['soft_rate']:.0%} / {fmt(p, 1)} / {fmt(v, 1)}".replace("%", r"\%"))
        lines.append(f"{CASE_LABEL.get(case, case)} & " + " & ".join(cells) + r" \\")
    lines += [r"\bottomrule", r"\end{tabular}"]
    (OUT / "guidance_robustness_table.tex").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("wrote guidance_robustness_table.tex")


GATE_CASES = [
    ("nominal", "Nominal"),
    ("dispersion", "IC dispersion"),
    ("thrust_-15pct", r"Thrust $-15\,\%$"),
    ("mass_est_+3pct", r"Mass est.\ $+3\,\%$"),
    ("mass_est_-3pct", r"Mass est.\ $-3\,\%$"),
    ("realistic_actuators", "Realistic actuators"),
    ("wind_dryden", "Dryden wind"),
]


def tex_gate(rows, rows_nogate, laws):
    """Soft landings with / without the landing gate, plus nominal propellant."""

    def soft(rs, law, case):
        sel = [r for r in rs if r["law"] == law and r["case"] == case and not r.get("error")]
        return sum(r["landing_class"] == "soft" for r in sel), len(sel)

    def fuel(rs, law):
        sel = [r["fuel_used_kg"] for r in rs if r["law"] == law and r["case"] == "nominal"]
        return f"{np.mean(sel):.0f}" if sel else "--"

    laws = [law for law in laws if any(r["law"] == law for r in rows_nogate)]
    lines = [
        r"\begin{tabular}{l" + "c" * len(laws) + "}",
        r"\toprule",
        "Case & " + " & ".join(LAW_LABEL[law] for law in laws) + r" \\",
        r"\midrule",
    ]
    for case, label in GATE_CASES:
        cells = []
        for law in laws:
            a, n = soft(rows_nogate, law, case)
            b, m = soft(rows, law, case)
            cells.append(f"{a}/{n} $\\to$ {b}/{m}" if n and m else "--")
        lines.append(label + " & " + " & ".join(cells) + r" \\")
    lines.append(
        r"Propellant, nominal [kg] & "
        + " & ".join(f"{fuel(rows_nogate, law)} $\\to$ {fuel(rows, law)}" for law in laws)
        + r" \\"
    )
    lines += [r"\bottomrule", r"\end{tabular}"]
    (OUT / "guidance_gate_table.tex").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("wrote guidance_gate_table.tex")


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--campaign", type=Path, default=ROOT / "results/guidance_campaign/latest")
    ap.add_argument(
        "--no-gate-campaign",
        type=Path,
        default=ROOT / "results/guidance_campaign/no_gate",
        help="campaign run with --no-gate (gate comparison table); skipped if missing",
    )
    args = ap.parse_args(argv)
    camp = args.campaign
    rows = load_rows(camp / "runs.csv")
    summary = json.loads((camp / "summary.json").read_text())
    compute = json.loads((camp / "compute_times.json").read_text())
    manifest = json.loads((camp / "manifest.json").read_text())
    laws = [law for law in LAW_ORDER if law in summary]
    cases = [
        c
        for c in CASE_LABEL
        if c not in SENSITIVITY_CASES and any(c in summary[law] for law in laws)
    ]
    lim = thrust_limits()

    h = histories(camp)
    fig_trajectory(h)
    fig_thrust(h, lim)
    fig_zemzev(h)
    fig_navigation(h)
    fig_dispersion(rows, laws)
    fig_robustness(summary, laws, cases)
    fig_sensitivity(rows, laws)
    fig_compute(compute, laws)
    tex_nominal(rows, laws)
    tex_robustness(summary, laws, cases)
    if (args.no_gate_campaign / "runs.csv").exists():
        tex_gate(rows, load_rows(args.no_gate_campaign / "runs.csv"), laws)

    compute_stats = {
        law: {
            "n": len(v),
            "p50_ms": float(np.percentile(v, 50)),
            "p95_ms": float(np.percentile(v, 95)),
            "max_ms": float(np.max(v)),
        }
        for law, v in compute.items()
        if v
    }
    nominal = {r["law"]: r for r in rows if r["case"] == "nominal"}
    metrics = {
        "campaign": str(camp.relative_to(ROOT)) if camp.is_relative_to(ROOT) else str(camp),
        "manifest": manifest,
        "limits": lim,
        "nominal": nominal,
        "summary": summary,
        "compute": compute_stats,
    }
    (OUT / "guidance_metrics.json").write_text(json.dumps(metrics, indent=2), encoding="utf-8")
    print("wrote guidance_metrics.json")


if __name__ == "__main__":
    main()
