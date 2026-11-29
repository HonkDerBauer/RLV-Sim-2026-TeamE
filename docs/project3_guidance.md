# Project 3: Powered-Descent Guidance — Technical Report

Status: 2026-11-29. Scope: [Project 3 brief](../materials/RSLV_GNC_Project3.pdf). Two guidance
families drive the Falcon 9-class first stage from its **navigation estimate** `x_hat` to a soft,
pinpoint touchdown: analytical ZEM/ZEV feedback guidance and convex optimization (LCvx, SCvx).
The results are in [project3_report.tex](../project3_report.tex); this file keeps the
engineering notes (formulation, derivations, implementation map, reproduction commands).

---

## 1. Problem formulation

### 1.1 Translational model used by guidance (3-DOF)

Guidance plans on a point mass in the local NED frame of the landing pad (origin = pad,
`D` positive down):

```
ṙ = v
v̇ = g + T/m (− D(v, h)/m, SCvx only)
ṁ = −‖T‖ / (Isp g0) − p_amb(h) A_e / (Isp g0)       (back-pressure flow, convex methods)
```

* `g` is the **nominal planning gravity**: the surface value of the plant's gravity model. On the
  rotating Earth (`environment/earth=rotating`) the centrifugal term `−ω×(ω×r_pad)` is added
  (`gnc/build.py`, `default_nominal`). The plant integrates inverse-square gravity; over a
  300 m descent the planning error is `Δg/g ≈ 2h/R ≈ 1e-4`, i.e. negligible.
* Net thrust at altitude `h` is `T_vac·throttle − p_amb(h)·A_e`; with one Merlin-class engine
  `T_vac = 981 kN`, throttle floor 0.4, `A_e = 0.9 m²` this gives **≈ 890 kN max / ≈ 301 kN min
  at sea level**. Because `T_min/m > g` for the landing mass (≈ 10.2 vs 9.81 m/s² at 29.5 t) the
  vehicle **cannot hover**: once lit, the engine must burn continuously to touchdown.
* Drag is ignored by ZEM/ZEV and LCvx (vacuum plan, drag is a feedback disturbance), handled with
  a frozen-coefficient template by LCvx's optional SOCP-2 pass, and modelled nonlinearly
  (Mach-dependent `C_D·A`, exponential density) inside SCvx.
* Rotational dynamics are **not** in the guidance model. Thrust direction follows the body axis;
  the attitude loop (PD, `ωn ≈ 1.4 rad/s`, `ζ = 0.7`) realizes the commanded direction with
  roughly 1–2 s of lag. This assumption turns out to be the dominant limitation (sections 7–10).

### 1.2 Terminal condition and constraints

| Item | Value | Where enforced |
|---|---|---|
| Target position | `r_f = [0, 0, 0]` (pad) | ZEM/ZEV target, convex hard equality |
| Target velocity | `v_f = 0` | same |
| Soft touchdown (success) | sink ≤ 2 m/s, lateral ≤ 1 m/s, tilt ≤ 5°, rate ≤ 0.1 rad/s, miss ≤ 10 m, propellant > 0 | `sim/loop.py` (`_SOFT_*`, scenario `success`) |
| Hard / crash boundary | sink 6 m/s, lateral 4 m/s, tilt 15°, rate 0.35 rad/s | `sim/loop.py` (`_CRASH_*`) |
| Thrust magnitude | `T_min ≤ ‖T‖ ≤ T_max` (back-pressure corrected) | ZEM/ZEV saturation; LCvx relaxed SOC + lossless |
| Thrust pointing / tilt | `≤ 15°` from vertical | ZEM/ZEV saturation; LCvx linear cone `−u_D ≥ cos θ σ` |
| Glide slope | elevation from pad `≥ 20°` | LCvx/SCvx SOC constraint (ZEM/ZEV: not enforced) |
| Throttle rate | `|Ṫ| ≤ 981 kN/s` | LCvx/SCvx linear constraint |
| Upright final node | `u_xy[N−1] = 0` | LCvx/SCvx (`convex_terminal_upright`) |
| Propellant | `m ≥ m_dry` | LCvx `z_N ≥ ln m_dry` |

### 1.3 Reference scenario

`scenario=pdg` (fixed flat Earth, USSA atmosphere, inverse-square gravity):

| | Value |
|---|---|
| Initial position | 300 m above the pad, on the axis (`[0, 0, −300]` NED) |
| Initial velocity | 25 m/s down |
| Attitude | upright (body +x up), engine armed, throttle 0 |
| Mass | 29 500 kg (≈ 3 700 kg usable propellant above the 25 800 kg dry + RCS gas) |
| Horizon | 40 s; navigation 100 Hz, control 50 Hz, guidance 1 Hz (+ 50 Hz `track`), log 10 Hz |
| Actuators | `ideal` for the comparison (the 3-DOF laws assume thrust tracking); `realistic` is a mismatch case |
| Navigation | `synthetic_eskf` (IMU 100 Hz, GNSS 10 Hz, radar altimeter 20 Hz) |

The end-to-end mission `scenario=launch_to_landing` (liftoff → separation → flip → entry burn →
aero descent → ZEM/ZEV landing on a droneship) uses the same ZEM/ZEV law; see
[launch_to_landing.md](reference/launch_to_landing.md).

---

## 2. GNC architecture and the truth boundary

```
                    TRUTH SIDE                                   ESTIMATE SIDE
 ┌──────────────────────────────────────────────┐   ┌──────────────────────────────────────────┐
 │ native 6-DOF plant (RK4, 1 ms)               │   │                                          │
 │  state x, faults, wind, density dispersion ──┼─► │ sensors (IMU/GNSS/radar, noise, bias,    │
 │                                              │   │ dropouts, outages, outliers)             │
 │                                              │   │        │                                 │
 │                                              │   │        ▼                                 │
 │                                              │   │ ESKF (15 states) ──► x_hat = (r̂, v̂, q̂, ω̂, m̂)
 │                                              │   │                         │                │
 │                                              │   │   guidance (1 Hz solve + 50 Hz track) ◄─┘│
 │                                              │   │        │ thrust_ned / Command            │
 │                                              │   │        ▼                                 │
 │  actuators (ideal / lag / rate limits) ◄─────┼── │ attitude PD + allocation (gimbal, fins,  │
 │                                              │   │ RCS, throttle)                           │
 └──────────────────────────────────────────────┘   └──────────────────────────────────────────┘
   truth also used for: scoring (KPIs, nav error)    nominal constants only (GncContext.nominal)
```

**Rules and how they are enforced**

1. The loop (`sim/loop.py`) hands guidance, control and allocation only `x_hat`; the truth
   snapshot goes to the navigation module's `measure` (sensor synthesis) and to logging.
2. Module factories receive a `GncContext` with **nominal** constants built once from the
   configured vehicle (`default_nominal`). Truth-only knobs are never read on the GNC side:
   engine `thrust_scale`, `engine_on`, `tvc_bias`, fin lock and wind are fault/plant inputs only.
   *Audit fix (this work):* the host-side atmosphere used by the allocation's q̄ schedule used to
   copy `density_scale`, the truth density dispersion; it now always plans on the nominal density.
3. `x_hat.m` is not estimated by the ESKF; it stands in for an onboard propellant-gauging estimate
   and equals truth plus a configurable bias (`gnc.navigation.mass_estimate_bias_kg`, 0 nominal).
   This is a stated assumption, exercised as a mismatch case (±900 kg ≈ ±3 %).
4. **Test** `tests/gnc/test_truth_isolation.py`: the closed loop is run twice with very different
   truth initial states (300 m vs 100 m, different velocity and mass) while a frozen navigation
   module reports the same `x_hat`. Every guidance thrust command and every actuator command is
   bit-identical for ZEM/ZEV, LCvx and SCvx.

---

## 3. ZEM/ZEV guidance

Module `src/gnc/guidance/zemzev.py`, config `configs/gnc/guidance/zemzev.yaml`.

### 3.1 Derivation (unconstrained energy-optimal control)

Minimize `J = ½∫₀^{t_go} ‖a(τ)‖² dτ` for `ṙ = v`, `v̇ = g + a`, with fixed `t_go`, `r(t_go) = r_f`,
`v(t_go) = v_f`. The Hamiltonian `H = ½‖a‖² + λ_rᵀv + λ_vᵀ(g + a)` gives `λ̇_r = 0`,
`λ̇_v = −λ_r`, and `∂H/∂a = 0 ⇒ a = −λ_v`. Hence the optimal acceleration is **linear in time**:
`a(τ) = c₁ + c₂ τ`. Integrating twice and imposing the terminal conditions,

```
ZEM = r_f − (r + v t_go + ½ g t_go²)        (miss if the thrust were switched off now)
ZEV = v_f − (v + g t_go)
∫₀ᵗ a dτ = ZEV,   ∫₀ᵗ (t − τ) a dτ = ZEM     (t = t_go)
```

Solving the two linear equations for `c₁` (the acceleration *now*) gives the feedback law

```
a_cmd = 6 ZEM / t_go² − 2 ZEV / t_go,        T_cmd = m̂ · a_cmd
```

with gravity compensation already inside ZEM/ZEV. The minimum cost of this profile is
`J(t) = 2‖ZEV‖²/t − 6 ZEVᵀZEM/t² + 6‖ZEM‖²/t³`, used for time-to-go selection. Re-evaluating the
law at every control tick from the current `x_hat` turns the open-loop optimum into feedback
(the 6/−2 gains are the optimal feedback gains; `tests/gnc/test_zemzev.py` checks closed-loop
convergence of the double integrator, the profile/cost identities and the quartic).

### 3.2 Time-to-go

* **Fixed** (`zemzev_tgo_mode: fixed`, the project preset): `t_f` is committed at ignition from
  the ignition search; `t_go = t_f − t`.
* **Energy-optimal** (`optimal`): minimize `Γ t + J(t)`; `J'(t) = 0` is the quartic
  `t P′(t) − 3 P(t) = 0` with `P = t³J`, solved every tick (`Γ = 20 m²/s⁴`). Re-solving makes
  drag a disturbance the feedback absorbs; it is required in `launch_to_landing`, where drag
  decelerates the booster about as strongly as the engine.

### 3.3 Constraint handling around the analytic law

* **Ignition (throttle floor, no hover).** Coast until the latest time at which the linear
  open-loop profile still fits `[(1+10 %)·T_min, (1−15 %)·T_max]` and the tilt cone, checked
  exactly per segment (`segment_profile_metrics`), with a 0.5 s lookahead.
* **Ignition planning cone** (`zemzev_ignition_tilt_max_deg: 5`). The feasibility check uses a
  5° cone instead of 15°; with no lateral divert nothing changes, with a divert the burn starts
  earlier and lasts longer so the attitude loop can follow (section 7.3).
* **Saturation with vertical priority** (`project_achievable`): keep the up component (capped at
  `T_max`), clip the lateral part to the tilt cone and the leftover magnitude, scale up to `T_min`.
* **Lateral gain floor** (`t_go,lat ≥ 8 s`) and lateral velocity nulling below 2.5 s: the lateral
  channel acts through body tilt, so its bandwidth must stay below the attitude loop's.
* **Terminal singularity:** below `t_go = 0.5 s` the latched open-loop vertical profile is flown.
* Optional, off in the preset: lag-aware lateral law (first-order lag Gramian) and an
  "upright at touchdown" (zero terminal lateral acceleration) constraint; see
  [launch_to_landing.md §5](reference/launch_to_landing.md).

---

## 4. Optimization-based guidance (LCvx and SCvx)

Modules `src/gnc/guidance/convex/{lcvx,guidance,scvx}.py`, solvers Clarabel (default) or QOCO.

### 4.1 LCvx formulation (Açıkmeşe & Ploen; Blackmore et al.)

Change of variables `u = T/m`, `σ ≥ ‖u‖` (slack), `z = ln m`. The nonconvex annulus
`T_min ≤ ‖T‖ ≤ T_max` becomes, with a reference `z₀(t)` (full-throttle mass profile),

```
‖u_k‖ ≤ σ_k                                              (relaxed, convex)
μ₁,k [1 − (z_k − z₀,k) + ½(z_k − z₀,k)²] ≤ σ_k ≤ μ₂,k [1 − (z_k − z₀,k)]
μ₁,k = T_min e^{−z₀,k},  μ₂,k = T_max e^{−z₀,k}           (second-order cone + linear)
z_{k+1} = z_k − α Δt σ_k − Δt ṁ_bp,k                      (α = 1/(Isp g0), linearized back-pressure flow)
```

Dynamics are discretized exactly for zero-order-hold acceleration (`N = 20` nodes, `Δt = t_f/N`):

```
v_{k+1} = v_k + Δt (g + u_k − d_k v_k)
r_{k+1} = r_k + Δt v_k + ½ Δt² (g + u_k − d_k v_k)       (d_k: frozen drag template, 0 = vacuum)
```

Constraints: `r₀ = r̂, v₀ = v̂, z₀ = ln m̂` (from `x_hat`), `r_N = r_f`, `v_N = 0`, `z_N ≥ ln m_dry`,
pointing `−u_D,k ≥ cos θ σ_k`, glide slope `−(r_k − r_f)_D ≥ tan γ ‖(r_k − r_f)_{NE}‖`,
thrust rate `|σ_{k+1} − σ_k| ≤ Ṫ_max Δt e^{−z₀,k}(1 − (z_k − z₀,k))`, upright last node.
**Cost:** minimum fuel `Σ σ_k Δt`.

**Losslessness.** By Pontryagin, the optimal relaxed solution satisfies `‖u‖ = σ` almost
everywhere (the thrust magnitude is bang-bang between the bounds), so the relaxation is tight. The
implementation does not rely on the theorem alone: every solution is post-checked for the
relaxation gap `max |‖u_k‖ − σ_k|`, thrust bounds and terminal error; violators are rejected
(`postcheck_failed` in the solver log).

### 4.2 Required baseline: fixed final time

`convex_touchdown_time_s: 18.0` fixes the terminal epoch (free-time optimum on `pdg` is ≈ 17.4 s);
the first feasible guidance tick ignites and commits that plan; a PD tracker with feedforward
thrust flies it (`k_r = [0.1, 0.1, 1] s⁻²`, `k_v = [0.6, 0.6, 4] s⁻¹`; lateral gains kept inside the
attitude bandwidth). Preset `+experiment=project3_lcvx_fixed`. It lands softly from the ESKF estimate in the
nominal case and every navigation case except an ungated GNSS outlier (section 7).

### 4.3 Advanced variants

* **Free final time:** golden-section line search on `t_f` (8 iterations) minimizing fuel, coarse
  grid fallback if the search misses a narrow feasible window.
* **Ignition timing** (new in this work, `convex_ignition_defer_s`). The original rule ignites at
  the *first* tick where a continuous burn is feasible. Because `T_min/m > g`, an early ignition
  forces a long burn near the throttle floor (LCvx fixed-`t_f` flies ≈ 15 s at `T_min`, Fig.
  `guidance_thrust`). The latest-feasible rule keeps coasting while a plan with
  `(1 − margin)·T_max` still exists from the predicted coast state one deferral interval later
  (`1.5 s` > guidance period), optionally checked inside a tighter tilt cone
  (`convex_ignition_defer_tilt_deg`). The committed plan keeps the same thrust headroom.
* **Drag:** LCvx SOCP-2 continuation with a frozen drag template; **SCvx** linearizes the
  nonlinear drag dynamics (native RK4 discretization) around the LCvx solution and iterates
  convex subproblems with a trust region (`80`), virtual control penalty (`1e4`) and convergence
  tolerance `1e-2` (≤ 12 iterations, QOCO subproblems).
* **Replanning** (`convex_replan: true`): fixed-time re-solve at 1 Hz from `x_hat` with the
  remaining time, re-anchoring with a free-time search if the window is lost, terminal freeze below
  2 s. Evaluated in section 7.3; it is **off** in the presets because it made results worse.
* **Solver health** is logged per solve (`solver_stats.json`: status, iterations, solve and wall
  time, post-check failures, grid fallbacks). Infeasibility before ignition means "keep coasting";
  after ignition the cached plan is flown and the solve retried next tick (no silent fallback).

---

## 5. Implementation map

| Piece | File |
|---|---|
| ZEM/ZEV law, t_go, ignition, saturation, telemetry | `src/gnc/guidance/zemzev.py` |
| LCvx SOCP (Clarabel/QOCO direct builders) | `src/gnc/guidance/convex/lcvx.py`, `clarabel_direct.py`, `qoco_direct.py` |
| Convex guidance wrapper (ignition, tracking, replanning) | `src/gnc/guidance/convex/guidance.py` |
| SCvx | `src/gnc/guidance/convex/scvx.py`, `src/native/scvx.cpp` |
| Nominal constants, scheduler, stack assembly | `src/gnc/build.py` |
| Project 3 presets | `configs/experiment/project3_*.yaml` |
| Campaign runner | `scripts/run_guidance_campaign.py` |
| Figures / tables | `report_assets/generate_guidance.py` → `report_assets/guidance_*` |
| Tests | `tests/gnc/test_zemzev.py`, `test_convex_*.py`, `test_truth_isolation.py` |

---

## 6.–10. Results, comparison, limitations, final question

Superseded by the final report, [project3_report.tex](../project3_report.tex) (sections 7–13).
It uses the 5-seed campaign (792 runs) and the landing gate
(`src/gnc/guidance/terminal.py`). An earlier single-seed version of these sections overstated
the nominal soft-landing rates; the seed-0 runs were a lucky draw.

---

## 11. Reproduction

```powershell
# One run per law (writes results/run_single/<date>/<time>/: kpi.json, trajectory.csv, plots,
# zemzev_log.json or solver_stats.json, replay.json)
.venv\Scripts\python scripts\run_single.py +experiment=project3_zemzev
.venv\Scripts\python scripts\run_single.py +experiment=project3_zemzev_optimal
.venv\Scripts\python scripts\run_single.py +experiment=project3_lcvx_fixed
.venv\Scripts\python scripts\run_single.py +experiment=project3_lcvx_first
.venv\Scripts\python scripts\run_single.py +experiment=project3_lcvx
.venv\Scripts\python scripts\run_single.py +experiment=project3_scvx
# any case on top, e.g.
.venv\Scripts\python scripts\run_single.py +experiment=project3_zemzev fault=engine_underperform

# Full campaign (~5 min) and all report figures/tables
.venv\Scripts\python scripts\run_guidance_campaign.py --out results/guidance_campaign/latest
.venv\Scripts\python report_assets\generate_guidance.py

# Tests for this work
.venv\Scripts\python -m pytest tests/gnc/test_zemzev.py tests/gnc/test_truth_isolation.py tests/gnc/test_convex_guidance.py
```

| Output | Produced by |
|---|---|
| `report_assets/guidance_{trajectory,thrust,zemzev,navigation}.pdf/png` | nominal histories from the campaign |
| `report_assets/guidance_{dispersion,robustness,compute}.pdf/png` | campaign `runs.csv`, `summary.json`, `compute_times.json` |
| `report_assets/guidance_{nominal,robustness}_table.tex`, `guidance_metrics.json` | same |
| §7.3 development table | ad-hoc sweeps on the 12-seed subset (seeds 0–11) with the overrides listed |
| §7.4 per-tick times | nominal runs, solver `per_solve` grouped by guidance tick |
