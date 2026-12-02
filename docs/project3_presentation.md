# Project 3 presentation pack: guidance algorithms (Team E)

Condensed material for the 12–15 min presentation + Q&A required by
[RSLV_GNC_Project3.pdf](../materials/RSLV_GNC_Project3.pdf). Every number comes from
[project3_report.tex](../project3_report.tex) or the runs listed at the end; every figure is in
`report_assets/` (use the `.png` in slides, the `.pdf` in the report).

Grading weights from the brief, and where each slide earns them: formulation 15 % (slides 2–3) ·
ZEM/ZEV 20 % (4) · optimization 25 % (5–6) · sim/nav integration 10 % (3, 11) · verification &
robustness 15 % (7–10) · technical reasoning 10 % (12–13) · report/presentation 5 %.

---

## Slide plan (≈ 13 slides, ≈ 1 min each)

### 1. Title and key question (0:30)
"Can we generate guidance commands that safely and accurately drive the vehicle from its
**estimated** state to the desired terminal condition?" Falcon 9-class first stage, 6-DOF
simulator + ESKF from Project 2, two guidance families: ZEM/ZEV and LCvx/SCvx.

**Answer in one line:** yes. All six configurations land softly in every nominal run from the ESKF
estimate. The hard parts are the throttle floor (no hover) and the 1–2 s attitude lag.

### 2. Problem formulation (1:00)
- 3-DOF point mass, pad NED frame: ṙ = v, v̇ = g + T/m, ṁ = −‖T‖/(Isp g0)
- Target r_f = 0, v_f = 0; soft touchdown = sink ≤ 2 m/s, lateral ≤ 1 m/s, tilt ≤ 5°, miss ≤ 10 m
- Constraints: 301 kN ≤ ‖T‖ ≤ 890 kN (one engine, sea level), tilt ≤ 15°, glide slope ≥ 20°,
  throttle rate ≤ 981 kN/s, m ≥ m_dry
- **Key physical fact:** T_min/m ≈ 10.2 m/s² > g → the booster **cannot hover**; once lit, it must
  burn continuously to touchdown
- Scenario `pdg`: 300 m up, 25 m/s down, 29.5 t (≈ 3.7 t usable propellant)

### 3. Architecture and the truth boundary (1:00)
Diagram: plant (truth) → sensors (IMU 100 Hz, GNSS 10 Hz, radar 20 Hz) → ESKF → **x̂** → guidance
(1 Hz solve, 50 Hz track) → attitude PD + allocation → plant.
- Guidance gets only x̂ and nominal constants; faults/wind/density dispersion are truth-only
- **Test** `tests/gnc/test_truth_isolation.py`: very different true states, same x̂ → guidance and
  actuator commands **bit-identical** (ZEM/ZEV, LCvx, SCvx)
- Audit found and fixed one leak (allocation read the true density dispersion)
- Stated assumption: mass is not filtered; x̂.m = truth + bias (tested ±1/3/6 %)

### 4. ZEM/ZEV design (1:30) — figure `guidance_zemzev.png`
- Energy-optimal control ⇒ linear-in-time acceleration ⇒
  **a = 6·ZEM/t_go² − 2·ZEV/t_go**, ZEM = r_f − (r + v t + ½ g t²), ZEV = v_f − (v + g t)
  (gravity compensation inside ZEM/ZEV)
- Time-to-go: committed t_f (main) or energy-optimal t_go (quartic t·P′ − 3P = 0, re-solved each tick)
- Ignition: coast until the latest time a margined open-loop profile still fits [1.1 T_min, 0.85 T_max]
- Saturation with vertical priority; lateral gain floor (8 s) because lateral thrust = body tilt
- **5° ignition planning cone**: a lateral divert ignites earlier → dispersion soft 3/12 → 11/12

### 5. LCvx formulation (1:30)
- Variables u = T/m, σ ≥ ‖u‖, z = ln m → **SOCP**; lossless: optimal ‖u‖ = σ (bang-bang)
- ZOH-exact dynamics on N = 20 nodes; min Σσ·Δt (fuel); hard r_N, v_N; tilt, glide slope,
  throttle rate, upright final node; every solve post-checked (relaxation gap, bounds)
- **Required baseline:** fixed t_f = 18 s from x̂ → lands soft 5/5, miss 0.7 m
- Stretch goals done: free t_f (golden section), drag (template + **SCvx** with trust region),
  replanning, Monte Carlo

### 6. Two design insights from the no-hover throttle floor (1:30) — figure `guidance_thrust.png`
- **Ignition timing dominates propellant:** same LCvx solver, first-feasible ignition
  **2382 kg** vs latest-feasible **1288 kg (−46 %)**; ZEM/ZEV 1269 kg
- **Landing gate:** a law that aims for v = 0 at h = 0 ends on a hard braking arc → 0.1 m altitude
  error = up to 2 m/s touchdown error; a plan clock that expires 1 m up cuts the engine.
  Fix: aim 3 m above the pad, then a minimum-thrust profile v_ref = √(v_td² + 2 a_min h) to 1 m/s.
  **Fixed-t_f LCvx nominal: 1/5 → 5/5 soft**

| Soft landings, without → with gate (same seeds) | ZEM/ZEV | LCvx fixed t_f | LCvx early | LCvx late | SCvx |
|---|---|---|---|---|---|
| Nominal (5) | 3 → 5 | **1 → 5** | 1 → 5 | 5 → 5 | 5 → 5 |
| Thrust −15 % (5) | 2 → 5 | 0 → 5 | 0 → 3 | 0 → 0 | 0 → 0 |
| IC dispersion (24) | 23 → 17 | 19 → 15 | 13 → 17 | 4 → 3 | 5 → 0 |
| Propellant, nominal [kg] | 1121 → 1269 | 2388 → 2546 | 2257 → 2382 | 1150 → 1288 | 1148 → 1286 |

Honest trade-off: the gate costs ≈ 140 kg and some lateral performance under dispersion.

### 7. Nominal results (1:00) — figures `guidance_trajectory.png`, `guidance_navigation.png`

| Law (5 noise seeds, ESKF) | Soft | Miss [m] | Speed [m/s] | Propellant [kg] | Ignition [s] |
|---|---|---|---|---|---|
| ZEM/ZEV, committed t_f | 5/5 | 1.94 | 1.36 | 1269 | 3.4 |
| ZEM/ZEV, optimal t_go | 5/5 | 2.01 | 1.20 | 1195 | 3.4 |
| LCvx, fixed t_f (baseline) | 5/5 | **0.70** | 1.38 | 2546 | 0.0 |
| LCvx, free t_f, early | 5/5 | 0.77 | 1.30 | 2382 | 0.0 |
| LCvx, free t_f, late | 5/5 | 1.68 | 1.39 | 1288 | 3.0 |
| SCvx, late | 5/5 | 1.68 | 1.39 | 1286 | 3.0 |

Constraints held: thrust in bounds, tilt ≤ 2.1°, glide slope ≥ 38°. Navigation error at the
guidance input < 0.82 m and < 0.26 m/s after the filter's first second.

### 8. Robustness campaign (1:30) — figure `guidance_robustness.png`
792 seeded 6-DOF runs (13 min): 6 laws × 22 cases; 5 seeds per case, 24 IC draws, 8 wind draws.

| Soft rate | ZEM/ZEV | ZEM/ZEV opt | LCvx fixed | LCvx early | LCvx late | SCvx |
|---|---|---|---|---|---|---|
| IC dispersion (24) | **71 %** | 58 % | 62 % | **71 %** | 12 % | 0 % |
| GNSS outage / IMU bias ×5 / prior offset | 100 % | 100 % | 100 % | 100 % | 100 % | 100 % |
| GNSS outlier, no gate / NIS-gated | 100/100 | 100/100 | **0**/100 | 40/100 | 100*/100 | 100*/100 |
| Thrust −15 % | **100 %** | 0 % | **100 %** | 60 % | 0 % | 0 % |
| Mass estimate +3 % / −3 % | 100/100 | 100/80 | 0/100 | 0/100 | 80/100 | 100/100 |
| Realistic actuators | 0 % | 0 % | 0 % | 0 %† | **100 %** | **100 %** |
| Dryden wind (8) | 100 % | 100 % | 100 % | 100 % | 75 % | 62 % |
| GNC delay 40 ms | 100 % | 100 % | 100 % | 100 % | 100 % | 100 % |

\* late-ignition laws land before the outlier at 12 s. † 1/5 soft but outside 10 m.
Dispersion failures are almost all **lateral speed > 1 m/s** at touchdown; misses stay small
(worst 4.5 m ZEM/ZEV, 1.9 m LCvx fixed). Figure `guidance_dispersion.png`.

### 9. Sensitivity (1:00) — figure `guidance_sensitivity.png`
- Thrust loss: ZEM/ZEV and LCvx fixed t_f soft up to **15 %**; late-ignition laws up to 10 %;
  optimal-t_go ZEM/ZEV degrades from 5 %; at 25 % no law lands (ignition margins used up)
- Mass-estimate error: ZEM/ZEV soft from −6 % to +3 %; LCvx with early ignition fails **any
  overestimate** (+1 %); at −6 % fixed-t_f LCvx finds **no feasible plan, never ignites, hits at
  77 m/s** → the clearest "solver infeasibility without fallback" example

### 10. Whole flight: liftoff → droneship (1:00) — figure `guidance_full_flight.png`
One continuous run: prescribed ascent, MECO 135 s, separation 140 s, RCS flip, 3-engine entry
burn, zero-AoA aero descent, landing burn (truth navigation).

| Landing guidance | Class | Miss [m] | Speed [m/s] | Propellant left [kg] |
|---|---|---|---|---|
| ZEM/ZEV, single engine (3-0-1) | soft | 4.3 | 0.59 | 8790 |
| LCvx, 3-engine brake to 3 km + single engine (3-0-3-1) | soft | 2.9 | 0.99 | **10002** |
| SCvx, same profile | soft | **1.0** | 1.05 | **10421** |

- From the 12 km / 670 m/s handover a single-engine **vacuum** plan is infeasible (it needs ≈ 24 km
  to stop without drag): every LCvx/SCvx solve was infeasible, no ignition, impact at 244 m/s.
  ZEM/ZEV survives because its feedback simply benefits from drag.
- Fix that made the convex laws work: 3-engine brake (like the real Falcon 9 profile) with 25 %
  thrust headroom, so the tracker can throttle down when drag helps. Robust to the handoff choice
  (2.5/3.0/3.5 km all soft).
- **Open point:** with ESKF navigation the whole flight lands hard (ZEM/ZEV, 13° tilt) or crashes
  (LCvx), although position/velocity errors stay ≤ 0.4 m / 0.11 m/s; not yet isolated.

### 10b. Optimization-based guidance before the landing (1:00) — figure `guidance_entry_opt.png`
The ascent (open-loop timetable) and the entry burn (heuristic: full retro thrust from 60 km to
800 m/s) were the parts of the whole flight without guidance. Both were made optimization-based;
the landing stays ZEM/ZEV from 12 km.
- **SCvx entry guidance** (`src/gnc/guidance/entry_scvx.py`): free-final-time SCvx with drag plans
  ONE three-engine burn and the engine-off descent to 12 km. It maximizes the handover mass subject
  to the heating proxy √ρ|v|³ ≤ 1.85e8, q ≤ 80 kPa, |v| ≤ 700 m/s at 12 km, a 6 t landing reserve,
  a 5° cone around retrograde and a drag-ballistic impact-point aim. It is re-solved every 2 s from
  the estimate (median 1.1–1.6 s per solve).
- **Optimized open-loop ascent** (`scripts/optimize_ascent.py`): SLSQP shooting on the 6-DOF over
  the kick, the throttle bucket and the MECO time, with the same staging state and max-Q →
  **640 kg less ascent propellant**.

| Whole flight (truth nav) | Class | Miss [m] | Left [kg] |
|---|---|---|---|
| Heuristic entry | soft | 4.0 | 8868 |
| SCvx entry | soft | 4.2 | 8292 |
| Optimized ascent + SCvx entry | hard (lateral 1.10 m/s) | 7.1 | 8570 |

| Dispersion (whole flight) | Heuristic entry | SCvx entry |
|---|---|---|
| Density −10 % | **crash**, 1 km off | hard, 7.9 m |
| Density +10 % | hard, 12.3 m | hard, 7.4 m, +2.7 t left |
| Thrust −2 % | crash, 38 km off | crash, 30 km off |

Message: **robust, not cheaper**. The SCvx entry rides the heating limit and avoids the heuristic's
second heating peak, but costs 550 kg. It turns the density −10 % crash into a near-soft landing. A
2 % thrust error in the *open-loop* ascent moves the impact point 30–38 km, and retro thrust cannot
add range. That is the argument for a closed-loop ascent.

Design lessons: without heating limits the fuel optimum burns in vacuum for range control and hits
the atmosphere at 1400 m/s. Fuel-optimal impact-point corrections are early pulses, so the plan
needs a single-burn window (no relight). A 15° cone leaves an angle of attack at cutoff, and the
unmodelled lift moved the impact point 450 m, so the cone is 5°. ZEM/ZEV with a re-optimized t_go
hovered on the deck, so a contact cutoff was added.

### 11. Computation time (0:45) — figure `guidance_compute.png`

| Law | Per call / solve (median, p95) | Per 1 Hz guidance tick |
|---|---|---|
| ZEM/ZEV committed t_f | 0.24 ms, 1.5 ms (every 20 ms) | — |
| ZEM/ZEV optimal t_go | 3.1 ms, 3.9 ms | — |
| LCvx SOCP (Clarabel, N = 20) | 13 ms, 19 ms | 52 ms (fixed t_f) … 560–620 ms (free t_f) |
| SCvx (≤ 12 QOCO subproblems) | 39 ms, 74 ms | 850 ms … **1.3 s** (> 1 s period!) |

### 12. Comparison of the two approaches (1:00)

| | ZEM/ZEV | LCvx / SCvx |
|---|---|---|
| Optimality | energy-optimal; 1269 kg | fuel-optimal per solve; 1288–2546 kg, set by ignition policy |
| Accuracy | 1.9 m | **0.7 m** (fixed t_f) |
| Model mismatch | **robust**: thrust −15 %, mass −6…+3 % | committed plan: mass-estimate errors break it |
| Constraints | heuristic (saturation, planning cone); no glide slope | **exact** in the plan |
| Compute | **< 1.5 ms** | 13–39 ms per solve, up to 1.3 s per tick |
| Infeasibility | never; saturates | no plan → no ignition |
| Whole flight | single engine, drag handled by feedback | needs 3-engine brake; then **less propellant** |

### 13. Final question: what would fail on a real RLV, and the redesign (1:30)
1. **Ideal thrust-direction tracking** (attitude lag 1–2 s) → lateral speed causes most failures
   → put thrust-vector dynamics/slew limits in the plan, or 6-DOF SCvx; planning cone
2. **No hover / terminal reachability** → engine cut 1 m up, hard braking arcs → landing gate +
   minimum-thrust terminal profile (implemented); robust ignition margins
3. **Thrust and mass uncertainty** → > 20 % thrust loss unrecoverable; LCvx breaks on mass
   overestimate → estimate T/m online from the accelerometers; worst-case planning
4. **Committed plans without fallback** → no ignition at −6 % mass → keep ZEM/ZEV as the fallback
5. **Navigation outliers** → ungated GNSS outlier 0/5, gated 5/5 → gating, radar priority near ground
6. **Compute** → SCvx 1.3 s tick → warm starts, bounded iterations, precomputed ignition tables

**Redesign = hybrid:** convex optimization for the ignition time and fuel-optimal reference at a low
rate, ZEM/ZEV-type feedback tracking it at 50 Hz and taking over when a solve is infeasible or
late, and a gated terminal phase for the last metres.

Closing (0:15): guidance interface ready for Project 4 (Command = thrust vector + attitude
reference + rate feed-forward); Project 4 should raise attitude bandwidth and add thrust tracking.

---

## Likely Q&A

| Question | Short answer |
|---|---|
| Why is LCvx not more fuel-efficient than ZEM/ZEV in the table? | Ignition timing: with T_min > mg, early ignition forces a long burn at the floor. With matched (late) ignition and only 15 % headroom LCvx used 1072 kg vs ZEM/ZEV 1142 kg (both without gate). |
| Is the relaxation really lossless? | Theory (Açıkmeşe & Ploen) says yes; we also post-check every solution for the gap ‖u‖ − σ and reject violators. |
| Does guidance use truth anywhere? | No; bit-identical-commands test. Mass is truth + bias, stated as an assumption and swept ±6 %. |
| Why not replan? | Implemented and tested: at 1 Hz it lowered the dispersion soft rate (79 % → 4/12 for fixed t_f). Cause not isolated, so off. |
| Why only 10/10/15 m dispersion? | One engine at 15° tilt gives ≈ 3 m/s² lateral; the 50 m default divert is outside the vehicle's authority from 300 m. |
| Why did seed 0 look perfect earlier? | Single-seed results overstated robustness; with 5 seeds the gate became necessary. Reported openly. |
| Gravity mismatch? | Planner uses surface gravity; over 300 m Δg/g ≈ 1e-4, negligible. |
| Is the SCvx entry fuel-optimal? | Per plan, yes (local optimum, multi-start over ignition altitude). In closed loop it uses 550 kg more than the heuristic. That pays for the heating and handover-speed limits and for the impact-point corrections, which the heuristic does not enforce. Its value is robustness to dispersions. |
| Why not a closed-loop ascent? | Out of scope for the deadline; the thrust −2 % case shows it is the next step (30–38 km range error from the open-loop ascent). |
| Real Falcon 9? | Uses single- or three-engine landing burns; our whole-flight convex result needs the 3-engine brake. |

---

## Reproduce every number and figure

```bash
python scripts/run_guidance_campaign.py --out results/guidance_campaign/latest          # 792 runs
python scripts/run_guidance_campaign.py --no-gate --laws zemzev lcvx_fixed lcvx_first lcvx_free scvx \
  --out results/guidance_campaign/no_gate                                                # gate table
python report_assets/generate_guidance.py                                                # slides 4-9, 11
python report_assets/generate_full_flight.py                                             # slide 10
python scripts/optimize_ascent.py --workers 4 --maxiter 15                              # ascent program
python report_assets/generate_entry_opt.py                                               # slide 10b
# single demo runs for a live replay
python scripts/run_single.py +experiment=project3_zemzev
python scripts/run_single.py +experiment=project3_lcvx_fixed
python scripts/run_single.py +experiment=project3_l2l_lcvx
python scripts/view_replay.py
```

| Slide | Figure / table |
|---|---|
| 4 | `report_assets/guidance_zemzev.png` |
| 6 | `report_assets/guidance_thrust.png`, `guidance_gate_table.tex` |
| 7 | `report_assets/guidance_trajectory.png`, `guidance_navigation.png`, `guidance_nominal_table.tex` |
| 8 | `report_assets/guidance_robustness.png`, `guidance_dispersion.png` |
| 9 | `report_assets/guidance_sensitivity.png` |
| 10 | `report_assets/guidance_full_flight.png`, `guidance_full_flight_table.tex` |
| 10b | `report_assets/guidance_entry_opt.png`, `guidance_entry_opt_table.tex`, `guidance_entry_robust_table.tex`, `ascent_opt.json` |
| 11 | `report_assets/guidance_compute.png` |
