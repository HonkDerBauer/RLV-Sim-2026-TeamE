# Launch-to-Landing Simulation and ZEM/ZEV Improvements

Status: 2026-11-25. Covers two pieces of work:

1. **End-to-end mission** (`scenario=launch_to_landing`): one continuous 6-DOF run from liftoff
   to a soft touchdown on a downrange droneship, with closed-loop GNC after stage separation.
2. **ZEM/ZEV lateral-divert work**: lag-aware lateral law, "upright at touchdown" constraint and an
   ignition planning cone (all optional, off by default).

```powershell
.venv\Scripts\python scripts\run_single.py scenario=launch_to_landing
```

---

## 1. Result at a glance

| Quantity | Value |
|---|---|
| Mission duration | liftoff 0 s → touchdown 512.3 s |
| Landing class | **soft**, `success: true` (all violation flags false) |
| Miss distance | 4.3 m |
| Touchdown speed | 0.59 m/s total, 0.07 m/s vertical |
| Tilt at touchdown | 0.5° |
| Propellant left | 8.8 t |
| Navigation | `identity` (truth pass-through); ESKF run not yet evaluated |

---

## 2. Mission timeline (nominal run)

| t [s] | Event / phase | Altitude | Speed | Notes |
|---|---|---|---|---|
| 0 | Liftoff (prescribed) | 0 | 0 | 545.2 t stack, pad 498 km up-range of the droneship |
| 10–12 | Pitch kick | 0.2 km | 45 m/s | gimbal 0.0035 rad for 2 s, then gravity turn |
| 50 / 74 | Throttle 80 % / 100 % | 7 / 16 km | | max-Q throttle bucket |
| 135 | MECO | 63 km | 1940 m/s | flight-path angle +37° |
| 140 | **Separation + GNC handoff** | 69 km | 1930 m/s | 47.4 t propellant in booster |
| 140–325 | **Flip coast** (engines off, RCS) | apogee 137 km at 260 s | | ~105° nose-up rotation at 0.7°/s |
| 389 | **Entry burn** (3 engines) | 59 km | 1979 m/s | ignites when descending through 60 km |
| 419 | Entry-burn cutoff | 30 km | 763 m/s | cutoff speed 800 m/s (1 Hz check) |
| 419–449 | **Aero descent** (fins, zero AoA) | | | engines into the flow |
| 449 | Hand over to **ZEM/ZEV** | 12 km | 670 m/s | ZEM/ZEV chooses its own ignition |
| 512.3 | **Touchdown** | 0 | 0.59 m/s | soft |

Propellant: 47.4 t at separation → 20.6 t after the entry burn → 8.8 t at touchdown.

---

## 3. How it works

### 3.1 Architecture: one simulation, two control regimes

```
             PRESCRIBED (open loop)                    CLOSED LOOP (GNC on x_hat)
  ┌────────────────────────────────────────┐ ┌───────────────────────────────────────────┐
  t=0         10      50/74     135   140  │ │                                           │
  liftoff ─ pitch ─ throttle ─ MECO ─ SEP ─┼─┼─► FLIP_COAST ─► REENTRY ─► AERO ─► POWERED│
                                        │  │ │   (RCS)        (3 eng)    (fins)   (ZEM/ZEV,
                                        │  │ │                                    1 engine)
                                        ▼  │ │                                           │
                         handoff.build(state, aux) → (GNC stack, navigation)            │
  └────────────────────────────────────────┘ └───────────────────────────────────────────┘
                     same native plant session, same trajectory, same replay
```

* The ascent uses the existing prescribed-input machinery (`PrescribedInputs`), exactly as the
  `ascent_separation` scenario does.
* The **last prescribed event is the separation**. On that tick the loop applies the separation
  (mass/CG/inertia/aero of the stack change to the booster), then calls the handoff hook, which
  builds:
  * the **GNC stack** (scheduler + phase laws + PD controller + allocation) with nominal constants
    from the **separated** vehicle (`separation.bundle.params`), and
  * the **navigation** module, initialized with a declared prior at the handoff state (the ascent
    navigation is not simulated; the prior offsets in the navigation config still apply).
* From that tick on the loop runs the normal closed-loop path (navigation → guidance at 1 Hz with
  fast `track` at the control rate → control/allocation at 50 Hz). Guidance only ever sees `x_hat`.

### 3.2 Coordinate frame and Earth model

* Fixed (non-rotating) Earth: **flat ground**, gravity locally vertical with inverse-square
  magnitude in altitude. Over flat ground the trajectory is translation-invariant.
* The **NED origin is the droneship**; the launch pad is placed up-range at
  `[-498170, 280, 0]` m. This keeps the landing KPIs (measured from the origin) meaningful.
  The offset was obtained by flying the mission without a landing burn and measuring the impact
  point. **If the ascent changes, the pad offset must be re-measured.**

### 3.3 Descent phase sequence (scheduler)

Latching sequence `FLIP_COAST → REENTRY_BURN → AERO_DESCENT → POWERED_DESCENT`:

| Transition | Guard | Config key |
|---|---|---|
| Flip coast → entry burn | descending **and** altitude < 60 km | `reentry_start_altitude` |
| Entry burn → aero | speed < 800 m/s **or** altitude < 20 km | `reentry_cutoff_speed_mps`, `reentry_end_altitude` |
| Aero → landing law | altitude < 12 km | `switch_altitude` |

The "descending" condition matters: separation happens on the ascending branch (69 km), so a
plain altitude guard would never fire, or would fire at the wrong time.

### 3.4 Phase laws

**Flip coast** (`FlipCoastGuidance`, engines off). The booster separates nose-first and must point
its engines along the velocity vector (retrograde) before the entry burn. Only the cold-gas RCS
can produce torque in vacuum, and it is weak (pitch couple ≈ 7.4 kN·m, angular acceleration
≈ 0.001 rad/s²). The law therefore commands a **rate profile**, not an attitude step:

```
θ     = angle between body +x and −v̂
ω_cmd = min(ω_max, sqrt(2 · α_brake · θ))   about the shortest rotation axis
```

Spin up, coast at ω_max = 0.7°/s, brake so as to arrive at rest. Within 3° it hands over to plain
attitude hold. Cold-gas cost scales with the rate (spin-up + braking impulse), so a slow flip is
cheap. The ~250 s coast leaves plenty of time.

**Entry burn** (existing `ReentryBurnGuidance`): three engines, full thrust opposing velocity.
The new speed-based cutoff stops it at 800 m/s instead of burning down to 20 km (that is why the
old `reentry_to_landing` scenario ran out of propellant).

**Aero descent** (`AeroDescentGuidance`, new `aero_attitude: retrograde`): holds body +x along
−v̂, i.e. zero angle of attack with the engines into the flow. The old law held the booster
vertical, which on a −45° flight path means ~45° AoA on a statically unstable base-first body.

**Landing burn** (ZEM/ZEV, single centre engine):
* Before ignition the booster keeps the retrograde attitude (`zemzev_coast_attitude: retrograde`).
* **Ignition** is ZEM/ZEV's own "latest feasible" rule: ignite once waiting longer would make
  every open-loop profile violate the thrust limits.
* **Time-to-go is re-solved every tick** (`zemzev_tgo_mode: optimal`). This is essential here:
  ZEM/ZEV's model is vacuum, but at 400–700 m/s drag decelerates the booster about as strongly as
  the engine. With a committed (fixed) final time the burn ran out of time a few hundred metres up
  and cut the engine. Re-solving t_go makes drag just another disturbance that feedback absorbs.
* Tilt cone 35° (`attitude_tilt_max_deg`): the burn starts as a gravity turn on a ~−60° flight
  path, which needs ~30° of thrust tilt.

### 3.5 Attitude control: roll-free pointing

The booster is axisymmetric, so only the direction of body +x matters. The guidance laws build
their reference attitude by different conventions, so their **roll angle is arbitrary**. With the
RCS enabled, the standard PD law tried to match that roll. This spun the booster up to 0.5 rad/s
in roll, burned the cold gas and coupled into pitch/yaw, and the booster **tumbled** in the aero
phase.

`roll_free: true` replaces the full quaternion error with the **pointing error** of body +x:

```
d     = reference body-x expressed in the current body frame
e     = sin(θ/2) · (x̂ × d)/|x̂ × d|        (roll component ≡ 0)
τ     = Kp·e − Kd·(ω − ω_ref)               (roll RATE is still damped)
```

This one change made the aero descent stable (pointing error < 1°).

### 3.6 Vehicle model after separation

* `separation.fwd_axis: [-1, 0, 0]` switches the booster to the **base-first recovery
  aerodynamics** (same coefficients as `plant/aero/table.yaml`). Before this option existed the
  separated booster kept the nose-first ascent aero.
* Grid fins deploy at separation.
* RCS enabled (`gnc.allocation.rcs_enabled: true`); it is off by default in the other scenarios.

---

## 4. How we got there: problems found and fixed

This sequence makes a good narrative for the presentation; each step was diagnosed from the
simulation logs.

| # | Symptom | Root cause | Fix |
|---|---|---|---|
| 1 | No end-to-end path existed | Mission mode cannot hand over to closed-loop GNC; closed loop rejects separation | Handoff hook in the loop + `launch_to_landing` input mode |
| 2 | Existing ascent: separation at 99 km, apogee 274 km | Pitch kick too small (steep ascent) | Kick 0.0035 rad, MECO at 135 s (more booster propellant) |
| 3 | Existing `reentry_to_landing` runs dry, hits at 173 m/s | Entry burn runs to 20 km with no speed cutoff | `reentry_cutoff_speed_mps` |
| 4 | Booster never flips during the coast | RCS disabled by default; nothing makes torque in vacuum | Enable RCS; add FLIP_COAST phase |
| 5 | RCS gas gone after 30 s, booster spins through | Step command saturates the weak RCS | Rate-profiled flip; 400 kg gas |
| 6 | Tumble right after entry-burn cutoff | PD fighting an arbitrary reference roll | Roll-free pointing control |
| 7 | High angle of attack in aero descent | Old law holds the booster vertical | Retrograde (zero-AoA) aero attitude |
| 8 | Landing burn ignites at 11 km, cuts off in the air | Vacuum ZEM/ZEV with committed t_f vs. strong drag | Re-solved (optimal) t_go |
| 9 | Lands 100 km from the pad | Pad position was a guess | Measured impact point; pad offset |

SCvx (drag-aware convex guidance) was tried as the landing law: every ignition search was
`PrimalInfeasible`, because its LCvx initializer is drag-free and has no solution from 670 m/s.
The team's unapplied `drag_continuation.patch` targets exactly this.

---

## 5. ZEM/ZEV lateral-divert work (pad landing, `pdg` scenario)

### 5.1 Problem

Lateral thrust comes from **tilting the body**, which goes through the attitude loop
(PD, ωn = 1.4 rad/s, ζ = 0.7 → effective lag ≈ 2ζ/ωn ≈ 1 s). Classic ZEM/ZEV assumes the thrust
acceleration responds instantly. From 300 m with a lateral offset the burn is only ~7 s long, so
the commanded tilt arrives ~2 s late, lateral velocity overshoots and the booster touches down
tilted (8–13°) and sliding (1.5–4 m/s): a **hard** landing.

### 5.2 Lag-aware ZEM/ZEV (optional, `zemzev_lateral_lag_tau_s`)

Model the lateral channel with a first-order lag `a' = (u − a)/τ` and solve the same
minimum-energy problem again. The zero-effort quantities now include the acceleration that is
already realized (estimated from the navigation attitude, `x_hat.q_bn`, and the commanded |T|):

```
E    = exp(−t/τ)
ZEM  = r_f − (r + v t + ½ g t² + a τ (t − τ(1−E)))
ZEV  = v_f − (v + g t + a τ (1−E))
h(t) = [ t − τ(1−E),  1−E ]           (effect of a command impulse on final r, v)
G(t) = ∫₀ᵗ h hᵀ ds                      (controllability Gramian, closed form)
u    = h(t)ᵀ G(t)⁻¹ [ZEM, ZEV]
```

For τ → 0 this reduces **exactly** to `6·ZEM/t² − 2·ZEV/t` (verified numerically, Gramian matches
quadrature to 1e-11).

**Upright at touchdown** (`zemzev_lateral_upright_terminal`): because acceleration is now a state,
a third terminal constraint `a(t_f) = 0` (zero lateral acceleration = zero tilt) can be added:
`ZEA = −a·E`, `h₃ = E/τ`, 3×3 Gramian.

### 5.3 Ignition planning cone (optional, `zemzev_ignition_tilt_max_deg`)

The ignition rule now checks the planned profile against a **tighter tilt cone** (e.g. 5°) than
the 15° attitude limit. With no lateral divert nothing changes; with a divert the burn
automatically starts earlier and lasts longer. Burn length turned out to be the dominant lever.

### 5.4 Results (ideal actuators, 300 m / 25 m/s start)

| Variant | Nominal | 25 m offset | 72 m offset |
|---|---|---|---|
| Original | soft | hard | hard |
| Planning cone 5° | soft, same fuel | **soft** | hard |
| Cone 5° + lag-aware + upright | soft | **soft**, more margin (tilt 2.6–3.0°, lateral ≤ 0.7 m/s) | hard (closer) |

The same classes hold with ESKF navigation. The 72 m case needs ~5.8 m/s² sideways, but 15° of
tilt gives only ~3 m/s²: it is **outside the vehicle's authority**, not a guidance defect.
Lag-aware law alone gave only small gains; lowering the lateral gain floor below 8 s crashed
(the 2nd-order loop plus the gimbal's non-minimum-phase response is not captured by a
first-order lag).

**Not yet decided:** which variant becomes the default. A seeded 24-case dispersion comparison
is scripted but has not been run.

---

## 6. Files changed

| File | Change |
|---|---|
| `configs/scenario/launch_to_landing.yaml` | **New** scenario |
| `src/sim/run.py` | `launch_to_landing` input mode; `GncHandoff` builds GNC + navigation for the separated booster |
| `src/sim/loop.py` | `handoff` hook at the last prescribed event; navigation step factored into `_nav_step`; prescribed phase tags offset by 100 in combined runs; `zemzev_log` collected |
| `src/plant/separation.py` | Optional `fwd_axis` in the separation spec |
| `src/core/interfaces.py`, `src/sim/replay.py` | New phase `FLIP_COAST = 4` and its name |
| `src/gnc/guidance/flip_coast.py` | **New**: `pointing_quat`, `pointing_from`, `FlipCoastGuidance` |
| `src/gnc/guidance/phase.py` | Guards `descending_below`, `any_of` |
| `src/gnc/build.py` | Optional flip phase, entry-burn speed cutoff, flip/aero config wiring |
| `src/gnc/guidance/aero_descent.py` | `attitude: retrograde` option |
| `src/gnc/control/pd.py` | `pointing_error`, `roll_free` option |
| `src/gnc/guidance/zemzev.py` | Lag-aware law, upright terminal, ignition planning cone, retrograde coast attitude |
| `configs/gnc/guidance/zemzev.yaml` | `zemzev_lateral_lag_tau_s: 0.0` documented |
| `scripts/run_single.py` | Writes `zemzev_log.json` |

**All new options default to the previous behaviour**, so existing scenarios are unchanged.

### New configuration keys

| Key | Default | Used in launch_to_landing |
|---|---|---|
| `gnc.scheduler.flip_coast` | false | true |
| `gnc.scheduler.reentry_start_altitude` | (required if flip) | 60000 |
| `gnc.scheduler.reentry_cutoff_speed_mps` | null | 800 |
| `gnc.scheduler.flip_rate_max_deg_s` / `flip_accel_deg_s2` | 0.7 / 0.03 | same |
| `gnc.control.roll_free` | false | true |
| `gnc.guidance.aero_attitude` | upright | retrograde |
| `gnc.guidance.zemzev_coast_attitude` | upright | retrograde |
| `gnc.guidance.zemzev_lateral_lag_tau_s` | 0 | 0 |
| `gnc.guidance.zemzev_lateral_upright_terminal` | false | false |
| `gnc.guidance.zemzev_ignition_tilt_max_deg` | = attitude cap | not set |
| `scenario.separation.fwd_axis` | ascent axis | [-1, 0, 0] |

---

## 7. Assumptions and limitations (say these in the talk)

* **Ascent is open loop** (prescribed throttle/gimbal schedule), tuned by hand for a plausible
  MECO (63 km, 1.94 km/s, +37°). It is not flight-calibrated and the upper stage's performance is
  not considered.
* **No ascent navigation.** The descent navigation starts at separation from a declared prior.
* **Flat, non-rotating Earth** over ~500 km downrange.
* **Cold gas raised to 400 kg** (model default 200 kg). The modelled RCS is a generic pure-couple
  layout (1.85 m arm), much weaker in pitch than real top-mounted thrusters.
* **Gas efficiency:** ~260 kg of gas is spent *holding* attitude after the flip (the PD gains are
  sized for gimbal/fins and saturate the RCS → pulse limit cycle). Gas runs out during the entry
  burn; the descent still works on gimbal and fins. Fix: RCS deadband + target-rate feed-forward.
* **ZEM/ZEV is a vacuum law.** It succeeds here only because t_go is re-solved and the feedback
  absorbs drag. A drag-aware ignition rule would be more principled.
* **Single nominal run.** No dispersion / Monte Carlo yet, no ESKF result yet.
* **Pad offset is tied to the ascent**; any ascent change needs a new impact-point measurement.

---

## 8. Verification status

* ZEM/ZEV unit tests: 12/12 pass. New math checked numerically (Gramian vs. quadrature, τ → 0
  limit, closed-loop convergence of a lagged double integrator).
* Full test suite: **281 passed, 1 failed** before stopping at the first failure. The failure is
  pre-existing and unrelated: `data/reference/crs11/upstream_README.md` was checked out with CRLF
  line endings, so its SHA-256 no longer matches the manifest. The untracked `.gitattributes`
  meant to prevent this is saved as UTF-16 and is ignored by git. The remaining tests were not
  run.
* **Missing tests** for the new code: handoff, flip phase, scheduler guards, roll-free control,
  separation `fwd_axis`.

---

## 9. Suggested 15-minute presentation outline

| Min | Slide | Content |
|---|---|---|
| 0–1 | Title + goal | Liftoff to droneship landing in one 6-DOF run; guidance on `x_hat` only |
| 1–3 | Mission overview | Timeline (section 2), altitude/speed plot, replay screenshot |
| 3–5 | Architecture | Prescribed ascent → handoff → closed-loop GNC (section 3.1 diagram); why the handoff is at separation |
| 5–7 | Descent phases | Flip (rate profile), entry burn with speed cutoff, zero-AoA aero, ZEM/ZEV landing |
| 7–9 | Debugging story | Table in section 4: tumble → roll-free control; drag vs. committed t_go |
| 9–12 | ZEM/ZEV analysis | Law, attitude-lag problem, lag-aware Gramian derivation, planning cone, results table |
| 12–14 | Limitations + next steps | Section 7; Monte Carlo, ESKF, RCS deadband, drag-aware ignition, SCvx |
| 14–15 | Summary + questions | |

**Plots worth generating:** altitude vs. downrange for the whole mission (coloured by phase);
speed and throttle vs. time; flip pointing error and RCS gas vs. time; ZEM/ZEV lateral position
and tilt for the 25 m case, original vs. improved.

---

## 10. Reproduce

```powershell
# End-to-end mission (nominal)
.venv\Scripts\python scripts\run_single.py scenario=launch_to_landing

# Same with ESKF navigation (not yet evaluated)
.venv\Scripts\python scripts\run_single.py scenario=launch_to_landing gnc/navigation=synthetic_eskf

# ZEM/ZEV pad landing, 25 m lateral offset, improved variant
.venv\Scripts\python scripts\run_single.py plant/actuator=ideal gnc/guidance=zemzev `
  scenario.ic.r_ned=[20,-15,-300] scenario.ic.v_ned=[1,-1,25] `
  +gnc.guidance.zemzev_ignition_tilt_max_deg=5 gnc.guidance.zemzev_lateral_lag_tau_s=1.0 `
  +gnc.guidance.zemzev_lateral_upright_terminal=true

# 3D replay of the last run
.venv\Scripts\python scripts\view_replay.py --system
```
