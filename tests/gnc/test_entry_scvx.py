"""Optimization-based entry guidance (free-final-time SCvx with drag)."""

from types import SimpleNamespace

import numpy as np
import pytest
from omegaconf import OmegaConf

from core.interfaces import Phase
from gnc.build import _nominal_atmosphere, build_scheduler
from gnc.guidance.entry_scvx import EntryModel, EntryScvx, EntryScvxGuidance, atmosphere_vec

MU, RE = 3.986004418e14, 6371000.0
# Separated booster descending through 100 km on the nominal launch-to-landing flight.
X0 = np.array([-111163.7, 280.0, -99852.7, 1557.6, 0.0, 840.4, 72557.4])
T_MAX = 3 * 914000.0
M_RES = 25400.0 + 6000.0


def _model():
    atm = atmosphere_vec("ussa_poly", 1.225, 8500.0)
    mach = np.array([0.0, 0.8, 1.2, 3.0, 12.0])
    cda = 10.52 * np.array([0.9, 1.0, 1.1, 0.9, 0.8])
    return EntryModel(MU, RE, atm, mach, cda, 311.0)


def test_vectorized_atmosphere_matches_nominal_scalar():
    params = SimpleNamespace(rho0=1.225, scale_height=8500.0, delta_T=0.0)
    scalar = _nominal_atmosphere("ussa_poly", params)
    vec = atmosphere_vec("ussa_poly", 1.225, 8500.0)
    h = np.array([0.0, 5e3, 11e3, 25e3, 48e3, 60e3, 80e3, 120e3])
    rho, a = vec(h)
    for k, hk in enumerate(h):
        rs, as_ = scalar(hk)
        assert rho[k] == pytest.approx(rs, rel=1e-9)
        assert a[k] == pytest.approx(as_, rel=1e-9)


def test_jacobian_matches_finite_differences():
    m = _model()
    x = X0.copy()
    x[2] = -40000.0
    u = np.array([-1e6, 0.0, -1.5e6, 2e6])
    A, B = m.jac(x, u)
    for j, step in enumerate([1.0, 1.0, 1.0, 0.1, 0.1, 0.1, 1.0]):
        dx = np.zeros(7)
        dx[j] = step
        fd = (m.f(x + dx, u)[0] - m.f(x - dx, u)[0]) / (2 * step)
        assert np.allclose(A[0][:, j], fd, rtol=1e-3, atol=1e-9)
    assert B[0][3, 0] == pytest.approx(1.0 / x[6])


@pytest.fixture(scope="module")
def plan():
    m = _model()
    g = EntryScvxGuidance(
        m, np.array([1.0, 1, 0, 0, 0, 1, 0, 0, 0]), T_MAX, 0.4, 12000.0,
        v_handover_max=700.0, m_reserve=M_RES, q_max=80e3, heat_max=1.85e8,
        aim_ne=(1646.0, -46.0), init_ignition_alts_m=(60000.0,),
    )
    xr, ur, s = g._initial_guess(X0)
    return g, g.solver.solve(X0, xr, ur, s)


def test_plan_meets_terminal_and_path_constraints_in_nonlinear_rollout(plan):
    g, sol = plan
    x_end = sol["X_true"][-1]
    assert abs(-x_end[2] - 12000.0) < 50.0
    assert np.linalg.norm(x_end[3:6]) <= 700.0 * 1.01
    assert sol["ip_err_m"] < 50.0
    assert sol["heat_max"] <= 1.85e8 * 1.02
    assert sol["q_max_pa"] <= 80e3 * 1.02
    assert x_end[6] >= M_RES - 1.0


def test_plan_is_a_single_burn_within_the_cone(plan):
    g, sol = plan
    U = sol["U"]
    on = np.flatnonzero(U[:, 3] / T_MAX > 1e-2)
    assert on.size > 0
    assert np.all(np.diff(on) == 1), "thrust confined to one contiguous window"
    X = sol["X"]
    for k in on:
        retro = -X[k, 3:6] / np.linalg.norm(X[k, 3:6])
        cos = U[k, :3] @ retro / max(np.linalg.norm(U[k, :3]), 1e-9)
        assert cos >= g.solver.cos_th - 1e-3


def test_burn_disallowed_gives_zero_thrust():
    m = _model()
    sv = EntryScvx(m, 20, T_MAX, 5.0, 12000.0, None, M_RES, aim_ne=(0.0, 0.0), iters=3)
    x0 = X0.copy()
    x0[2] = -30000.0
    xr = np.linspace(x0, x0 + np.r_[0, 0, 18000.0, 0, 0, 0, 0], 21)
    ur = np.zeros((20, 4))
    sol = sv.solve(x0, xr, ur, 30.0, burn_allowed=False)
    assert np.max(sol["U"][:, 3]) < 1e-3 * T_MAX


def test_scheduler_drops_aero_phase_for_scvx_entry():
    base = dict(
        type="altitude", powered_brake=False, reentry_end_altitude=20000.0,
        switch_altitude=12000.0, brake_end_altitude=800.0, flip_coast=True,
        reentry_start_altitude=100000.0, reentry_cutoff_speed_mps=800.0,
    )
    retro = build_scheduler(OmegaConf.create(base), "flip")
    scvx = build_scheduler(OmegaConf.create({**base, "entry_law": "scvx"}), "flip")
    assert int(Phase.AERO_DESCENT) in retro.phases
    assert scvx.phases == [
        int(Phase.FLIP_COAST), int(Phase.REENTRY_BURN), int(Phase.POWERED_DESCENT)
    ]
    x = SimpleNamespace(r_ned=np.array([0.0, 0.0, -15000.0]), v_ned=np.array([0.0, 0.0, 500.0]))
    mem = {"phase_idx": 1}
    assert scvx.phase(x, 0.0, mem)[0] == int(Phase.REENTRY_BURN)  # no cutoff-speed guard
    x.r_ned = np.array([0.0, 0.0, -11000.0])
    assert scvx.phase(x, 0.0, mem)[0] == int(Phase.POWERED_DESCENT)
