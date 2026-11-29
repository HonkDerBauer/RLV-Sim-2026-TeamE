"""Landing gate and post-gate terminal descent (gnc/guidance/terminal.py)."""

from types import SimpleNamespace

import numpy as np
import pytest

from gnc.guidance.terminal import TerminalDescent, gate_speed, min_thrust_decel

G = 9.80665
RHO_MIN, RHO_MAX, M = 301e3, 890e3, 28300.0


def _state(h, vz, vxy=(0.0, 0.0)):
    return SimpleNamespace(
        r_ned=np.array([0.0, 0.0, -h]), v_ned=np.array([vxy[0], vxy[1], vz]), m=M
    )


def _fly(h, vz, law, vxy=(0.0, 0.0), dt=1e-3):
    """Point mass with instantaneous thrust; returns the velocity at contact."""
    r, v = np.array([0.0, 0.0, -h]), np.array([vxy[0], vxy[1], vz])
    while r[2] < 0.0:
        thrust = law.command(SimpleNamespace(r_ned=r, v_ned=v, m=M), RHO_MIN, RHO_MAX)
        a = np.array([0.0, 0.0, G]) + (np.zeros(3) if thrust is None else thrust / M)
        v = v + a * dt
        r = r + v * dt
    return v


def test_gate_speed_matches_min_thrust_profile():
    a = min_thrust_decel(RHO_MIN, M, G)
    assert a == pytest.approx(RHO_MIN / M - G)
    assert gate_speed(1.0, a, 3.0) == pytest.approx(np.sqrt(1.0 + 2.0 * a * 3.0))


@pytest.mark.parametrize("vz_gate", [3.5, 4.5, 6.0])
def test_terminal_descent_lands_at_the_touchdown_speed(vz_gate):
    law = TerminalDescent(1.0, G)
    v = _fly(3.0, vz_gate, law)
    assert 0.8 < v[2] < 1.5  # sink speed near v_td even when arriving fast
    assert np.linalg.norm(v[:2]) < 1e-9


def test_terminal_descent_is_insensitive_to_altitude_error():
    """A 0.3 m altitude-estimate error changes the touchdown speed by much less than 1 m/s."""
    law = TerminalDescent(1.0, G)

    class Biased:
        def command(self, x, lo, hi):
            shifted = SimpleNamespace(r_ned=x.r_ned + np.array([0, 0, -0.3]), v_ned=x.v_ned, m=x.m)
            return law.command(shifted, lo, hi)

    v_true = _fly(3.0, 3.5, law)[2]
    v_biased = _fly(3.0, 3.5, Biased())[2]
    assert abs(v_biased - v_true) < 0.5


def test_terminal_descent_nulls_lateral_velocity_and_cuts_when_stopped():
    law = TerminalDescent(1.0, G)
    v = _fly(3.0, 3.5, law, vxy=(0.6, -0.4))
    assert np.linalg.norm(v[:2]) < 0.4
    assert law.command(_state(1.0, 0.0), RHO_MIN, RHO_MAX) is None  # stopped: no climb-away


def test_zemzev_gate_shifts_target_and_terminal_velocity():
    from test_zemzev import NOMINAL

    from gnc.guidance.zemzev import ZemZevGuidance

    g = ZemZevGuidance(NOMINAL, np.array([1.0]), 4, gate_alt_m=3.0, touchdown_sink_mps=1.0)
    assert g.r_f[2] == pytest.approx(-3.0)
    assert g.v_f[2] > 1.0 and np.allclose(g.v_f[:2], 0.0)
    assert g.terminal is not None


def test_lcvx_fixed_time_gate_lands_soft_with_eskf():
    """Regression: without the gate this seed cut the engine ~1 m up and landed at 5 m/s."""
    from conftest import compose_cfg

    from sim.run import run_configured

    cfg = compose_cfg(
        ["+experiment=project3_lcvx_fixed", "gnc.guidance.convex_gate_alt_m=3.0", "seed=1"]
    )
    _, r = run_configured(cfg, record_telemetry=False)
    assert r.landing_class == "soft"
    assert r.landing_speed_vertical < 2.0
