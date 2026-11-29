"""Project 3 hard rule: guidance consumes only the navigation estimate x_hat.

The closed loop is run twice with very different TRUTH initial states while a frozen navigation
module reports the same estimate every tick. Every guidance command and every actuator command
must then be bit-identical: no truth may reach guidance, control or allocation by any side path.
"""

from __future__ import annotations

import copy

import numpy as np
import pytest
from conftest import compose_cfg

from core.interfaces import Measurement
from gnc.build import build_gnc
from plant.dynamics import build_plant, ic_from_scenario, initial_state
from sim.loop import run_simulation


class _FrozenNav:
    """Reports a fixed estimate regardless of the truth state it is handed."""

    def __init__(self, x_hat):
        self._x_hat = x_hat

    def measure(self, state, seed):
        return copy.deepcopy(self._x_hat)

    def estimate(self, meas, act, memory):
        return meas, memory


class _Recorder:
    """Pass-through GNC stack wrapper recording every guidance and allocation output."""

    def __init__(self, stack):
        self._stack = stack
        self.guide_log, self.act_log = [], []

    def initial_memory(self):
        return self._stack.initial_memory()

    def guide(self, x_hat, t, memory):
        cmd, memory = self._stack.guide(x_hat, t, memory)
        self.guide_log.append((t, np.array(cmd.thrust_vector, copy=True), int(cmd.phase)))
        return cmd, memory

    def control_allocate(self, cmd, x_hat, memory, t=None):
        act, memory = self._stack.control_allocate(cmd, x_hat, memory, t)
        self.act_log.append(
            np.concatenate(
                [np.ravel(act.throttle), np.ravel(act.gimbal), np.ravel(act.fin), np.ravel(act.rcs)]
            )
        )
        return act, memory


def _run(cfg, ic_override, x_hat, t_max):
    bundle = build_plant(cfg)
    ic = ic_from_scenario(cfg.scenario, cfg.seed)
    ic.update(ic_override)
    state0 = initial_state(ic, bundle.params)
    rec = _Recorder(build_gnc(cfg, bundle.params))
    h = cfg.scenario.horizon
    run_simulation(
        bundle,
        state0,
        rec,
        _FrozenNav(x_hat),
        t_max=t_max,
        ctrl_dt=float(h.ctrl_dt),
        plant_dt=float(cfg.plant_dt),
        nav_dt=h.nav_dt,
        guidance_dt=h.guidance_dt,
        log_dt=h.log_dt,
        record_telemetry=False,
    )
    return rec


@pytest.mark.parametrize("guidance", ["zemzev", "lcvx", "scvx"])
def test_commands_independent_of_truth(guidance):
    cfg = compose_cfg([f"gnc/guidance={guidance}", "plant/actuator=ideal"])
    # Estimate: 100 m up, 45 m/s down (past the ignition point, so the engine is lit).
    q_up = np.array([np.cos(np.pi / 4), 0.0, -np.sin(np.pi / 4), 0.0])  # pitch +90 deg: nose up
    x_hat = Measurement(
        r_ned=np.array([3.0, -2.0, -100.0]),
        v_ned=np.array([0.5, 0.0, 45.0]),
        q_bn=q_up,
        w_body=np.zeros(3),
        m=29500.0,
        t=None,
    )
    nominal_truth = {"r_ned": [3.0, -2.0, -100.0], "v_ned": [0.5, 0.0, 45.0]}
    perturbed_truth = {"r_ned": [60.0, 40.0, -320.0], "v_ned": [-4.0, 3.0, 20.0], "m": 31000.0}
    a = _run(cfg, nominal_truth, x_hat, t_max=1.6)
    b = _run(cfg, perturbed_truth, x_hat, t_max=1.6)

    assert len(a.guide_log) == len(b.guide_log) >= 2
    assert len(a.act_log) == len(b.act_log) >= 80
    throttle = np.array(a.act_log)[:, 0]
    assert np.max(throttle) > 0.0, "engine never lit: the test would prove nothing"
    for (ta, tha, pa), (tb, thb, pb) in zip(a.guide_log, b.guide_log, strict=True):
        assert ta == tb and pa == pb
        np.testing.assert_array_equal(tha, thb)
    np.testing.assert_array_equal(np.array(a.act_log), np.array(b.act_log))
