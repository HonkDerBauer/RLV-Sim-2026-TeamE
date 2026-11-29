"""Terminal descent below a landing gate (shared by ZEM/ZEV and the convex laws).

Why a gate. With one engine the throttle floor exceeds the landing weight (T_min/m > g), so the
vehicle cannot hover or hold a constant sink rate. A law that aims for zero velocity exactly at
the ground therefore ends on a hard-braking arc, and a few tenths of a metre of altitude-estimate
error then turn into metres per second of touchdown speed; a plan whose clock runs out above the
ground cuts the engine and the vehicle drops.

The gate design: the main law targets a point ``h_gate`` above the pad with sink speed
``v_gate``; below it this law tracks the minimum-thrust velocity profile

    v_ref(h) = sqrt(v_td^2 + 2 a_min h),   a_min = T_min(h)/m - g   (net deceleration at T_min)

which reaches the ground at ``v_td``. Near the ground the deceleration is only a_min (about
1 m/s^2), so an altitude error dh changes the touchdown speed by about a_min dh / v_td.
``v_gate`` is sized with the LARGEST plausible a_min (dry mass), so the vehicle always reaches the
gate at least as fast as the profile and the loop only ever has to brake harder than T_min, which
it can. If the vehicle is nevertheless (almost) stopped above the ground, the engine is cut
instead of climbing away.
"""

from __future__ import annotations

import numpy as np

_UP = np.array([0.0, 0.0, -1.0])


def min_thrust_decel(rho_min: float, m: float, g: float) -> float:
    """Net upward deceleration at the throttle floor [m/s^2] (may be <= 0 if T_min/m < g)."""
    return float(rho_min) / float(m) - float(g)


def gate_speed(v_td: float, a_min_max: float, h_gate: float) -> float:
    """Sink speed at the gate so the minimum-thrust profile reaches the ground at ``v_td``."""
    return float(np.sqrt(v_td * v_td + 2.0 * max(a_min_max, 0.0) * h_gate))


class TerminalDescent:
    """Velocity-profile tracking from the gate to touchdown, using only ``x_hat``."""

    def __init__(
        self,
        v_td: float,
        g: float,
        k_v: float = 6.0,
        lateral_tau_s: float = 1.0,
        lateral_tilt_max_deg: float = 8.0,
        stop_vz_mps: float = 0.2,
    ):
        if not v_td > 0.0:
            raise ValueError("touchdown sink speed must be positive")
        self.v_td = float(v_td)
        self.g = float(g)
        self.k_v = float(k_v)
        self.lat_tau = float(lateral_tau_s)
        self.lat_tilt = float(np.deg2rad(lateral_tilt_max_deg))
        self.stop_vz = float(stop_vz_mps)

    def command(self, x_hat, rho_min: float, rho_max: float):
        """NED thrust vector, or ``None`` for engine off (vehicle stopped above the ground)."""
        r = np.asarray(x_hat.r_ned, float)
        v = np.asarray(x_hat.v_ned, float)
        m = float(np.asarray(x_hat.m))
        h = max(-float(r[2]), 0.0)
        if float(v[2]) < self.stop_vz:
            return None  # cannot hover: drop the last few centimetres rather than climb
        a_min = min_thrust_decel(rho_min, m, self.g)
        v_ref = float(np.sqrt(self.v_td**2 + 2.0 * max(a_min, 0.0) * h))
        # Vertical: a_T,D = -g + k (v_ref - v_D)  (NED, D positive down).
        a_up = self.g + self.k_v * (float(v[2]) - v_ref)
        # Lateral: null horizontal velocity inside a small tilt cone (upright at contact).
        a_lat = -v[:2] / self.lat_tau if self.lat_tau > 0.0 else np.zeros(2)
        cap = max(a_up, 0.0) * np.tan(self.lat_tilt)
        n = float(np.linalg.norm(a_lat))
        if n > cap > 0.0:
            a_lat = a_lat * (cap / n)
        thrust = m * np.array([a_lat[0], a_lat[1], -a_up])
        # Magnitude into [rho_min, rho_max] along the commanded direction (upward by construction).
        up = float(thrust @ _UP)
        if up <= 0.0:
            return rho_min * _UP
        mag = float(np.linalg.norm(thrust))
        return thrust * (float(np.clip(mag, rho_min, rho_max)) / mag)
