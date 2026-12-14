"""A deliberately grip-unaware planner/controller (the "untrusted AI planner" stand-in).

Pure-pursuit steering plus a speed profile built for a dry road: it limits lateral
acceleration to `a_lat` and plans braking at `a_decel`, whatever the surface is.
That is the premise of GripGuard: the planner is competent but does not know the
current grip, so the Guardian must bound what it asks for.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from sim.track import Track


@dataclass
class PlannerConfig:
    v_cruise: float = 22.0
    a_lat: float = 3.5        # m/s^2, dry-road comfort target
    a_accel: float = 1.5
    a_decel: float = 2.5
    wheelbase: float = 2.8
    k_speed: float = 1.0      # 1/s
    max_brake_cmd: float = 6.0
    max_accel_cmd: float = 2.5
    emergency_decel: float = 6.0


@dataclass
class PlannerCommand:
    steer: float
    accel: float
    target_speed: float


class PlannerStub:
    def __init__(self, track: Track, cfg: PlannerConfig, v_start: float):
        self.track, self.cfg = track, cfg
        k = np.maximum(np.abs(track.kappa), 1e-4)
        v = np.minimum(np.sqrt(cfg.a_lat / k), cfg.v_cruise)
        ds = track.ds
        v[0] = min(v[0], max(v_start, 0.0)) if v_start > 0 else v[0]
        for i in range(1, len(v)):  # forward: acceleration limit
            v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * cfg.a_accel * ds))
        for i in range(len(v) - 2, -1, -1):  # backward: braking limit
            v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * cfg.a_decel * ds))
        self.profile = v
        self.stop_requested = False

    def profile_at(self, s: float) -> float:
        return float(np.interp(s, self.track.s, self.profile))

    def request_emergency_stop(self):
        self.stop_requested = True

    def command(self, s: float, x: float, y: float, psi: float, v: float) -> PlannerCommand:
        c, tr = self.cfg, self.track
        ld = min(25.0, max(5.0, 0.5 * v + 4.0))
        tx, ty = tr.point_ahead(s + ld)
        alpha = math.atan2(ty - y, tx - x) - psi
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        steer = math.atan(2.0 * c.wheelbase * math.sin(alpha) / ld)
        if self.stop_requested:
            return PlannerCommand(steer, -c.emergency_decel if v > 0.1 else 0.0, 0.0)
        horizon = max(0.5 * v, 1.0)
        v_now, v_ahead = self.profile_at(s), self.profile_at(s + horizon)
        a_ff = (v_ahead ** 2 - v_now ** 2) / (2.0 * horizon)
        accel = c.k_speed * (v_ahead - v) + a_ff
        accel = max(-c.max_brake_cmd, min(c.max_accel_cmd, accel))
        return PlannerCommand(steer, accel, v_ahead)

    PREVIEW_DECEL = 0.8  # m/s^2: the horizon must let a car on ice (mu ~0.11 with eta 0.75) slow down

    def preview(self, s: float, v: float, count: int = 16) -> Tuple[float, List[float]]:
        """Curvature of the planned path at (i+1)*ds ahead.

        The horizon must cover the distance needed to slow down at low-grip deceleration:
        H = clamp(v^2 / (2 * 0.8), 40, 400) m, ds = H / count (>= 2 m). A fixed short
        horizon (e.g. 16 x 8 m) is not enough on ice at 20 m/s: the Guardian would see the
        curve too late to brake within its own envelope."""
        horizon = min(400.0, max(40.0, v * v / (2.0 * self.PREVIEW_DECEL)))
        ds = max(2.0, horizon / count)
        return ds, [self.track.kappa_at(s + (i + 1) * ds) if s + (i + 1) * ds <= self.track.length else 0.0
                    for i in range(count)]
