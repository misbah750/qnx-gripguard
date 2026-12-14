"""Track geometry for the light simulator.

A centreline is built from segments with continuous curvature (linear transitions
in and out of every arc), sampled every `ds` metres. Surface zones override the
base friction coefficient between two arc-length positions.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Sequence, Tuple

import numpy as np


@dataclass
class Straight:
    length: float


@dataclass
class Curve:
    radius: float          # m (> 0)
    angle_deg: float       # heading change; positive = left turn
    transition: float = 20.0  # m of linear curvature change at each end


@dataclass
class Zone:
    s0: float
    s1: float
    mu: float
    label: str = ""


@dataclass
class Track:
    segments: Sequence[object]
    ds: float = 0.25
    half_width: float = 3.5
    base_mu: float = 0.9
    zones: List[Zone] = field(default_factory=list)

    def __post_init__(self):
        kappa: List[float] = []
        for seg in self.segments:
            if isinstance(seg, Straight):
                kappa += [0.0] * max(1, int(round(seg.length / self.ds)))
            elif isinstance(seg, Curve):
                k = math.copysign(1.0 / seg.radius, seg.angle_deg)
                total = math.radians(abs(seg.angle_deg))
                lt = seg.transition
                arc = total / abs(k) - lt  # each transition contributes |k| * lt / 2 of heading
                if arc < 0:
                    raise ValueError("curve too short for its transitions")
                n_t = max(1, int(round(lt / self.ds)))
                n_a = int(round(arc / self.ds))
                kappa += [k * (i + 0.5) / n_t for i in range(n_t)]
                kappa += [k] * n_a
                kappa += [k * (n_t - i - 0.5) / n_t for i in range(n_t)]
            else:
                raise TypeError(seg)
        n = len(kappa) + 1
        self.kappa = np.zeros(n)
        self.kappa[:-1] = kappa
        self.kappa[-1] = kappa[-1]
        self.s = np.arange(n) * self.ds
        self.psi = np.zeros(n)
        self.x = np.zeros(n)
        self.y = np.zeros(n)
        for i in range(1, n):
            k = self.kappa[i - 1]
            psi0 = self.psi[i - 1]
            psi1 = psi0 + k * self.ds
            mid = 0.5 * (psi0 + psi1)
            self.psi[i] = psi1
            self.x[i] = self.x[i - 1] + self.ds * math.cos(mid)
            self.y[i] = self.y[i - 1] + self.ds * math.sin(mid)
        self.length = float(self.s[-1])

    @classmethod
    def from_points(cls, xs: Sequence[float], ys: Sequence[float], ds: float = 0.5, half_width: float = 1.75,
                    base_mu: float = 0.9) -> "Track":
        """Build a track from a centreline polyline (e.g. CARLA waypoints, already converted to a
        right-handed frame). Resampled every `ds` m; curvature from a smoothed heading derivative."""
        x = np.asarray(xs, dtype=float)
        y = np.asarray(ys, dtype=float)
        seg = np.hypot(np.diff(x), np.diff(y))
        s_raw = np.concatenate([[0.0], np.cumsum(seg)])
        n = max(3, int(s_raw[-1] / ds) + 1)
        s = np.linspace(0.0, s_raw[-1], n)
        xi, yi = np.interp(s, s_raw, x), np.interp(s, s_raw, y)
        psi = np.unwrap(np.arctan2(np.gradient(yi), np.gradient(xi)))
        k = np.gradient(psi, s)
        w = max(1, int(round(4.0 / ds)))  # ~4 m moving average: waypoint noise would dominate otherwise
        k = np.convolve(k, np.ones(2 * w + 1) / (2 * w + 1), mode="same")
        t = cls.__new__(cls)
        t.segments, t.ds, t.half_width, t.base_mu, t.zones = [], float(s[1] - s[0]), half_width, base_mu, []
        t.s, t.x, t.y, t.psi, t.kappa = s, xi, yi, psi, k
        t.length = float(s[-1])
        return t

    # ------------------------------------------------------------------ queries
    def kappa_at(self, s: float) -> float:
        return float(np.interp(s, self.s, self.kappa))

    def pose_at(self, s: float) -> Tuple[float, float, float]:
        s = min(max(s, 0.0), self.length)
        return (float(np.interp(s, self.s, self.x)), float(np.interp(s, self.s, self.y)),
                float(np.interp(s, self.s, self.psi)))

    def point_ahead(self, s: float) -> Tuple[float, float]:
        """Point at arc length s, extrapolated straight beyond the end."""
        if s <= self.length:
            x, y, _ = self.pose_at(s)
            return x, y
        x, y, psi = self.pose_at(self.length)
        extra = s - self.length
        return x + extra * math.cos(psi), y + extra * math.sin(psi)

    def mu_at(self, s: float) -> float:
        for z in self.zones:
            if z.s0 <= s < z.s1:
                return z.mu
        return self.base_mu

    def project(self, x: float, y: float, hint: int = 0) -> Tuple[float, float, int]:
        """Nearest centreline point: returns (s, signed lateral error [left +], index)."""
        lo = max(0, hint - 80)
        hi = min(len(self.s), hint + 400)
        dx = self.x[lo:hi] - x
        dy = self.y[lo:hi] - y
        i = lo + int(np.argmin(dx * dx + dy * dy))
        psi = self.psi[i]
        ex, ey = x - self.x[i], y - self.y[i]
        along = ex * math.cos(psi) + ey * math.sin(psi)
        lat = -ex * math.sin(psi) + ey * math.cos(psi)
        s = min(max(self.s[i] + along, 0.0), self.length)
        return s, lat, i

    def edges(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        nx, ny = -np.sin(self.psi), np.cos(self.psi)
        w = self.half_width
        return self.x + w * nx, self.y + w * ny, self.x - w * nx, self.y - w * ny
