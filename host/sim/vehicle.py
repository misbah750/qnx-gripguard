"""Light vehicle simulator: planar dynamic bicycle model with a friction-limited tyre.

Deliberately small and readable, so every result in the evaluation can be traced to
a line of physics. It is NOT a validated vehicle model; it exists so the Guardian can
be exercised closed-loop on any laptop before (or instead of) CARLA.

Model
- States: x, y, yaw psi, body velocities vx, vy, yaw rate r, road-wheel angle delta,
  applied longitudinal demand a_act.
- Lateral tyre force per axle: simplified Magic Formula, D = mu*Fz, initial slope
  Fz*c_eff, force held at >= slide_floor*D past the peak.
- Longitudinal force per axle: demand split front/rear, capped at abs_cap*mu*Fz
  (an idealised ABS / traction control: wheels never lock, but saturate).
- Combined slip: friction ellipse, Fy = Fy_pure * sqrt(1 - (Fx/D)^2).
- Static + longitudinal load transfer; aerodynamic drag and rolling resistance.
- Steering actuator: first-order lag plus rate limit. Powertrain/brakes: first-order lag.
- Sensors: IMU specific force, yaw rate, speed, steering angle, optional wheel data,
  with seeded Gaussian noise.
No ESC, no suspension, no roll/pitch dynamics, no camber, no tyre relaxation length.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Dict, List

G = 9.80665


@dataclass
class VehicleParams:
    m: float = 1500.0
    Iz: float = 2250.0
    lf: float = 1.2
    lr: float = 1.6
    h_cg: float = 0.55
    wheel_radius: float = 0.33
    C_shape: float = 1.6          # Magic Formula shape factor
    c_front: float = 18.0         # cornering stiffness per unit load, 1/rad
    c_rear: float = 22.0
    slide_floor: float = 0.9      # force kept past the peak, fraction of D
    abs_cap: float = 0.95         # longitudinal force cap, fraction of D
    steer_tau: float = 0.08
    steer_rate: float = 0.7       # rad/s
    steer_max: float = 0.6
    accel_tau: float = 0.15
    max_drive: float = 3.5        # m/s^2 the powertrain can deliver
    max_brake: float = 10.0
    drive_front: float = 0.4      # share of drive force on the front axle
    brake_front: float = 0.6
    drag: float = 0.40            # N/(m/s)^2
    rolling: float = 0.012        # fraction of weight
    substep: float = 0.005

    @property
    def L(self) -> float:
        return self.lf + self.lr


@dataclass
class VehicleState:
    x: float = 0.0
    y: float = 0.0
    psi: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    r: float = 0.0
    delta: float = 0.0
    a_act: float = 0.0
    ax: float = 0.0   # specific force, body x (what an IMU measures)
    ay: float = 0.0
    # per-axle diagnostics, [front, rear]
    alpha: List[float] = field(default_factory=lambda: [0.0, 0.0])
    slip_ratio: List[float] = field(default_factory=lambda: [0.0, 0.0])
    utilization: List[float] = field(default_factory=lambda: [0.0, 0.0])
    long_saturated: List[bool] = field(default_factory=lambda: [False, False])

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)

    @property
    def beta(self) -> float:
        return math.atan2(self.vy, self.vx) if self.vx > 0.5 else 0.0


class Vehicle:
    def __init__(self, params: VehicleParams | None = None, seed: int = 1, noise: bool = True):
        self.p = params or VehicleParams()
        self.st = VehicleState()
        self.rng = random.Random(seed)
        self.noise = noise

    def reset(self, x: float, y: float, psi: float, v: float):
        self.st = VehicleState(x=x, y=y, psi=psi, vx=v)

    # ---------------------------------------------------------------- tyre
    def _lateral(self, alpha: float, Fz: float, mu: float, c: float) -> float:
        D = mu * Fz
        if D <= 0.0:
            return 0.0
        c_eff = c * min(1.0, 0.3 + mu)  # low-grip surfaces are also less stiff
        B = c_eff / (self.p.C_shape * mu)
        x = B * alpha
        f = D * math.sin(self.p.C_shape * math.atan(x))
        if abs(x) > math.tan(math.pi / (2.0 * self.p.C_shape)):  # past the peak
            f = math.copysign(max(abs(f), self.p.slide_floor * D), alpha)
        return f

    # ---------------------------------------------------------------- step
    def step(self, dt: float, accel_cmd: float, steer_cmd: float, mu_front: float, mu_rear: float):
        p, s = self.p, self.st
        n = max(1, int(round(dt / p.substep)))
        h = dt / n
        for _ in range(n):
            # actuators
            target = max(-p.steer_max, min(p.steer_max, steer_cmd))
            d_rate = (target - s.delta) / p.steer_tau
            d_rate = max(-p.steer_rate, min(p.steer_rate, d_rate))
            s.delta += d_rate * h
            a_cmd = max(-p.max_brake, min(p.max_drive, accel_cmd))
            s.a_act += (a_cmd - s.a_act) * h / (p.accel_tau + h)

            moving = s.vx > 0.05
            F_res = (p.drag * s.vx * s.vx + p.rolling * p.m * G) if moving else 0.0
            F_dem = p.m * s.a_act + F_res if (moving or s.a_act > 0) else 0.0
            if not moving and F_dem < 0:
                F_dem = 0.0
            share = p.drive_front if F_dem >= 0 else p.brake_front
            Fx_dem = [F_dem * share, F_dem * (1.0 - share)]

            # loads with longitudinal transfer
            W = p.m * G
            dFz = p.m * s.ax * p.h_cg / p.L
            Fz = [max(0.1 * W, W * p.lr / p.L - dFz), max(0.1 * W, W * p.lf / p.L + dFz)]
            mu = [mu_front, mu_rear]

            # slip angles
            vx_eff = max(s.vx, 1.0)
            alpha = [s.delta - math.atan2(s.vy + p.lf * s.r, vx_eff), -math.atan2(s.vy - p.lr * s.r, vx_eff)]

            Fx, Fy, util, sat, sr = [0.0, 0.0], [0.0, 0.0], [0.0, 0.0], [False, False], [0.0, 0.0]
            for i, c in enumerate((p.c_front, p.c_rear)):
                D = mu[i] * Fz[i]
                cap = p.abs_cap * D
                fx = max(-cap, min(cap, Fx_dem[i]))
                sat[i] = abs(Fx_dem[i]) > cap
                fy0 = self._lateral(alpha[i], Fz[i], mu[i], c)
                fy = fy0 * math.sqrt(max(0.0, 1.0 - (fx / D) ** 2)) if D > 0 else 0.0
                Fx[i], Fy[i] = fx, fy
                util[i] = math.hypot(fx, fy) / D if D > 0 else 1.0
                if sat[i]:  # ABS / traction control cycling around the peak
                    over = abs(Fx_dem[i]) / cap - 1.0
                    sr[i] = math.copysign(min(0.3, 0.12 + 0.2 * over), fx)
                else:
                    sr[i] = 0.06 * fx / D if D > 0 else 0.0

            cd, sd = math.cos(s.delta), math.sin(s.delta)
            fx_body = Fx[0] * cd - Fy[0] * sd + Fx[1] - math.copysign(F_res, s.vx)
            fy_body = Fx[0] * sd + Fy[0] * cd + Fy[1]
            mz = p.lf * (Fx[0] * sd + Fy[0] * cd) - p.lr * Fy[1]
            s.ax, s.ay = fx_body / p.m, fy_body / p.m

            if s.vx < 1.5:  # low speed: kinematic bicycle (dynamic model is stiff here)
                s.vx = max(0.0, s.vx + s.ax * h)
                s.r = s.vx * math.tan(s.delta) / p.L
                s.vy = s.r * p.lr
                s.ay = s.vx * s.r
            else:
                dvx = s.ax + s.vy * s.r
                dvy = s.ay - s.vx * s.r
                dr = mz / p.Iz
                s.vx += dvx * h
                s.vy += dvy * h
                s.r += dr * h
            if s.vx <= 0.0:
                s.vx = s.vy = s.r = 0.0
            cp, sp = math.cos(s.psi), math.sin(s.psi)
            s.x += (s.vx * cp - s.vy * sp) * h
            s.y += (s.vx * sp + s.vy * cp) * h
            s.psi += s.r * h
            s.alpha, s.slip_ratio, s.utilization, s.long_saturated = alpha, sr, util, sat

    # ---------------------------------------------------------------- sensors
    def sensors(self) -> Dict[str, object]:
        s, g = self.st, (self.rng.gauss if self.noise else (lambda m, sd: m))
        sr = [s.slip_ratio[0], s.slip_ratio[0], s.slip_ratio[1], s.slip_ratio[1]]
        sa = [s.alpha[0], s.alpha[0], s.alpha[1], s.alpha[1]]
        omega = [s.vx * (1.0 + x) / self.p.wheel_radius for x in sr]
        return {
            "speed": max(0.0, g(s.vx, 0.02)),
            "ax": g(s.ax, 0.05),
            "ay": g(s.ay, 0.05),
            "yaw_rate": g(s.r, 0.003),
            "steer": g(s.delta, 0.001),
            "slip_ratio": [g(x, 0.003) for x in sr],
            "slip_angle": [g(x, 0.002) for x in sa],
            "omega": omega,
        }
