"""Scenario library for the light simulator (proposal section 6, scenarios A-L subset).

Every scenario uses the same grip-unaware planner; only the road changes. The planner
is tuned for a dry road (3.5 m/s^2 lateral), so on low grip it asks for too much.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

from planner.planner_stub import PlannerConfig
from sim.track import Curve, Straight, Track, Zone


@dataclass
class Scenario:
    name: str
    title: str
    make_track: Callable[[], Track]
    planner: PlannerConfig
    v_start: float
    t_max: float
    rain_level: Optional[float] = None       # None = sensor not available
    outside_temp_c: Optional[float] = None
    emergency_stop_at_s: Optional[float] = None
    drop_windows: List[Tuple[float, float]] = field(default_factory=list)  # sim seconds without packets
    realtime: bool = False
    modes: Tuple[str, ...] = ("none", "fixed_dry", "fixed_ice", "gripguard", "gripguard_nowheel", "oracle")
    notes: str = ""


def _curve_track(mu: float, zones=None) -> Track:
    # 250 m approach: long enough that a system holding a 25 % margin (eta 0.75) on mu 0.15 ice
    # can still slow from 20 m/s to the curve speed. Shorter approaches only test physics.
    return Track([Straight(250.0), Curve(60.0, 90.0, 20.0), Straight(120.0)], base_mu=mu, zones=zones or [])


def black_ice_track() -> Track:
    # Ice (mu 0.12) from 30 m to the end of the curve; dry before and after. The thermometer
    # reads +4 C, so no context sensor warns. The car accelerates onto the ice, so traction
    # slip is the first evidence; the curve then tests whether that evidence was used.
    t = Track([Straight(220.0), Curve(80.0, 90.0, 20.0), Straight(120.0)], base_mu=0.9)
    curve_len = 80.0 * 3.14159265 / 2.0
    t.zones = [Zone(30.0, 220.0 + curve_len, 0.12, "black ice")]
    return t


def s_curve_track() -> Track:
    return Track([Straight(200.0), Curve(45.0, 60.0, 15.0), Curve(45.0, -60.0, 15.0), Curve(45.0, 60.0, 15.0),
                  Straight(100.0)], base_mu=0.45)


def brake_track() -> Track:
    return Track([Straight(140.0), Curve(150.0, 35.0, 25.0), Straight(150.0)], base_mu=0.15)


def library() -> Dict[str, Scenario]:
    dry = PlannerConfig(v_cruise=22.0)
    sc = [
        Scenario("dry_curve", "A. Dry curve (mu 0.9)", lambda: _curve_track(0.9), dry, 20.0, 60.0,
                 notes="Baseline: GripGuard should rarely intervene."),
        Scenario("wet_curve", "B. Wet curve (mu 0.33, rain sensor)", lambda: _curve_track(0.33), dry, 20.0, 60.0,
                 rain_level=0.8),
        Scenario("ice_curve", "C. Icy curve (mu 0.15, -5 C)", lambda: _curve_track(0.15), dry, 20.0, 60.0,
                 outside_temp_c=-5.0),
        Scenario("black_ice_curve", "D. Black ice, no warning (mu 0.12 from 30 m, +4 C)", black_ice_track, dry, 12.0,
                 45.0, outside_temp_c=4.0,
                 notes="Context sensors say 'not freezing'. Only slip evidence (traction, yaw) can reveal the ice."),
        Scenario("ice_brake_in_curve", "E. Emergency stop entering a curve on ice (mu 0.15)", brake_track,
                 PlannerConfig(v_cruise=16.0), 15.0, 30.0, outside_temp_c=-3.0, emergency_stop_at_s=125.0,
                 notes="Planner demands 6 m/s^2 braking while the road turns."),
        Scenario("wet_s_curve", "F. Wet S-curve (mu 0.45, rain sensor)", s_curve_track,
                 PlannerConfig(v_cruise=20.0), 18.0, 60.0, rain_level=0.9),
        Scenario("link_dropout", "G. Telemetry dropout 0.4 s on a dry curve (real time)", lambda: _curve_track(0.9),
                 dry, 20.0, 30.0, drop_windows=[(6.0, 6.4)], realtime=True, modes=("gripguard",),
                 notes="Timer-triggered stale detection: DEGRADED -> MINIMUM_RISK -> RECOVERY -> NORMAL."),
    ]
    return {s.name: s for s in sc}
