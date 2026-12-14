import math

import pytest

from planner.planner_stub import PlannerConfig, PlannerStub
from sim.track import Curve, Straight, Track, Zone
from sim.vehicle import G, Vehicle


def test_track_curve_heading_and_curvature():
    t = Track([Straight(50), Curve(60, 90, 20), Straight(50)])
    assert t.psi[-1] == pytest.approx(math.pi / 2, abs=0.01)
    assert max(abs(t.kappa)) == pytest.approx(1 / 60, rel=1e-6)
    s, lat, _ = t.project(10.0, 1.0, 0)
    assert s == pytest.approx(10.0, abs=0.3) and lat == pytest.approx(1.0, abs=0.05)


def test_track_zones():
    t = Track([Straight(100)], base_mu=0.9, zones=[Zone(20, 40, 0.1)])
    assert t.mu_at(10) == 0.9 and t.mu_at(30) == 0.1


def _steady_turn(mu, v, steer, seconds=6.0):
    veh = Vehicle(seed=1, noise=False)
    veh.reset(0, 0, 0, v)
    for _ in range(int(seconds / 0.02)):
        accel = 0.3 * (v - veh.st.vx)  # hold speed
        veh.step(0.02, accel, steer, mu, mu)
    return veh


def test_dry_cornering_matches_kinematics_at_low_lateral_g():
    v, steer = 15.0, 0.03
    veh = _steady_turn(0.9, v, steer)
    expected = v * v * math.tan(steer) / 2.8
    assert veh.st.ay == pytest.approx(expected, rel=0.25)  # understeer makes it a bit lower


def test_lateral_acceleration_bounded_by_friction():
    veh = _steady_turn(0.15, 15.0, 0.2)
    assert abs(veh.st.ay) <= 0.15 * G * 1.02


def test_braking_on_ice_bounded_by_friction():
    veh = Vehicle(seed=1, noise=False)
    veh.reset(0, 0, 0, 20.0)
    for _ in range(50):
        veh.step(0.02, -8.0, 0.0, 0.15, 0.15)
    p = veh.p
    resist = (p.drag * veh.st.vx ** 2 + p.rolling * p.m * G) / p.m  # drag does not go through the tyres
    assert -veh.st.ax - resist <= 0.15 * G * 1.02
    assert any(veh.st.long_saturated)


def test_planner_profile_respects_lateral_target():
    t = Track([Straight(100), Curve(50, 90, 15), Straight(100)])
    p = PlannerStub(t, PlannerConfig(v_cruise=25.0, a_lat=3.5), 20.0)
    import numpy as np
    lat = p.profile ** 2 * np.abs(t.kappa)
    assert lat.max() <= 3.5 + 1e-6


def test_preview_horizon_covers_low_grip_stopping_distance():
    t = Track([Straight(600)])
    p = PlannerStub(t, PlannerConfig(), 20.0)
    ds, k = p.preview(0.0, 20.0)
    assert len(k) == 16 and ds * 16 >= 20.0 ** 2 / (2 * 0.8) - 1e-6
