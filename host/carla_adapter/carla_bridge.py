"""CARLA adapter: drives a CARLA vehicle through the Guardian.

STATUS: UNVERIFIED. Written against the CARLA 0.9.x Python API (0.9.15 targeted) but never
run: no CARLA install or suitable GPU was available when it was written. Phase 5 must run
it, check every conversion below against the installed version, and calibrate the
CARLA tire_friction -> mu mapping before any oracle or grip claim is made.

What it does (SRS section 6.3, CARLA bridge interface):
- synchronous mode, fixed_delta_seconds = 0.02 (the Guardian period); lockstep with the Guardian
- route from map waypoints; the same grip-unaware planner as the light simulator
- converts CARLA's left-handed frame (x forward, y right, z up; yaw clockwise in degrees)
  into the right-handed ISO frame the Guardian uses (y left, yaw counter-clockwise, radians)
- angular velocity from Actor.get_angular_velocity() is in deg/s; the IMU gyroscope is rad/s
- VehicleControl.steer is normalised [-1, 1]: road-wheel angle = steer * max_steer_angle
- no wheel slip data (not exposed by the Python API): validity bits for wheel data stay 0
- optional low-grip zones via 'static.trigger.friction' actors (tire_friction, not mu!)

Usage (Linux recommended; CARLA server already running):
    python -m carla_adapter.carla_bridge --mode gripguard --guardian-port 45700 --town Town04
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time
from typing import List, Optional

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from gripguard_bridge import protocol as P  # noqa: E402
from gripguard_bridge.client import GuardianLink  # noqa: E402
from planner.planner_stub import PlannerConfig, PlannerStub  # noqa: E402
from sim.track import Track  # noqa: E402

try:
    import carla  # type: ignore
except ImportError:  # keeps the module importable for tests and docs on machines without CARLA
    carla = None

DT = 0.02
BRIDGE_TIMEOUT_S = 0.15


# ------------------------------------------------------------------ frame conversion
def to_iso_xy(loc) -> tuple:
    """CARLA location (left-handed) -> right-handed x, y."""
    return loc.x, -loc.y


def to_iso_yaw(rotation) -> float:
    """CARLA yaw (degrees, clockwise seen from above) -> radians, counter-clockwise."""
    return -math.radians(rotation.yaw)


def body_velocity(vehicle) -> tuple:
    """Forward and leftward speed in the vehicle frame (m/s)."""
    v = vehicle.get_velocity()
    tf = vehicle.get_transform()
    fwd, right = tf.get_forward_vector(), tf.get_right_vector()
    vx = v.x * fwd.x + v.y * fwd.y + v.z * fwd.z
    vy_right = v.x * right.x + v.y * right.y + v.z * right.z
    return vx, -vy_right


def yaw_rate_iso(vehicle) -> float:
    """Yaw rate in rad/s, counter-clockwise positive. CARLA reports deg/s in its left-handed frame."""
    return -math.radians(vehicle.get_angular_velocity().z)


# ------------------------------------------------------------------ longitudinal control
class AccelController:
    """Turns an authorized acceleration into throttle/brake. Feed-forward + PI on the measured
    acceleration; the gains are starting values to tune in Phase 5."""

    def __init__(self, a_throttle_full: float = 4.0, a_brake_full: float = 9.0, kp: float = 0.08, ki: float = 0.15):
        self.a_tf, self.a_bf, self.kp, self.ki = a_throttle_full, a_brake_full, kp, ki
        self.integ = 0.0

    def __call__(self, a_cmd: float, a_meas: float, dt: float) -> tuple:
        err = a_cmd - a_meas
        self.integ = max(-0.3, min(0.3, self.integ + self.ki * err * dt))
        if a_cmd >= 0:
            u = a_cmd / self.a_tf + self.kp * err + self.integ
            return max(0.0, min(1.0, u)), 0.0
        u = -a_cmd / self.a_bf - self.kp * err - self.integ
        return 0.0, max(0.0, min(1.0, u))


# ------------------------------------------------------------------ route
def build_route(world_map, start_tf, length_m: float = 600.0, step: float = 2.0) -> Track:
    wp = world_map.get_waypoint(start_tf.location)
    xs: List[float] = []
    ys: List[float] = []
    travelled = 0.0
    while travelled < length_m:
        x, y = to_iso_xy(wp.transform.location)
        xs.append(x)
        ys.append(y)
        nxt = wp.next(step)
        if not nxt:
            break
        wp = nxt[0]  # first branch at junctions; choose a junction-free route for evaluation
        travelled += step
    return Track.from_points(xs, ys)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--town", default=None)
    ap.add_argument("--spawn-index", type=int, default=0)
    ap.add_argument("--mode", choices=["none", "gripguard", "oracle"], default="gripguard")
    ap.add_argument("--guardian-host", default="127.0.0.1")
    ap.add_argument("--guardian-port", type=int, default=45700)
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--v-cruise", type=float, default=20.0)
    ap.add_argument("--tire-friction", type=float, default=None,
                    help="set every wheel's tire_friction (CARLA units, NOT mu; calibrate first)")
    ap.add_argument("--oracle-mu", type=float, default=None,
                    help="ground-truth mu for --mode oracle (from your calibration of tire_friction)")
    ap.add_argument("--rain", type=float, default=None, help="precipitation 0-100 (also sent as rain_level)")
    ap.add_argument("--log", default="carla_run.csv")
    a = ap.parse_args(argv)
    if carla is None:
        sys.exit("the 'carla' Python package is not installed (it must match the simulator version)")
    if a.mode == "oracle" and a.oracle_mu is None:
        sys.exit("--mode oracle needs --oracle-mu (calibrated ground truth)")

    client = carla.Client(a.host, a.port)
    client.set_timeout(20.0)
    world = client.load_world(a.town) if a.town else client.get_world()
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = DT
    world.apply_settings(settings)
    if a.rain is not None:
        weather = world.get_weather()
        weather.precipitation = a.rain
        weather.precipitation_deposits = a.rain
        weather.wetness = a.rain
        world.set_weather(weather)

    actors = []
    link: Optional[GuardianLink] = None
    try:
        bp = world.get_blueprint_library().filter("vehicle.tesla.model3")[0]
        spawn = world.get_map().get_spawn_points()[a.spawn_index]
        vehicle = world.spawn_actor(bp, spawn)
        actors.append(vehicle)
        pc = vehicle.get_physics_control()
        max_steer_rad = math.radians(pc.wheels[0].max_steer_angle)
        if a.tire_friction is not None:
            for w in pc.wheels:
                w.tire_friction = a.tire_friction
            vehicle.apply_physics_control(pc)

        imu_data = {"ax": 0.0, "ay": 0.0}

        def on_imu(m):
            # IMU frame follows the vehicle (left-handed): +y is to the right.
            imu_data["ax"], imu_data["ay"] = m.accelerometer.x, -m.accelerometer.y

        imu = world.spawn_actor(world.get_blueprint_library().find("sensor.other.imu"), carla.Transform(),
                                attach_to=vehicle)
        imu.listen(on_imu)
        actors.append(imu)

        world.tick()
        route = build_route(world.get_map(), vehicle.get_transform())
        planner = PlannerStub(route, PlannerConfig(v_cruise=a.v_cruise), 0.0)
        if a.mode != "none":
            link = GuardianLink(a.guardian_host, a.guardian_port)
        ctrl = AccelController()
        hint, seq, t = 0, 0, 0.0
        last_out, last_out_t = None, -1.0
        with open(a.log, "w", newline="") as f:
            log = csv.writer(f)
            log.writerow(["t", "s", "lat", "v", "ax", "ay", "yaw_rate", "steer", "req_accel", "req_steer",
                          "auth_accel", "auth_steer", "decision", "state", "evidence", "mu_safe", "reasons"])
            while t < a.seconds:
                tf = vehicle.get_transform()
                x, y = to_iso_xy(tf.location)
                psi = to_iso_yaw(tf.rotation)
                vx, _vy = body_velocity(vehicle)
                r = yaw_rate_iso(vehicle)
                steer_meas = -vehicle.get_control().steer * max_steer_rad  # CARLA steer > 0 turns right
                s, lat, hint = route.project(x, y, hint)
                if s >= route.length - 5.0:
                    break
                cmd = planner.command(s, x, y, psi, vx)
                accel, steer = cmd.accel, cmd.steer
                out = None
                if link is not None:
                    seq += 1
                    pkt = P.InputPacket(seq=seq, sim_time_ns=int(round(t * 1e9)), mono_time_ns=time.perf_counter_ns(),
                                        speed_mps=vx, accel_x_mps2=imu_data["ax"], accel_y_mps2=imu_data["ay"],
                                        yaw_rate_rps=r, steer_meas_rad=steer_meas,
                                        req_target_speed_mps=cmd.target_speed, req_accel_mps2=cmd.accel,
                                        req_steer_rad=cmd.steer, validity=P.V_PREVIEW)
                    pkt.preview_ds_m, pkt.preview_curvature = planner.preview(s, vx)
                    pkt.preview_count = 16
                    if a.rain is not None:
                        pkt.validity |= P.V_RAIN
                        pkt.rain_level = a.rain / 100.0
                    if a.mode == "oracle":
                        pkt.validity |= P.V_ORACLE_MU
                        pkt.oracle_mu = a.oracle_mu
                    outs = link.exchange(pkt, timeout=0.5)
                    if outs:
                        last_out, last_out_t = outs[-1], t
                    if last_out is None or t - last_out_t > BRIDGE_TIMEOUT_S:
                        accel, steer = (-2.0 if vx > 0.5 else 0.0), steer_meas  # bridge fail-safe
                    else:
                        out = last_out
                        accel, steer = out.auth_accel_mps2, out.auth_steer_rad
                throttle, brake = ctrl(accel, imu_data["ax"], DT)
                vehicle.apply_control(carla.VehicleControl(throttle=throttle, brake=brake,
                                                           steer=max(-1.0, min(1.0, -steer / max_steer_rad))))
                log.writerow([f"{t:.2f}", f"{s:.2f}", f"{lat:.3f}", f"{vx:.3f}", f"{imu_data['ax']:.3f}",
                              f"{imu_data['ay']:.3f}", f"{r:.4f}", f"{steer_meas:.4f}", f"{cmd.accel:.3f}",
                              f"{cmd.steer:.4f}", f"{accel:.3f}", f"{steer:.4f}",
                              out.decision_name if out else "", out.state_name if out else "",
                              out.evidence_name if out else "", f"{out.mu_safe:.3f}" if out else "",
                              " ".join(out.reason_names) if out else ""])
                world.tick()
                t += DT
    finally:
        if link:
            link.close()
        for actor in reversed(actors):
            try:
                if hasattr(actor, "stop"):
                    actor.stop()
                actor.destroy()
            except Exception:
                pass
        world.apply_settings(original)
    print(f"log written to {os.path.abspath(a.log)}")


if __name__ == "__main__":
    main()
