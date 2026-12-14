"""Closed-loop runner: light simulator + planner + bridge + Guardian.

Modes (the four-way comparison of proposal section 13, plus two variants):
  none               planner commands go straight to the vehicle
  fixed_dry          Guardian with a fixed grip assumption of 0.9 (oracle field held constant)
  fixed_ice          Guardian with a fixed grip assumption of 0.15
  gripguard          Guardian with its own estimator (the system under test)
  gripguard_nowheel  same, but without wheel slip data (yaw/consistency evidence only, as in CARLA)
  oracle             Guardian told the true grip under the car (upper bound, evaluation only)
The fixed and oracle modes reuse the same governor through the evaluation-only oracle
field, so the comparison isolates what the grip estimate is worth.
"""
from __future__ import annotations

import math
import os
import re
import shlex
import socket
import subprocess
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

from gripguard_bridge import protocol as P
from gripguard_bridge.client import GuardianLink
from planner.planner_stub import PlannerStub
from scenarios.library import Scenario
from sim.vehicle import Vehicle

DT = 0.02
FIXED_MU = {"fixed_dry": 0.9, "fixed_ice": 0.15}
BRIDGE_TIMEOUT_S = 0.15  # bridge's own fail-safe if the Guardian goes silent
LOSS_LATERAL_M = 3.5     # leaving the lane half-width counts as a road departure
SPIN_BETA_RAD = 0.35


@dataclass
class RunResult:
    scenario: str
    mode: str
    series: Dict[str, np.ndarray]
    metrics: Dict[str, float]
    guardian_log: Optional[str] = None
    guardian_stdout: str = ""


@dataclass
class RemoteGuardian:
    """Start the Guardian on another machine (for example the QNX VM) over SSH for every run.

    remote_dir must hold the `gripguard` binary and `gripguard.conf`. The run's decision log is
    written there and copied back afterwards.
    """
    target: str                 # user@host, as for ssh
    remote_dir: str = "/tmp/gg"
    peer_ip: str = ""           # this machine's address as the target sees it ("" = detect)

    @property
    def host(self) -> str:
        return self.target.split("@")[-1]


SSH_OPTS = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=8"]
QNX_SUMMARY = re.compile(r"\[(\w+)\] decisions=(\d+) exec_us p50<=(\d+) p95<=(\d+) p99<=(\d+) max=(\d+) \| "
                         r"timer interval ms min=([\d.]+) mean=([\d.]+) max=([\d.]+) \| missed_deadlines=(\d+)")


def local_ip_towards(host: str) -> str:
    """The local address the OS would use to reach `host` (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((host, 9))
        return s.getsockname()[0]
    finally:
        s.close()


def runtime_summary(stdout: str) -> Dict[str, float]:
    """Parse the timing line the Guardian runtime prints when it exits."""
    m = QNX_SUMMARY.search(stdout or "")
    if not m:
        return {}
    keys = ("decisions", "exec_p50_us", "exec_p95_us", "exec_p99_us", "exec_max_us", "timer_min_ms",
            "timer_mean_ms", "timer_max_ms", "missed_deadlines")
    return {"runtime": m.group(1), **{k: float(v) for k, v in zip(keys, m.groups()[1:])}}


def _runtime_args(port: int, log_path: str, peer: str, mode: str, lockstep: bool) -> List[str]:
    args = ["--port", str(port), "--log", log_path, "--peer", peer, "--exit-after-idle", "1.0"]
    if lockstep:
        args.append("--lockstep")
    if mode in FIXED_MU or mode == "oracle":
        args.append("--oracle")
    return args


def _await_start(proc: subprocess.Popen, what: str) -> None:
    """The runtime prints one 'gripguard ... runtime' line once its socket is bound."""
    seen = []
    for _ in range(20):
        line = proc.stdout.readline()
        if not line:
            break
        if line.startswith("gripguard ") and " runtime" in line:
            return
        seen.append(line.rstrip())
    proc.kill()
    raise RuntimeError(f"{what} failed to start: {seen!r}")


def _start_guardian(exe: str, port: int, log_path: str, mode: str, lockstep: bool) -> subprocess.Popen:
    args = [exe] + _runtime_args(port, log_path, "127.0.0.1", mode, lockstep)
    proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    _await_start(proc, "guardian")
    return proc


def _start_remote_guardian(rg: RemoteGuardian, port: int, remote_log: str, mode: str,
                           lockstep: bool) -> subprocess.Popen:
    peer = rg.peer_ip or local_ip_towards(rg.host)
    args = [f"{rg.remote_dir}/gripguard", "--config", f"{rg.remote_dir}/gripguard.conf"] + \
        _runtime_args(port, remote_log, peer, mode, lockstep)
    cmd = ["ssh"] + SSH_OPTS + [rg.target, " ".join(shlex.quote(a) for a in args)]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    _await_start(proc, f"remote guardian on {rg.target}")
    return proc


def run(sc: Scenario, mode: str, guardian_exe: Optional[str], out_dir: str, port: int = 45700,
        seed: int = 1, guardian_host: Optional[str] = None,
        remote: Optional[RemoteGuardian] = None) -> RunResult:
    track = sc.make_track()
    planner = PlannerStub(track, sc.planner, sc.v_start)
    veh = Vehicle(seed=seed)
    x0, y0, psi0 = track.pose_at(0.0)
    veh.reset(x0, y0, psi0, sc.v_start)

    use_guardian = mode != "none"
    proc, link, log_path, remote_log = None, None, None, None
    if use_guardian:
        if remote:
            remote_log = f"{remote.remote_dir}/{sc.name}__{mode}__decisions.csv"
            proc = _start_remote_guardian(remote, port, remote_log, mode, lockstep=not sc.realtime)
            link = GuardianLink(remote.host, port)
        elif guardian_host:
            link = GuardianLink(guardian_host, port)
        else:
            if not guardian_exe or not os.path.exists(guardian_exe):
                raise FileNotFoundError("Guardian host runtime not built: run scripts/build_host.sh")
            log_path = os.path.join(out_dir, f"{sc.name}__{mode}__decisions.csv")
            proc = _start_guardian(guardian_exe, port, log_path, mode, lockstep=not sc.realtime)
            link = GuardianLink("127.0.0.1", port)

    rows: List[Dict[str, float]] = []
    hint, seq = 0, 0
    last_out: Optional[P.OutputPacket] = None
    last_out_t = -1.0
    auth_accel, auth_steer = 0.0, 0.0
    t, status = 0.0, "timeout"
    event_s = None
    t_wall0 = time.perf_counter()
    try:
        while t < sc.t_max:
            st = veh.st
            s, lat, hint = track.project(st.x, st.y, hint)
            if abs(lat) > LOSS_LATERAL_M + 3.0 or abs(st.beta) > 1.2:
                status = "crash"
                break
            if s >= track.length - 2.0:
                status = "completed"
                break
            if sc.emergency_stop_at_s is not None and s >= sc.emergency_stop_at_s and not planner.stop_requested:
                planner.request_emergency_stop()
                event_s = s
            if planner.stop_requested and st.vx < 0.05:
                status = "stopped"
                break

            cmd = planner.command(s, st.x, st.y, st.psi, st.vx)
            sens = veh.sensors()
            mu_f, mu_r = track.mu_at(s + veh.p.lf), track.mu_at(s - veh.p.lr)
            mu_true = min(mu_f, mu_r)

            decision = state = evidence = -1
            reasons, mu_safe, mu_est, conf, exec_us = 0, float("nan"), float("nan"), float("nan"), 0
            if use_guardian:
                seq += 1
                pkt = P.InputPacket(seq=seq, sim_time_ns=int(round(t * 1e9)), mono_time_ns=time.perf_counter_ns(),
                                    speed_mps=sens["speed"], accel_x_mps2=sens["ax"], accel_y_mps2=sens["ay"],
                                    yaw_rate_rps=sens["yaw_rate"], steer_meas_rad=sens["steer"],
                                    req_target_speed_mps=cmd.target_speed, req_accel_mps2=cmd.accel,
                                    req_steer_rad=cmd.steer)
                pkt.validity = P.V_PREVIEW
                if mode != "gripguard_nowheel":
                    pkt.validity |= P.V_WHEEL_SLIP_RATIO | P.V_WHEEL_SLIP_ANGLE | P.V_WHEEL_OMEGA
                    pkt.wheel_slip_ratio = sens["slip_ratio"]
                    pkt.wheel_slip_angle_rad = sens["slip_angle"]
                    pkt.wheel_omega_rps = sens["omega"]
                if sc.rain_level is not None:
                    pkt.validity |= P.V_RAIN
                    pkt.rain_level = sc.rain_level
                if sc.outside_temp_c is not None:
                    pkt.validity |= P.V_OUTSIDE_TEMP
                    pkt.outside_temp_c = sc.outside_temp_c
                if mode in FIXED_MU or mode == "oracle":
                    pkt.validity |= P.V_ORACLE_MU
                    pkt.oracle_mu = FIXED_MU.get(mode, mu_true)
                pkt.preview_ds_m, pkt.preview_curvature = planner.preview(s, st.vx)
                pkt.preview_count = 16

                dropped = any(a <= t < b for a, b in sc.drop_windows)
                if sc.realtime:
                    if not dropped:
                        link.send(pkt)
                    outs = link.poll(t_wall0 + t + DT)
                else:
                    outs = [] if dropped else link.exchange(pkt)
                if outs:
                    last_out, last_out_t = outs[-1], t
                    auth_accel, auth_steer = last_out.auth_accel_mps2, last_out.auth_steer_rad
                if last_out is None or t - last_out_t > BRIDGE_TIMEOUT_S:
                    # bridge fail-safe: the Guardian is silent; brake gently, hold the wheel
                    auth_accel = -2.0 if st.vx > 0.5 else 0.0
                    bridge_fallback = 1
                else:
                    bridge_fallback = 0
                if last_out is not None:
                    o = last_out
                    decision, state, evidence, reasons = o.decision, o.state, o.evidence, o.reasons
                    mu_safe, mu_est, conf, exec_us = o.mu_safe, o.mu_est, o.confidence, o.cycle_exec_us
                accel_cmd, steer_cmd = auth_accel, auth_steer
            else:
                bridge_fallback = 0
                accel_cmd, steer_cmd = cmd.accel, cmd.steer

            rows.append(dict(t=t, s=s, x=st.x, y=st.y, lat=lat, v=st.vx, beta=st.beta, ax=st.ax, ay=st.ay,
                             r=st.r, delta=st.delta, util_f=st.utilization[0], util_r=st.utilization[1],
                             mu_true=mu_true, req_accel=cmd.accel, req_steer=cmd.steer,
                             cmd_accel=accel_cmd, cmd_steer=steer_cmd, decision=decision, state=state,
                             evidence=evidence, reasons=reasons, mu_safe=mu_safe, mu_est=mu_est, confidence=conf,
                             exec_us=exec_us, bridge_fallback=bridge_fallback,
                             g_total=math.hypot(st.ax, st.ay) / 9.80665))
            veh.step(DT, accel_cmd, steer_cmd, mu_f, mu_r)
            t += DT
    finally:
        stdout = ""
        if link:
            link.close()
        if proc:
            try:
                stdout, _ = proc.communicate(timeout=20)
            except subprocess.TimeoutExpired:
                proc.kill()
                stdout, _ = proc.communicate()
        if remote and remote_log:  # copy the decision log back next to the other results
            local = os.path.join(out_dir, f"{sc.name}__{mode}__decisions.csv")
            got = subprocess.run(["scp", "-q"] + SSH_OPTS + [f"{remote.target}:{remote_log}", local],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60)
            log_path = local if got.returncode == 0 else None

    series = {k: np.array([r[k] for r in rows], dtype=float) for k in rows[0]} if rows else {}
    from evaluator.metrics import compute_metrics
    metrics = compute_metrics(sc, series, status, event_s)
    return RunResult(sc.name, mode, series, metrics, log_path, stdout or "")
