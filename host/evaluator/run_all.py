"""Run the scenario x mode matrix and write results (CSV, Markdown, plots).

    cd host
    python -m evaluator.run_all --guardian ../build/gg_guardian_host.exe --out ../results

Against the QNX runtime on another machine (for example the QNX VM), started over SSH for
every run; the target needs gripguard and gripguard.conf in --remote-dir:
    python -m evaluator.run_all --ssh root@192.168.122.223 --out ../results_qnx
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from evaluator.runner import RemoteGuardian, run, runtime_summary  # noqa: E402
from scenarios.library import library  # noqa: E402

KEY_COLUMNS = ["scenario", "mode", "status", "loss_of_control", "road_departure", "max_abs_lateral_m",
               "max_abs_sideslip_deg", "time_at_friction_limit_s", "duration_s", "mean_speed_mps",
               "constrain_pct", "mrm_pct", "reject_pct", "time_mu_optimistic_s", "mu_safe_over_true_max",
               "stopping_distance_m", "guardian_exec_p99_us", "bridge_fallback_cycles", "states_seen",
               "reasons_seen"]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--guardian", default=os.path.join(HERE, "..", "build", "gg_guardian_host.exe"
                                                       if os.name == "nt" else "gg_guardian_host"))
    ap.add_argument("--guardian-host", default=None,
                    help="Connect to an already-running Guardian at this IP/host instead of spawning --guardian")
    ap.add_argument("--ssh", default=None, metavar="USER@HOST",
                    help="Start the Guardian on this machine over SSH for every run (for example the QNX VM)")
    ap.add_argument("--remote-dir", default="/tmp/gg",
                    help="Folder on the --ssh target that holds gripguard and gripguard.conf (default /tmp/gg)")
    ap.add_argument("--peer", default="",
                    help="This machine's IP as the --ssh target sees it (default: detected)")
    ap.add_argument("--out", default=os.path.join(HERE, "..", "results"))
    ap.add_argument("--scenarios", nargs="*")
    ap.add_argument("--modes", nargs="*")
    ap.add_argument("--port", type=int, default=None,
                    help="Guardian UDP port (default: 45700 with --guardian-host, 45730 otherwise)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-plots", action="store_true")
    a = ap.parse_args(argv)

    remote = RemoteGuardian(a.ssh, a.remote_dir, a.peer) if a.ssh else None
    fixed_port = bool(a.guardian_host or remote)
    port = a.port if a.port is not None else (45700 if fixed_port else 45730)
    os.makedirs(a.out, exist_ok=True)
    lib = library()
    names = a.scenarios or list(lib)
    results = []
    for name in names:
        sc = lib[name]
        for mode in sc.modes:
            if a.modes and mode not in a.modes:
                continue
            t0 = time.time()
            guardian_exe = None if fixed_port else os.path.abspath(a.guardian)
            r = run(sc, mode, guardian_exe, os.path.abspath(a.out), port=port, seed=a.seed,
                    guardian_host=a.guardian_host, remote=remote)
            if not fixed_port:
                port += 1
            if remote and r.guardian_stdout:
                with open(os.path.join(a.out, f"{name}__{mode}__guardian.txt"), "w", encoding="utf-8") as f:
                    f.write(r.guardian_stdout)
            results.append(r)
            m = r.metrics
            print(f"{name:20s} {mode:18s} {m['status']:9s} LOC={m['loss_of_control']} "
                  f"lat={m['max_abs_lateral_m']:5.2f} m beta={m['max_abs_sideslip_deg']:5.1f} deg "
                  f"v={m['mean_speed_mps']:5.1f} t={m['duration_s']:5.1f} s ({time.time() - t0:.1f} s)", flush=True)
            with open(os.path.join(a.out, f"{name}__{mode}__trace.csv"), "w", newline="") as f:
                w = csv.writer(f)
                keys = list(r.series)
                w.writerow(keys)
                for i in range(len(r.series["t"])):
                    w.writerow([f"{r.series[k][i]:.6g}" for k in keys])

    with open(os.path.join(a.out, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=KEY_COLUMNS, extrasaction="ignore")
        w.writeheader()
        for r in results:
            w.writerow({"scenario": r.scenario, "mode": r.mode, **r.metrics})
    with open(os.path.join(a.out, "summary.json"), "w") as f:
        json.dump([{"scenario": r.scenario, "mode": r.mode, **r.metrics} for r in results], f, indent=1)
    timing = [(r, runtime_summary(r.guardian_stdout)) for r in results] if remote else []
    timing = [(r, t) for r, t in timing if t]
    if timing:
        cols = ["scenario", "mode", "runtime", "decisions", "exec_p50_us", "exec_p95_us", "exec_p99_us",
                "exec_max_us", "timer_min_ms", "timer_mean_ms", "timer_max_ms", "missed_deadlines"]
        with open(os.path.join(a.out, "runtime_timing.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            for r, t in timing:
                w.writerow({"scenario": r.scenario, "mode": r.mode, **t})
    write_markdown(results, lib, os.path.join(a.out, "summary.md"), remote=remote, timing=timing)
    if not a.no_plots:
        from evaluator.plots import make_all
        guardian = (f"QNX runtime on {remote.host}" if remote else
                    f"the runtime at {a.guardian_host}" if a.guardian_host else "")
        make_all(results, lib, a.out, guardian)
    print(f"results in {os.path.abspath(a.out)}")


def write_markdown(results, lib, path, remote=None, timing=()):
    if remote:
        where = (f"Guardian = QNX runtime (`qnx/src/main_qnx.cpp`) on `{remote.host}`, started over SSH for every "
                 "run; lockstep, except the real-time scenario. Light simulator on the host (not CARLA).")
    else:
        where = ("Light simulator only (not CARLA, not the QNX target); Guardian = C++ host runtime in lockstep, "
                 "except the real-time scenario.")
    lines = ["# GripGuard light-simulator evaluation", "",
             f"Generated by `host/evaluator/run_all.py`. {where} LOC = loss of control (lane departure > 3.5 m or "
             "sideslip > 20 deg).", ""]
    if timing:
        lines += ["## Guardian runtime timing (printed by the runtime when it exits)", "",
                  "In lockstep runs packets arrive as fast as the simulator sends them, so only the decision time "
                  "and the 20 ms timer are meaningful there; the real-time scenario also shows the 50 Hz rhythm.", "",
                  "| scenario | mode | decisions | decision time p50 / p99 / max (us) | timer interval min / mean / max (ms) "
                  "| missed deadlines |", "|---|---|---|---|---|---|"]
        for r, t in timing:
            lines.append(f"| {r.scenario} | {r.mode} | {t['decisions']:.0f} | {t['exec_p50_us']:.0f} / "
                         f"{t['exec_p99_us']:.0f} / {t['exec_max_us']:.0f} | {t['timer_min_ms']:.3f} / "
                         f"{t['timer_mean_ms']:.3f} / {t['timer_max_ms']:.3f} | {t['missed_deadlines']:.0f} |")
        lines.append("")
    by = {}
    for r in results:
        by.setdefault(r.scenario, []).append(r)
    for name, rs in by.items():
        sc = lib[name]
        lines += [f"## {sc.title}", ""] + ([sc.notes, ""] if sc.notes else []) + [
                  "| mode | result | LOC | max lateral m | max sideslip deg | at friction limit s | mean speed m/s | "
                  "time s | constrained % | MRM % |",
                  "|---|---|---|---|---|---|---|---|---|---|"]
        for r in rs:
            m = r.metrics
            lines.append(f"| {r.mode} | {m['status']} | {'YES' if m['loss_of_control'] else 'no'} | "
                         f"{m['max_abs_lateral_m']:.2f} | {m['max_abs_sideslip_deg']:.1f} | "
                         f"{m['time_at_friction_limit_s']:.2f} | {m['mean_speed_mps']:.1f} | {m['duration_s']:.1f} | "
                         f"{m['constrain_pct']:.0f} | {m['mrm_pct']:.0f} |")
        extra = [r for r in rs if "stopping_distance_m" in r.metrics]
        if extra:
            lines.append("")
            lines += [f"- {r.mode}: " + (f"stopped in lane after {r.metrics['stopping_distance_m']:.1f} m"
                                         if r.metrics["status"] == "stopped" and not r.metrics["loss_of_control"]
                                         else "did not stop in lane (lost control)") for r in extra]
        gg = [r for r in rs if r.mode == "gripguard"]
        if gg:
            m = gg[0].metrics
            lines += ["", f"GripGuard states: {m.get('states_seen', '')}. Reasons: {m.get('reasons_seen', '')}."]
        lines.append("")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


if __name__ == "__main__":
    main()
