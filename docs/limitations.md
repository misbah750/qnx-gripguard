# Limitations (read before quoting any result)

GripGuard is a hackathon prototype. It is not a vehicle safety system, not certified, and it
must never control a real vehicle.

## What has and has not been run

| Part | Status |
|---|---|
| Portable Guardian core (C++14) | Built warning-free with g++ 6.3 (MinGW); 39 unit tests / 373 checks pass |
| Host runtime (`main_host.cpp`) | Runs on Windows. All results come from this runtime. |
| QNX runtime (`main_qnx.cpp`), `qnx/Makefile` | Built with QNX SDP 8.0 (`q++ -Vgcc_ntox86_64`, gcc 12.2.0) and run on QNX 8.0.0 in a QEMU x86_64 VM (2 vCPUs, KVM) inside WSL2 Ubuntu on a Windows laptop. Unit tests pass on QNX. All 31 Guardian runs give the same outcomes as on the PC (`results_qnx/`). **Not run on target hardware**; the `aarch64le` (Raspberry Pi) build has not been tried. |
| `qnx/CMakeLists.txt` | Host build only; not used for the results. |
| CARLA adapter (`host/carla_adapter`) | **Never run.** Written against the CARLA 0.9.x API. The frame conversions and the throttle/brake controller need checking against the installed version. |
| `scripts/build_host.ps1` | Run on Windows PowerShell with MinGW g++; builds and passes the unit tests. |
| Light simulator and evaluation | Run; results in `results/`. |

## Simulator

- The light simulator is a dynamic bicycle model with a Magic-Formula lateral tire, a friction-ellipse cap, load transfer and noisy sensors. It is **not validated** against a real vehicle or against CARLA. Results show the *logic* works under a plausible model; they are not evidence about real roads.
- Braking is modelled as ABS-like: longitudinal force is capped at 0.95·μ·Fz, and wheel lock is not modelled. There is no ESC, no suspension, no grade and no banking.
- The planner stub is deliberately grip-unaware, as the comparison requires. A real planner would already slow down for rain, so the margin GripGuard shows over "no guard" is larger here than it would be in practice.
- Each scenario was run with one seed. The scenario approaches were adjusted during development so that every guarded mode has time to react. This is documented in `host/scenarios/library.py`. No parameter sweeps or held-out scenarios have been run yet.

## Estimator

- **Black ice without wheel data fails** (scenario D, `gripguard_nowheel`):
  - The only evidence was one longitudinal-shortfall episode at the start of the ice.
  - The ceiling then relaxed (0.11 → 0.21 over 235 m).
  - The yaw residual in the curve stayed under its threshold.
  - The car spun at the curve exit.

  With wheel-slip data the same scenario completes. CARLA's Python API does not expose wheel slip, so **CARLA runs behave like `nowheel`**. Candidate fixes:
  - slower ceiling relaxation, at the cost of availability;
  - active probing (proposal §8.6);
  - a wheel-speed-based slip estimate.

  These are not implemented.
- **On the dry road GripGuard never gets past the 0.50 prior.** The planner never uses more grip than that, so nothing is proven. As a result, 37 % of dry-road cycles are CONSTRAIN decisions. Only the acceleration is trimmed (median 0.43 m/s²); steering is never changed. The cost is 0.4 s over a 25 s run. This counts against the "false interventions" metric (proposal §14). Active probing, or a higher prior on a dry context signal, would reduce it.
- **The wet prior (0.35) is above the true wet grip in scenario B (0.33).** The run completes because η = 0.75 leaves margin. The priors are configuration, not knowledge.
- **The longitudinal-shortfall check assumes flat ground.** On a downhill grade, braking delivers less measured deceleration than commanded and may read as slip; on an uphill grade, the reverse. Grade compensation is needed before testing on maps with slopes.
- **On uniform ice with a cold-temperature signal, μ_safe is the freezing prior (0.20), above the true 0.15.** GripGuard therefore drives faster than the oracle (icy curve: 36.2 s against 41.0 s) with a larger lane offset (0.33 m against 0.09 m). On this road, η is what keeps the car on the road, not the estimate.

## Timing

- **QNX in QEMU is not real-time evidence for hardware.** The VM runs under nested virtualization: Windows, then WSL2, then QEMU/KVM. Its numbers are indicative only.
  - Real-time scenario G, idle VM: 0 missed deadlines; the 20 ms timer between 18.6 and 21.4 ms; decision time p99 ≤ 30 µs, max 160 µs.
  - Two busy loops at priority 10 on both vCPUs: same driving outcome; p99 ≤ 70 µs, max 589 µs; **6 missed deadlines** (timer up to 30.4 ms).
  - Lockstep runs: decision-time maxima up to 3.9 ms and occasional timer gaps of up to 100 ms (worst run: 10 missed ticks).

  The safety thread (SCHED_FIFO 30) should not be delayed by priority-10 work, so we suspect the virtualization layers (vCPU scheduling by the Windows host), but have not proven it. The `tracelogger` kernel trace, which would show it, has not been taken. A Raspberry Pi 4/5 run is needed before any timing claim.
- Host timing numbers come from Windows and are **indicative only**. The decision logic took 7–23 µs at p99 per cycle, with a maximum of 132 µs. The missed-deadline counts the host runtime reports reflect Windows timer granularity, not the Guardian. The 5 ms p99 requirement is met in every QNX VM run (p99 ≤ 140 µs), but see the QEMU caveat above.
- In lockstep mode the stale timeout is 1000 ms wall-clock, so stale-data handling is only exercised in real-time mode (scenario G).

## Security

- There is no message authentication. The CRC detects corruption, not tampering.
- UDP is unauthenticated. By default the Guardian accepts packets only from 127.0.0.1 (`peer_ip`); `--peer any` removes even that check. An HMAC build is reserved (reason bit 20) but not implemented.

## Not claimed

The project makes none of these claims:
- ISO 26262 / ISO 21448 compliance;
- real-world μ accuracy;
- timing guarantees on any platform;
- suitability for any vehicle.
