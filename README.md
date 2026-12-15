# QNX GripGuard

**Road-friction estimation and a real-time stability Guardian on QNX.** QNX Global Hackathon 2026 project.

**Demo video (2 min 11 s):** https://youtu.be/p_Ob0CKNumI

[![QNX GripGuard demo video on YouTube](https://img.youtube.com/vi/p_Ob0CKNumI/maxresdefault.jpg)](https://youtu.be/p_Ob0CKNumI)

**Screenshots of the live QNX run:** [docs/screenshots](docs/screenshots/README.md)

A grip-unaware planner drives the car. GripGuard sits between the planner and the vehicle:

1. It estimates how much grip the road has, from evidence.
2. It checks every command against that grip. Combined braking and cornering must fit inside the friction circle, and the curves ahead must be reachable at a speed the road allows.
3. It approves, trims, rejects, or brings the car to a controlled stop. Every decision carries a reason.

> **Status: hackathon prototype, not a vehicle safety system.**
> - **Runs on QNX 8.0.** The Guardian is built with QNX SDP 8.0 and runs on QNX 8.0.0 in a QEMU virtual machine. Every scenario below has also been run against it, with the same outcomes as on the PC ([QNX results](#running-on-qnx-80-qemu)).
> - **Not tested on vehicle hardware.** It has not run on target hardware yet, and the CARLA adapter has never been run.
>
> See [docs/limitations.md](docs/limitations.md) before quoting any result.

**Hackathon category: Automotive & Mobility.** Target: QNX 8.0.0 on QEMU x86_64. Toolchain: QNX SDP 8.0 `q++ -Vgcc_ntox86_64` (gcc 12.2.0). Setup: [docs/qnx-qemu-wsl2.md](docs/qnx-qemu-wsl2.md).

![Black ice without warning: no guard loses control; GripGuard detects slip and slows for the curve](results/black_ice_curve.png)

## Why it matters, and why QNX

**Who it is for.** Carmakers and Tier-1 suppliers building driver-assistance and automated-driving stacks, many of which already run on QNX. Their planners, increasingly machine-learned, are mostly validated on good roads. A wet or icy curve is a classic triggering condition in ISO 21448 (SOTIF), the standard for hazards that come from a function's limits rather than from a fault. GripGuard is a small, independent check that sits next to any planner without retraining it.

**Why QNX.** The Guardian has to decide on time, every time, even when the planner or the network misbehaves. In a vehicle it would run as its own QNX process, isolated from the planner by the microkernel. Its safety thread runs at a fixed FIFO priority and wakes on pulses, both for new data and for its own 20 ms timer, so it notices silence without any help from the sender. On QNX 8.0 that gave a decision time p99 ≤ 30 µs and no missed deadlines on an idle VM ([details](#running-on-qnx-80-qemu)). Next steps: QNX's safety-certified OS (QNX OS for Safety) and real hardware ([docs/next-steps.md](docs/next-steps.md)).

## Results (light simulator; identical with the Guardian on the PC and on QNX 8.0)

All rows use the same planner, which knows nothing about grip. ✗ means loss of control: a lane departure greater than 3.5 m or a sideslip greater than 20°. Times are to the end of the route, or to standstill for E.

| Scenario | No guard | Fixed dry limit | Fixed ice limit | **GripGuard** | GripGuard, no wheel data | Oracle (true μ) |
|---|---|---|---|---|---|---|
| A. Dry curve, μ 0.9 | ✓ 25.2 s | ✓ 25.4 s | ✓ 40.9 s | **✓ 25.6 s** | ✓ 25.6 s | ✓ 25.4 s |
| B. Wet curve, μ 0.33, rain sensor | ✗ lost control | ✗ lost control | ✓ 41.0 s | **✓ 28.7 s** | ✓ 28.7 s | ✓ 29.2 s |
| C. Icy curve, μ 0.15, −5 °C | ✗ lost control | ✗ lost control | ✓ 41.0 s | **✓ 36.2 s** | ✓ 36.2 s | ✓ 41.0 s |
| D. Black ice, μ 0.12, no warning (+4 °C) | ✗ lost control | ✗ lost control | ✓ 42.3 s | **✓ 43.5 s** | ✗ lost control | ✓ 40.6 s |
| E. Emergency stop into an icy curve | ✗ lost control | ✗ lost control | ✓ stopped, 23.2 s | **✓ stopped, 20.3 s** | ✓ stopped, 20.3 s | ✓ stopped, 23.2 s |
| F. Wet S-curve, μ 0.45, rain sensor | ✓ 30.2 s | ✓ 30.4 s | ✓ 50.9 s | **✓ 34.8 s** | ✓ 34.8 s | ✓ 32.0 s |
| G. 0.4 s telemetry dropout, dry | – | – | – | **✓ 25.6 s** | – | – |

What this shows:
- **Wet, ice, black ice and the emergency stop.** GripGuard keeps control where the unguarded planner and a fixed dry-road limit do not.
- **Dry road and wet S-curve.** GripGuard costs little time compared with a fixed ice limit, which is safe but slow everywhere.
- **D, black ice without wheel data.** This is a real gap: one slip episode is not enough evidence to carry through the curve ([details](docs/estimator.md#known-limitation)).
- **G, telemetry dropout.** The Guardian's own timer detects the silence: NORMAL → DEGRADED → MINIMUM_RISK → RECOVERY → NORMAL, with no help from the bridge.

Full tables: [results/summary.md](results/summary.md) (Guardian on the PC) and [results_qnx/summary.md](results_qnx/summary.md) (Guardian on QNX 8.0). Each run also writes a trace and a decision log.

## Running on QNX 8.0 (QEMU)

`scripts/qnx_eval.sh` does the whole QNX run in one command:
1. builds the Guardian with the QNX SDP 8.0 toolchain;
2. copies it to a QNX 8.0.0 VM (QEMU x86_64, 2 vCPUs, KVM, inside WSL2 Ubuntu on a Windows laptop);
3. runs the unit tests there;
4. drives every scenario and mode against `gripguard` on QNX.

For each run, the script starts `gripguard` on QNX over SSH. The simulator talks to it over UDP. The decision log is copied back afterwards.

| Check on QNX 8.0.0 (QEMU) | Result |
|---|---|
| Unit tests (`gg_tests`) | 39 tests, 373 checks, 0 failures ([output](results_qnx/qnx_target_unit_tests.txt)) |
| 31 closed-loop runs with the Guardian on QNX (7 scenarios, up to 5 Guardian modes each) | Every outcome, distance, speed and time identical to the PC run; only the measured decision times differ ([summary](results_qnx/summary.md)) |
| G. Real time at 50 Hz, idle VM | 0 missed deadlines; 20 ms timer between 18.6 and 21.4 ms; decision time p99 ≤ 30 µs, max 160 µs ([runtime output](results_qnx/link_dropout__gripguard__guardian.txt)) |
| G. Real time, two busy loops at normal priority on both vCPUs | Same driving outcome and state sequence; decision time p99 ≤ 70 µs, max 589 µs; **6 missed deadlines** (timer up to 30.4 ms) ([runtime output](results_qnx/cpu_load/link_dropout__gripguard__guardian.txt)) |

The timing comes from a VM nested inside WSL2 on a laptop, so it is indicative only. The lockstep runs also show occasional timer gaps of up to 100 ms. Those runs send packets as fast as possible, not at 50 Hz. We think the gaps and the missed deadlines under load come from the virtualization layers, but we have not proven it. Real target hardware (Raspberry Pi 4/5) is the next step.

QNX mechanisms the runtime is built on ([qnx/src/main_qnx.cpp](qnx/src/main_qnx.cpp)):
- **Three threads with fixed `SCHED_FIFO` priorities:**
  - the safety thread (30);
  - the UDP receive thread (25);
  - the logger (8), which drains a lock-free ring buffer so file I/O never blocks a decision.
- **One channel, two pulses.** The safety thread blocks in `MsgReceive()` on its own channel and wakes for two kinds of pulse:
  - a NEW_DATA pulse, sent with `MsgSendPulse()` by the receive thread;
  - a periodic timer pulse, from `timer_create(CLOCK_MONOTONIC)` with `SIGEV_PULSE_INIT`. This is how stale data is caught even when no packet arrives.
- **CPU pinning (optional).** `ThreadCtl(_NTO_TCTL_RUNMASK)` pins the safety thread to a CPU, set by `safety_runmask` in the config.
- **Startup self-check.** It fails closed if the channel, timer or socket cannot be created.

## Quick start (Windows or Linux, no QNX needed)

Requirements: a C++14 compiler (g++ or clang++) and Python 3.10+. For the video only: `ffmpeg`, `panda3d` and `opencv-python`.

Windows PowerShell (for example the terminal in VS Code or Antigravity):

```powershell
powershell -ExecutionPolicy Bypass -File scripts\build_host.ps1   # builds and runs the unit tests
cd host
python -m pip install -r requirements.txt
python -m pytest -q tests
python -m evaluator.run_all --out ..\results
python -m evaluator.promo --results ..\results_qnx --out ..\media\gripguard_demo.mp4   # the demo video, about 30 min
```

Git Bash, Linux or macOS:

```sh
sh scripts/build_host.sh                                  # builds build/gg_guardian_host and build/gg_tests
./build/gg_tests test_vectors/protocol_vectors.txt        # 39 tests, 373 checks
cd host
python -m pip install -r requirements.txt
python -m pytest -q tests                                 # 19 tests, starts the real Guardian
python -m evaluator.run_all --out ../results              # full matrix, about 3 minutes
```

Run the Guardian on its own (it listens on UDP 45700):

```sh
./build/gg_guardian_host --config qnx/config/gripguard.conf --log decisions.csv
./build/gg_guardian_host --print-config                   # every parameter with unit and range
```

### QNX 8.0 target (QEMU)

Full setup on a Windows laptop with WSL2: [docs/qnx-qemu-wsl2.md](docs/qnx-qemu-wsl2.md). With QNX SDP 8.0 installed and the VM running:

```sh
source ~/qnx800/qnxsdp-env.sh
cd qnx && make                                   # x86_64 -> build-x86_64/gripguard, build-x86_64/gg_tests
make ARCH=aarch64le                              # Raspberry Pi 4/5 (not run yet)
cd .. && bash scripts/qnx_eval.sh root@<vm-ip>   # build, copy, unit tests on QNX, all scenarios -> results_qnx/
```

### CARLA (not yet run)

```sh
python -m carla_adapter.carla_bridge --mode gripguard --town Town04
```

The adapter, in `host/carla_adapter/carla_bridge.py`:
- converts CARLA's left-handed frame to ISO;
- uses synchronous mode at 50 Hz;
- reuses the same planner and protocol.

It has never been run. CARLA's Python API does not expose wheel slip, so CARLA runs behave like the "no wheel data" column above.

## Repository

| Path | Contents |
|---|---|
| `qnx/` | The Guardian in C++14: portable core, host and QNX runtimes, unit tests, config, Makefile and CMake |
| `host/` | Python: protocol codec and client, light simulator, planner stub, scenarios, evaluator, plots, CARLA adapter, tests |
| `docs/` | [architecture](docs/architecture.md), [protocol](docs/protocol.md), [estimator](docs/estimator.md), [QNX in QEMU on WSL2](docs/qnx-qemu-wsl2.md), [test plan](docs/test-plan.md), [limitations](docs/limitations.md), [next steps](docs/next-steps.md), [demo video](docs/demo-video.md), [submission guide](docs/submission-guide.md), [screenshots](docs/screenshots/README.md) |
| `docs/submission/` | Hackathon proposal, SRS and implementation prompt (Markdown, Word and PDF) |
| `results/` | Evaluation with the Guardian on the PC: summary tables and figures (per-run traces and decision logs are regenerated by the run and not tracked in git) |
| `results_qnx/` | The same evaluation with the Guardian running on QNX 8.0 in QEMU, plus the runtime's timing output, the on-target unit test log and the CPU-load run |
| `scripts/` | Host build scripts, `qnx_eval.sh` (QNX build + on-target tests + evaluation), `qnx_demo.sh` (paced demo for screen recording), protocol test-vector generator |
| `media/` | The demo video (`python -m evaluator.promo`, also [on YouTube](https://youtu.be/p_Ob0CKNumI)): 3D views of the runs, the recorded QNX session (`media/qnx_session/`), results |

## Team

- **Hooria Ahmed:** built GripGuard version 1.0, the first version of the project; got the QNX SDP 8.0 development license and started setting up the QNX development environment; tested the icy-curve scenario; published the [demo video](https://youtu.be/p_Ob0CKNumI) on YouTube; added the [screenshots of the live QNX run](docs/screenshots/README.md).
- **Misbah ul Hasan** ([misbah750](https://github.com/misbah750)): built the current version of GripGuard with Claude Code (the C++ Guardian and its QNX 8.0 runtime, the simulator and evaluator, the QNX 8.0 VM in QEMU, the evaluation runs on QNX, and the demo video), and maintains this repository.

## License

MIT License: see [LICENSE](LICENSE). This covers this repository's own code and documents.

QNX SDP 8.0 itself is not included. It is used under QNX's free non-commercial license, and any commercial QNX deployment needs a commercial QNX license.
