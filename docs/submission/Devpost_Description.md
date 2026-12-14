# Devpost submission text (copy and paste)

Replace the `<...>` placeholders before submitting. Each section below matches a field on the Devpost "Enter a submission" form.

---

## Project name

QNX GripGuard

## Elevator pitch (short tagline)

A real-time safety Guardian on QNX 8.0 that estimates road grip and stops an AI driving planner from asking for more braking and cornering than the road can give.

## Category

Automotive & Mobility

## Built with (tags)

qnx, qnx-sdp-8.0, qnx-neutrino, qemu, c++, python, posix, pthreads, udp, numpy, matplotlib, wsl2, ffmpeg

## Links

- Code repository: `<https://github.com/<user>/<repo>>`
- Video: `<https://youtu.be/...>`
- Best Codelab / Tutorial bonus (optional): `<https://github.com/<user>/<repo>/blob/main/docs/qnx-qemu-wsl2.md>`

---

## About the project

### Inspiration

On a dry road a car can brake and turn hard at the same time. On a wet or icy road, the same command puts it into a slide. Automated-driving planners are increasingly built with machine learning, and they don't reliably know how much grip the road has right now. We wanted a small, independent, deterministic component that sits between the planner and the actuators and asks one question 50 times a second: *can the road actually deliver this?* That is a real-time, safety-critical job: the kind of job QNX exists for.

### What it does

GripGuard is a runtime-assurance Guardian (the "Simplex" pattern) for automated driving. It runs on QNX 8.0. Every 20 ms it receives the vehicle state and the planner's proposed command, then:

1. **Validates the packet:** CRC-32, sequence number, freshness, plausibility.
2. **Estimates the grip it can rely on (μ_safe)**, from an evidence ladder:
   - a configured prior that rain or freezing temperature can only *lower*;
   - a *proven* lower bound from grip the car has already used without slipping;
   - a *slip ceiling* when wheel slip, yaw mismatch or missing deceleration show the tyres are sliding.
3. **Builds the friction envelope:** combined braking and cornering must stay inside a circle of radius A = 0.75 · μ_safe · g.
4. **Checks the road ahead.** The planner sends the curvature of the next stretch of road, and the Guardian brakes *before* any curve the current grip cannot support.
5. **Decides:** APPROVE, CONSTRAIN (trim the command into the envelope), REJECT or MINIMUM_RISK (a controlled stop whose own deceleration stays inside the envelope). Every decision carries a reason code and goes into a log.

The Guardian also has its own timer. If packets stop, it notices on its own: DEGRADED, then MINIMUM_RISK, then RECOVERY when data returns. It needs no help from the sender.

**Results.** We compared the same grip-unaware planner across 7 scenarios with no guard, fixed dry and ice limits, GripGuard, and an oracle that knows the true grip. Without a guard, the car loses control on the wet curve, the icy curve, black ice and an emergency stop on ice. GripGuard keeps control in all of them. On a dry road it costs 0.4 s over 25 s, where a fixed ice limit costs 15.7 s. With the Guardian running on QNX 8.0, every one of the 31 Guardian runs gives exactly the same outcome as the PC build.

### How it uses QNX

The Guardian is a native C++14 process built with the QNX SDP 8.0 toolchain (`q++ -Vgcc_ntox86_64`, gcc 12.2.0). It runs on QNX 8.0.0 in a QEMU x86_64 VM. It is designed around QNX's real-time primitives (`qnx/src/main_qnx.cpp`):

- **Three threads with fixed `SCHED_FIFO` priorities** (line 65):
  - safety thread (30);
  - UDP receive thread (25, `rx_main`, line 71);
  - logger (8, `logger_main`, line 100).

  Logging goes through a lock-free single-producer ring buffer (line 58), so file I/O never blocks a decision.
- **Pulses on a channel:**
  - The safety thread blocks in `MsgReceive()` (line 217) on its own channel: `ChannelCreate`, line 155; `ConnectAttach` with `_NTO_SIDE_CHANNEL`, line 160.
  - The receive thread wakes it with `MsgSendPulse()` (line 94) when a valid packet arrives.
- **A monotonic timer that delivers pulses:** `SIGEV_PULSE_INIT` plus `timer_create(CLOCK_MONOTONIC)` (lines 166–168) send a 20 ms pulse to the same channel. This is the dual trigger: decisions are made on new data, but stale data is caught on the timer even when nothing arrives.
- **CPU pinning:** `ThreadCtl(_NTO_TCTL_RUNMASK)` (line 181), configured by `safety_runmask`.
- **A fail-closed startup self-check.** If the configuration is invalid, or the channel, timer or socket cannot be created, the process never reaches NORMAL.

**Evidence in the repository:**
- `qnx/Makefile`: the QNX toolchain build.
- `scripts/qnx_eval.sh`: builds, copies the binaries to the VM, runs the unit tests on QNX, then runs every scenario against the QNX runtime.
- `results_qnx/`: output from the run on QNX 8.0:
  - the on-target unit test log;
  - the summary;
  - the runtime's own timing report for each run;
  - decision logs written on QNX.
- `docs/qnx-qemu-wsl2.md`: the full setup.

### How we built it

- **Guardian core.** Portable C++14 with no allocation in the decision path and a fixed binary protocol: 204-byte input, 100-byte output, big-endian, CRC-32. The same core builds for the QNX runtime and for a PC host runtime, so it can be unit-tested anywhere. It has 39 unit tests and 373 checks, including:
  - a 20,000-case random property test of the envelope;
  - cross-language protocol test vectors;
  - a byte-identical replay test.
- **Light vehicle simulator (Python).** A dynamic bicycle model with a Magic-Formula tyre, load transfer and noisy sensors. It also has a deliberately grip-unaware planner and seven scenarios (dry, wet, ice, black ice with no warning, an emergency stop on ice, a wet S-curve and a telemetry dropout).
- **Evaluator.** Runs every scenario against every baseline and writes tables, plots and a video. With `--ssh`, it starts the Guardian on the QNX VM for each run and talks to it over UDP across the QEMU bridge.
- **QNX setup.** QNX SDP 8.0 (free non-commercial license) installed in WSL2 Ubuntu 22.04 on a Windows laptop. The VM is built with `mkqnximage --type=qemu` and runs with KVM, on a `virbr0` bridge.
- `<Optional, if true: We used AI coding assistants (Claude, Gemini in Antigravity) to help write and review code and documents; the design decisions, verification runs and results are ours.>`

### Challenges we ran into

- **Simple rules failed in closed loop.** Our first estimator either collapsed its grip estimate during harmless transients, or relaxed it while the car was still sliding. The fix:
  - slip "episodes" that hold the ceiling at the peak;
  - a multiplicative relaxation;
  - a slip check that allows for actuator lag. Without it, normal lag looked like slip and caused a braking loop.
- **Spins at curve exits.** The governor had used the *planned* lateral load. It now uses the *measured* load.
- **Setting up QNX without hardware.** We ran QNX inside QEMU, inside WSL2, on Windows. This meant fixing WSL DNS for the QNX Software Center, and setting up bridge networking (libvirt `virbr0`, `qemu-bridge-helper`) so the VM and the simulator could talk.
- **Honest timing.** In the VM, under CPU load, we saw 6 missed deadlines. We report them instead of hiding them. Timing inside nested virtualization is not hardware evidence.

### Accomplishments that we're proud of

- **It runs on QNX 8.0**, and gives exactly the same outcomes as the PC build in all 31 Guardian runs.
- **The 20 ms timer pulse alone** moves the Guardian to a minimum-risk state when the data stops. This works with and without CPU load.
- **One command reproduces everything on QNX:** `bash scripts/qnx_eval.sh root@<vm-ip>`.
- **The limitations are written down** in `docs/limitations.md`.

### What we learned

- Grip can't be measured directly; it can only be bounded from evidence. A safety layer has to be explicit about which bound it uses.
- On QNX, the threads, priorities, pulses and timer are a natural fit for a "decide on data, but never miss the deadline check" loop.
- Closed-loop testing finds design faults that unit tests don't.

### What's next

- Run on a **Raspberry Pi 4/5** with the QNX Quick Start Target Image (`make ARCH=aarch64le`).
- Take a `tracelogger` kernel trace to explain the missed deadlines in the VM.
- Run a 10-minute soak.
- Connect the **CARLA** simulator. The adapter is written but has never been run.
- Fix black ice without wheel-slip data, which still fails today: active grip probing, or a slip estimate from wheel speeds.
- Add message authentication (HMAC).

### Build and run instructions

- **QNX version:** QNX SDP 8.0 / QNX 8.0.0.
- **Target:** QEMU x86_64 VM built with `mkqnximage --type=qemu` (2 vCPUs, 1 GB, KVM).
- **Toolchain:** `q++ -Vgcc_ntox86_64` (gcc 12.2.0) through `qnx/Makefile`.
- **Host:** Ubuntu 22.04 (WSL2 on Windows 11), Python 3.10.

```sh
source ~/qnx800/qnxsdp-env.sh
cd qnx && make                                   # build-x86_64/gripguard, build-x86_64/gg_tests
cd .. && bash scripts/qnx_eval.sh root@<vm-ip>   # copy to the VM, unit tests on QNX, all scenarios
bash scripts/qnx_demo.sh root@<vm-ip>            # short paced demo (the one in the video)
```

Full setup, from an empty Windows laptop to the QNX VM: `docs/qnx-qemu-wsl2.md`. To try it without QNX (PC build plus the simulator), see the README quick start.

**Safety note:** this is a hackathon prototype for simulation only. It is not a vehicle safety system and must never control a real vehicle.
