# Context for Claude: QNX GripGuard (version 2.2, 14 December 2026)

Paste this into a new Claude chat, together with:
- the project proposal;
- the SRS;
- `QNX_GripGuard_Master_Implementation_Prompt.txt`;
- the repository README.

Then ask your question.

## Who and what

- **Team:** a two-person team of third-year Computer Science students.
- **Competition:** the QNX Global Hackathon 2026 (Devpost), category Automotive & Mobility.
- **Deadline:** 15 December 2026, 2:00 pm Eastern, which is 16 December, 00:00 GMT+5.
- **Project:** QNX GripGuard, a runtime-assurance Guardian for automated driving. A grip-unaware planner proposes commands. Every 20 ms the Guardian:
  - estimates the grip it can rely on (an evidence ladder: prior, proven lower bound, slip ceiling);
  - checks combined braking and cornering against a friction circle A = 0.75 · μ_safe · g, and checks the curves ahead;
  - approves, constrains, rejects or commands a minimum-risk stop, always with a reason code.
- Simulation only. It is not a vehicle safety system.

## What exists and has been run

| Part | State |
|---|---|
| Guardian core (C++14, `qnx/src`) | 39 unit tests / 373 checks pass on the PC **and on QNX 8.0** |
| QNX runtime (`qnx/src/main_qnx.cpp`) | Built with QNX SDP 8.0 (`q++ -Vgcc_ntox86_64`, gcc 12.2.0) with no warnings. Runs on QNX 8.0.0 in a QEMU x86_64 VM (2 vCPUs, KVM) inside WSL2 Ubuntu 22.04 on a Windows laptop. Design: three `SCHED_FIFO` threads (safety 30, receive 25, logger 8); the safety thread does `MsgReceive` on a channel and is woken by a new-data pulse or a 20 ms `CLOCK_MONOTONIC` timer pulse; lock-free ring to the logger; optional `ThreadCtl` runmask; `--exit-after-idle` for evaluation runs. |
| Host runtime (`main_host.cpp`) | Same core on Windows/Linux, used for development and the PC results |
| Light simulator, planner, scenarios, evaluator (`host/`, Python) | 19 pytest cases pass. There are 7 scenarios (A dry, B wet, C ice, D black ice without warning, E emergency stop on ice, F wet S-curve, G 0.4 s telemetry dropout in real time) and 6 modes (none, fixed_dry, fixed_ice, gripguard, gripguard_nowheel, oracle). |
| QNX evaluation | `bash scripts/qnx_eval.sh root@<vm-ip>` does the whole run: it builds, copies to `/tmp/gg` on the VM, runs the unit tests there, then runs `run_all --ssh`. For each run, that starts `gripguard` on QNX over SSH and copies the decision log back. Output goes to `results_qnx/`. |
| Demo for the video | `bash scripts/qnx_demo.sh root@<vm-ip>`, a paced 75 s terminal demo, and `media/gripguard_demo.mp4` (2 min 11 s, 1080p, made by `host/evaluator/promo.py`: 3D views of the runs from `results_qnx/`, a timed recording of `qnx_demo.sh` on the QNX VM from `media/qnx_session/`, a results dashboard, original synthesized music) |
| CARLA adapter (`host/carla_adapter`) | Written, **never run** (needs a GPU with about 8 GB) |

## Results (identical with the Guardian on the PC and on QNX 8.0)

| Scenario | No guard | Fixed ice limit | GripGuard | GripGuard, no wheel data | Oracle |
|---|---|---|---|---|---|
| A. Dry, μ 0.9 | 25.2 s | 40.9 s | 25.6 s | 25.6 s | 25.4 s |
| B. Wet, μ 0.33 | lost control | 41.0 s | 28.7 s | 28.7 s | 29.2 s |
| C. Ice, μ 0.15 | lost control | 41.0 s | 36.2 s | 36.2 s | 41.0 s |
| D. Black ice, no warning | lost control | 42.3 s | 43.5 s | **lost control** | 40.6 s |
| E. Emergency stop on ice | lost control | stopped 23.2 s | stopped 20.3 s | stopped 20.3 s | stopped 23.2 s |
| F. Wet S-curve, μ 0.45 | 30.2 s | 50.9 s | 34.8 s | 34.8 s | 32.0 s |
| G. 0.4 s dropout | – | – | 25.6 s | – | – |

A fixed dry limit loses control in B, C, D and E.

Timing on QNX in the VM is indicative only (Windows → WSL2 → QEMU):
- **Real-time G, idle VM:** 0 missed deadlines; the timer stayed between 18.6 and 21.4 ms; decision time p99 ≤ 30 µs, maximum 160 µs.
- **With two priority-10 busy loops:** same outcome; p99 ≤ 70 µs; **6 missed deadlines** (timer up to 30.4 ms).
- **Lockstep runs:** occasional timer gaps of up to 100 ms.
- **When packets stop:** the timer pulse moves the Guardian to DEGRADED, then MINIMUM_RISK 20 ms later.

## Known limitations (do not overclaim)

- Black ice without wheel-slip data fails (D, no wheel data). CARLA gives no wheel slip.
- On a dry road the estimate stays at the 0.50 prior, so about a third of cycles trim acceleration (cost 0.4 s).
- The longitudinal slip check assumes flat ground.
- The wet and freezing priors can be above the true grip; η = 0.75 provides the margin.
- There is no message authentication: CRC-32 only, plus a peer IP allowlist.
- It has not run on hardware (Raspberry Pi 4/5 is next). There is no kernel trace yet and no 10-minute soak.

## Still to do for the submission

1. Push to a **public** GitHub repository. The MIT `LICENSE` is already in place and must show in About.
2. Upload `media/gripguard_demo.mp4` (finished, 2:11) to YouTube as **public**, with the GitHub link in the description.
3. Fill in the Devpost form from `docs/submission/Devpost_Description.md`, choose Automotive & Mobility, and submit.

Details are in `docs/submission-guide.md`, `docs/demo-video.md` and `docs/qnx-qemu-wsl2.md`.

## Rules for the assistant

- Report results only from actual runs, and say where each number comes from.
- Keep the "simulation only" and "VM timing is indicative" caveats.
- Verify every QNX API against the installed SDP 8.0 headers.
- Never suggest connecting this to a real vehicle.
