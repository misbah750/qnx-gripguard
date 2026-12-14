# Architecture

GripGuard is a runtime-assurance layer (the Simplex pattern): an untrusted, grip-unaware
planner proposes a command; a small, deterministic Guardian on QNX checks it against how
much grip the road is believed to have, and approves, constrains, rejects it, or takes over
with a minimum-risk stop. The planner never talks to the vehicle directly.

```
 simulator (light sim or CARLA)                       Guardian (C++)
 ┌────────────────────────────┐   GG_INPUT_V1 (UDP)    ┌──────────────────────────────────┐
 │ vehicle + sensors          │ ─────────────────────▶ │ validator ─▶ estimator ─▶ governor│
 │ planner stub (no grip      │                        │      │             │          │   │
 │ knowledge)                 │ ◀───────────────────── │      └─▶ state machine ◀──────┘   │
 │ throttle/brake controller  │   GG_OUTPUT_V1 (UDP)   │ actuation monitor, metrics, log  │
 └────────────────────────────┘                        └──────────────────────────────────┘
```

## Source layout

| Path | What it is |
|---|---|
| `qnx/include/gg`, `qnx/src` | The Guardian. Portable C++14 core with no OS calls (`types`, `config`, `protocol`, `validator`, `envelope`, `estimator`, `governor`, `state_machine`, `monitor`, `guardian`), a thin platform layer (`platform`, `ring`, `runtime_common`) and two runtimes. |
| `qnx/src/main_host.cpp` | Host runtime for Windows/Linux: single-threaded `select()` loop, UDP, CSV log. Used for all results in this repository. |
| `qnx/src/main_qnx.cpp` | QNX runtime: RX thread, safety thread, logger thread (see below). **Not yet compiled or run on a QNX target.** |
| `qnx/tests/test_main.cpp` | Unit, property and determinism tests for the core (39 tests, 373 checks). |
| `qnx/config/gripguard.conf` | Every parameter, with its unit and allowed range. Unknown keys and out-of-range values stop startup. |
| `host/gripguard_bridge` | Python codec for the protocol and a UDP client (lockstep `exchange`). |
| `host/sim` | Light simulator: track geometry with friction zones, dynamic bicycle model with a Magic-Formula tire, noisy sensors. |
| `host/planner` | Planner stub: pure pursuit plus a dry-road speed profile. It knows nothing about grip. |
| `host/scenarios`, `host/evaluator` | Scenario library, closed-loop runner, metrics, plots and the run-all matrix. |
| `host/carla_adapter` | CARLA bridge. **Written against the CARLA 0.9.x API but never run.** |

## The safety cycle

Each cycle the Guardian takes the newest valid input and runs these steps in a fixed order.

1. **Validate.** Check the packet: magic, version, type, length, CRC, sequence (newer than the last), freshness, finite values and range checks. A ground-truth grip field is rejected unless the Guardian was started with `--oracle`.
2. **Estimate grip.** The evidence ladder gives μ_safe and its source: PRIOR, PROVEN, SLIP_LIMITED, FALLBACK or ORACLE (see `estimator.md`).
3. **Envelope.** A = η·μ_safe·g, with η = 0.75.
4. **Governor.** Each step works on the command left by the previous one.
   1. **Lateral first.** If the lateral demand v²·tan δ/L alone exceeds A, cut the steering to 90 % of A.
   2. **Longitudinal residual.** The residual is √(A² − load²), where load is the larger of the commanded and the measured lateral acceleration. Braking may use the whole residual; driving may use only 50 % of it, because drive torque goes through fewer wheels.
   3. **Look-ahead.** For each of the up-to-16 preview points, compute v_curve = √(0.9·A/|κ|). If the car cannot slow to that speed in time, add braking.
   4. **State caps.** DEGRADED and RECOVERY tighten the limits.
   5. **Rate limits.** Steering rate is limited, and so is jerk when acceleration increases. Reductions are never delayed.
   6. **Envelope clamp.** This runs last, so no output leaves the envelope.
5. **State machine.** The states are INITIALIZING, NORMAL, LIMITED, DEGRADED, MINIMUM_RISK, RECOVERY and FAULT_LATCHED. Stale data, invalid data and actuation mismatch drive the transitions.
6. **Output.** The packet carries the decision (APPROVE / CONSTRAIN / REJECT / MINIMUM_RISK), one acceleration command plus steering, μ_safe, the evidence source, reason bits and timing.

**Bumpless start.** The first authorized command is rate-limited from the *measured* state, so the Guardian never starts by demanding a step change.

## Dual trigger

The safety cycle runs on two triggers:
- a **new-data** event, when a valid packet arrives;
- a **periodic timer** (20 ms).

The timer is what detects silence. If no fresh input has arrived for 100 ms, the first timer tick moves to DEGRADED and the next moves to MINIMUM_RISK. Those outputs are sent without any input, which is why they appear in the logs with `trigger=1`. In lockstep with a slower-than-real-time simulator, the wall-clock stale limit is 1000 ms, while the simulation-time gap limit stays 100 ms.

## QNX runtime (`main_qnx.cpp`)

| Thread | Policy | Job |
|---|---|---|
| RX | SCHED_FIFO, below safety | `recvfrom` → decode → hands the newest packet to the safety thread → `MsgSendPulse(NEW_DATA)` |
| safety (main) | SCHED_FIFO, highest; optional CPU pin with `ThreadCtl(_NTO_TCTL_RUNMASK)` | `MsgReceive` on a private channel; handles NEW_DATA pulses and timer pulses (`timer_create(CLOCK_MONOTONIC)` + `SIGEV_PULSE_INIT`) |
| logger | SCHED_FIFO, lowest | drains a lock-free single-producer/single-consumer ring of decision records to CSV. When the ring is full, records are dropped and counted; the safety thread never blocks on I/O. |

The core is the same object code in both runtimes, so the host results test the same decision logic that would run on QNX. They do **not** test QNX timing. The timing evidence planned for QNX (kernel traces, p99 cycle time, a process-kill demo) is listed in the proposal, Section 10, and in `limitations.md`.
