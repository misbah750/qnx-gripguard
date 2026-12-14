
# Software Requirements Specification (SRS)
## QNX GripGuard – Road Friction Estimation & Vehicle Stability Guardian

**Structure:** IEEE/ISO/IEC/IEEE 29148-inspired student SRS; not a compliance claim  
**Version:** 2.2 | **Date:** 14 December 2026 | **Status:** Proposed baseline; starter implementation built and run on QNX 8.0 (QEMU)  
**Target:** QNX SDP 8.0 + CARLA host simulation

## Document control

| Field | Value |
|---|---|
| Product | QNX GripGuard |
| Document | Software Requirements Specification |
| Version | 2.2 |
| Status | Proposed baseline; implementation verified on QNX 8.0.0 in QEMU |
| Target OS | QNX SDP 8.0 |
| Simulator | CARLA; exact build to be pinned |
| Physical hardware | Not required for MVP; verified target so far: QEMU x86_64 VM |
| Approval | Pending team review |

### Revision history

| Version | Date | Change |
|---|---|---|
| 1.0 | 13 Dec 2026 | Initial baseline |
| 2.0 | 14 Dec 2026 | Evidence-ladder estimator (GG-FR-043 to 046), look-ahead check (GG-FR-047), envelope clamp last (GG-FR-048), defined REJECT output and single longitudinal command (GG-FR-050, 051), grip-aware minimum-risk stop (GG-FR-052), actuation-consistency monitor (GG-FR-053), dual-trigger cycle and simulation-time freshness (GG-FR-041, 054), ground-truth field rejection (GG-FR-042), baseline comparison (GG-FR-056), QNX evidence and host-buildable core (GG-NFR-022 to 026), new tests GG-T-015 to 023 |
| 2.1 | 14 Dec 2026 | Changes found by closed-loop testing of the starter implementation: slip-episode rules and multiplicative ceiling relaxation (GG-FR-045), lag-aware shortfall and absolute yaw floor (GG-FR-045), FALLBACK and ORACLE evidence sources (GG-FR-046), look-ahead curve speed uses the saturated lateral share (GG-FR-047), measured lateral load and drive-traction share (GG-FR-057), bumpless start (GG-FR-058), preview horizon length, updated Appendix A values, known limitations (Section 11) |
| 2.2 | 14 Dec 2026 | Verified on QNX 8.0.0 in a QEMU x86_64 VM: QNX build (`q++`, gcc 12.2.0), on-target unit tests, closed loop over UDP with the runtime started over SSH (`--exit-after-idle`), real-time and CPU-load timing, timer-only transition to MINIMUM_RISK (GG-FR-054); host/guest network resolved (Section 12.1); VM timing caveat (Section 11) |

## 1. Introduction

### 1.1 Purpose

This SRS defines the functional, non-functional, interface, data, safety-state, and verification requirements for QNX GripGuard. It provides a shared, testable contract for developers implementing the QNX Guardian process, host simulator bridge, CARLA scenarios, and evaluation dashboard.

### 1.2 Scope

QNX GripGuard is a prototype runtime authorization service for an AI-driven vehicle simulation. Its core decision logic runs as a native C/C++ process on QNX SDP 8.0. It receives vehicle telemetry and a proposed driving command from a host-side bridge, estimates effective tire-road grip with a confidence value, checks combined longitudinal and lateral demand, and returns an authorized command.

The host bridge applies only the command returned by GripGuard to the CARLA vehicle. The project is simulation-only.

### 1.3 Intended audience

- QNX/C/C++ developer.
- CARLA/Python developer.
- Vehicle dynamics and controls contributor.
- Dashboard developer.
- Test engineer.
- Hackathon reviewer.

### 1.4 Document conventions

- `GG-FR-nnn`: Functional requirement.
- `GG-NFR-nnn`: Non-functional requirement.
- `GG-IF-nnn`: External interface requirement.
- `GG-DATA-nnn`: Data requirement.
- `GG-SAF-nnn`: Safety behaviour requirement.
- `GG-TEST-nnn`: Verification requirement.
- **Shall** indicates a mandatory requirement.
- **Should** indicates a recommended requirement.
- **May** indicates an optional feature.
- Numeric values marked initial/configurable are prototype defaults, not universal automotive limits.

### 1.5 Definitions and abbreviations

| Term | Definition |
|---|---|
| AI Planner | Host-side component that proposes vehicle controls |
| Guardian | QNX process that evaluates and authorizes commands |
| Grip estimate | Estimated effective tire-road grip parameter |
| μ̂_eff | Effective grip estimate calibrated for the selected simulation vehicle |
| μ_safe | Conservative grip bound used by the command governor |
| Ground truth | CARLA scenario's configured friction setting, used only by evaluator |
| Friction envelope | Simplified limit on combined longitudinal/lateral acceleration |
| Command governor | Deterministic logic that approves or constrains proposed controls |
| CARLA bridge | Host-side process connecting CARLA and QNX Guardian |
| QEMU | Virtual-machine emulator used as a QNX target |
| SI | International System of Units |
| Stale input | Input older than the configured maximum age |
| MRM | Minimum-risk maneuver / configured controlled-stop response |
| μ_prior | Grip assumed without evidence; context signals may only lower it |
| μ_proven | Grip the vehicle has already used without slip evidence (lower bound) |
| μ_ceiling | Grip at which slip was observed (upper bound) |
| Evidence source | Which term sets μ_safe: PRIOR, PROVEN or SLIP_LIMITED; FALLBACK when confidence is low; ORACLE in the evaluation-only oracle mode |
| Look-ahead horizon | Planner's intended path curvature at up to 16 points ahead |
| Lockstep mode | Configuration for simulators slower than real time; freshness judged mainly on simulation time |
| Actuation-consistency monitor | Check that the vehicle executes the steering Guardian authorized |
| Light simulator | Python vehicle simulator that speaks the same protocol as the CARLA bridge |

## 2. Overall description

### 2.1 Product perspective

GripGuard is a separate safety-oriented process in a host-simulator/QNX-target architecture.

```text
CARLA + AI Planner (host)
       |
       | telemetry + proposed command
       v
QNX 8.0 GripGuard
  - packet validation
  - grip estimation
  - confidence evaluation
  - friction envelope
  - command governor
  - state machine
       |
       | authorized command
       v
CARLA bridge applies approved control
       |
       v
Vehicle simulation + evaluator logs
```

The CARLA simulator and AI Planner are not part of the QNX executable. The QNX process performs the grip-related decision and command authorization.

### 2.2 Product functions

At a high level, the product shall:
1. Receive and validate vehicle telemetry and proposed controls.
2. Maintain a fresh, consistent input snapshot.
3. Estimate effective grip and confidence.
4. Compute requested lateral and longitudinal demand.
5. Evaluate combined demand against a conservative friction envelope.
6. Approve, constrain, reject, or replace a proposed command.
7. Detect stale, invalid, or missing inputs.
8. Execute a defined safety-state transition.
9. Return an authorized command and reason code.
10. Record diagnostic and performance metrics.

### 2.3 User classes

| User | Needs |
|---|---|
| Developer | Build, configure, run and debug Guardian |
| Scenario operator | Start CARLA scenarios and inject faults |
| Evaluator/judge | Understand decisions and observe evidence |
| Analyst | Export logs and compare scenario outcomes |

### 2.4 Operating environment

**QNX target**
- QNX SDP 8.0 virtual target.
- QEMU configuration supported by the selected host and target architecture.
- QNX network stack enabled.
- Native QNX C/C++ compiler and libraries.

**Host**
- Supported Linux or Windows x86-64 development machine.
- CARLA build compatible with host.
- Python bridge and planner.
- Optional React dashboard and analysis tools.
- Light simulator (Python) as an alternative to CARLA.

**Optional hardware target**
- Raspberry Pi 4/5 running the QNX 8.0 Quick Start Target Image, reachable from the host over Ethernet.

**Network**
- Isolated QEMU virtual network.
- UDP input and output datagrams for prototype.
- Configured host/guest IP addresses and ports.

### 2.5 Design and implementation constraints

1. The core Guardian decision logic shall execute on QNX 8.0.
2. The host shall not pre-compute the Guardian decision and merely forward it.
3. CARLA ground-truth friction shall not be sent as input to the Guardian estimator or command governor.
4. All Guardian calculations shall use SI units.
5. The safety cycle shall use bounded data structures and bounded computation.
6. Network reception and logging shall not block the safety-cycle thread.
7. The project shall not connect to a real vehicle or real actuator.
8. QNX API use shall be checked against installed SDP 8.0 headers and official documentation.
9. CARLA API capabilities shall be checked against the exact pinned build before the estimator is finalized.
10. Context signals shall only lower the grip prior; no input may enlarge the envelope beyond what evidence supports.
11. The envelope clamp shall be the final step of every decision.
12. QNX-specific code (channels, pulses, timers, thread control) shall be kept in separate source files from the portable decision core.

### 2.6 Assumptions and dependencies

- The team has access to QNX SDP 8.0 and a valid license/evaluation entitlement.
- A QNX 8.0 QEMU image can be generated for the selected host/target architecture.
- The host and QNX guest can communicate over an isolated virtual network.
- CARLA can run on the development host with sufficient graphics/compute resources.
- A vehicle model and test route can be configured.
- The selected CARLA build provides sufficient telemetry for the chosen estimator path.
- If detailed wheel-slip telemetry is unavailable, the estimator shall use a reduced-confidence dynamics-response mode.
- The evaluator can access scenario ground-truth friction separately from Guardian.
- CARLA needs a GPU with at least 6 GB of memory (8 GB recommended). Where a laptop cannot run it, the light simulator substitutes, with the same protocol and Guardian.

## 3. System architecture and component requirements

### 3.1 Host simulator adapter

The adapter shall:
- Read CARLA vehicle state.
- Read available wheel telemetry.
- Normalize coordinate frames and units.
- Obtain the AI Planner's proposed command.
- Create and transmit a versioned input packet.
- Receive the authorized output packet.
- Apply only the authorized output to CARLA.
- Log ground-truth friction separately for evaluation.
- Send the planner's look-ahead curvature horizon and any available context signals.
- Apply a bridge-local controlled stop if no Guardian output arrives within the bridge timeout.

The light simulator implements the same adapter interface, so the bridge, protocol and Guardian are identical for both simulators.

### 3.2 QNX Guardian process

The QNX process shall include:
- Network receive thread.
- Latest-valid snapshot store.
- Periodic safety-cycle thread.
- Input validator.
- Grip estimator.
- Friction-envelope evaluator.
- Command governor.
- Safety state machine.
- Output sender.
- Bounded asynchronous event logger.
- Look-ahead (preview) evaluator.
- Actuation-consistency monitor.
- Metrics (cycle time, jitter, deadline misses).

### 3.3 Dashboard/evaluator

The dashboard is optional for the core MVP. It may read exported CSV/JSON logs or receive host-side status events. It shall not be placed in the QNX safety-cycle path.

## 4. Functional requirements

### 4.1 Input reception and validation

**GG-FR-001 – Receive input datagrams**  
The QNX process shall receive input datagrams from the configured host bridge.

**GG-FR-002 – Validate protocol header**  
The receiver shall validate the magic value, protocol version, message type, declared payload length, and CRC before accepting a packet.

**GG-FR-003 – Validate sequence number**  
The receiver shall reject duplicate or older sequence numbers. It shall record sequence gaps as packet-loss evidence.

**GG-FR-004 – Validate timestamps**  
The receiver shall validate simulation and host timestamps against configured plausibility and freshness rules.

**GG-FR-005 – Validate numeric fields**  
The receiver shall reject non-finite values, out-of-range values, unsupported units, and invalid enum values.

**GG-FR-006 – Maintain latest valid snapshot**  
The receiver shall publish a consistent latest-valid snapshot to the safety-cycle thread without requiring that thread to perform socket I/O.

**GG-FR-007 – Track data freshness**  
The system shall calculate the age of the latest valid input and expose it in diagnostics.

**GG-FR-041 – Simulation-time freshness**
The system shall treat a gap in simulation time between consecutive valid packets larger than the configured threshold (initial 100 ms) as missing data (`STALE_TELEMETRY`). In `lockstep` mode the wall-clock stale threshold shall be configurable separately (initial 1000 ms), so a simulator running slower than real time does not cause false stale detection.

**GG-FR-042 – Reject ground-truth fields**
Unless Guardian was started in an explicit evaluation-oracle mode, it shall reject any input packet whose oracle-grip validity bit is set, with reason `GROUND_TRUTH_FIELD_REJECTED`. Evaluation-oracle mode shall be reported in every output and decision log.

### 4.2 Grip estimation

**GG-FR-008 – Estimate effective grip**  
The system shall calculate an effective grip estimate using only telemetry fields explicitly allowed by the configured estimator mode.

**GG-FR-009 – Provide confidence**  
The estimator shall output a confidence value in the range [0, 1].

**GG-FR-010 – Maintain conservative grip bound**  
The system shall derive a conservative grip bound from the estimate and its uncertainty, using configurable policy parameters.

**GG-FR-011 – Handle insufficient excitation**  
If observed vehicle dynamics do not provide sufficient information to identify grip, the estimator shall not invent a precise estimate: it shall keep the estimate at or below the prior and report the evidence source as PRIOR (GG-FR-043 to GG-FR-046). *(Changed in 2.0: v1 reduced confidence instead, which pushed ordinary driving into the fallback and constrained the dry baseline.)*

**GG-FR-012 – Handle missing wheel telemetry**  
If wheel-slip or wheel-angular-speed telemetry is unavailable, the system shall use the documented reduced-capability estimator mode or conservative fallback. It shall not fabricate wheel data.

**GG-FR-013 – Keep ground truth separate**  
The Guardian input protocol and estimator shall not contain the CARLA ground-truth friction setting. Ground truth shall be accessible only to the host evaluator/logging path.

**GG-FR-014 – Filter noisy observations**  
The estimator shall use a bounded filter/window and shall document its parameters and latency.

**GG-FR-043 – Grip prior and context signals**
The estimator shall start from a configured prior μ_prior. Context signals (rain-sensor level, outside temperature) shall only lower the prior, never raise it, and shall set reason `CONTEXT_PRIOR_LOWERED` when they do.

**GG-FR-044 – Proven lower bound**
When valid, fresh, consistent telemetry shows a combined acceleration a_tot with no slip evidence, the estimator shall raise μ_proven to at least a_tot/g. μ_proven shall decay toward μ_floor with distance travelled (configured half-distance).

**GG-FR-045 – Slip ceiling**
Slip evidence is any of the following:
- a yaw-rate residual against a lagged linear bicycle reference that exceeds both a relative threshold and an absolute floor;
- a wheel slip ratio or slip angle above threshold, used only when the validity bit is set;
- a longitudinal shortfall: the measured acceleration falls clearly short of the authorized acceleration after the latter is passed through a first-order actuator-lag model. Over-delivery shall not count.

Slip shall be declared only after evidence persists for a configured number of samples. A slip episode then proceeds as follows:
- **At the start of an episode,** the estimator shall take the peak utilization from within the persistence window only. It shall use unfiltered samples with single-sample spikes removed.
- **During the episode,** the peak shall only rise. The estimator shall set μ_ceiling = peak × (1 + margin), cut μ_proven to μ_ceiling and set reason `SLIP_EVIDENCE`. μ_ceiling shall not relax while the episode lasts.
- **After the evidence has cleared,** μ_ceiling shall relax toward μ_max multiplicatively with distance travelled: it shall at most double per configured distance.

**GG-FR-046 – Safe grip value and evidence source**
μ_safe shall equal min(μ_ceiling, max(μ_proven, μ_prior)), clamped to [μ_floor, μ_max], and shall be further limited to μ_fallback while confidence is below threshold. Every output shall report the evidence source: PRIOR, PROVEN or SLIP_LIMITED, or FALLBACK when the confidence limit applies, or ORACLE in the evaluation-only oracle mode. Confidence shall reflect signal validity, freshness and consistency (for example lateral acceleration versus speed × yaw rate).

### 4.3 Demand calculation and friction envelope

**GG-FR-015 – Calculate requested curvature**  
The system shall calculate path curvature from the configured vehicle model and requested road-wheel steering angle, or consume a validated curvature field if the planner protocol explicitly provides one.

**GG-FR-016 – Calculate lateral acceleration demand**  
The system shall calculate simplified lateral demand using vehicle speed and requested curvature.

**GG-FR-017 – Calculate longitudinal demand**  
The system shall use the proposed longitudinal acceleration/deceleration request and apply configured limits.

**GG-FR-018 – Calculate combined demand ratio**  
The system shall calculate normalized combined longitudinal/lateral demand using the configured friction-envelope model.

**GG-FR-019 – Apply uncertainty margin**  
The system shall use the conservative grip bound and configured utilization factor, not the raw point estimate alone, when authorizing a command.

**GG-FR-020 – Handle invalid calculations**  
The system shall detect divide-by-zero, negative square-root arguments, non-finite intermediate values, and out-of-range model parameters. Invalid calculations shall not result in command approval.

**GG-FR-047 – Look-ahead approach-speed check**
When the input contains a look-ahead horizon, the system shall compute for each point the grip-limited curve speed, using the same lateral share of the envelope as GG-FR-049, and the highest allowable approach speed for a planned deceleration a_plan (Appendix B). It shall command at least the deceleration needed to satisfy the most demanding point, limited by the remaining longitudinal capacity, and shall block positive acceleration when within the configured margin of the limit. Reason: `PREVIEW_SPEED_EXCEEDED`.

**GG-FR-048 – Envelope clamp last**
The final step before output shall clamp the authorized command to the envelope, so no output exceeds η·μ_safe·g (within numerical tolerance), regardless of rate limiting.

### 4.4 Command governor

**GG-FR-021 – Approve feasible command**  
The system shall approve a proposed command only when all input, freshness, confidence-policy, and friction-envelope checks pass.

**GG-FR-022 – Constrain infeasible command**  
When a command exceeds the envelope but a feasible constrained command can be computed, the system shall reduce the relevant speed, steering, or longitudinal demand according to the deterministic policy.

**GG-FR-023 – Enforce output bounds**  
All output controls shall be clamped to configured simulator limits.

**GG-FR-024 – Rate-limit changes**  
The system shall apply configurable rate limits to authorized steering and longitudinal-control changes to avoid abrupt command discontinuities.

**GG-FR-025 – Explain decision**  
Every non-APPROVE decision shall include one or more machine-readable reason codes.

**GG-FR-026 – Reference input sequence**  
Every output packet shall identify the input sequence number from which the decision was derived.

**GG-FR-049 – Priority when lateral demand alone exceeds the envelope**
The governor shall then reduce the authorized steering so that lateral demand equals a configured share of the envelope (initial 0.90) and use the remaining capacity for braking.

**GG-FR-050 – REJECT output**
A REJECT decision shall still produce an output: the previous authorized steering clamped to the envelope, and no positive longitudinal acceleration.

**GG-FR-051 – Single longitudinal command**
The output shall carry exactly one longitudinal command: the authorized acceleration in m/s². Any speed in the output is advisory and shall be labelled as such. The host shall convert acceleration to simulator throttle/brake with a documented, deterministic controller.

**GG-FR-057 – Measured lateral load and drive-traction share (version 2.1)**
The longitudinal capacity left after cornering shall be computed from the larger of the commanded and the measured lateral acceleration. When the vehicle is still turning after the steering has been reduced, for example at a curve exit, this prevents the governor from granting the full envelope to acceleration. Positive acceleration shall be limited to a configured share (initial 0.5) of that residual capacity, because drive torque acts through fewer wheels than braking. Braking may use the full residual.

**GG-FR-058 – Bumpless start (version 2.1)**
When no command has been authorized yet, rate limits shall start from the measured acceleration and steering, so the first authorized command is never a step change.

### 4.5 Safety states and fault handling

**GG-FR-027 – Implement state machine**  
The system shall implement INITIALIZING, NORMAL, LIMITED, DEGRADED, MINIMUM_RISK, RECOVERY, and FAULT_LATCHED states.

**GG-FR-028 – Detect stale telemetry**  
When latest valid telemetry exceeds the configured stale threshold, the system shall transition to DEGRADED or MINIMUM_RISK according to configured policy.

**GG-FR-029 – Handle low estimator confidence**  
When confidence falls below the configured threshold, the system shall use the conservative grip fallback and prevent aggressive command authorization.

**GG-FR-030 – Handle communication loss**  
If no valid input arrives within the configured timeout, the system shall send the configured safe output if communication remains possible and report that the input channel is stale. The host bridge shall also have its own timeout behaviour if Guardian output stops arriving.

**GG-FR-031 – Controlled recovery**  
The system shall require a configured number of consecutive valid input samples and safe conditions before transitioning from DEGRADED/MINIMUM_RISK to NORMAL.

**GG-FR-032 – Latch internal fatal errors**  
Unrecoverable configuration, protocol, or internal consistency errors shall transition to FAULT_LATCHED and prevent normal authorization until the defined reset/restart procedure.

**GG-FR-052 – Grip-aware minimum-risk deceleration**
The minimum-risk deceleration shall not exceed the longitudinal capacity left by the current lateral demand, computed with μ_safe or, when the estimate is not trusted, with μ_fallback.

**GG-FR-053 – Actuation-consistency monitor**
The system shall compare the measured road-wheel steering angle with a first-order-lag model of the steering it authorized (configured time constant). An error above the configured tolerance for the configured number of consecutive samples shall set `ACTUATION_MISMATCH` and transition to DEGRADED.

**GG-FR-054 – Dual-trigger safety cycle**
The safety-cycle thread shall decide immediately on a new-data pulse from the receive thread, and shall also run on a periodic timer pulse that checks freshness and deadlines when no new data has arrived.

### 4.6 Diagnostics and logging

**GG-FR-033 – Record decisions**  
The system shall record timestamp, input sequence, requested command, authorized command, grip estimate, confidence, demand ratio, state, and reason code.

**GG-FR-034 – Record performance**  
The system shall record safety-cycle execution duration, cycle interval, deadline misses, packet count, packet loss, and stale-input events.

**GG-FR-035 – Bounded logging**  
The safety-cycle thread shall not perform blocking file I/O. Logging shall use a bounded queue or preallocated ring buffer and a lower-priority logger thread.

**GG-FR-036 – Export experiment data**  
The host evaluator shall export scenario configuration and ground-truth friction separately from Guardian decision logs so comparisons can be made without contaminating estimator input.

**GG-FR-055 – g-g data**
Every decision record shall include the requested and authorized longitudinal and lateral accelerations and the envelope radius η·μ_safe·g, so a g-g diagram can be drawn.

**GG-FR-056 – Baseline comparison**
The host evaluator shall run each scenario with no guard, a fixed independent-limit guard, GripGuard, and GripGuard in evaluation-oracle mode, and shall report the same metrics for all four.

### 4.7 Configuration and lifecycle

**GG-FR-037 – Load configuration**  
The process shall load validated configuration values for loop period, timeouts, vehicle wheelbase, steering calibration, safety factor, grip fallback, estimator thresholds, and output limits.

**GG-FR-038 – Validate configuration**  
Invalid or contradictory configuration shall prevent transition to NORMAL.

**GG-FR-039 – Startup self-check**  
The process shall verify configuration, protocol setup, timer creation, network setup, and internal data structures before authorizing normal commands.

**GG-FR-040 – Graceful shutdown**  
On a controlled shutdown request, the process shall stop normal authorization, send the configured final simulator-safe output where possible, flush bounded logs, and release resources.

## 5. Non-functional requirements

### 5.1 Timing and performance

**GG-NFR-001 – Nominal cycle**  
The initial prototype shall target a 50 Hz safety cycle (20 ms period). The period shall be configurable.

**GG-NFR-002 – Execution-time target**  
On the documented reference QEMU/host configuration, the target is p99 safety-cycle execution time ≤ 5 ms. Actual results and test conditions shall be reported.

**GG-NFR-003 – Deadline monitoring**  
The system shall count and log missed 20 ms safety-cycle deadlines. The nominal 10-minute test target is zero missed cycles; stress-test results shall be reported even if the target is not met.

**GG-NFR-004 – Fault response timing**  
After the configured stale-input timeout is reached, the system shall transition on the next safety cycle and produce the configured minimum-risk output within one additional cycle, subject to the simulator transport path.

**GG-NFR-005 – Bounded work**  
The safety-cycle computation shall use bounded loops and bounded data structures. It shall not allocate unbounded memory or perform blocking network/file operations.

### 5.2 Resource use

**GG-NFR-006 – CPU measurement**  
The QNX process CPU utilization shall be measured over nominal and stress scenarios. The report shall identify VM vCPU count, host CPU, CARLA load, and sample interval.

**GG-NFR-007 – Memory measurement**  
The QNX process resident memory shall be measured and reported.

**GG-NFR-008 – Queue bounds**  
All internal queues and history buffers shall have fixed configured capacities and explicit overflow counters.

### 5.3 Reliability and data quality

**GG-NFR-009 – Fail conservatively**  
Missing, stale, corrupt, or contradictory data shall never cause the system to increase the allowed command envelope.

**GG-NFR-010 – Repeatability**  
The same recorded input sequence and configuration shall produce the same decision sequence within documented floating-point tolerance.

**GG-NFR-011 – Traceability**  
Each output shall be traceable to an input sequence, configuration version, and estimator mode.

### 5.4 Portability and maintainability

**GG-NFR-012 – QNX-native build**  
The Guardian executable shall compile using the QNX SDP 8.0 toolchain.

**GG-NFR-013 – Host/target separation**  
CARLA-specific code shall remain on the host. QNX Guardian shall not depend on CARLA Python libraries.

**GG-NFR-014 – Modular implementation**  
Protocol, estimator, envelope, command governor, state machine, and diagnostics shall be separate modules with unit-testable interfaces.

### 5.5 Security and integrity

**GG-NFR-015 – Peer allowlist**  
The prototype shall accept input only from the configured host peer.

**GG-NFR-016 – Packet integrity**  
The protocol shall include a checksum such as CRC32 to detect accidental packet corruption. CRC32 shall not be described as authentication.

**GG-NFR-017 – Isolated test network**  
The QEMU/host network shall be isolated from production networks where practical.

**GG-NFR-018 – No physical actuator connection**  
The MVP shall not expose an interface to a real vehicle or physical actuator.

### 5.6 Usability and observability

**GG-NFR-019 – Explainability**  
The dashboard/logs shall display why a command was approved, constrained, rejected, or replaced.

**GG-NFR-020 – Unit clarity**  
All displayed measurements shall include units.

**GG-NFR-021 – Ground-truth separation**  
Dashboard labels shall clearly distinguish estimated grip from simulator ground truth.

### 5.7 QNX evidence and portability (version 2.0)

**GG-NFR-022 – Scheduling configuration**
The safety-cycle thread's priority, scheduling policy and CPU runmask shall be configurable and shall be reported in each measurement record.

**GG-NFR-023 – Kernel trace evidence**
At least one nominal run should be recorded with the QNX kernel trace facility (`tracelogger`) and summarised in the test evidence.

**GG-NFR-024 – Host-buildable core**
The protocol, estimator, envelope, governor and state-machine modules shall compile with a host C++14 compiler without QNX headers, so unit tests and log replay run on the development host. Decisions from the host and QNX builds should match within floating-point tolerance on the same input log.

**GG-NFR-025 – Process isolation**
A stretch build may split the network gateway, Guardian and logger into separate QNX processes that communicate by message passing (proposal Section 10.6).

**GG-NFR-026 – Message authentication**
The protocol may append a truncated HMAC-SHA256 with a pre-shared key; failures use reason `AUTH_FAILED`.

## 6. External interface requirements

### 6.1 Host-to-QNX input interface

Transport: UDP datagram over the isolated QEMU network.

Logical message: `GG_INPUT_V1`.

Required header fields:
- Magic: `GGRD`.
- Protocol version.
- Message type.
- Sequence number.
- Simulation timestamp.
- Host monotonic timestamp.
- Payload length.
- CRC32.

Required telemetry payload:
- Vehicle speed (m/s).
- Longitudinal acceleration (m/s²).
- Lateral acceleration (m/s²).
- Yaw rate (rad/s).
- Road-wheel steering angle (rad) or explicitly normalized steering.
- Telemetry-validity bitmask.
- Optional wheel telemetry, each field guarded by a validity bit.

Required planner payload:
- Proposed target speed (m/s).
- Proposed longitudinal acceleration (m/s²).
- Proposed steering angle (rad).
- Optional proposed curvature (1/m), if its source and convention are documented.

Look-ahead payload (validity bit):
- Number of points (0–16), point spacing (m), path curvature at each point (1/m).

Context payload (validity bit per signal):
- Rain-sensor level (0–1), outside temperature (°C).

Evaluation-only payload:
- Oracle grip value. Accepted only in evaluation-oracle mode (GG-FR-042).

The wire format shall use explicit serialization and network byte order. Do not transmit a compiler-dependent C/C++ struct by copying its memory representation.

Reference layout (wire format version 1, big-endian, IEEE-754 float32): 32-byte header + 168-byte input payload + 4-byte CRC32 = 204 bytes. The output is a 32-byte header + 64-byte payload + CRC32 = 100 bytes. The field-by-field table is in `docs/protocol.md` of the repository and is checked by shared Python/C++ test vectors.

### 6.2 QNX-to-host output interface

Transport: UDP datagram.

Logical message: `GG_OUTPUT_V1`.

Fields:
- Protocol version and message type.
- Output sequence.
- Referenced input sequence.
- Decision enum.
- Safety state enum.
- Authorized longitudinal acceleration (m/s²), the single longitudinal command.
- Authorized road-wheel steering angle (rad).
- Advisory speed (m/s), display only.
- Estimated effective grip.
- Conservative grip bound.
- Confidence.
- Combined-demand ratio.
- Proven grip lower bound, evidence source and look-ahead speed limit.
- Input age, deadline-miss and rejected-packet counters.
- Reason bitmask.
- Guardian timestamp and cycle duration.
- CRC32.

### 6.3 CARLA bridge interface

The bridge shall:
- Obtain vehicle speed and acceleration from the selected CARLA API.
- Obtain yaw rate and steering state with documented unit conversion.
- Obtain wheel telemetry only if the pinned build supports it.
- Apply the Guardian-approved command through CARLA's vehicle-control API.
- Keep scenario ground truth in a separate evaluator data path.
- Convert CARLA conventions: left-handed frame (y right), angular velocity in deg/s, world-frame acceleration rotated into the vehicle frame, normalized steering mapped to road-wheel angle.

### 6.4 Dashboard interface

Optional MVP interface. It may consume host-side logs or a local host service. It shall display:
- Vehicle state.
- Planner request.
- Guardian output.
- Estimated grip and confidence.
- Combined-demand ratio.
- Safety state and reason codes.
- Timing metrics.
- Scenario identifier and ground-truth friction in an explicitly separate evaluation panel.
- g-g diagram with the envelope circle and the requested and authorized points.
- Evidence source and look-ahead speed limit.

## 7. Data requirements

### 7.1 Core data structures

**TelemetrySnapshot**
- sequence: unsigned integer
- simulation_time_ns: unsigned 64-bit integer
- receive_time_ns: unsigned 64-bit integer
- speed_mps: float
- accel_x_mps2: float
- accel_y_mps2: float
- yaw_rate_rps: float
- steering_angle_rad: float
- wheel_slip_ratio[4]: float, optional
- wheel_slip_angle_rad[4]: float, optional
- wheel_omega_rad_s[4]: float, optional
- validity_flags: bitmask
- context_rain_level: float in [0,1], optional
- context_outside_temp_c: float, optional

**PlannerCommand**
- sequence: unsigned integer
- target_speed_mps: float
- accel_request_mps2: float
- steering_angle_rad: float
- optional curvature_per_m: float
- command_timestamp_ns: unsigned 64-bit integer
- preview_count: integer 0–16
- preview_spacing_m: float
- preview_curvature_per_m[16]: float

**GripEstimate**
- mu_estimate: float
- mu_safe: float
- confidence: float in [0,1]
- estimator_mode: enum
- evidence_flags: bitmask
- mu_prior, mu_proven, mu_ceiling: float
- evidence_source: PRIOR / PROVEN / SLIP_LIMITED / FALLBACK / ORACLE
- estimate_timestamp_ns: unsigned 64-bit integer

**GuardianDecision**
- decision: APPROVE / CONSTRAIN / REJECT / MINIMUM_RISK
- state: safety-state enum
- advisory_speed_mps: float (display only)
- authorized_accel_mps2: float
- authorized_steering_rad: float
- demand_ratio: float
- reason_codes: bitmask
- source_input_sequence: unsigned integer
- preview_speed_limit_mps: float

### 7.2 Units and conventions

All internal calculations shall use:
- m/s for speed.
- m/s² for acceleration.
- radians for angles.
- rad/s for angular rates.
- seconds or nanoseconds for time, with explicit field names.
- dimensionless effective grip parameter calibrated to the selected simulation vehicle.

The host adapter is responsible for converting CARLA units into these conventions.

### 7.3 Reason codes

Minimum reason-code set:
- `OK_WITHIN_ENVELOPE`
- `GRIP_MARGIN_LOW`
- `COMBINED_DEMAND_EXCEEDED`
- `LOW_ESTIMATOR_CONFIDENCE`
- `STALE_TELEMETRY`
- `INVALID_TELEMETRY`
- `BAD_PACKET_CRC`
- `OUT_OF_ORDER_PACKET`
- `COMMAND_OUT_OF_RANGE`
- `MODEL_PARAMETER_INVALID`
- `NO_FEASIBLE_COMMAND`
- `RECOVERY_IN_PROGRESS`
- `INTERNAL_FAULT`

Added in version 2.0:
- `PREVIEW_SPEED_EXCEEDED`
- `ACTUATION_MISMATCH`
- `GROUND_TRUTH_FIELD_REJECTED`
- `CONTEXT_PRIOR_LOWERED`
- `SLIP_EVIDENCE`
- `RATE_LIMITED`
- `PEER_PROCESS_LOST` (multi-process stretch build)
- `AUTH_FAILED` (HMAC stretch)

## 8. Safety state machine

| State | Entry condition | Permitted behaviour | Exit condition |
|---|---|---|---|
| INITIALIZING | Process start | No normal command approval | Self-check passed and valid input received |
| NORMAL | Valid inputs, confidence acceptable, envelope feasible | Approve or constrain small deviations | Demand margin low or input quality degrades |
| LIMITED | Request approaches/exceeds envelope but can be constrained | Constrained commands only | Stable feasible requests for configured samples |
| DEGRADED | Stale/invalid/low-confidence input | Conservative policy; no aggressive command | Valid stable inputs for recovery count |
| MINIMUM_RISK | No normal command can be justified | Configured controlled deceleration/stop output | Recovery procedure and stable inputs |
| RECOVERY | Re-entry checks underway | Gradual re-entry; bounded command | Recovery checks pass or fault recurs |
| FAULT_LATCHED | Fatal internal/configuration/protocol fault | No normal authorization | Explicit reset/restart policy |

The exact transition table and priority of simultaneous faults shall be implemented and unit-tested.

When several conditions hold at once, the highest-priority state wins: FAULT_LATCHED > MINIMUM_RISK > DEGRADED > RECOVERY > LIMITED > NORMAL. A REJECT decision is not a state: it can occur in any non-latched state and always produces the output defined in GG-FR-050.

## 9. Use cases

### UC-01: Approve a feasible high-grip manoeuvre
**Actor:** Host bridge / AI Planner  
**Precondition:** Guardian is NORMAL; input packet is valid and fresh; confidence is acceptable.  
**Main flow:** Bridge sends telemetry and proposed command; Guardian estimates grip; calculates combined demand; demand is within envelope; Guardian returns APPROVE.  
**Postcondition:** Bridge applies authorized command to CARLA.  
**Acceptance:** Output references the correct input sequence and reason is `OK_WITHIN_ENVELOPE`.

### UC-02: Constrain a manoeuvre on reduced grip
**Precondition:** Valid input; grip estimate is lower; proposed combined demand exceeds envelope.  
**Main flow:** Guardian calculates feasible longitudinal/lateral limits; reduces target speed or acceleration; returns CONSTRAIN.  
**Postcondition:** Bridge applies constrained command.  
**Acceptance:** Output demand is within configured envelope tolerance.

### UC-03: Enter minimum-risk response on low confidence
**Precondition:** Grip estimator confidence falls below threshold.  
**Main flow:** Guardian selects conservative grip fallback; if no safe command can be justified, transitions to MINIMUM_RISK and returns reason code.  
**Acceptance:** No command is approved using an invalid or overconfident estimate.

### UC-04: Handle stale telemetry
**Precondition:** No fresh valid input arrives before timeout.  
**Main flow:** Guardian detects stale input; transitions to DEGRADED/MINIMUM_RISK; emits configured output and event.  
**Acceptance:** State transition and response time are logged.

### UC-05: Reject corrupt or out-of-order packet
**Precondition:** Packet has invalid CRC or sequence.  
**Main flow:** Receiver rejects packet and increments diagnostic counter.  
**Acceptance:** Corrupt/old packet does not replace latest valid snapshot.

### UC-06: Recover after temporary data loss
**Precondition:** Guardian is DEGRADED or MINIMUM_RISK.  
**Main flow:** Fresh valid packets resume; configured consecutive-sample and stability checks pass; Guardian enters RECOVERY and then NORMAL.  
**Acceptance:** No immediate unsafe jump to NORMAL after one packet.

### UC-07: Brake before a curve on a wet road
**Precondition:** Rain sensor active; μ_prior lowered; planner approaches a curve at a speed chosen for a dry road.
**Main flow:** Guardian evaluates the look-ahead horizon, finds the approach speed above v_allow and commands deceleration before the curve.
**Acceptance:** Braking starts before the curve; reason `PREVIEW_SPEED_EXCEEDED`; curve entry speed is reported.

### UC-08: Detect a bridge that bypasses Guardian
**Precondition:** Fault injection makes the bridge apply the planner's steering.
**Main flow:** Measured steering diverges from the lag model of authorized steering for the configured number of samples.
**Acceptance:** `ACTUATION_MISMATCH` and transition to DEGRADED.

## 10. Verification and validation plan

### 10.1 Unit tests

- Packet encode/decode.
- CRC validation.
- Sequence comparison and wrap handling.
- Timestamp age calculation.
- Range and finite-number validation.
- Grip estimator filtering.
- Confidence calculation.
- Friction-envelope math.
- Near-zero curvature handling.
- Negative square-root guard.
- Command clamping and rate limiting.
- State transitions and simultaneous faults.
- Reason-code generation.
- Evidence ladder: proven bound, decay, slip ceiling, context lowering only.
- Look-ahead approach-speed check.
- Grip-aware minimum-risk deceleration.
- Envelope clamp after rate limiting.
- Cross-language protocol test vectors (Python and C++).

### 10.2 Integration tests

- Host bridge to QNX UDP receive.
- QNX output to host bridge.
- Correct sequence correlation.
- QNX process restart.
- CARLA command application.
- Dashboard/log ingestion.
- QEMU network loss and recovery.
- Light-simulator closed loop (same protocol as CARLA).
- Guardian process kill and restart (bridge timeout, RECOVERY).

### 10.3 Scenario tests

| Test ID | Scenario | Expected result |
|---|---|---|
| GG-T-001 | Dry/high grip, feasible turn | APPROVE |
| GG-T-002 | Wet/medium grip, same aggressive turn | CONSTRAIN |
| GG-T-003 | Low grip, excessive combined demand | CONSTRAIN or MINIMUM_RISK |
| GG-T-004 | High braking plus high cornering | Combined demand detected |
| GG-T-005 | Wheel telemetry absent | Reduced-confidence estimator mode |
| GG-T-006 | Contradictory dynamics signals | Confidence decreases; conservative policy |
| GG-T-007 | Stale telemetry | DEGRADED/MINIMUM_RISK |
| GG-T-008 | Corrupt CRC | Packet rejected |
| GG-T-009 | Old sequence | Packet rejected |
| GG-T-010 | Sudden friction-zone transition | Estimate adapts or fallback activates within configured window |
| GG-T-011 | Invalid steering/acceleration value | Command rejected |
| GG-T-012 | Safety-cycle overload | Missed cycle counted and reported |
| GG-T-013 | Recovery after fault | Stable recovery sequence required |
| GG-T-014 | Replay same input log | Same decisions within numerical tolerance |
| GG-T-015 | Wet road before a curve, rain sensor on | Braking starts before the curve; `PREVIEW_SPEED_EXCEEDED` |
| GG-T-016 | Ice patch with no context signal | `SLIP_EVIDENCE`; ceiling drops; cycles to detection reported |
| GG-T-017 | Minimum-risk stop on ice | Deceleration within envelope; no wheel lock |
| GG-T-018 | Bridge applies the planner's command (bypass) | `ACTUATION_MISMATCH`; DEGRADED |
| GG-T-019 | Packet carries the oracle field in normal mode | Packet rejected; `GROUND_TRUTH_FIELD_REJECTED` |
| GG-T-020 | Guardian process killed and restarted | Bridge-local stop; INITIALIZING, RECOVERY, then NORMAL |
| GG-T-021 | Simulator slower than real time (lockstep) | No false stale detection; real data gaps still detected |
| GG-T-022 | Dry baseline | Mostly APPROVE; false-intervention share reported |
| GG-T-023 | Four-way comparison | Metrics for no guard, fixed limits, GripGuard and oracle |

### 10.4 Performance tests

Measure:
- Safety-cycle interval.
- Execution-time distribution (mean, p95, p99, maximum).
- Jitter.
- Missed cycles.
- Packet loss and packet age.
- Guardian process CPU consumption.
- Resident memory.
- Decision-to-host-application latency.
- The same measurements with a lower-priority CPU hog running on the QNX target.
- A kernel trace (`tracelogger`) of at least one nominal run.

Each result shall include host CPU, QEMU vCPU count, QNX image, CARLA version, simulation step, scenario, and measurement duration.

### 10.5 Acceptance criteria

The MVP is accepted when:
1. The Guardian process builds and runs on QNX SDP 8.0.
2. The QNX process performs the grip-envelope calculation itself.
3. CARLA receives only Guardian-authorized commands.
4. High-grip, medium-grip, and low-grip scenarios produce distinguishable, explainable decisions.
5. Ground-truth friction is not present in Guardian input.
6. Stale, corrupt, and out-of-order packets are handled safely.
7. Low estimator confidence triggers conservative behaviour.
8. All non-APPROVE decisions include a reason code.
9. Timing and resource metrics are exported.
10. A reproducible demo and setup guide are delivered.
11. The dry-road baseline is mostly approved, and the share of constrained cycles is reported.
12. The look-ahead check starts braking before the curve on the wet road.
13. Minimum-risk deceleration stays inside the envelope on ice.
14. The four-way comparison is produced from actual runs, with test conditions stated.

## 11. Prototype safety limitations

GripGuard is a student simulation prototype. It is not a safety-certified automotive controller and shall not be connected to a real vehicle.

The simplified friction-circle model does not represent all vehicle dynamics. A real vehicle safety function would require vehicle-specific modelling, validated sensors, hazard analysis, independent safety mechanisms, robust fault containment, hardware testing, and applicable functional-safety processes.

The minimum-risk behaviour must be chosen for the simulation and must not be generalized to all real-world driving situations.

Known limitations found by testing the starter implementation in the light simulator (version 2.1; details in the repository's `docs/limitations.md`):
- **Black ice without wheel data.** With no context warning and no wheel-slip data, a single early slip episode was not enough evidence: the ceiling relaxed before the curve and control was lost. With wheel data the same scenario completed. CARLA's Python API does not provide wheel slip, so CARLA runs have this limitation.
- **Dry road.** The estimator stays at the prior (0.50) because the planner never uses more grip, so about a third of dry-road cycles trim acceleration (steering is not changed).
- **Grade.** The longitudinal-shortfall check assumes flat ground.
- **Priors.** The context priors (wet 0.35, freezing 0.20) can sit above the true grip; the utilization factor η provides the remaining margin.
- **Timing evidence (version 2.2).** QNX timing so far comes from a QEMU VM nested in WSL2 on a laptop.
  - With an idle VM: 0 missed deadlines at 50 Hz.
  - With two priority-10 busy loops: 6 missed deadlines (timer up to 30.4 ms), with an unchanged outcome.

  This does not demonstrate GG-NFR timing on hardware. A kernel trace and a Raspberry Pi run are required.

## 12. Open decisions to resolve before implementation

1. Which CARLA build will be pinned?
2. Does that build expose wheel slip ratio and wheel angular velocity telemetry?
3. Which vehicle model and wheelbase will be used?
4. What is the fixed simulation step?
5. Which effective-grip calibration procedure will be used?
6. What is the conservative fallback grip value?
7. What utilization factor will be used for the MVP?
8. Which host/guest network configuration will be used?
9. What output control convention will be used: target speed + steering, or throttle/brake + steering?
10. What exact minimum-risk response is appropriate for the chosen simulator scenario?

These decisions shall be recorded in the configuration and README before final benchmarking.

### 12.1 Version 2.0 recommendations (team to confirm)

- **Q1–Q2 CARLA build and wheel telemetry:** pin after the Phase 0 spike; develop against the light simulator until then.
- **Q4 simulation step:** 20 ms fixed step, so one simulator step equals one safety cycle.
- **Q6 fallback grip:** keep 0.25, but use it only when confidence is low; normal operation starts from μ_prior = 0.50 (GG-FR-043 to GG-FR-046).
- **Q8 host/guest network (resolved in 2.2):** a QEMU bridge (`virbr0`, 192.168.122.0/24) inside WSL2. The Guardian's peer allowlist is set to the host's bridge address.
- **Q7 utilization factor:** keep η = 0.75 for the MVP and report sensitivity in the parameter sweep.
- **Q8 network:** bridged/TAP networking for QEMU rather than user-mode NAT, which adds delay and jitter; wired Ethernet for a Raspberry Pi target.
- **Q9 output convention:** authorized acceleration plus road-wheel steering; speed is advisory only (GG-FR-051).
- **Q10 minimum-risk response:** grip-aware controlled deceleration in lane, steering held inside the envelope (GG-FR-052).

## Appendix A – Proposed initial configuration

The following are starting values for experimentation, not validated safety thresholds:

| Parameter | Initial value | Notes |
|---|---:|---|
| Safety loop | 50 Hz | 20 ms period |
| Stale telemetry timeout | 100 ms | Configurable |
| Recovery valid samples | 20 | At 50 Hz, nominally 0.4 s |
| Utilization factor η | 0.75 | Tune and document |
| Low-confidence threshold | 0.60 | Tune on held-out scenarios |
| Conservative fallback grip | 0.25 effective model value | Simulator-calibrated; not a real-world μ claim |
| QNX p99 cycle execution target | 5 ms | Reference QEMU setup only |
| Nominal test duration | 10 minutes | Record missed cycles |
| No-evidence grip prior μ_prior | 0.50 | Context may only lower it |
| Wet prior (rain sensor ≥ 0.3) | 0.35 | |
| Near-freezing prior (below 3 °C) | 0.20 | |
| Grip floor / maximum | 0.05 / 1.20 | Clamp for μ_safe |
| Proven-bound half-distance | 50 m | Decay with distance travelled |
| Ceiling relaxation | Doubles at most every 250 m | Multiplicative; held during a slip episode (version 2.1) |
| Yaw-residual slip threshold | 0.35 relative and 0.04 rad/s absolute | Evaluated above 4 m/s; reference lag 0.12 s |
| Wheel slip-ratio / slip-angle threshold | 0.10 / 0.07 rad | Only when wheel telemetry is valid |
| Longitudinal-shortfall threshold | max(0.7 m/s², 40 %) | Against the authorized acceleration lagged by τ = 0.25 s |
| Slip persistence | 4 samples | Episode peak taken from these samples only |
| Drive-traction share | 0.5 of residual capacity | Positive acceleration only (GG-FR-057) |
| Look-ahead points | Up to 16 | Spacing chosen by the planner; the horizon should cover the low-grip stopping distance (reference planner: H = clamp(v²/(2 × 0.8 m/s²), 40 m, 400 m), spacing H/16) |
| Planned approach deceleration a_plan | 0.6 × η·μ_safe·g | |
| Lateral share when saturated | 0.90 | |
| Minimum-risk deceleration maximum | 4.0 m/s² | Also grip-limited |
| Lockstep wall-clock stale timeout | 1000 ms | Simulation-time gap threshold stays 100 ms |
| Actuation monitor | 0.05 rad for 10 samples, lag τ = 0.10 s | |
| Steering rate limit | 0.6 rad/s road-wheel | |
| Jerk limit (increasing acceleration) | 10 m/s³ | Reductions are not delayed |

## Appendix B – Formula reference

Effective grip envelope:

\[
\sqrt{a_x^2+a_y^2} \leq \eta \mu_{safe} g
\]

Curvature approximation:

\[
\kappa=\frac{\tan(\delta)}{L}
\]

Lateral acceleration demand:

\[
a_y=v^2|\kappa|
\]

Combined demand ratio:

\[
\rho=
\sqrt{
\left(\frac{a_x}{\eta\mu_{safe}g}\right)^2+
\left(\frac{a_y}{\eta\mu_{safe}g}\right)^2
}
\]

Residual lateral capacity after longitudinal demand:

\[
a_{y,max}=\sqrt{(\eta\mu_{safe}g)^2-a_x^2}
\]

Approximate curve speed bound:

\[
v_{safe}=\sqrt{\frac{a_{y,max}}{|\kappa|}}
\]

Evidence ladder (version 2.0), with a_tot the measured combined acceleration and Δs the distance travelled:

\[
\mu^{decayed}=\mu_{floor}+(\mu-\mu_{floor})\,2^{-\Delta s/s_{1/2}}
\qquad
\mu_{proven}\leftarrow\max\left(\mu_{proven}^{decayed},\ \frac{a_{tot}}{g}\right)
\]

\[
\mu_{safe}=\mathrm{clamp}\left(\min\left(\mu_{ceiling},\ \max(\mu_{proven},\ \mu_{prior})\right),\ \mu_{floor},\ \mu_{max}\right)
\]

Look-ahead check for point i at distance d_i with curvature κ_i:

\[
v_{curve,i}=\sqrt{\frac{s_{lat}\,\eta\,\mu_{safe}\,g}{|\kappa_i|}}
\qquad
v_{allow,i}=\sqrt{v_{curve,i}^{2}+2\,a_{plan}\,d_i}
\qquad
a_{need}=\max_i\frac{v^{2}-v_{curve,i}^{2}}{2\,d_i}
\]

where s_lat is the lateral share used when saturated (0.90).

Lateral load and longitudinal limits (version 2.1), with A = η·μ_safe·g:

\[
a_{y,load}=\min\left(\max(|a_{y,cmd}|,\ |a_{y,meas}|),\ A\right)
\qquad
a_{x,brake}\leq\sqrt{A^{2}-a_{y,load}^{2}}
\qquad
a_{x,drive}\leq f_{drive}\sqrt{A^{2}-a_{y,load}^{2}}
\]

Grip-aware minimum-risk deceleration:

\[
a_{mrm}=\min\left(a_{mrm,max},\ \sqrt{(\eta\,\mu_{safe}\,g)^{2}-a_{y,load}^{2}}\right)
\]

Ceiling relaxation after an episode, over distance Δs with doubling distance s₂:

\[
\mu_{ceiling}\leftarrow\min\left(\mu_{max},\ \mu_{ceiling}\cdot 2^{\Delta s/s_{2}}\right)
\]

All formulas are simplified prototype models and must be protected against invalid inputs and numerical edge cases.

## Appendix C – Reference documentation

- QNX SDP 8.0 installation and target systems: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.qnxsdp.quickstart/topic/install_host.html
- QNX SDP 8.0 message-passing API: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.sys_arch/topic/ipc_Message_API.html
- QNX SDP 8.0 `MsgReceive()`: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/m/msgreceive.html
- CARLA vehicle physics: https://carla.readthedocs.io/en/latest/tuto_G_control_vehicle_physics/
- CARLA friction triggers: https://carla.readthedocs.io/en/0.9.9/tuto_G_add_friction_triggers/
- CARLA 0.9.16 Python API: https://carla.readthedocs.io/en/0.9.16/python_api/
- CARLA UE5 Python API (check selected build compatibility): https://carla-ue5.readthedocs.io/en/latest/python_api/
- CARLA RSS sensor (Linux builds only): https://carla.readthedocs.io/en/0.9.16/adv_rss/
- QNX Quick Start Target Image for Raspberry Pi: https://www.qnx.com/developers/docs/qnxeverywhere/com.qnx.doc.target_images/topic/qsti/intro.html
- Free QNX SDP 8.0 licence for non-commercial use: https://qnx.com/getqnx
- FHWA Road Weather Management Program: https://ops.fhwa.dot.gov/weather/roadimpact.htm
- L. Sha, "Using Simplicity to Control Complexity," IEEE Software 18(4), 2001.
- S. Shalev-Shwartz, S. Shammah, A. Shashua, "On a Formal Model of Safe and Scalable Self-driving Cars," arXiv:1708.06374, 2017.
