
# QNX GripGuard
## Road Friction Estimation & Real-Time Vehicle Stability Guardian
**Detailed Project Proposal | QNX Global Hackathon 2026**

**Project type:** QNX-native runtime assurance / automotive mobility prototype  
**Target OS:** QNX SDP 8.0  
**Primary demonstration:** CARLA autonomous-vehicle simulation  
**Physical hardware:** Not required for the MVP; a Raspberry Pi 4/5 running QNX 8.0 is the recommended optional target  
**Version:** 2.2 | **Date:** 14 December 2026  
**Status:** Starter implementation built and run on QNX 8.0 (QEMU x86_64 virtual machine); hardware and CARLA runs pending  
**Hackathon category:** Automotive & Mobility

## Document purpose

This proposal defines the problem, product concept, technical approach, implementation plan, demonstration, and evaluation strategy for QNX GripGuard. It is intended for team alignment and implementation handoff. It is not a production vehicle safety design, certification argument, or claim of functional-safety compliance.

### What changed in version 2.2

The Guardian now runs on QNX 8.0:
- **Build.** `main_qnx.cpp` and the core build with the QNX SDP 8.0 toolchain (`q++ -Vgcc_ntox86_64`, gcc 12.2.0) with no warnings.
- **Target.** QNX 8.0.0 in a QEMU x86_64 virtual machine (2 vCPUs, KVM), built with `mkqnximage` inside WSL2 Ubuntu 22.04 on a Windows laptop. The VM uses a `virbr0` bridge network.
- **On-target tests.** The 39 unit tests (373 checks) pass on QNX.
- **Closed loop on QNX.** `scripts/qnx_eval.sh` starts the QNX runtime over SSH for every run, using a new `--exit-after-idle` option. It drives every scenario and mode from the light simulator over UDP. All 31 Guardian runs give the same outcomes, distances and times as the PC build (Section 14.1).
- **Real time on QNX.** At 50 Hz with an idle VM there were 0 missed deadlines. With two priority-10 busy loops on both vCPUs, the outcome was the same, but 6 deadlines were missed. Timing inside a VM is indicative only (Section 14.1).
- **Timer-only fail-safe.** When the simulator stops sending, the Guardian's own timer pulse moves it to DEGRADED and then MINIMUM_RISK (GG-FR-054), with and without CPU load.

### What changed in version 2.1

A starter implementation now exists:
- the Guardian core in C++14, with 39 unit tests;
- a host runtime;
- a light simulator and an evaluation matrix;
- a QNX runtime and a CARLA adapter, which have not yet been built or run.

Closed-loop testing found faults in the version 2.0 design. Each was fixed, and the fixes are now part of the design:

- **Slip episodes.** The ceiling is set from the peak utilization within the persistence window, held for the whole episode, and afterwards relaxes multiplicatively: it at most doubles per 250 m. Earlier rules either collapsed the ceiling during transients or relaxed it while the car was still sliding (Section 8.5).
- **Slip evidence.** The longitudinal-shortfall check now allows for actuator lag; without this it treated normal lag as slip and triggered a braking loop. The yaw-residual check also has an absolute floor.
- **Governor.**
  - The look-ahead curve speed uses the same 90 % lateral share as in-curve steering.
  - Longitudinal capacity is computed from the *measured* lateral load, which prevents spins at curve exits.
  - Positive acceleration is limited to half of the residual capacity.
  - The first command starts from the measured state (bumpless start; Sections 9.4 and 9.5).
- **Look-ahead horizon.** It must cover the low-grip stopping distance. A 2–3 s horizon is too short on ice.
- **First results and known limits.** See Section 14.1. Black ice without wheel data still fails, and the reason is documented.

### What changed in version 2.0

- **Evidence-based grip estimate.** The single fallback value is replaced by an evidence ladder: a configured prior that context signals can only lower, a *proven* lower bound from grip the vehicle has already used without slipping, and a *slip ceiling* from detected sliding (Section 8.5). With the v1 defaults the dry-road baseline would have been constrained.
- **Look-ahead check.** The planner sends the path curvature for the next 2–3 s, and Guardian brakes before a curve the current grip cannot support (Section 9.4).
- **Grip-aware minimum-risk manoeuvre.** The controlled stop is limited by the same envelope, so it cannot lock the wheels on ice (Section 9.6).
- **Defined command conventions.** One longitudinal command (acceleration) plus steering, and a defined output for REJECT (Sections 9.3 and 11.2).
- **Simulation-time-aware freshness** and a dual-trigger safety cycle, for CARLA runs that are slower than real time (Section 10.2).
- **Stronger QNX evidence.** CPU pinning, kernel traces, a live process-kill demo, an optional Raspberry Pi target and a stretch multi-process design (Sections 10.5 and 10.6).
- **Evaluation that tests the claim.** A four-way comparison (no guard, fixed limits, GripGuard, oracle), a g-g diagram, parameter sweeps and stability metrics (Section 14).
- **Lower-risk development.** A lightweight simulator that speaks the same protocol, so Guardian can be built and demonstrated without CARLA (Section 7.1).
- **Positioning.** Related work now names the Simplex / runtime-assurance pattern and Responsibility-Sensitive Safety (Section 5.1).

## 1. Executive summary

QNX GripGuard is an independent, QNX 8.0-based runtime safety supervisor for an AI-driven autonomous vehicle. Its specific responsibility is to evaluate whether a proposed combination of steering, acceleration, and braking is compatible with the vehicle's currently estimated tire-road grip.

Simple command guards often validate each control independently: speed is below a configured limit, steering is within a range, and braking is below a maximum. Those checks can miss an important physical interaction: braking and cornering use the same limited tire-road force capacity. A command that is individually within every limit may still demand more combined tire force than the road can provide.

GripGuard addresses this problem by maintaining a conservative, confidence-aware estimate of effective available grip; predicting the lateral acceleration required by the requested path; combining lateral and longitudinal demand in a friction-envelope model; and approving, constraining, or rejecting the proposed command.

The AI planner remains responsible for perception, route planning, and proposed driving actions. It does not directly control the simulated vehicle. A host-side CARLA bridge sends vehicle telemetry and the AI's proposed command to a Guardian process running on QNX. Guardian returns an authorized command. The bridge applies only that authorized command to CARLA.

The key contribution is not the invention of tire friction estimation, electronic stability control, or runtime assurance. Those are established areas. The proposed contribution is a compact, independently executing, QNX-native authorization service that combines a confidence-aware grip estimate with a combined braking/cornering envelope, exposes the reasons for intervention, and is evaluated under repeatable low-grip and fault-injection scenarios.

Architecturally, GripGuard is an instance of the Simplex / runtime-assurance pattern: a complex, unverified controller (the AI planner) is paired with a simple, analysable supervisor that may override it. GripGuard's supervisor is specific to tire-road grip and includes a look-ahead check, so it can begin slowing the vehicle before a curve the road cannot support, not only after the turn has started.

**Project promise:** The same AI manoeuvre can be accepted on a high-grip surface, constrained on a wet surface, and rejected or replaced by a minimum-risk action on a low-grip surface—because the QNX supervisor evaluates the physical grip margin rather than relying only on fixed steering and speed limits.

## 2. Problem statement

Autonomous driving planners may generate a desired speed, steering angle, and longitudinal acceleration using camera, radar, LiDAR, map, and localization inputs. However, a planner's requested manoeuvre may be physically infeasible under the current road conditions.

Examples include:
- Heavy braking while turning sharply.
- Entering a curve too quickly on a wet or icy surface.
- Applying abrupt steering while longitudinal traction is already being used for acceleration or braking.
- Continuing an aggressive manoeuvre when wheel-slip or vehicle-response observations indicate reduced grip.
- Making a decision using a grip estimate that is stale, uncertain, or inconsistent with current vehicle dynamics.

**Why it matters.** The U.S. Federal Highway Administration attributes roughly 12% of U.S. crashes (2019–2023 average) to adverse weather, and about three-quarters of weather-related crashes occur on wet pavement [9]. Earlier FHWA editions used a broader definition (about 22%), so quote the live page and its definition at submission time.

Tire-road friction is limited. Longitudinal and lateral tire forces compete for the available friction capacity. Consequently, independently valid throttle, brake, and steering values can produce an unsafe combined demand.

**Engineering question:** How can a separate real-time supervisor use vehicle-dynamics observations to estimate a conservative grip margin and constrain an AI-proposed manoeuvre before that command reaches the vehicle-control interface?

## 3. Product vision and positioning

### 3.1 Product statement

QNX GripGuard is a local, low-overhead, real-time authorization layer between an autonomous-driving planner and a vehicle simulator's actuator interface.

### 3.2 One-line pitch

**GripGuard checks whether the road can support what the AI wants the vehicle to do.**

### 3.3 Primary users

- Autonomous-driving and ADAS developers.
- Embedded and QNX developers.
- Vehicle-dynamics and controls students.
- Test engineers evaluating planner robustness.
- Hackathon judges reviewing QNX-specific implementation.

## 4. Goals and non-goals

### 4.1 Goals

1. Run the core Guardian supervisor as a native C/C++ process on QNX SDP 8.0.
2. Receive timestamped vehicle telemetry and a proposed driving command from a host-side simulator bridge.
3. Validate packet integrity, sequence numbers, units, ranges, and data freshness.
4. Estimate an effective grip indicator from available vehicle-dynamics observations, with an explicit confidence value.
5. Calculate combined longitudinal and lateral demand using a configurable friction-envelope model.
6. Approve, constrain, or replace proposed commands according to a deterministic policy.
7. Return a versioned authorized command to the simulator bridge.
8. Enter a defined degraded or minimum-risk state when telemetry is stale, invalid, or too uncertain.
9. Record every intervention with a reason code and enough context for replay.
10. Measure supervisor cycle time, jitter, CPU consumption, memory use, intervention rate, and simulation outcomes.
11. Check the planner's intended path ahead (look-ahead horizon) against the grip envelope.
12. Report the evidence behind every grip estimate (prior, proven or slip-limited).
13. Compare GripGuard against no-guard, fixed-limit and oracle baselines on the same scenarios.

### 4.2 Non-goals

The hackathon MVP will not:
- Control a real passenger vehicle or road-going actuator.
- Claim ISO 26262 compliance, ASIL capability, or production readiness.
- Replace ABS, ESC, traction control, a certified braking controller, or a vehicle's existing safety systems.
- Prove collision avoidance in all traffic conditions.
- Perform production-grade camera-based road-surface classification.
- Guarantee an exact physical coefficient of friction from arbitrary passive observations.
- Treat CARLA's internal friction multiplier as a real-world coefficient of friction without calibration.
- Use simulator ground-truth friction as an input to Guardian's decision algorithm.
- Depend on cloud connectivity.

## 5. Prior art and differentiation

Grip estimation, tire-force modelling, friction-circle/ellipse constraints, traction control, ABS, ESC, and runtime assurance are established research and engineering areas. The team must not claim that these concepts are new.

The project should be positioned around this specific integration and demonstration:
- QNX 8.0 executes the independent authorization process.
- The grip estimate includes confidence and a conservative lower-bound policy.
- The supervisor evaluates combined braking and cornering demand, rather than checking steering and braking independently.
- The same requested manoeuvre is tested against multiple simulated friction conditions.
- Simulator ground truth is isolated to the evaluation harness and is never sent to the Guardian decision input.
- Every decision is logged with a reason code and measurable timing.
- Loss of telemetry or low estimator confidence causes a defined conservative state.
- Grip evidence is explicit: the prior, the proven lower bound and the slip ceiling are reported separately, so reviewers can see *why* Guardian believes the road can or cannot support a manoeuvre.
- A look-ahead check turns grip knowledge into early braking before curves.

### 5.1 Related patterns to cite

- **Simplex architecture / runtime assurance.** A high-performance but unverified controller is monitored by a simple verified controller and a switching rule (Sha, 2001 [10]). Aviation formalises the same idea as run-time assurance in ASTM F3269 [11]. GripGuard is a grip-specific runtime-assurance monitor.
- **Responsibility-Sensitive Safety (RSS).** RSS derives safe following distances from assumed braking capabilities (Shalev-Shwartz et al., 2017 [12]). Those capabilities are fixed parameters; GripGuard's μ_safe could supply them dynamically ("grip-aware RSS", a stretch goal). CARLA includes an RSS sensor, available only in Linux builds [13].
- **Electronic stability control and tire-force estimation.** Production ESC and ABS act on wheel-level actuators at much higher rates. GripGuard sits one level higher, between planner and actuator interface, and does not replace them.

Before final submission, conduct a fresh prior-art search of QNX repositories, hackathon submissions, academic papers, and commercial stability-control products. The project is differentiated by its implementation and evidence, not by an unsupported claim that no similar system exists.

## 6. Proposed user-visible demonstration

The main demonstration uses a single autonomous vehicle on a repeatable test track containing dry, wet, and low-grip sections. The AI planner proposes the same or comparable turning/braking manoeuvre in each section.

| Scenario | Simulated grip condition | Expected Guardian action |
|---|---|---|
| A | High grip / dry | Approve if combined demand is within margin |
| B | Medium grip / wet | Reduce target speed or longitudinal demand |
| C | Low grip / ice-like | Strongly constrain manoeuvre or enter minimum-risk response |
| D | High brake demand while cornering | Limit combined demand |
| E | Telemetry becomes stale | Enter DEGRADED, then minimum-risk response |
| F | Grip estimate confidence falls | Use conservative configured grip bound |
| G | Invalid or out-of-order packet | Reject packet; retain last valid snapshot only until freshness timeout |
| H | Wet road before a curve, rain sensor active | Look-ahead check starts braking *before* the curve |
| I | Unannounced ice patch (no context signal) | Slip evidence lowers the grip ceiling within a few cycles; shown as an honest limitation |
| J | Guardian process killed with `slay`, then restarted | Bridge times out to a controlled stop; restarted Guardian passes RECOVERY before NORMAL |
| K | Bridge bypasses Guardian (fault injection) | Actuation-consistency monitor raises `ACTUATION_MISMATCH` and degrades |
| L | CPU hog at lower priority on the QNX target | Safety-cycle timing unchanged; histogram shown |

The dashboard should show, at minimum:
- Current vehicle speed.
- Requested and authorized speed.
- Requested and authorized steering.
- Requested and authorized longitudinal acceleration/braking.
- Estimated effective grip and confidence.
- Predicted lateral acceleration.
- Combined demand ratio.
- Safety state.
- Intervention reason.
- Guardian cycle execution time and missed-cycle count.
- **g-g diagram:** the friction circle of radius η·μ_safe·g, shrinking as grip falls, with the planner's request (red) and the authorized command (green) plotted as points.
- Evidence source (prior / proven / slip-limited) and the look-ahead speed limit.

**Interactive option:** let a judge act as the planner with a gamepad and try to drive into an icy curve. GripGuard's intervention is then felt, not just described.

## 7. System context and architecture

### 7.1 Deployment model

The recommended no-hardware development configuration is:
- **Development host:** Linux or Windows x86-64 PC supported by the selected QNX SDP 8.0 toolchain.
- **QNX target:** QNX 8.0 virtual machine running under a supported QEMU configuration.
- **Simulator:** CARLA running on the host computer.
- **Host bridge:** Python process that reads CARLA state, obtains the planner's proposed command, serializes the packet, sends it to QNX, receives Guardian's authorized command, and applies that command to CARLA.
- **Guardian:** Native C/C++ executable on QNX.
- **Lightweight simulator (build first):** a Python dynamic bicycle model with a combined-slip tire model and friction zones, speaking the same UDP protocol as the CARLA bridge. It runs on any laptop, is deterministic, and makes unit, regression and parameter-sweep tests fast. CARLA asks for a GPU with at least 6 GB of memory (8 GB recommended), so check each team laptop early. The light simulator is also the demo fallback if CARLA fails on the day.
- **Optional hardware target:** a Raspberry Pi 4 or 5 running the QNX Everywhere Quick Start Target Image (SDP 8.0) [14, 15], connected to the host over Ethernet. A physical board removes the "QEMU timing is not real" caveat from the timing results.

QNX's official SDP 8.0 documentation lists QEMU and other virtual targets as supported target-system options. The team must verify the chosen host/target architecture combination and exact QNX image before implementation.

### 7.2 Logical architecture

```text
HOST COMPUTER
+-----------------------------------------------------------+
| CARLA Simulator                                           |
|   | vehicle state / wheel telemetry                       |
|   v                                                       |
| Host Bridge + AI Planner                                  |
|   | merge telemetry + proposed command                    |
|   | versioned UDP packet                                  |
+---|-------------------------------------------------------+
    |
    | QEMU virtual network
    v
QNX 8.0 VIRTUAL TARGET
+-----------------------------------------------------------+
| GripGuard C/C++ Process                                   |
|  Network RX Thread --> Latest Valid Snapshot             |
|                            |                              |
|  QNX Timer/Pulse --> Safety-Cycle Thread                  |
|                            |                              |
|                   Input Validation                        |
|                            |                              |
|                   Grip Estimator                          |
|                            |                              |
|                   Friction Envelope                       |
|                            |                              |
|                   Command Governor                        |
|                            |                              |
|                   Authorized Command                      |
|                            |                              |
|                 Network TX / Event Logger                 |
+-----------------------------------------------------------+
    |
    | authorized command packet
    v
HOST BRIDGE --> CARLA VehicleControl
    |
    +--> Dashboard / CSV experiment logger
```

### 7.3 Component responsibilities

**A. CARLA scenario and vehicle simulator**
- Creates the vehicle, route, road sections, and traffic scenario.
- Configures repeatable friction conditions.
- Runs a fixed simulation step for reproducibility.
- Provides vehicle speed, acceleration, yaw rate, steering state, and available wheel telemetry.
- Maintains ground-truth friction values in the evaluator only.

**B. AI planner**
- Produces a proposed target speed, steering request, and longitudinal acceleration request.
- Supports normal mode and fault-injection modes.
- Does not write directly to the CARLA vehicle actuator.
- Sends proposed commands to the host bridge.

**C. Host bridge**
- Collects simulator telemetry and planner commands.
- Performs unit conversion and coordinate-frame normalization.
- Adds sequence numbers and timestamps.
- Sends packets to QNX.
- Receives Guardian output and applies only the authorized command.
- Logs simulator ground truth separately from Guardian input/output.
- Applies its own controlled stop if no Guardian output arrives within its timeout (Guardian may be dead or unreachable).

**D. QNX GripGuard**
- Validates packets and data freshness.
- Maintains a latest-valid telemetry snapshot.
- Estimates effective grip and confidence.
- Computes combined-force demand and a conservative command envelope.
- Approves, constrains, or overrides the planner command.
- Publishes diagnostic state and event records.
- Runs its safety cycle using a QNX timer/pulse design.
- Evaluates the planner's look-ahead curvature horizon against the grip envelope.
- Checks that the vehicle actually executes what it authorized (actuation-consistency monitor).

**E. Dashboard and evaluator**
- Displays requested versus authorized controls.
- Shows grip estimate, confidence, friction-envelope utilization, and state.
- Compares outcomes across surface scenarios.
- Uses ground truth only for offline evaluation and charts.

## 8. Grip estimation strategy

### 8.1 Important terminology

The estimator produces an **effective grip estimate** (μ̂_eff) calibrated for the selected simulator vehicle and tire model. CARLA's wheel-friction multiplier is a simulator parameter and must not be described as a directly measured real-world μ value.

The project distinguishes:
- **Estimated grip:** what Guardian infers from allowed observations.
- **Ground-truth simulator setting:** what the scenario author configured inside CARLA; evaluator-only.
- **Conservative grip bound:** the lower value used by the safety envelope after accounting for uncertainty.

### 8.2 Candidate estimator inputs

Use signals genuinely available in the pinned CARLA build:
- Vehicle longitudinal speed.
- Longitudinal acceleration.
- Lateral acceleration.
- Yaw rate.
- Steering angle or normalized steering input.
- Wheel angular speed, if the selected CARLA build exposes it.
- Wheel longitudinal slip ratio and lateral slip angle, if exposed.
- Telemetry timestamp and validity flags.

The exact CARLA release/branch must be pinned after an API spike. Some CARLA documentation branches expose detailed wheel telemetry such as wheel angular velocity and slip, while the packaged 0.9.16 Python API reference may not expose the same method. The adapter must detect capability at startup. If wheel-slip telemetry is unavailable, use a reduced-confidence dynamics-response estimator and do not fabricate wheel measurements.

### 8.3 MVP estimator

Implement a transparent, explainable estimator rather than an opaque machine-learning model.

Candidate evidence:
1. Longitudinal slip ratio under acceleration/braking, when available.
2. Lateral slip angle and yaw-response residual, when available.
3. Measured lateral acceleration relative to requested curvature and speed.
4. Measured deceleration relative to requested braking effort.
5. Persistence and consistency of evidence over a short window.

The estimator should:
- Filter noisy observations with a bounded low-pass or moving-window filter.
- Update the estimate only when observations are informative.
- Maintain a confidence score.
- Produce a conservative lower-bound estimate for safety calculations.
- Reduce confidence when signals are missing, contradictory, stale, or outside the calibrated vehicle model.
- Use a configurable conservative fallback grip value when confidence is low.

Do not infer a precise maximum friction coefficient from ordinary non-slip driving alone. If the vehicle is not exciting the tire dynamics enough to identify grip, report low confidence and use the conservative fallback.

### 8.4 Calibration and validation

For each CARLA vehicle/tire configuration:
1. Select several simulator friction settings.
2. Run repeatable straight-line braking and constant-radius cornering tests.
3. Log observable signals and evaluator-only ground truth.
4. Fit or tune the estimator's mapping to an effective grip range.
5. Validate on scenarios not used for tuning.
6. Report estimation error and confidence calibration.
7. Keep ground truth out of Guardian's network packet.

### 8.5 Evidence ladder (version 2.0)

Grip is only observable when the tires work near their limit. In ordinary driving the estimator has little to learn from, so the v1 rule "low confidence → fallback 0.25" would apply almost all the time. With η = 0.75 that allows only 0.75 × 0.25 × 9.81 ≈ 1.84 m/s² of combined acceleration, while a 50 km/h turn on a 50 m radius needs about 3.9 m/s². The dry-road baseline would be constrained and the demo would not show a difference between surfaces.

Version 2.0 separates *what Guardian knows about the road* from *how much it trusts its signals*. Below, a_tot = √(a_x² + a_y²) is the measured combined acceleration.

| Evidence | Meaning | Update rule |
|---|---|---|
| Prior μ_prior | Grip assumed when there is no evidence | Configured (initial 0.50). Context signals may only lower it: rain sensor → 0.35; outside temperature below 3 °C → 0.20. Context never raises it. |
| Proven lower bound μ_proven | Grip the vehicle has already used without slipping | When a_tot is achieved with no slip evidence, the road has shown μ ≥ a_tot/g. Keep the maximum and decay it toward the floor with distance travelled (initial half-distance 50 m), because the road ahead may differ. |
| Slip ceiling μ_ceiling | Grip at which sliding was observed | Slip evidence (yaw-rate residual against a linear bicycle reference, wheel slip ratio or slip angle above threshold, or achieved deceleration well below the authorized value) sets μ_ceiling from the peak utilization of the slip episode (plus a 5 % margin) and cuts μ_proven to it. The ceiling is held while the episode lasts, then relaxes upward multiplicatively: it at most doubles every 250 m. |

The safety value combines them:

\[
\mu_{safe} = \mathrm{clamp}\left(\min\left(\mu_{ceiling},\ \max(\mu_{proven},\ \mu_{prior})\right),\ \mu_{floor},\ \mu_{max}\right)
\]

**Confidence** in version 2.0 measures data quality and model consistency: valid and fresh signals, agreement between lateral acceleration and speed × yaw rate, and speed inside the calibrated range. If confidence falls below the threshold (0.60), Guardian uses min(μ_safe, μ_fallback) with μ_fallback = 0.25 and blocks aggressive commands, as in v1. The **evidence source** (PRIOR, PROVEN or SLIP_LIMITED; FALLBACK when confidence is low; ORACLE in the evaluation-only oracle mode) is reported in every output, so the dashboard can show why the envelope has its current size.

**Honest limitation.** A sudden ice patch with no context signal can only be detected after slip begins. The demo shows this case (scenario I) and how quickly the ceiling drops, rather than hiding it.

### 8.6 Active probing (stretch)

When the evidence source is PRIOR and the road ahead is straight and clear, a brief, gentle braking pulse can raise μ_proven or reveal a low ceiling before the next curve. Treat this as a stretch goal and log every probe.

## 9. Combined tire-force envelope

### 9.1 Core model

A simplified friction-circle model is suitable for the MVP:

\[
\sqrt{a_x^2+a_y^2} \leq \eta \,\hat{\mu}_{safe}\,g
\]

where:
- \(a_x\) is requested longitudinal acceleration or deceleration magnitude.
- \(a_y\) is requested lateral acceleration.
- \(\hat{\mu}_{safe}\) is the conservative effective grip estimate.
- \(g\) is gravitational acceleration.
- \(\eta\) is a configurable utilization factor below 1.

For a bicycle-model approximation:

\[
\kappa = \frac{\tan(\delta)}{L}
\qquad
a_{y,req}=v^2|\kappa|
\]

where δ is road-wheel steering angle in radians and L is wheelbase.

Define the normalized combined-demand ratio:

\[
\rho =
\sqrt{
\left(\frac{a_{x,req}}{\eta\hat{\mu}_{safe}g}\right)^2+
\left(\frac{a_{y,req}}{\eta\hat{\mu}_{safe}g}\right)^2
}
\]

Interpretation:
- ρ ≤ 1: request is inside the simplified envelope.
- ρ > 1: request exceeds the configured envelope and must be constrained.
- Invalid or low-confidence estimate: use the conservative fallback policy; do not treat the request as safe merely because the formula cannot be evaluated.

This is a simplified model for a simulation prototype. It does not capture all tire, load-transfer, suspension, combined-slip, temperature, road-bank, or transient effects.

### 9.2 Command-constraining policy

When the request exceeds the envelope:
1. Preserve the requested path where feasible.
2. Compute a maximum permissible lateral acceleration after reserving force for longitudinal demand.
3. Derive a conservative curve speed limit.
4. Reduce target speed and/or longitudinal acceleration.
5. Apply rate limits to avoid abrupt command changes.
6. If no feasible command exists or inputs are invalid, transition to the configured minimum-risk response.

A useful simplified bound is:

\[
a_{y,max}=\sqrt{
(\eta\hat{\mu}_{safe}g)^2-a_{x,req}^2
}
\]

For nonzero curvature:

\[
v_{safe}=\sqrt{\frac{a_{y,max}}{|\kappa|}}
\]

If \(a_{x,req}\) alone exceeds the available bound, longitudinal demand must also be reduced. Guard against negative values under the square root and handle near-zero curvature explicitly.

### 9.3 Command outcomes

- **APPROVE:** request lies within the envelope and all input checks pass.
- **CONSTRAIN:** command can be made feasible by reducing speed, steering demand, or longitudinal demand according to configured policy.
- **MINIMUM_RISK:** input integrity, estimator confidence, or feasibility is insufficient; issue the predefined conservative simulator response.
- **REJECT:** out-of-range, non-finite or otherwise unauthorized command inside an otherwise valid packet. Guardian still sends an output: it holds the previous authorized steering (clamped to the envelope) and authorizes no positive acceleration. Malformed packets (bad CRC, wrong version, old sequence) are dropped before any decision and counted; they do not produce outputs of their own.

The MVP must make the policy deterministic and log the reason for each outcome.

### 9.4 Look-ahead (preview) check

The checks above only judge the command for the current cycle. On a low-grip road this is too late: once the steering is turned into a curve at too high a speed, slowing down needs braking force the road cannot provide. In version 2.0 the planner also sends the curvature κ_i of its intended path at up to 16 points ahead (spacing Δs). The horizon must cover the stopping distance on a low-grip road. Testing showed that 2–3 s is too short on ice, so the reference planner uses H = clamp(v²/(2 × 0.8 m/s²), 40 m, 400 m). For each point at distance d_i, Guardian computes the speed the curve allows and the highest speed from which the vehicle can still reach it with a planned deceleration a_plan:

\[
v_{curve,i}=\sqrt{\frac{s_{lat}\,\eta\,\mu_{safe}\,g}{|\kappa_i|}}
\qquad
v_{allow,i}=\sqrt{v_{curve,i}^{2}+2\,a_{plan}\,d_i}
\]

s_lat (0.90) is the lateral share from Section 9.5, so the speed planned for a curve matches what Guardian will allow inside it. a_plan is a configured fraction (initial 0.6) of η·μ_safe·g. If the current speed exceeds v_allow,i for any point, Guardian commands at least the deceleration needed for the most demanding point,

\[
a_{need}=\max_i\frac{v^{2}-v_{curve,i}^{2}}{2\,d_i}
\]

limited by the longitudinal capacity left after the current lateral demand. Close to the limit it also blocks positive acceleration. The reason code is `PREVIEW_SPEED_EXCEEDED`. The loop runs over at most 16 points, so the computation stays bounded.

### 9.5 Governor priority order

When lateral demand alone exceeds the envelope, the vehicle cannot shed speed instantly. The deterministic order is:

1. Limit lateral demand to a configured share (initial 90%) of η·μ_safe·g by reducing the authorized steering angle.
2. Use the remaining combined capacity for braking, so the requested path becomes feasible again as speed falls. The remaining capacity is computed from the larger of the commanded and the *measured* lateral acceleration, because the car may still be turning after the steering has been cut. Positive acceleration may use only half of it, because drive torque acts through fewer wheels.
3. Apply the look-ahead limit and rate limits. The first command starts from the measured acceleration and steering (bumpless start).
4. Apply the envelope clamp last, so no output can leave the envelope, even after rate limiting.

### 9.6 Grip-aware minimum-risk manoeuvre

A fixed controlled-stop deceleration (for example 3–4 m/s²) exceeds the grip of an icy road: μ ≈ 0.1 gives about 0.7 m/s² with η = 0.75. The wheels would lock and the vehicle could no longer steer. The minimum-risk deceleration is therefore

\[
a_{mrm}=\min\left(a_{mrm,max},\ \sqrt{(\eta\,\mu_{safe}\,g)^{2}-a_{y}^{2}}\right)
\]

where a_y is the measured or commanded lateral acceleration, whichever is larger.

using μ_fallback when the estimate is not trusted. Check whether the selected CARLA vehicle model has ABS, and do not rely on it.

### 9.7 Friction ellipse (optional)

Tires usually provide different longitudinal and lateral capacity. Replacing the circle with an ellipse (separate η_x and η_y) is a small change to the same formulas and can be tuned during calibration.


## 10. QNX implementation design

### 10.1 Core process and threads

| Thread | Responsibility | Scheduling approach |
|---|---|---|
| Network RX | Receive, validate, decode packets; update latest snapshot | Medium priority; bounded work |
| Safety cycle | Periodic evaluation and command decision | Higher than logger/visualization; measured and configured |
| Network TX | Send authorized command and acknowledgement | Medium priority |
| Logger | Write bounded event records asynchronously | Low priority |
| Health monitor | Track cycle timing, queue depth, packet loss and process health | Low/medium priority |

Do not hard-code priorities without checking the QNX system's allowed priority range and required abilities. Use a configuration file and document the actual values used in the demo.

### 10.2 Periodic execution

Use QNX-supported timer and pulse mechanisms. A typical design uses:
- `ChannelCreate()` to create a channel.
- `ConnectAttach()` to create a connection to the channel.
- `timer_create()` with a `SIGEV_PULSE` event.
- `timer_settime()` to arm a periodic timer.
- `MsgReceive()` to wait for the timer pulse.

The safety-cycle thread should block waiting for its pulse rather than busy-polling. Network reception should occur in a separate thread so a slow socket operation does not block the safety cycle.

**Dual trigger (version 2.0).** The safety-cycle thread waits on one channel for two kinds of pulse:

- a *new-data* pulse, which the receive thread sends with `MsgSendPulse()` after publishing a valid snapshot, so the decision is made at once and stays in step with the simulator;
- the periodic *timer* pulse, which acts as deadline and watchdog: if no new data has arrived it checks freshness and, when the input is stale, issues the DEGRADED or minimum-risk output.

**Two clocks for freshness.** CARLA in synchronous mode often runs slower than real time while rendering, so a 100 ms wall-clock threshold would fire even though no data was lost. Guardian therefore checks monotonic (wall-clock) age to detect communication loss, and gaps in simulation time between consecutive packets to detect missing data. A `lockstep` configuration uses a longer wall-clock timeout for slow simulators; the light simulator runs in real time with the normal 100 ms threshold.

### 10.3 Host-to-QNX transport

For the prototype, use UDP datagrams over the QEMU virtual network:
- Fixed, versioned message format.
- Sequence number.
- Simulation timestamp.
- Monotonic send timestamp.
- Payload length.
- CRC32 for accidental corruption detection.
- Explicit units and coordinate conventions.
- Peer IP/port allowlist.

CRC32 is not authentication. This prototype is not a secure vehicle network. Do not connect it to a real vehicle.

The host bridge sends a combined input packet containing the latest telemetry and the AI's proposed command. Guardian returns a versioned authorized-command packet. Packet loss is handled through sequence-gap detection and freshness timeouts.

### 10.4 QNX-native integration

The project must genuinely execute its decision logic on QNX 8.0. CARLA and the dashboard may run on the host. The QNX process must not be a decorative relay that simply forwards a decision made on Linux.

QNX-specific evidence should include:
- QNX process running in the VM.
- QNX timer/pulse-driven safety cycle.
- QNX thread scheduling configuration.
- QNX-native C/C++ build.
- QNX-side packet validation and grip-envelope calculation.
- QNX-side decision log and timing measurements.

### 10.5 Stronger QNX evidence for judges

- **CPU pinning and priorities:** pin the safety-cycle thread to its own core with a runmask (`ThreadCtl()` with `_NTO_TCTL_RUNMASK`) and give it a documented `SCHED_FIFO` priority. Verify both against the installed 8.0 headers.
- **Kernel trace:** record a trace with `tracelogger` and show it in the System Profiler: the safety thread wakes every 20 ms and finishes well inside its budget.
- **Load test:** run a CPU-hogging process at a lower priority and show that the cycle-time histogram does not change.
- **Live fault demo:** kill the Guardian process with `slay` during a run. The bridge's own timeout brings the vehicle to a controlled stop; the restarted Guardian passes INITIALIZING and RECOVERY before NORMAL.
- **Real board:** run the same binary on a Raspberry Pi with QNX 8.0 (Section 7.1), so timing figures come from hardware rather than QEMU.

### 10.6 Multi-process design (stretch)

QNX's microkernel isolates faults between processes. A stretch version splits Guardian into processes that use QNX message passing (`name_attach()`, `name_open()`, `MsgSend()`, `MsgReceive()`, `MsgReply()`):

```text
gg_netgw      UDP + packet validation  --MsgSend-->  gg_guardian
gg_guardian   estimator, envelope, governor, state machine
gg_logger     file I/O at low priority (fed by gg_guardian)
gg_supervisor watches the others and restarts a failed process
```

If `gg_netgw` dies, `gg_guardian` receives a disconnect notification (channel created with `_NTO_CHF_DISCONNECT`; verify in 8.0), enters MINIMUM_RISK and recovers when the gateway restarts. Killing the gateway live shows the fault-isolation benefit in about 20 seconds. Keep the single-process MVP working first; the core modules are the same in both designs.

## 11. Data model and protocol overview

### 11.1 Input packet: `GG_INPUT_V1`

Required fields:
- Magic value, protocol version, message type.
- Sequence number.
- Simulation timestamp and host monotonic timestamp.
- Vehicle speed (m/s).
- Longitudinal acceleration (m/s²).
- Lateral acceleration (m/s²).
- Yaw rate (rad/s).
- Road-wheel steering angle (rad), or a clearly identified normalized input.
- Requested target speed (m/s).
- Requested longitudinal acceleration (m/s²).
- Requested steering angle (rad).
- Optional per-wheel slip and angular-speed fields with explicit validity flags.
- Look-ahead horizon: number of points (0–16), spacing Δs (m) and the path curvature at each point (1/m).
- Context signals with validity bits: rain-sensor level (0–1) and outside temperature (°C).
- Evaluation-only oracle grip field. Guardian rejects any packet that carries it unless it was started in an explicit evaluation-oracle mode, which is used only for the oracle baseline and logged as such.

### 11.2 Output packet: `GG_OUTPUT_V1`

Required fields:
- Protocol version and sequence reference.
- Decision enum.
- Safety state.
- Authorized longitudinal acceleration (m/s²): the single longitudinal command. The host converts it to throttle/brake with a documented, deterministic controller.
- Advisory speed (m/s), for display only.
- Authorized steering command.
- Estimated effective grip.
- Conservative grip bound.
- Estimator confidence.
- Combined-demand ratio.
- Reason bitmask.
- Guardian cycle timestamp and execution duration.
- Proven grip lower bound, evidence source and look-ahead speed limit.

### 11.3 Unit conventions

Use SI units internally:
- Speed: m/s.
- Acceleration: m/s².
- Angles: radians.
- Yaw rate: rad/s.
- Time: nanoseconds or milliseconds with explicit field names.
- Friction estimate: dimensionless effective model parameter.

Convert CARLA API units in the host adapter. Never mix km/h with m/s or degrees with radians inside Guardian.

**CARLA conversion traps.** CARLA uses Unreal's left-handed frame (x forward, y right, z up), so yaw rate and lateral acceleration change sign relative to the usual (ISO) vehicle convention. Angular velocity is reported in degrees per second. `get_acceleration()` is in world axes and must be rotated into the vehicle frame. The control interface takes normalized steering in [−1, 1], so read the actual road-wheel angle (for example with `get_wheel_steer_angle()`) or calibrate the mapping.

### 11.4 Message authentication (stretch)

CRC32 only detects accidental corruption. A stretch version appends a truncated HMAC-SHA256 computed with a pre-shared key and uses the sequence number as the freshness value (similar in spirit to AUTOSAR SecOC). Rejected packets get the reason `AUTH_FAILED`.

## 12. Safety states and transitions

| State | Meaning | Expected behaviour |
|---|---|---|
| INITIALIZING | Startup, configuration and input validation | No normal command authorization |
| NORMAL | Valid inputs and adequate confidence | Evaluate and approve feasible commands |
| LIMITED | Grip envelope is approached or request is constrained | Issue constrained command |
| DEGRADED | Input freshness, confidence, or data quality is insufficient | Use conservative policy; block aggressive commands |
| MINIMUM_RISK | No acceptable normal command can be authorized | Issue configured controlled deceleration/stop response |
| RECOVERY | Inputs have recovered; re-entry conditions are checked | Require stable valid samples and controlled transition |
| FAULT_LATCHED | Internal fatal error or unrecoverable configuration/protocol fault | Stop normal authorization; require restart/reset policy |

Recovery must not jump directly from MINIMUM_RISK to NORMAL after one good packet. Require a configured number of consecutive valid samples and a safe transition policy.

When several conditions hold at once, the highest-priority state wins: FAULT_LATCHED > MINIMUM_RISK > DEGRADED > RECOVERY > LIMITED > NORMAL.

## 13. Demonstration and test scenarios

1. **Dry/high-grip baseline:** normal curve and braking manoeuvre should be approved when within the envelope.
2. **Wet/medium-grip curve:** same planner request should be constrained.
3. **Ice/low-grip curve:** aggressive request should be rejected or replaced by a minimum-risk response.
4. **Combined braking and cornering:** each demand alone is acceptable, but their combination exceeds the envelope.
5. **Low estimator confidence:** missing or contradictory wheel telemetry causes conservative fallback.
6. **Stale telemetry:** stop host telemetry; Guardian detects timeout and transitions.
7. **Packet corruption:** corrupted CRC packet is discarded.
8. **Out-of-order packets:** old sequence is discarded.
9. **Sudden grip transition:** vehicle enters a low-friction patch; Guardian adapts within the configured observation and response window.
10. **High CPU load on host:** verify the QNX safety process continues to receive data and report timing; record limitations of a virtualized test.
11. **Baseline comparison:** run identical scenarios with Guardian bypassed and with Guardian enabled; compare safety-envelope violations, vehicle stability indicators, route completion, and interventions.
12. **Look-ahead braking:** wet road before a curve with the rain sensor active; Guardian starts braking before the curve.
13. **Unannounced ice patch:** no context signal; measure how many cycles the slip ceiling needs to drop.
14. **Process kill and restart:** `slay` the Guardian during a run; bridge timeout, then RECOVERY.
15. **Bridge bypass:** the bridge applies the planner's command instead of Guardian's; the actuation-consistency monitor detects it.
16. **Grip-aware minimum-risk stop on ice:** no wheel lock; deceleration stays inside the envelope.
17. **Four-way comparison and sweep:** no guard, fixed limits, GripGuard and oracle across a grid of grip, speed and curve radius.

## 14. Evaluation metrics and success criteria

All targets below are prototype acceptance targets to be measured on the documented reference host/QEMU configuration. They are not guarantees for a production vehicle.

| Metric | Proposed target / evidence |
|---|---|
| Safety-cycle frequency | 50 Hz nominal (20 ms period), configurable |
| Cycle execution time | p99 ≤ 5 ms in reference test configuration; report actual values |
| Missed cycles | Zero in a 10-minute nominal simulation run; report all misses under stress |
| Input freshness | Configurable; initial stale threshold 100 ms |
| Stale-input response | Enter DEGRADED on first safety cycle after timeout; send minimum-risk output within one additional cycle |
| Packet integrity | All deliberately corrupted packets rejected |
| Sequence handling | Duplicate and older packets rejected |
| Grip estimation | Report error against evaluator-only ground truth over held-out scenarios; do not claim accuracy until measured |
| Low-confidence behaviour | Conservative fallback selected whenever confidence is below threshold |
| Envelope enforcement | No Guardian output exceeds configured simplified envelope, subject to numerical tolerance |
| CPU and memory | Measure QNX process CPU and resident memory; publish host, VM, and workload conditions |
| Explainability | Every non-APPROVE decision has a reason code and logged input/output snapshot |
| Baselines | Same scenarios run with no guard, fixed independent limits, GripGuard, and an oracle that knows the true grip (evaluation only) |
| Vehicle stability | Peak sideslip angle, peak lateral deviation from the path and yaw-rate error, compared across baselines |
| False interventions | Share of cycles constrained in the dry baseline; report it and keep it low |
| Look-ahead effectiveness | Curve entry speed versus the curve's grip-limited speed on wet and icy roads |
| Robustness sweep | Heatmap of outcomes over grip × entry speed × curve radius |
| Estimator response | Cycles from first slip evidence to a reduced ceiling in the ice-patch scenario |

### 14.1 First results (version 2.2: light simulator; Guardian on the PC and on QNX 8.0)

These results come from the starter implementation:
- the C++ Guardian in lockstep with the Python light simulator (not CARLA), run twice with identical outcomes: once as the host runtime on the PC, and once as the QNX runtime on QNX 8.0.0 in a QEMU VM;
- the same grip-unaware planner in every row;
- one seed.

"Lost control" means a lane departure greater than 3.5 m or a sideslip greater than 20°. Times are to the end of the route, or to standstill for the emergency stop.

| Scenario | No guard | Fixed dry limit | Fixed ice limit | **GripGuard** | GripGuard, no wheel data | Oracle (true μ) |
|---|---|---|---|---|---|---|
| A. Dry curve, μ 0.9 | 25.2 s | 25.4 s | 40.9 s | **25.6 s** | 25.6 s | 25.4 s |
| B. Wet curve, μ 0.33, rain sensor | lost control | lost control | 41.0 s | **28.7 s** | 28.7 s | 29.2 s |
| C. Icy curve, μ 0.15, −5 °C | lost control | lost control | 41.0 s | **36.2 s** | 36.2 s | 41.0 s |
| D. Black ice, μ 0.12, no warning (+4 °C) | lost control | lost control | 42.3 s | **43.5 s** | lost control | 40.6 s |
| E. Emergency stop into an icy curve | lost control | lost control | stopped, 23.2 s | **stopped, 20.3 s** | stopped, 20.3 s | stopped, 23.2 s |
| F. Wet S-curve, μ 0.45, rain sensor | 30.2 s | 30.4 s | 50.9 s | **34.8 s** | 34.8 s | 32.0 s |
| G. 0.4 s telemetry dropout, dry | – | – | – | **25.6 s** | – | – |

Findings:
- **Low-grip scenarios.** GripGuard keeps control in every low-grip scenario where the unguarded planner and a fixed dry-road limit lose it. It does this at a much smaller time cost than a fixed ice limit.
- **Black ice without wheel data.** This variant fails. One early slip episode is not enough evidence to carry through the curve, which motivates active probing (Section 8.6) or wheel-speed data.
- **Dry road.** GripGuard trims acceleration in about a third of cycles, because nothing proves more grip than the 0.50 prior. The cost is 0.4 s over 25 s, and steering is never changed.
- **Timing on QNX (QEMU VM, indicative only).**
  - Real time at 50 Hz, idle VM: the 20 ms timer stayed between 18.6 and 21.4 ms, with 0 missed deadlines; decision time p99 ≤ 30 µs, maximum 160 µs.
  - Two priority-10 busy loops on both vCPUs: the same driving outcome; p99 ≤ 70 µs, but 6 missed deadlines (timer up to 30.4 ms).
  - Lockstep runs: occasional timer gaps of up to 100 ms.

  We suspect the nested virtualization (Windows, WSL2, QEMU), but have not proven it. A kernel trace and a Raspberry Pi run are next.

Repository files `docs/limitations.md`, `results/summary.md` and `results_qnx/summary.md` give the details.

## 15. Technology stack

| Layer | Technology |
|---|---|
| Target OS | QNX SDP 8.0 |
| Guardian implementation | C or C++ using QNX toolchain |
| QNX scheduling/IPC | POSIX threads, QNX channels, messages, pulses, timers |
| Simulator | CARLA; exact release/branch pinned after API verification |
| Host adapter | Python |
| Network | UDP over isolated QEMU virtual network |
| Dashboard | React or Python dashboard (optional MVP layer) |
| Data analysis | Python, CSV, NumPy, Matplotlib |
| Build | QNX SDP 8.0 `q++ -Vgcc_ntox86_64` (gcc 12.2.0) via `qnx/Makefile`; host build with g++ |
| Version control | Git |
| Light simulator | Python dynamic bicycle model with a Magic-Formula lateral tire, friction-ellipse cap and load transfer (implemented) |
| Optional QNX hardware | Raspberry Pi 4/5 with the QNX Everywhere Quick Start Target Image |
| Timing evidence | QNX `tracelogger` and System Profiler |
| Host build of core modules | Any C++14 compiler, for unit tests and log replay |

## 16. Development roadmap

### Phase 0 – Environment and API validation
- Confirm QNX SDP 8.0 license and host prerequisites.
- Create and boot a QEMU QNX 8.0 target.
- Build and run a minimal QNX C application.
- Verify network connectivity between host and QNX guest.
- Install and pin a CARLA build.
- Verify exact vehicle telemetry and friction-control APIs.
- Decide whether wheel-slip telemetry is available; record fallback estimator path.
- Check CARLA's GPU requirement (at least 6 GB, 8 GB recommended) against the team laptops.
- Build the light simulator, so Guardian work never waits on CARLA.

**Deliverable:** Reproducible environment and API compatibility report.

### Phase 1 – Protocol and simulator bridge
- Define packet format and units.
- Implement host telemetry adapter.
- Implement planner stub.
- Send input packets to QNX.
- Implement a host-side command receiver.
- Test sequence, CRC, timeout and unit conversions.

**Deliverable:** End-to-end packet round trip with a stub QNX program.

### Phase 2 – QNX Guardian skeleton
- Implement network RX/TX threads.
- Implement QNX timer/pulse safety loop.
- Maintain a latest-valid snapshot.
- Implement state machine and event reason codes.
- Add bounded logging.

**Deliverable:** QNX process receives input and returns a deterministic pass-through or safe-stop command.

### Phase 3 – Grip estimator and envelope
- Implement input filtering and confidence scoring.
- Implement effective grip estimate.
- Implement combined-force demand ratio.
- Implement speed/acceleration/steering constraint logic.
- Add conservative fallback.

**Deliverable:** Unit-tested QNX grip-envelope engine.

### Phase 4 – CARLA integration and scenarios
- Apply only Guardian-authorized output.
- Create repeatable dry, wet and low-grip zones.
- Add aggressive combined braking/turning planner scenario.
- Add packet loss, stale telemetry and low-confidence fault injection.

**Deliverable:** Working closed-loop simulation.

### Phase 5 – Dashboard, benchmarking and submission
- Display requested versus authorized commands.
- Display grip estimate, confidence and demand ratio.
- Log scenario metadata and results.
- Measure cycle time, jitter, CPU and memory.
- Record a concise demonstration video.
- Prepare README, architecture, SRS, build guide and test evidence.

**Deliverable:** Reproducible hackathon prototype and submission package.

### MVP cut line

| Priority | Scope |
|---|---|
| Must | Protocol and CRC, QNX timer/pulse safety cycle, friction envelope, evidence-ladder estimator, look-ahead check, state machine, stale-data handling, three surfaces (dry, wet, ice), g-g chart, timing numbers |
| Should | Four-way comparison, actuation-consistency monitor, CARLA closed loop, kernel trace, Raspberry Pi target |
| Could | Multi-process split, HMAC, gamepad mode, grip-aware RSS, active probing, live dashboard |

## 17. Suggested two-person team split

**Member A – QNX and real-time systems**
- QNX 8.0 VM and toolchain.
- Native C/C++ Guardian process.
- Timer/pulse safety cycle.
- Network protocol and validation.
- State machine and command governor.
- QNX timing/CPU measurements.

**Member B – Vehicle simulation and evaluation**
- CARLA installation and scenario design.
- Host bridge and telemetry adapter.
- Planner and fault-injection scenarios.
- Grip estimator calibration dataset.
- Dashboard and experiment plots.
- Demo video and result documentation.

**Joint work:** algorithm review, integration, test-case review, safety-policy decisions, and final presentation.

## 18. Risks and mitigations

| Risk | Mitigation |
|---|---|
| CARLA API differs by release | Pin the build after an API spike; use capability detection and a documented fallback |
| Grip is not observable during normal driving | Track confidence; use conservative fallback when there is insufficient excitation |
| CARLA friction multiplier is confused with physical μ | Calibrate an effective model parameter; keep ground truth evaluator-only |
| Estimator overfits test scenes | Use held-out routes, speeds and friction settings |
| QEMU timing is variable | Report host/VM configuration; distinguish simulation measurements from hardware guarantees |
| UDP packet loss | Sequence numbers, CRC, freshness timeout, safe-state transition |
| Unit mismatch | SI units internally and explicit adapter conversion tests |
| Overly aggressive braking worsens stability | Use combined envelope and a smooth, bounded minimum-risk policy |
| Scope becomes too large | Complete QNX core and three main scenarios before dashboard/stretch goals |
| Novelty is overstated | Document related work and state the project's specific integration contribution |
| Grip unobservable in normal driving, so the dry demo gets constrained | Evidence ladder: prior, proven lower bound and slip ceiling (Section 8.5) |
| CARLA too heavy for team laptops | Light simulator with the same protocol; CARLA only where hardware allows |
| CARLA slower than real time triggers false stale detection | Simulation-time freshness and lockstep mode (Section 10.2) |
| Minimum-risk stop exceeds grip and locks the wheels | Grip-aware minimum-risk deceleration (Section 9.6) |
| A host bridge bug bypasses Guardian | Actuation-consistency monitor (`ACTUATION_MISMATCH`) |

## 19. Hackathon presentation strategy

Recommended category: **Automotive & Mobility**, subject to the current official category wording.

Recommended judging story:
1. Explain why independent fixed-threshold guards are insufficient, using the g-g diagram.
2. Show the QNX 8.0 Guardian process running (QEMU or Raspberry Pi).
3. Dry road: the AI's manoeuvre is approved.
4. Wet road: the same manoeuvre; the look-ahead check brakes before the curve and the dashboard shows the reason.
5. Ice patch: slip evidence shrinks the friction circle; the grip-aware minimum-risk stop avoids wheel lock.
6. Kill the Guardian process live: controlled stop, restart, RECOVERY.
7. Show the four-way comparison chart from the actual runs (no guard, fixed limits, GripGuard, oracle).
8. Present measured timing: cycle histogram, kernel trace, behaviour under CPU load.

Do not claim the prototype is certified, production-safe, or capable of guaranteeing collision avoidance.

## 20. Final project statement

QNX GripGuard is a QNX-native, independent runtime authorization prototype for autonomous vehicles. It evaluates an AI planner's requested steering and longitudinal actions against a confidence-aware, conservative estimate of available tire-road grip. By modelling the combined demand of braking and cornering, it can approve, constrain, or replace a manoeuvre before the command is applied in the simulator.

Its value is the combination of vehicle-dynamics reasoning, explicit uncertainty handling, QNX real-time execution, explainable intervention, and repeatable evaluation—not an unsupported claim to have invented vehicle stability control.

**Final tagline: “GripGuard – Before the AI turns or brakes, check whether the road can support it.”**

## 21. Technical references

1. QNX SDP 8.0 installation and target systems: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.qnxsdp.quickstart/topic/install_host.html
2. QNX SDP 8.0 system architecture and message passing: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.sys_arch/topic/ipc_Message_API.html
3. QNX SDP 8.0 `MsgReceive()` reference: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/m/msgreceive.html
4. CARLA vehicle physics and wheel friction: https://carla.readthedocs.io/en/latest/tuto_G_control_vehicle_physics/
5. CARLA friction triggers: https://carla.readthedocs.io/en/0.9.9/tuto_G_add_friction_triggers/
6. CARLA 0.9.16 Python API: https://carla.readthedocs.io/en/0.9.16/python_api/
7. CARLA UE5 Python API – vehicle telemetry fields; verify selected build compatibility: https://carla-ue5.readthedocs.io/en/latest/python_api/
8. QNX SDP 8.0 virtual-machine generation: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/m/mkqnximage.html
9. FHWA Road Weather Management Program, How do weather events impact roads?: https://ops.fhwa.dot.gov/weather/roadimpact.htm
10. L. Sha, "Using Simplicity to Control Complexity," IEEE Software, vol. 18, no. 4, 2001.
11. ASTM F3269, Standard Practice for Methods to Safely Bound Behavior of Aircraft Systems Containing Complex Functions Using Run-Time Assurance.
12. S. Shalev-Shwartz, S. Shammah, A. Shashua, "On a Formal Model of Safe and Scalable Self-driving Cars," arXiv:1708.06374, 2017.
13. CARLA RSS sensor (Linux builds only): https://carla.readthedocs.io/en/0.9.16/adv_rss/
14. Free QNX SDP 8.0 licence for non-commercial use: https://qnx.com/getqnx
15. QNX Quick Start Target Image for Raspberry Pi: https://www.qnx.com/developers/docs/qnxeverywhere/com.qnx.doc.target_images/topic/qsti/intro.html
16. H. B. Pacejka, Tire and Vehicle Dynamics, 3rd ed., Butterworth-Heinemann, 2012.
