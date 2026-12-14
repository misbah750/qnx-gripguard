# Grip estimator: the evidence ladder

Source: `qnx/src/estimator.cpp`. Parameters: `qnx/config/gripguard.conf` (values below are the defaults).

Grip (μ) is only observable when the tires work near their limit. In ordinary driving there
is little to learn from, so the estimator keeps three separate values and reports which one
is in charge.

| Term | Meaning | Rule |
|---|---|---|
| **μ_prior** | Grip assumed with no evidence | 0.50. Context can only **lower** it: rain ≥ 0.3 → 0.35; outside temperature below 3 °C → 0.20. Reason `CONTEXT_PRIOR_LOWERED`. |
| **μ_proven** | Grip the car has already used without slipping | While there is no slip evidence and v > 2 m/s: μ_proven ← max(μ_proven, utilization − 0.03). Decays toward μ_floor with distance (half-distance 50 m), because the road ahead may differ. |
| **μ_ceiling** | Grip at which sliding was seen | Set by a slip episode (below). Cuts μ_proven to itself. Relaxes upward with distance, **multiplicatively**: it at most doubles every 250 m. |

\[
\mu_{safe}=\mathrm{clamp}\big(\min(\mu_{ceiling},\ \max(\mu_{proven},\ \mu_{prior})),\ 0.05,\ 1.2\big)
\]

**Evidence source** reported in every output:
- **PRIOR** - neither of the others is in charge.
- **PROVEN** - μ_proven ≥ μ_prior.
- **SLIP_LIMITED** - the ceiling is in charge.
- **FALLBACK** - confidence < 0.6. μ_safe is then limited to 0.25 and reason `LOW_ESTIMATOR_CONFIDENCE` is set.
- **ORACLE** - evaluation baseline only.

## Utilization

Utilization is the combined acceleration √(a_x² + a_y²)/g. It is calculated in two ways:

- **Filtered** (τ = 0.05 s). Feeds μ_proven. The filter lag makes this the conservative choice.
- **Raw, two-sample minimum** (no lag). Feeds the slip ceiling. The minimum removes single-sample spikes. A filter would smear the higher grip from just before a sudden grip drop into the first samples on the new surface.

## Slip evidence

One sample counts as evidence if **any** of these holds:

1. **Yaw residual.** The measured yaw rate differs from a linear-bicycle reference, r_ref = v·δ/(L + K·v²), lagged by τ = 0.12 s. Both of these must hold:
   - the residual exceeds 35 % of |r_ref|;
   - the residual exceeds 0.04 rad/s.

   The check runs only above 4 m/s and when |r_ref| > 0.04 rad/s. The absolute floor stops filter lag at low yaw rates from looking like slip.
2. **Wheel slip ratio** > 0.10 on any wheel. Used only when the validity bit says the simulator provides it.
3. **Wheel slip angle** > 0.07 rad on any wheel. Same condition.
4. **Longitudinal shortfall.** The authorized acceleration is passed through a first-order actuator model (τ = 0.25 s). If the measured acceleration falls short of that model by more than max(0.7 m/s², 40 %), the sample counts. This runs only above 2 m/s and when |model| > 1 m/s². Only *under*-delivery counts; going faster downhill is not evidence of low grip.

A counter rises by one with each evidence sample and falls by one without one. Slip is
declared at **4** (`slip_persist_samples`).

## Slip episode

- **Start.** The episode peak is the highest raw utilization within the last 4 samples. That is the persistence window, so older samples from a grippier surface are excluded.
- **During the episode.** The peak can only rise. μ_ceiling = peak × 1.05, and it does **not** relax with distance. The driver easing off must not drive the ceiling down, and the ceiling must not creep up while the car is still sliding.
- **End.** The episode ends when the counter has fallen back to 0. From then on the ceiling relaxes multiplicatively.
- **Afterwards.** New proof of more grip raises the ceiling at once: if μ_proven rises above it, the ceiling follows.

## Confidence

Confidence is based on how well the lateral acceleration agrees with speed × yaw rate:

- **Above 3 m/s,** a residual above 1.5 m/s² lowers the target. It reaches −0.7 at 4.5 m/s².
- **Above 45 m/s** (outside the calibrated range), the target is halved.

Confidence follows its target with a time constant of 0.3 s.

## Why each rule exists

Each rule fixes a failure that appeared in closed-loop runs. The run notes are kept in the project history.

| Rule | Failure it fixes |
|---|---|
| Episode peak instead of "utilization when detected" | The ceiling collapsed to the floor during short transients. |
| Lag-aware shortfall, plus a bumpless start in the Guardian | Normal actuator lag read as slip, which caused braking, which caused more "slip": a loop. |
| Ceiling held during an episode | The ceiling relaxed while the car was still sliding. |
| Raw two-sample minimum over the persistence window | On a sudden grip drop, dry-road samples set an optimistic ceiling. |
| Absolute yaw floor | False slip at low yaw rates, caused by reference filter lag. |
| Multiplicative relaxation, 250 m doubling | The old gap-based rule let a 0.10 ceiling reach 0.23 within 15 m. |

## Known limitation

A sudden low-grip patch with no context signal can only be detected after slip begins. In
the black-ice scenario, the run without wheel data saw a single shortfall episode near the
start of the ice. The ceiling then relaxed from 0.11 to 0.21 over 235 m with no new
excitation. Inside the curve the yaw residual stayed at 15–25 %, below the threshold, so no
new evidence came, and the car lost control at the curve exit. With wheel-slip data the
same scenario completes. Ways to close this gap are wheel-speed data, active probing
(proposal §8.6) or slower relaxation. Each trades some availability for safety; see
`limitations.md`.
