# Wire protocol (GG_INPUT_V1 / GG_OUTPUT_V1)

UDP, one packet per datagram. All fields are **big-endian**; floats are IEEE-754 binary32.
Both ends serialize field by field (C++: `qnx/src/protocol.cpp`; Python:
`host/gripguard_bridge/protocol.py`); structs are never copied onto the wire.
Shared test vectors in `test_vectors/protocol_vectors.txt` are checked by both test suites.

## Header (32 bytes) - Python `>4sBBHIQQHH`

| Offset | Type | Field |
|---:|---|---|
| 0 | char[4] | magic `GGRD` |
| 4 | u8 | version = 1 |
| 5 | u8 | msg_type: 1 input, 2 output |
| 6 | u16 | flags (reserved, 0) |
| 8 | u32 | seq: newer-than check uses 32-bit serial-number arithmetic |
| 12 | u64 | sim_time_ns: simulation time; used for the simulation-time gap check |
| 20 | u64 | mono_time_ns: sender's monotonic clock (diagnostic only; clocks are not shared) |
| 28 | u16 | payload_len: 168 for input, 64 for output |
| 30 | u16 | reserved |

The packet ends with a **CRC-32/IEEE** (`zlib.crc32`) over header + payload, as u32.
Input packet: 32 + 168 + 4 = **204 bytes**. Output packet: 32 + 64 + 4 = **100 bytes**.
Any other length is rejected before decoding.

## Input payload (168 bytes) - `>I5f3f4f4f4f3fB3xf16f`

| Field | Unit | Notes |
|---|---|---|
| validity | bit set | bit 0 wheel slip ratio, 1 wheel slip angle, 2 wheel speed, 3 preview, 4 rain, 5 outside temperature, 31 oracle μ |
| speed_mps, accel_x_mps2, accel_y_mps2, yaw_rate_rps, steer_meas_rad | SI | ISO vehicle frame: x forward, y left, yaw counter-clockwise positive; steering is road-wheel angle |
| req_target_speed_mps, req_accel_mps2, req_steer_rad | SI | planner request; acceleration is the longitudinal command, speed is informational |
| wheel_slip_ratio[4], wheel_slip_angle_rad[4], wheel_omega_rps[4] | -, rad, rad/s | FL, FR, RL, RR; used only when their validity bit is set |
| rain_level | 0-1 | context: may only lower the grip prior |
| outside_temp_c | °C | context: may only lower the grip prior |
| oracle_mu | - | **evaluation only**: rejected (`GROUND_TRUTH_FIELD_REJECTED`) unless the Guardian runs with `--oracle` |
| preview_count | u8 + 3 pad | 0-16 |
| preview_ds_m | m | spacing; point i is at (i+1)·ds ahead |
| preview_curvature[16] | 1/m | curvature of the planned path, signed |

## Output payload (64 bytes) - `>IBBBBI3f4f2f4I`

| Field | Notes |
|---|---|
| source_seq | seq of the input this decision was derived from; a timer-triggered output repeats the last accepted input's seq (its own header seq still increments) |
| decision | 0 APPROVE, 1 CONSTRAIN, 2 REJECT, 3 MINIMUM_RISK |
| state | 0 INITIALIZING, 1 NORMAL, 2 LIMITED, 3 DEGRADED, 4 MINIMUM_RISK, 5 RECOVERY, 6 FAULT_LATCHED |
| evidence | 0 PRIOR, 1 PROVEN, 2 SLIP_LIMITED, 3 FALLBACK, 4 ORACLE |
| out_flags | bit 0 oracle mode, 1 lockstep, 2 wheel data used |
| reasons | bit set, below |
| auth_accel_mps2, auth_steer_rad | the authorized command: **one** longitudinal value plus road-wheel steering |
| advisory_speed_mps | advisory only; never a second longitudinal command |
| mu_est, mu_safe, confidence, demand_ratio | estimator and envelope state |
| mu_proven, preview_speed_limit_mps | evidence-ladder lower bound; tightest look-ahead speed |
| cycle_exec_us, input_age_us, missed_deadlines, packets_rejected | timing and health counters |

## Reason bits

| Bit | Name | Bit | Name |
|---:|---|---:|---|
| 0 | OK_WITHIN_ENVELOPE | 11 | RECOVERY_IN_PROGRESS |
| 1 | GRIP_MARGIN_LOW | 12 | INTERNAL_FAULT |
| 2 | COMBINED_DEMAND_EXCEEDED | 13 | PREVIEW_SPEED_EXCEEDED |
| 3 | LOW_ESTIMATOR_CONFIDENCE | 14 | ACTUATION_MISMATCH |
| 4 | STALE_TELEMETRY | 15 | GROUND_TRUTH_FIELD_REJECTED |
| 5 | INVALID_TELEMETRY | 16 | CONTEXT_PRIOR_LOWERED |
| 6 | BAD_PACKET_CRC | 17 | SLIP_EVIDENCE |
| 7 | OUT_OF_ORDER_PACKET | 18 | RATE_LIMITED |
| 8 | COMMAND_OUT_OF_RANGE | 19 | PEER_PROCESS_LOST (reserved, multi-process build) |
| 9 | MODEL_PARAMETER_INVALID | 20 | AUTH_FAILED (reserved, HMAC build) |
| 10 | NO_FEASIBLE_COMMAND | | |

## REJECT and timer outputs

When an input is rejected, an output packet is still sent. It carries the previous authorized steering, clamped to the envelope, and no positive acceleration.

When the timer fires and no fresh data has arrived, an output is also sent. It carries the minimum-risk command and reason `STALE_TELEMETRY`.

The host bridge has its own fallback. If it receives nothing for 150 ms, it brakes at −2 m/s² and holds the steering.

There is no authentication in version 1. The CRC detects corruption, not tampering. Bit 20 is reserved for an HMAC build.
