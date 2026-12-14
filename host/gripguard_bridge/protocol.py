"""GG_INPUT_V1 / GG_OUTPUT_V1 wire format - Python side (mirror of qnx/src/protocol.cpp).

Big-endian, IEEE-754 float32, explicit layout. See docs/protocol.md.
The C++ tests check these bytes against test_vectors/protocol_vectors.txt.
"""
from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass, field
from typing import List

MAGIC = b"GGRD"
VERSION = 1
MSG_INPUT = 1
MSG_OUTPUT = 2
MAX_PREVIEW = 16

HEADER = struct.Struct(">4sBBHIQQHH")                     # 32 bytes
INPUT_PAYLOAD = struct.Struct(">I5f3f4f4f4f3fB3xf16f")    # 168 bytes
OUTPUT_PAYLOAD = struct.Struct(">IBBBBI3f4f2f4I")         # 64 bytes
CRC = struct.Struct(">I")
INPUT_SIZE = HEADER.size + INPUT_PAYLOAD.size + CRC.size   # 204
OUTPUT_SIZE = HEADER.size + OUTPUT_PAYLOAD.size + CRC.size  # 100
assert HEADER.size == 32 and INPUT_PAYLOAD.size == 168 and OUTPUT_PAYLOAD.size == 64

# input validity bits
V_WHEEL_SLIP_RATIO = 1 << 0
V_WHEEL_SLIP_ANGLE = 1 << 1
V_WHEEL_OMEGA = 1 << 2
V_PREVIEW = 1 << 3
V_RAIN = 1 << 4
V_OUTSIDE_TEMP = 1 << 5
V_ORACLE_MU = 1 << 31  # evaluation only

# output flags
F_ORACLE_MODE = 1 << 0
F_LOCKSTEP = 1 << 1
F_WHEEL_DATA_USED = 1 << 2

DECISIONS = ["APPROVE", "CONSTRAIN", "REJECT", "MINIMUM_RISK"]
STATES = ["INITIALIZING", "NORMAL", "LIMITED", "DEGRADED", "MINIMUM_RISK", "RECOVERY", "FAULT_LATCHED"]
EVIDENCE = ["PRIOR", "PROVEN", "SLIP_LIMITED", "FALLBACK", "ORACLE"]
REASONS = [
    "OK_WITHIN_ENVELOPE", "GRIP_MARGIN_LOW", "COMBINED_DEMAND_EXCEEDED", "LOW_ESTIMATOR_CONFIDENCE",
    "STALE_TELEMETRY", "INVALID_TELEMETRY", "BAD_PACKET_CRC", "OUT_OF_ORDER_PACKET",
    "COMMAND_OUT_OF_RANGE", "MODEL_PARAMETER_INVALID", "NO_FEASIBLE_COMMAND", "RECOVERY_IN_PROGRESS",
    "INTERNAL_FAULT", "PREVIEW_SPEED_EXCEEDED", "ACTUATION_MISMATCH", "GROUND_TRUTH_FIELD_REJECTED",
    "CONTEXT_PRIOR_LOWERED", "SLIP_EVIDENCE", "RATE_LIMITED", "PEER_PROCESS_LOST", "AUTH_FAILED",
]
REASON_BIT = {name: 1 << i for i, name in enumerate(REASONS)}


def reasons_to_names(bits: int) -> List[str]:
    return [name for i, name in enumerate(REASONS) if bits & (1 << i)]


class ProtocolError(ValueError):
    pass


@dataclass
class InputPacket:
    seq: int = 0
    sim_time_ns: int = 0
    mono_time_ns: int = 0
    flags: int = 0
    validity: int = 0
    speed_mps: float = 0.0
    accel_x_mps2: float = 0.0
    accel_y_mps2: float = 0.0
    yaw_rate_rps: float = 0.0
    steer_meas_rad: float = 0.0
    req_target_speed_mps: float = 0.0
    req_accel_mps2: float = 0.0
    req_steer_rad: float = 0.0
    wheel_slip_ratio: List[float] = field(default_factory=lambda: [0.0] * 4)
    wheel_slip_angle_rad: List[float] = field(default_factory=lambda: [0.0] * 4)
    wheel_omega_rps: List[float] = field(default_factory=lambda: [0.0] * 4)
    rain_level: float = 0.0
    outside_temp_c: float = 0.0
    oracle_mu: float = 0.0
    preview_count: int = 0
    preview_ds_m: float = 0.0
    preview_curvature: List[float] = field(default_factory=lambda: [0.0] * MAX_PREVIEW)


@dataclass
class OutputPacket:
    seq: int = 0
    sim_time_ns: int = 0
    mono_time_ns: int = 0
    flags: int = 0
    source_seq: int = 0
    decision: int = 2
    state: int = 0
    evidence: int = 0
    out_flags: int = 0
    reasons: int = 0
    auth_accel_mps2: float = 0.0
    auth_steer_rad: float = 0.0
    advisory_speed_mps: float = 0.0
    mu_est: float = 0.0
    mu_safe: float = 0.0
    confidence: float = 0.0
    demand_ratio: float = 0.0
    mu_proven: float = 0.0
    preview_speed_limit_mps: float = 0.0
    cycle_exec_us: int = 0
    input_age_us: int = 0
    missed_deadlines: int = 0
    packets_rejected: int = 0

    @property
    def decision_name(self) -> str:
        return DECISIONS[self.decision] if self.decision < len(DECISIONS) else "?"

    @property
    def state_name(self) -> str:
        return STATES[self.state] if self.state < len(STATES) else "?"

    @property
    def evidence_name(self) -> str:
        return EVIDENCE[self.evidence] if self.evidence < len(EVIDENCE) else "?"

    @property
    def reason_names(self) -> List[str]:
        return reasons_to_names(self.reasons)


def _header(msg_type: int, flags: int, seq: int, sim_ns: int, mono_ns: int, payload_len: int) -> bytes:
    return HEADER.pack(MAGIC, VERSION, msg_type, flags & 0xFFFF, seq & 0xFFFFFFFF,
                       sim_ns & 0xFFFFFFFFFFFFFFFF, mono_ns & 0xFFFFFFFFFFFFFFFF, payload_len, 0)


def _seal(body: bytes) -> bytes:
    return body + CRC.pack(zlib.crc32(body) & 0xFFFFFFFF)


def encode_input(p: InputPacket) -> bytes:
    if len(p.preview_curvature) != MAX_PREVIEW:
        raise ProtocolError("preview_curvature must have 16 entries")
    payload = INPUT_PAYLOAD.pack(
        p.validity & 0xFFFFFFFF,
        p.speed_mps, p.accel_x_mps2, p.accel_y_mps2, p.yaw_rate_rps, p.steer_meas_rad,
        p.req_target_speed_mps, p.req_accel_mps2, p.req_steer_rad,
        *p.wheel_slip_ratio, *p.wheel_slip_angle_rad, *p.wheel_omega_rps,
        p.rain_level, p.outside_temp_c, p.oracle_mu,
        p.preview_count, p.preview_ds_m, *p.preview_curvature)
    return _seal(_header(MSG_INPUT, p.flags, p.seq, p.sim_time_ns, p.mono_time_ns, INPUT_PAYLOAD.size) + payload)


def encode_output(o: OutputPacket) -> bytes:
    payload = OUTPUT_PAYLOAD.pack(
        o.source_seq, o.decision, o.state, o.evidence, o.out_flags, o.reasons,
        o.auth_accel_mps2, o.auth_steer_rad, o.advisory_speed_mps,
        o.mu_est, o.mu_safe, o.confidence, o.demand_ratio,
        o.mu_proven, o.preview_speed_limit_mps,
        o.cycle_exec_us, o.input_age_us, o.missed_deadlines, o.packets_rejected)
    return _seal(_header(MSG_OUTPUT, o.flags, o.seq, o.sim_time_ns, o.mono_time_ns, OUTPUT_PAYLOAD.size) + payload)


def _check(data: bytes, size: int, msg_type: int, payload_size: int):
    if len(data) != size:
        raise ProtocolError(f"bad length {len(data)}")
    if data[:4] != MAGIC:
        raise ProtocolError("bad magic")
    (crc,) = CRC.unpack_from(data, size - 4)
    if crc != zlib.crc32(data[:-4]) & 0xFFFFFFFF:
        raise ProtocolError("bad CRC")
    magic, ver, typ, flags, seq, sim_ns, mono_ns, plen, _ = HEADER.unpack_from(data, 0)
    if ver != VERSION or typ != msg_type or plen != payload_size:
        raise ProtocolError("bad header")
    return flags, seq, sim_ns, mono_ns


def decode_input(data: bytes) -> InputPacket:
    flags, seq, sim_ns, mono_ns = _check(data, INPUT_SIZE, MSG_INPUT, INPUT_PAYLOAD.size)
    v = INPUT_PAYLOAD.unpack_from(data, HEADER.size)
    return InputPacket(seq=seq, sim_time_ns=sim_ns, mono_time_ns=mono_ns, flags=flags, validity=v[0],
                       speed_mps=v[1], accel_x_mps2=v[2], accel_y_mps2=v[3], yaw_rate_rps=v[4], steer_meas_rad=v[5],
                       req_target_speed_mps=v[6], req_accel_mps2=v[7], req_steer_rad=v[8],
                       wheel_slip_ratio=list(v[9:13]), wheel_slip_angle_rad=list(v[13:17]),
                       wheel_omega_rps=list(v[17:21]), rain_level=v[21], outside_temp_c=v[22], oracle_mu=v[23],
                       preview_count=v[24], preview_ds_m=v[25], preview_curvature=list(v[26:42]))


def decode_output(data: bytes) -> OutputPacket:
    flags, seq, sim_ns, mono_ns = _check(data, OUTPUT_SIZE, MSG_OUTPUT, OUTPUT_PAYLOAD.size)
    v = OUTPUT_PAYLOAD.unpack_from(data, HEADER.size)
    return OutputPacket(seq=seq, sim_time_ns=sim_ns, mono_time_ns=mono_ns, flags=flags, source_seq=v[0],
                        decision=v[1], state=v[2], evidence=v[3], out_flags=v[4], reasons=v[5],
                        auth_accel_mps2=v[6], auth_steer_rad=v[7], advisory_speed_mps=v[8],
                        mu_est=v[9], mu_safe=v[10], confidence=v[11], demand_ratio=v[12],
                        mu_proven=v[13], preview_speed_limit_mps=v[14],
                        cycle_exec_us=v[15], input_age_us=v[16], missed_deadlines=v[17], packets_rejected=v[18])
