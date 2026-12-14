// Shared enums, reason codes and constants for QNX GripGuard.
// Portable C++14: no OS headers here.
#pragma once

#include <cstddef>
#include <cstdint>

namespace gg {

constexpr double kG = 9.80665;       // standard gravity, m/s^2
constexpr int kMaxPreview = 16;      // look-ahead points carried by the protocol
constexpr int kWheels = 4;

enum class Decision : uint8_t { APPROVE = 0, CONSTRAIN = 1, REJECT = 2, MINIMUM_RISK = 3 };

enum class State : uint8_t {
    INITIALIZING = 0,
    NORMAL = 1,
    LIMITED = 2,
    DEGRADED = 3,
    MINIMUM_RISK = 4,
    RECOVERY = 5,
    FAULT_LATCHED = 6
};

// Which term of the evidence ladder sets mu_safe.
enum class Evidence : uint8_t { PRIOR = 0, PROVEN = 1, SLIP_LIMITED = 2, FALLBACK = 3, ORACLE = 4 };

// Reason-code bitmask (SRS 7.3). Bit positions are part of the wire protocol.
namespace reason {
enum : uint32_t {
    OK_WITHIN_ENVELOPE = 1u << 0,
    GRIP_MARGIN_LOW = 1u << 1,
    COMBINED_DEMAND_EXCEEDED = 1u << 2,
    LOW_ESTIMATOR_CONFIDENCE = 1u << 3,
    STALE_TELEMETRY = 1u << 4,
    INVALID_TELEMETRY = 1u << 5,
    BAD_PACKET_CRC = 1u << 6,
    OUT_OF_ORDER_PACKET = 1u << 7,
    COMMAND_OUT_OF_RANGE = 1u << 8,
    MODEL_PARAMETER_INVALID = 1u << 9,
    NO_FEASIBLE_COMMAND = 1u << 10,
    RECOVERY_IN_PROGRESS = 1u << 11,
    INTERNAL_FAULT = 1u << 12,
    PREVIEW_SPEED_EXCEEDED = 1u << 13,
    ACTUATION_MISMATCH = 1u << 14,
    GROUND_TRUTH_FIELD_REJECTED = 1u << 15,
    CONTEXT_PRIOR_LOWERED = 1u << 16,
    SLIP_EVIDENCE = 1u << 17,
    RATE_LIMITED = 1u << 18,
    PEER_PROCESS_LOST = 1u << 19,  // reserved: multi-process stretch build
    AUTH_FAILED = 1u << 20         // reserved: HMAC stretch build
};
}  // namespace reason

const char* decision_name(Decision d);
const char* state_name(State s);
const char* evidence_name(Evidence e);

// Writes "NAME|NAME|..." into buf (always NUL-terminated). Returns buf.
const char* reasons_to_string(uint32_t bits, char* buf, size_t len);

// Writes v in decimal; returns buf. buf needs 21 bytes. (Avoids %llu, unsupported by some C runtimes.)
const char* u64_to_dec(uint64_t v, char* buf);

inline bool is_finite(double x) { return x == x && x - x == 0.0; }

inline double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

}  // namespace gg
