#include "gg/types.h"

#include <cstring>

namespace gg {

const char* decision_name(Decision d) {
    switch (d) {
        case Decision::APPROVE: return "APPROVE";
        case Decision::CONSTRAIN: return "CONSTRAIN";
        case Decision::REJECT: return "REJECT";
        case Decision::MINIMUM_RISK: return "MINIMUM_RISK";
    }
    return "?";
}

const char* state_name(State s) {
    switch (s) {
        case State::INITIALIZING: return "INITIALIZING";
        case State::NORMAL: return "NORMAL";
        case State::LIMITED: return "LIMITED";
        case State::DEGRADED: return "DEGRADED";
        case State::MINIMUM_RISK: return "MINIMUM_RISK";
        case State::RECOVERY: return "RECOVERY";
        case State::FAULT_LATCHED: return "FAULT_LATCHED";
    }
    return "?";
}

const char* evidence_name(Evidence e) {
    switch (e) {
        case Evidence::PRIOR: return "PRIOR";
        case Evidence::PROVEN: return "PROVEN";
        case Evidence::SLIP_LIMITED: return "SLIP_LIMITED";
        case Evidence::FALLBACK: return "FALLBACK";
        case Evidence::ORACLE: return "ORACLE";
    }
    return "?";
}

const char* reasons_to_string(uint32_t bits, char* buf, size_t len) {
    static const char* const names[] = {
        "OK_WITHIN_ENVELOPE", "GRIP_MARGIN_LOW", "COMBINED_DEMAND_EXCEEDED", "LOW_ESTIMATOR_CONFIDENCE",
        "STALE_TELEMETRY", "INVALID_TELEMETRY", "BAD_PACKET_CRC", "OUT_OF_ORDER_PACKET",
        "COMMAND_OUT_OF_RANGE", "MODEL_PARAMETER_INVALID", "NO_FEASIBLE_COMMAND", "RECOVERY_IN_PROGRESS",
        "INTERNAL_FAULT", "PREVIEW_SPEED_EXCEEDED", "ACTUATION_MISMATCH", "GROUND_TRUTH_FIELD_REJECTED",
        "CONTEXT_PRIOR_LOWERED", "SLIP_EVIDENCE", "RATE_LIMITED", "PEER_PROCESS_LOST", "AUTH_FAILED"};
    if (len == 0) return buf;
    buf[0] = '\0';
    size_t used = 0;
    for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); ++i) {
        if (!(bits & (1u << i))) continue;
        size_t n = std::strlen(names[i]);
        if (used + n + 2 > len) break;
        if (used) buf[used++] = '|';
        std::memcpy(buf + used, names[i], n);
        used += n;
        buf[used] = '\0';
    }
    return buf;
}

const char* u64_to_dec(uint64_t v, char* buf) {
    char tmp[21];
    int n = 0;
    do {
        tmp[n++] = char('0' + v % 10u);
        v /= 10u;
    } while (v != 0);
    for (int i = 0; i < n; ++i) buf[i] = tmp[n - 1 - i];
    buf[n] = '\0';
    return buf;
}

}  // namespace gg
