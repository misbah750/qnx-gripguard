// Safety state machine (proposal Section 12, SRS GG-FR-027..032, Section 8).
// Priority when several conditions hold: FAULT_LATCHED > MINIMUM_RISK > DEGRADED
// > RECOVERY > LIMITED > NORMAL.
#pragma once

#include <cstdint>

#include "gg/config.h"
#include "gg/types.h"

namespace gg {

struct SampleConditions {
    bool valid = true;              // telemetry decoded and in range
    bool sim_gap = false;           // simulation-time gap before this sample
    bool low_confidence = false;
    bool actuation_mismatch = false;
    bool constrained = false;       // governor decision was CONSTRAIN
    bool no_feasible = false;       // governor could not find any command
    bool internal_fault = false;    // non-finite output or broken invariant
};

class SafetyStateMachine {
public:
    explicit SafetyStateMachine(const Config& cfg) : cfg_(cfg) {}

    // Called for every received sample (new-data trigger). Returns the new state.
    State on_sample(const SampleConditions& c);

    // Called on the periodic timer when no fresh data exists. `stale` is true when the
    // latest valid input is older than the configured threshold.
    State on_tick(bool stale);

    // Configuration or startup self-check failed.
    void latch_fault() { state_ = State::FAULT_LATCHED; }

    State state() const { return state_; }
    uint32_t recovery_progress() const { return good_count_; }

private:
    const Config& cfg_;
    State state_ = State::INITIALIZING;
    uint32_t good_count_ = 0;     // consecutive good samples (INITIALIZING / RECOVERY)
    uint32_t approve_count_ = 0;  // consecutive approvals while LIMITED
    uint32_t invalid_count_ = 0;  // consecutive invalid samples
    uint32_t stale_ticks_ = 0;
};

}  // namespace gg
