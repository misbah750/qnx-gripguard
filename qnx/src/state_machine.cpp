#include "gg/state_machine.h"

namespace gg {

State SafetyStateMachine::on_sample(const SampleConditions& c) {
    if (state_ == State::FAULT_LATCHED) return state_;
    if (c.internal_fault) {
        state_ = State::FAULT_LATCHED;
        return state_;
    }
    stale_ticks_ = 0;

    if (!c.valid) {
        ++invalid_count_;
        good_count_ = 0;
        if (invalid_count_ >= uint32_t(cfg_.invalid_to_mrm_samples))
            state_ = State::MINIMUM_RISK;
        else if (state_ != State::MINIMUM_RISK && state_ != State::INITIALIZING)
            state_ = State::DEGRADED;
        return state_;
    }
    invalid_count_ = 0;

    if (c.no_feasible) {
        good_count_ = 0;
        state_ = State::MINIMUM_RISK;
        return state_;
    }

    const bool bad = c.sim_gap || c.low_confidence || c.actuation_mismatch;

    switch (state_) {
        case State::INITIALIZING:
            if (bad) {
                good_count_ = 0;
            } else if (++good_count_ >= uint32_t(cfg_.init_samples)) {
                good_count_ = 0;
                state_ = c.constrained ? State::LIMITED : State::NORMAL;
            }
            break;
        case State::NORMAL:
        case State::LIMITED:
            if (bad) {
                good_count_ = 0;
                state_ = State::DEGRADED;
            } else if (c.constrained) {
                approve_count_ = 0;
                state_ = State::LIMITED;
            } else if (state_ == State::LIMITED && ++approve_count_ >= uint32_t(cfg_.limited_exit_samples)) {
                approve_count_ = 0;
                state_ = State::NORMAL;
            }
            break;
        case State::DEGRADED:
        case State::MINIMUM_RISK:
            if (bad) {
                good_count_ = 0;
            } else {
                good_count_ = 1;
                state_ = State::RECOVERY;  // never straight to NORMAL (GG-FR-031)
            }
            break;
        case State::RECOVERY:
            if (bad) {
                good_count_ = 0;
                state_ = State::DEGRADED;
            } else if (++good_count_ >= uint32_t(cfg_.recovery_samples)) {
                good_count_ = 0;
                approve_count_ = 0;
                state_ = c.constrained ? State::LIMITED : State::NORMAL;
            }
            break;
        case State::FAULT_LATCHED:
            break;
    }
    return state_;
}

State SafetyStateMachine::on_tick(bool stale) {
    if (state_ == State::FAULT_LATCHED || !stale) return state_;
    good_count_ = 0;
    ++stale_ticks_;
    // First stale cycle: DEGRADED (minimum-risk command already issued);
    // next cycle: MINIMUM_RISK (SRS GG-NFR-004).
    if (stale_ticks_ == 1 && state_ != State::MINIMUM_RISK && state_ != State::INITIALIZING)
        state_ = State::DEGRADED;
    else
        state_ = State::MINIMUM_RISK;
    return state_;
}

}  // namespace gg
