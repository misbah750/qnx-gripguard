// Portable Guardian core: ties validation results, estimator, governor, monitor
// and state machine together. No OS calls, no allocation after construction.
// The QNX runtime (main_qnx.cpp) and the host runtime (main_host.cpp) both drive it.
#pragma once

#include <cstddef>
#include <cstdint>

#include "gg/config.h"
#include "gg/estimator.h"
#include "gg/governor.h"
#include "gg/monitor.h"
#include "gg/protocol.h"
#include "gg/state_machine.h"
#include "gg/validator.h"

namespace gg {

// One row of the decision log (GG-FR-033, GG-FR-055). Plain data: safe to copy
// through a lock-free ring buffer to the logger thread.
struct DecisionRecord {
    uint64_t mono_ns = 0, sim_time_ns = 0;
    uint32_t source_seq = 0, out_seq = 0, reasons = 0, exec_us = 0, age_us = 0;
    uint8_t decision = 0, state = 0, evidence = 0, trigger = 0;  // trigger: 0 data, 1 timer
    float v = 0, ax_meas = 0, ay_meas = 0, yaw_rate = 0, steer_meas = 0;
    float req_accel = 0, req_steer = 0, req_speed = 0, ay_req = 0;
    float auth_accel = 0, auth_steer = 0, ay_auth = 0, advisory_speed = 0;
    float mu_prior = 0, mu_proven = 0, mu_ceiling = 0, mu_est = 0, mu_safe = 0, confidence = 0;
    float envelope = 0, rho_req = 0, rho_auth = 0, preview_limit = 0;
};

const char* decision_record_csv_header();
int decision_record_to_csv(const DecisionRecord& r, char* buf, size_t len);

class Guardian {
public:
    Guardian(const Config& cfg, bool oracle_mode);

    // Safety-cycle step for a received sample. `action` is PUBLISH or REPLY_REJECT.
    // Fills `out` (always sent) and `rec`. The caller sets out.cycle_exec_us and encodes.
    void decide(const Snapshot& snap, RxAction action, uint32_t rx_reasons, uint64_t now_ns, OutputPacket& out,
                DecisionRecord& rec);

    // Timer step. Returns true when an output must be sent (stale input handling).
    bool tick(uint64_t now_ns, OutputPacket& out, DecisionRecord& rec);

    // Startup self-check failure or unrecoverable error.
    void latch_fault() { sm_.latch_fault(); }

    // Final output for a controlled shutdown (GG-FR-040). Returns false if no peer yet.
    bool shutdown_output(uint64_t now_ns, OutputPacket& out);

    State state() const { return sm_.state(); }
    bool has_data() const { return have_data_; }
    const GripEstimate& estimate() const { return est_.last(); }

private:
    void fill_output(const GovernorOutput& g, uint32_t reasons, uint32_t source_seq, uint64_t sim_ns, uint64_t now_ns,
                     uint32_t age_us, OutputPacket& out);
    void fill_record(const GovernorOutput& g, const OutputPacket& out, uint8_t trigger, DecisionRecord& rec);

    const Config& cfg_;
    bool oracle_mode_;
    GripEstimator est_;
    SafetyStateMachine sm_;
    ActuationMonitor act_;

    bool have_data_ = false;
    Snapshot last_;
    uint64_t last_sim_ns_ = 0;
    bool have_prev_auth_ = false;
    double prev_accel_ = 0, prev_steer_ = 0;
    uint32_t out_seq_ = 0;
    uint32_t packets_rejected_ = 0;
};

}  // namespace gg
