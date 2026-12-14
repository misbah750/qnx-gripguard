// Deterministic command governor (proposal 9.2-9.6, SRS GG-FR-015..026, 047..052).
#pragma once

#include <cstdint>

#include "gg/config.h"
#include "gg/types.h"

namespace gg {

enum class GovernorMode {
    NORMAL,       // full envelope
    DEGRADED,     // envelope with positive-acceleration cap
    RECOVERY,     // reduced eta and positive-acceleration cap
    MINIMUM_RISK  // grip-aware controlled stop
};

struct GovernorInput {
    GovernorMode mode = GovernorMode::NORMAL;
    double v = 0;
    double req_accel = 0, req_steer = 0, req_target_speed = 0;
    int preview_count = 0;
    double preview_ds = 0;
    const float* preview_curvature = nullptr;
    double mu_safe = 0;
    double ay_meas = 0;  // measured lateral acceleration (m/s^2); 0 if unknown
    double dt_s = 0.02;
    bool have_prev = false;
    double prev_accel = 0, prev_steer = 0;
};

struct GovernorOutput {
    Decision decision = Decision::REJECT;
    double accel = 0, steer = 0, advisory_speed = 0;
    double A = 0;                       // envelope radius used, m/s^2
    double ax_req = 0, ay_req = 0, rho_req = 0;
    double ay_auth = 0, rho_auth = 0;
    double preview_speed_limit = 0;
    uint32_t reasons = 0;
};

// Range check of the planner request (GG-FR-005, COMMAND_OUT_OF_RANGE).
bool command_in_range(const Config& cfg, double accel, double steer, double target_speed);

GovernorOutput govern(const Config& cfg, const GovernorInput& in);

// REJECT output (GG-FR-050): previous steering clamped to the envelope, no positive acceleration.
GovernorOutput reject_output(const Config& cfg, const GovernorInput& in, uint32_t reasons);

}  // namespace gg
