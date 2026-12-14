// Evidence-ladder grip estimator (proposal 8.5, SRS GG-FR-008..014, 043..046).
#pragma once

#include <cstdint>

#include "gg/config.h"
#include "gg/types.h"

namespace gg {

struct EstimatorInput {
    double dt_s = 0.02;
    double v = 0, ax = 0, ay = 0, yaw_rate = 0, steer_meas = 0;
    bool slip_ratio_valid = false, slip_angle_valid = false;
    double slip_ratio[kWheels] = {0, 0, 0, 0};
    double slip_angle[kWheels] = {0, 0, 0, 0};
    bool rain_valid = false, temp_valid = false;
    double rain_level = 0, outside_temp_c = 0;
    double prev_auth_accel = 0;  // what Guardian authorized in the previous cycle
    bool have_prev_auth = false;
    bool oracle_valid = false;   // evaluation-oracle mode only
    double oracle_mu = 0;
};

struct GripEstimate {
    double mu_prior = 0, mu_proven = 0, mu_ceiling = 0;
    double mu_est = 0;     // ladder result before the confidence fallback
    double mu_safe = 0;    // value the governor must use
    double confidence = 0; // signal quality and consistency, 0..1
    double utilization = 0;
    double ay_filtered = 0;  // measured lateral acceleration after the signal filter
    Evidence evidence = Evidence::PRIOR;
    bool slip_evidence = false;
    bool wheel_data_used = false;
    uint32_t reasons = 0;
};

class GripEstimator {
public:
    explicit GripEstimator(const Config& cfg) : cfg_(cfg) { reset(); }
    void reset();
    GripEstimate update(const EstimatorInput& in);
    const GripEstimate& last() const { return last_; }

private:
    static constexpr int kHistory = 16;  // bounded utilization history (~0.3 s at 50 Hz)

    const Config& cfg_;
    bool primed_ = false;
    double ax_f_ = 0, ay_f_ = 0, r_f_ = 0, r_ref_f_ = 0;
    double a_model_ = 0;  // authorized acceleration passed through the expected response lag
    double mu_proven_ = 0, mu_ceiling_ = 0;
    double conf_ = 1.0;
    int slip_count_ = 0;
    bool in_episode_ = false;   // a slip episode is in progress
    double episode_peak_ = 0.0; // highest utilization seen in the current episode
    double util_raw_prev_ = 0.0;
    double util_hist_[kHistory] = {};
    int hist_pos_ = 0;
    GripEstimate last_;
};

}  // namespace gg
