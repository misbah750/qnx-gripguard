#include "gg/estimator.h"

#include <cmath>

namespace gg {

void GripEstimator::reset() {
    primed_ = false;
    ax_f_ = ay_f_ = r_f_ = r_ref_f_ = a_model_ = 0.0;
    mu_proven_ = cfg_.mu_floor;
    mu_ceiling_ = cfg_.mu_max;
    conf_ = 1.0;
    slip_count_ = 0;
    in_episode_ = false;
    episode_peak_ = 0.0;
    util_raw_prev_ = 0.0;
    for (double& u : util_hist_) u = 0.0;
    hist_pos_ = 0;
    last_ = GripEstimate();
}

GripEstimate GripEstimator::update(const EstimatorInput& in) {
    GripEstimate out;
    const double dt = clampd(in.dt_s, 0.0, 0.2);
    const double v = in.v > 0.0 ? in.v : 0.0;

    // 1. Low-pass filter the measured signals (bounded state, fixed cost).
    const double a = cfg_.signal_filter_tau_s > 0 ? dt / (cfg_.signal_filter_tau_s + dt) : 1.0;
    if (!primed_) {
        ax_f_ = in.ax;
        ay_f_ = in.ay;
        r_f_ = in.yaw_rate;
    } else {
        ax_f_ += a * (in.ax - ax_f_);
        ay_f_ += a * (in.ay - ay_f_);
        r_f_ += a * (in.yaw_rate - r_f_);
    }

    // 2. Decay the proven bound and relax the ceiling with distance travelled.
    const double ds = v * dt;
    const double fp = std::pow(2.0, -ds / cfg_.proven_half_distance_m);
    // Multiplicative relaxation: evidence of low grip expires at the same relative rate whatever
    // its level (a gap-based rule would let a 0.10 ceiling reach 0.23 within 15 m).
    const double fc = std::pow(2.0, ds / cfg_.ceiling_doubling_distance_m);
    mu_proven_ = cfg_.mu_floor + (mu_proven_ - cfg_.mu_floor) * fp;
    mu_ceiling_ = mu_ceiling_ * fc < cfg_.mu_max ? mu_ceiling_ * fc : cfg_.mu_max;

    // 3. Utilization actually achieved. The filtered value feeds the proven bound (conservative);
    //    the slip ceiling uses unfiltered samples through a two-sample minimum, which removes
    //    single-sample spikes without the filter lag that would smear a higher-grip surface
    //    into the first samples after a sudden grip drop.
    const double util = std::sqrt(ax_f_ * ax_f_ + ay_f_ * ay_f_) / kG;
    const double util_raw = std::sqrt(in.ax * in.ax + in.ay * in.ay) / kG;
    const double util_robust = primed_ && util_raw_prev_ < util_raw ? util_raw_prev_ : util_raw;
    util_raw_prev_ = util_raw;
    util_hist_[hist_pos_] = util_robust;
    hist_pos_ = (hist_pos_ + 1) % kHistory;
    out.utilization = util;
    out.ay_filtered = ay_f_;

    // 4. Slip evidence.
    bool evidence_now = false;
    // 4a. Yaw-rate residual against a linear bicycle reference (lagged like the vehicle).
    const double r_ref = v * in.steer_meas / (cfg_.wheelbase_m + cfg_.understeer_gradient * v * v);
    const double ay_lag = cfg_.yaw_ref_tau_s > 0 ? dt / (cfg_.yaw_ref_tau_s + dt) : 1.0;
    r_ref_f_ = primed_ ? r_ref_f_ + ay_lag * (r_ref - r_ref_f_) : r_ref;
    // Relative AND absolute: at small yaw rates a relative test alone reacts to filter lag.
    if (v > cfg_.slip_yaw_min_speed && std::fabs(r_ref_f_) > cfg_.slip_yaw_min_rate) {
        const double resid = std::fabs(r_f_ - r_ref_f_);
        if (resid > cfg_.slip_yaw_residual_rel * std::fabs(r_ref_f_) && resid > cfg_.slip_yaw_min_rate)
            evidence_now = true;
    }
    // 4b. Wheel slip, only when the simulator actually provides it.
    if (in.slip_ratio_valid) {
        out.wheel_data_used = true;
        for (double s : in.slip_ratio)
            if (std::fabs(s) > cfg_.slip_ratio_threshold) evidence_now = true;
    }
    if (in.slip_angle_valid) {
        out.wheel_data_used = true;
        for (double s : in.slip_angle)
            if (std::fabs(s) > cfg_.slip_angle_threshold_rad) evidence_now = true;
    }
    // 4c. Longitudinal shortfall: the vehicle achieves clearly less acceleration or braking than
    //     was authorized, after allowing for the normal response lag (a saturated tyre cannot
    //     deliver it). Over-delivery is not evidence of low grip.
    if (in.have_prev_auth) {
        const double la = cfg_.accel_response_tau_s > 0 ? dt / (cfg_.accel_response_tau_s + dt) : 1.0;
        a_model_ = primed_ ? a_model_ + la * (in.prev_auth_accel - a_model_) : ax_f_;
        if (v > 2.0 && std::fabs(a_model_) > 1.0) {
            const double tol = std::fmax(cfg_.accel_shortfall_mps2, 0.4 * std::fabs(a_model_));
            const double shortfall = a_model_ > 0 ? a_model_ - ax_f_ : ax_f_ - a_model_;
            if (shortfall > tol) evidence_now = true;
        }
    } else {
        a_model_ = ax_f_;
    }
    slip_count_ = evidence_now ? slip_count_ + 1 : (slip_count_ > 0 ? slip_count_ - 1 : 0);
    const bool slip = slip_count_ >= int(cfg_.slip_persist_samples);
    if (slip_count_ == 0) in_episode_ = false;  // episode over once the evidence has fully cleared
    out.slip_evidence = slip;

    // 5. Update the ladder.
    if (slip) {
        // The friction mobilised when the slip appeared is the evidence. Within one episode the
        // ceiling follows the episode's highest utilization: it must not keep falling because the
        // driver (or the governor) has since eased off.
        // While the evidence is active the ceiling does not relax with distance.
        if (!in_episode_) {
            // Start of an episode: use only the samples inside the persistence window. Older
            // samples may come from a higher-grip surface just before a sudden grip drop.
            in_episode_ = true;
            episode_peak_ = 0.0;
            const int n = int(clampd(cfg_.slip_persist_samples, 1, kHistory));
            for (int k = 0; k < n; ++k) {
                const double u = util_hist_[(hist_pos_ - 1 - k + 2 * kHistory) % kHistory];
                if (u > episode_peak_) episode_peak_ = u;
            }
        } else if (util_robust > episode_peak_) {
            episode_peak_ = util_robust;
        }
        mu_ceiling_ = clampd(episode_peak_ * (1.0 + cfg_.ceiling_margin), cfg_.mu_floor, cfg_.mu_max);
        if (mu_proven_ > mu_ceiling_) mu_proven_ = mu_ceiling_;
        out.reasons |= reason::SLIP_EVIDENCE;
    } else if (v > 2.0 && slip_count_ == 0) {
        const double proof = util - cfg_.proven_noise_margin;
        if (proof > mu_proven_) mu_proven_ = proof;
        if (mu_ceiling_ < mu_proven_) mu_ceiling_ = mu_proven_;  // newer evidence of more grip
    }

    double prior = cfg_.mu_prior;
    if (in.rain_valid && in.rain_level >= cfg_.rain_threshold && cfg_.mu_prior_wet < prior) {
        prior = cfg_.mu_prior_wet;
        out.reasons |= reason::CONTEXT_PRIOR_LOWERED;
    }
    if (in.temp_valid && in.outside_temp_c < cfg_.freezing_temp_c && cfg_.mu_prior_freezing < prior) {
        prior = cfg_.mu_prior_freezing;
        out.reasons |= reason::CONTEXT_PRIOR_LOWERED;
    }

    // 6. Confidence: signal consistency (lateral acceleration vs speed * yaw rate) and calibrated range.
    double target = 1.0;
    if (v > 3.0) {
        const double resid = std::fabs(ay_f_ - v * r_f_);
        if (resid > cfg_.consistency_tol_mps2)
            target -= clampd((resid - cfg_.consistency_tol_mps2) / (2.0 * cfg_.consistency_tol_mps2), 0.0, 1.0) * 0.7;
    }
    if (v > cfg_.calibrated_max_speed) target *= 0.5;
    const double ca = dt / (0.3 + dt);
    conf_ = primed_ ? conf_ + ca * (target - conf_) : target;

    // 7. Combine.
    const double upper = mu_proven_ > prior ? mu_proven_ : prior;
    double mu_est = mu_ceiling_ < upper ? mu_ceiling_ : upper;
    mu_est = clampd(mu_est, cfg_.mu_floor, cfg_.mu_max);
    Evidence ev = Evidence::PRIOR;
    if (mu_ceiling_ < upper)
        ev = Evidence::SLIP_LIMITED;
    else if (mu_proven_ >= prior)
        ev = Evidence::PROVEN;

    double mu_safe = mu_est;
    if (conf_ < cfg_.low_conf_threshold) {
        mu_safe = mu_est < cfg_.mu_fallback ? mu_est : cfg_.mu_fallback;
        ev = Evidence::FALLBACK;
        out.reasons |= reason::LOW_ESTIMATOR_CONFIDENCE;
    }

    if (in.oracle_valid) {  // evaluation-oracle baseline: ground truth replaces the estimate
        mu_est = mu_safe = clampd(in.oracle_mu, cfg_.mu_floor, cfg_.mu_max);
        ev = Evidence::ORACLE;
        conf_ = 1.0;
        out.reasons &= ~reason::LOW_ESTIMATOR_CONFIDENCE;
    }

    out.mu_prior = prior;
    out.mu_proven = mu_proven_;
    out.mu_ceiling = mu_ceiling_;
    out.mu_est = mu_est;
    out.mu_safe = mu_safe;
    out.confidence = conf_;
    out.evidence = ev;
    primed_ = true;
    last_ = out;
    return out;
}

}  // namespace gg
