#include "gg/governor.h"

#include <cmath>

#include "gg/envelope.h"

namespace gg {
namespace {

double sgn(double x) { return x < 0 ? -1.0 : 1.0; }

// Lateral load used for the longitudinal residual: the larger of the commanded and the
// measured lateral acceleration. At a curve exit the steering unwinds before the vehicle
// stops turning; using the command alone would hand grip that is still in use to the
// longitudinal channel.
double lateral_load(double ay_cmd, double ay_meas, double A) {
    const double l = std::fmax(std::fabs(ay_cmd), std::fabs(ay_meas));
    return l < A ? l : A;
}

// Longitudinal limits for a given lateral load. Positive acceleration only uses the
// driven wheels' share of the envelope (drive_traction_fraction).
double brake_cap(double A, double ay_load) { return env::residual_capacity(A, ay_load); }
double drive_cap(const Config& cfg, double A, double ay_load) {
    return cfg.drive_traction_fraction * env::residual_capacity(A, ay_load);
}

// Clamp (accel, steer) into the envelope of radius A at speed v. Steering first
// (lateral), then longitudinal with the residual capacity. Returns true if changed.
bool clamp_to_envelope(const Config& cfg, double v, double A, double ay_meas, double& accel, double& steer) {
    bool changed = false;
    double ay = env::lateral_accel(v, env::curvature(steer, cfg.wheelbase_m));
    if (std::fabs(ay) > A && v > env::kMinSpeed) {
        steer = env::steer_for_lateral(sgn(ay) * A, v, cfg.wheelbase_m);
        ay = env::lateral_accel(v, env::curvature(steer, cfg.wheelbase_m));
        changed = true;
    }
    const double load = lateral_load(ay, ay_meas, A);
    const double up = drive_cap(cfg, A, load), down = brake_cap(A, load);
    if (accel > up) { accel = up; changed = true; }
    if (accel < -down) { accel = -down; changed = true; }
    return changed;
}

void apply_output_limits(const Config& cfg, GovernorOutput& o) {
    o.steer = clampd(o.steer, -cfg.max_steer_rad, cfg.max_steer_rad);
    o.accel = clampd(o.accel, -cfg.max_decel_mps2, cfg.max_accel_mps2);
}

void finish(const Config& cfg, double v, GovernorOutput& o) {
    apply_output_limits(cfg, o);
    o.ay_auth = env::lateral_accel(v, env::curvature(o.steer, cfg.wheelbase_m));
    o.rho_auth = env::demand_ratio(o.accel, o.ay_auth, o.A);
}

}  // namespace

bool command_in_range(const Config& cfg, double accel, double steer, double target_speed) {
    if (!is_finite(accel) || !is_finite(steer) || !is_finite(target_speed)) return false;
    if (accel > cfg.cmd_max_accel || accel < -cfg.cmd_max_decel) return false;
    if (std::fabs(steer) > cfg.max_steer_rad) return false;
    if (target_speed < 0.0 || target_speed > cfg.cmd_max_speed) return false;
    return true;
}

GovernorOutput reject_output(const Config& cfg, const GovernorInput& in, uint32_t reasons) {
    GovernorOutput o;
    o.decision = Decision::REJECT;
    o.reasons = reasons;
    o.A = env::envelope_radius(cfg.eta, in.mu_safe);
    o.steer = in.have_prev ? in.prev_steer : 0.0;
    o.accel = in.have_prev && in.prev_accel < 0.0 ? in.prev_accel : 0.0;
    if (o.A > 0.0) clamp_to_envelope(cfg, in.v, o.A, in.ay_meas, o.accel, o.steer);
    o.advisory_speed = in.v;
    finish(cfg, in.v, o);
    return o;
}

GovernorOutput govern(const Config& cfg, const GovernorInput& in) {
    GovernorOutput o;
    const double v = in.v > 0.0 ? in.v : 0.0;
    double eta = cfg.eta;
    if (in.mode == GovernorMode::RECOVERY) eta *= cfg.recovery_eta_factor;
    o.A = env::envelope_radius(eta, in.mu_safe);
    o.ax_req = in.req_accel;
    o.ay_req = env::lateral_accel(v, env::curvature(in.req_steer, cfg.wheelbase_m));
    o.rho_req = env::demand_ratio(o.ax_req, o.ay_req, o.A);

    if (!(o.A > 0.0) || !is_finite(o.A)) {
        // Invalid model parameter: never approve (GG-FR-020); fall through to a stop
        // with the fallback grip, which is validated at startup.
        o.reasons |= reason::MODEL_PARAMETER_INVALID | reason::NO_FEASIBLE_COMMAND;
        o.A = env::envelope_radius(cfg.eta, cfg.mu_fallback);
        o.decision = Decision::MINIMUM_RISK;
        o.steer = in.have_prev ? in.prev_steer : 0.0;
        o.accel = 0.0;
        clamp_to_envelope(cfg, v, o.A, in.ay_meas, o.accel, o.steer);
        const double ay = env::lateral_accel(v, env::curvature(o.steer, cfg.wheelbase_m));
        o.accel = v > 0.1 ? -env::mrm_decel(o.A, lateral_load(ay, in.ay_meas, o.A), cfg.mrm_decel_max) : 0.0;
        finish(cfg, v, o);
        return o;
    }

    if (in.mode == GovernorMode::MINIMUM_RISK) {
        // Hold the lane: keep the previous steering, but inside the envelope; brake
        // with what the tires can still give (GG-FR-052).
        o.decision = Decision::MINIMUM_RISK;
        o.steer = in.have_prev ? in.prev_steer : 0.0;
        o.accel = 0.0;
        clamp_to_envelope(cfg, v, o.A, in.ay_meas, o.accel, o.steer);
        const double ay = env::lateral_accel(v, env::curvature(o.steer, cfg.wheelbase_m));
        o.accel = v > 0.1 ? -env::mrm_decel(o.A, lateral_load(ay, in.ay_meas, o.A), cfg.mrm_decel_max) : 0.0;
        o.advisory_speed = 0.0;
        finish(cfg, v, o);
        return o;
    }

    bool constrained = false;
    double steer = in.req_steer;
    double accel = in.req_accel;
    double ay = o.ay_req;

    // Step 1-2: lateral first (GG-FR-049), then longitudinal within the residual capacity.
    if (std::fabs(ay) > o.A && v > env::kMinSpeed) {
        const double ay_target = sgn(ay) * cfg.lateral_share_saturated * o.A;
        steer = env::steer_for_lateral(ay_target, v, cfg.wheelbase_m);
        ay = env::lateral_accel(v, env::curvature(steer, cfg.wheelbase_m));
        accel = -brake_cap(o.A, lateral_load(ay, in.ay_meas, o.A));  // shed speed so the path becomes feasible
        o.reasons |= reason::COMBINED_DEMAND_EXCEEDED | reason::GRIP_MARGIN_LOW;
        constrained = true;
    } else {
        const double load = lateral_load(ay, in.ay_meas, o.A);
        const double up = drive_cap(cfg, o.A, load), down = brake_cap(o.A, load);
        if (accel > up || accel < -down) {
            accel = clampd(accel, -down, up);
            o.reasons |= reason::COMBINED_DEMAND_EXCEEDED;
            constrained = true;
        }
    }

    // Step 3a: look-ahead approach-speed check (GG-FR-047).
    double v_limit = 1e6;
    if (in.preview_curvature && in.preview_count > 0 && in.preview_ds > 0.0) {
        const double a_plan = cfg.a_plan_fraction * o.A;
        double a_need = 0.0;
        const int n = in.preview_count < kMaxPreview ? in.preview_count : kMaxPreview;
        for (int i = 0; i < n; ++i) {
            const double kappa = in.preview_curvature[i];
            if (std::fabs(kappa) < env::kMinCurvature) continue;
            const double d = (i + 1) * in.preview_ds;
            // Same lateral share as the in-curve rule, so the car arrives with steering headroom
            // left for path corrections instead of exactly at the saturation limit.
            const double v_curve = env::curve_speed(cfg.lateral_share_saturated * o.A, kappa);
            const double v_allow = env::allowed_approach_speed(v_curve, a_plan, d);
            if (v_allow < v_limit) v_limit = v_allow;
            if (v > v_allow) {
                const double need = env::required_decel(v, v_curve, d);
                if (need > a_need) a_need = need;
            }
        }
        if (a_need > 0.0) {
            const double cap = brake_cap(o.A, lateral_load(ay, in.ay_meas, o.A));
            const double brake = a_need < cap ? a_need : cap;
            if (accel > -brake) {
                accel = -brake;
                o.reasons |= reason::PREVIEW_SPEED_EXCEEDED;
                constrained = true;
            }
        } else if (v > v_limit * (1.0 - cfg.preview_margin) && accel > 0.0) {
            accel = 0.0;  // close to the limit: no more acceleration
            o.reasons |= reason::PREVIEW_SPEED_EXCEEDED;
            constrained = true;
        }
    }
    o.preview_speed_limit = v_limit < 1e6 ? v_limit : 0.0;

    // Degraded / recovery: cap positive acceleration.
    if ((in.mode == GovernorMode::DEGRADED || in.mode == GovernorMode::RECOVERY) && accel > cfg.degraded_max_accel) {
        accel = cfg.degraded_max_accel;
        constrained = true;
    }

    // Step 3b: rate limits (steering rate; jerk on increasing acceleration only).
    if (in.have_prev) {
        const double dt = clampd(in.dt_s, 0.005, 0.1);
        const double max_ds = cfg.steer_rate_rad_s * dt;
        if (std::fabs(steer - in.prev_steer) > max_ds) {
            steer = in.prev_steer + sgn(steer - in.prev_steer) * max_ds;
            o.reasons |= reason::RATE_LIMITED;
            constrained = true;
        }
        const double max_up = in.prev_accel + cfg.jerk_mps3 * dt;
        if (accel > max_up) {
            accel = max_up;
            o.reasons |= reason::RATE_LIMITED;
            constrained = true;
        }
    }

    // Step 4: envelope clamp last (GG-FR-048).
    if (clamp_to_envelope(cfg, v, o.A, in.ay_meas, accel, steer)) {
        o.reasons |= reason::COMBINED_DEMAND_EXCEEDED;
        constrained = true;
    }

    o.steer = steer;
    o.accel = accel;
    const double v_curve_now = env::curve_speed(cfg.lateral_share_saturated * o.A,
                                                env::curvature(in.req_steer, cfg.wheelbase_m));
    double adv = in.req_target_speed;
    if (v_curve_now < adv) adv = v_curve_now;
    if (o.preview_speed_limit > 0.0 && o.preview_speed_limit < adv) adv = o.preview_speed_limit;
    o.advisory_speed = adv;

    if (o.rho_req > cfg.grip_margin_warn) o.reasons |= reason::GRIP_MARGIN_LOW;
    o.decision = constrained ? Decision::CONSTRAIN : Decision::APPROVE;
    if (!constrained) o.reasons |= reason::OK_WITHIN_ENVELOPE;
    finish(cfg, v, o);
    return o;
}

}  // namespace gg
