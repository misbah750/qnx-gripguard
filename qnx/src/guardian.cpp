#include "gg/guardian.h"

#include <cmath>
#include <cstdio>

#include "gg/envelope.h"

namespace gg {

Guardian::Guardian(const Config& cfg, bool oracle_mode)
    : cfg_(cfg), oracle_mode_(oracle_mode), est_(cfg), sm_(cfg), act_(cfg) {}

void Guardian::fill_output(const GovernorOutput& g, uint32_t reasons, uint32_t source_seq, uint64_t sim_ns,
                           uint64_t now_ns, uint32_t age_us, OutputPacket& out) {
    const GripEstimate& e = est_.last();
    out = OutputPacket();
    out.hdr.seq = ++out_seq_;
    out.hdr.sim_time_ns = sim_ns;
    out.hdr.mono_time_ns = now_ns;
    out.source_seq = source_seq;
    out.decision = g.decision;
    out.state = sm_.state();
    out.evidence = e.evidence;
    out.out_flags = uint8_t((oracle_mode_ ? outflag::ORACLE_MODE : 0) | (cfg_.lockstep > 0.5 ? outflag::LOCKSTEP : 0) |
                            (e.wheel_data_used ? outflag::WHEEL_DATA_USED : 0));
    out.reasons = reasons;
    out.auth_accel_mps2 = float(g.accel);
    out.auth_steer_rad = float(g.steer);
    out.advisory_speed_mps = float(g.advisory_speed);
    out.mu_est = float(e.mu_est);
    out.mu_safe = float(e.mu_safe);
    out.confidence = float(e.confidence);
    out.demand_ratio = float(g.rho_req < 1e5 ? g.rho_req : 1e5);
    out.mu_proven = float(e.mu_proven);
    out.preview_speed_limit_mps = float(g.preview_speed_limit);
    out.input_age_us = age_us;
    out.packets_rejected = packets_rejected_;
}

void Guardian::fill_record(const GovernorOutput& g, const OutputPacket& out, uint8_t trigger, DecisionRecord& r) {
    const GripEstimate& e = est_.last();
    const InputPacket& p = last_.pkt;
    r = DecisionRecord();
    r.mono_ns = out.hdr.mono_time_ns;
    r.sim_time_ns = out.hdr.sim_time_ns;
    r.source_seq = out.source_seq;
    r.out_seq = out.hdr.seq;
    r.reasons = out.reasons;
    r.age_us = out.input_age_us;
    r.decision = uint8_t(out.decision);
    r.state = uint8_t(out.state);
    r.evidence = uint8_t(out.evidence);
    r.trigger = trigger;
    r.v = p.speed_mps;
    r.ax_meas = p.accel_x_mps2;
    r.ay_meas = p.accel_y_mps2;
    r.yaw_rate = p.yaw_rate_rps;
    r.steer_meas = p.steer_meas_rad;
    r.req_accel = p.req_accel_mps2;
    r.req_steer = p.req_steer_rad;
    r.req_speed = p.req_target_speed_mps;
    r.ay_req = float(g.ay_req);
    r.auth_accel = out.auth_accel_mps2;
    r.auth_steer = out.auth_steer_rad;
    r.ay_auth = float(g.ay_auth);
    r.advisory_speed = out.advisory_speed_mps;
    r.mu_prior = float(e.mu_prior);
    r.mu_proven = float(e.mu_proven);
    r.mu_ceiling = float(e.mu_ceiling);
    r.mu_est = float(e.mu_est);
    r.mu_safe = float(e.mu_safe);
    r.confidence = float(e.confidence);
    r.envelope = float(g.A);
    r.rho_req = float(g.rho_req < 1e5 ? g.rho_req : 1e5);
    r.rho_auth = float(g.rho_auth < 1e5 ? g.rho_auth : 1e5);
    r.preview_limit = float(g.preview_speed_limit);
}

void Guardian::decide(const Snapshot& snap, RxAction action, uint32_t rx_reasons, uint64_t now_ns,
                      OutputPacket& out, DecisionRecord& rec) {
    const InputPacket& p = snap.pkt;
    packets_rejected_ = snap.packets_rejected;
    double dt = 0.02;
    if (have_data_ && p.hdr.sim_time_ns > last_sim_ns_) dt = double(p.hdr.sim_time_ns - last_sim_ns_) / 1e9;
    const State prev_state = sm_.state();

    GovernorInput gi;
    gi.have_prev = have_prev_auth_;
    gi.prev_accel = prev_accel_;
    gi.prev_steer = prev_steer_;
    gi.dt_s = dt;
    if (!have_prev_auth_ && is_finite(p.accel_x_mps2) && is_finite(p.steer_meas_rad)) {
        // Bumpless start: the first command continues from what the vehicle is doing now.
        gi.have_prev = true;
        gi.prev_accel = p.accel_x_mps2;
        gi.prev_steer = p.steer_meas_rad;
    }

    GovernorOutput g;
    uint32_t reasons = rx_reasons;

    if (action == RxAction::REPLY_REJECT) {
        // Content not usable (invalid telemetry or a ground-truth field): do not feed the
        // estimator; hold a safe command and count the sample as invalid.
        gi.v = have_data_ ? last_.pkt.speed_mps : (is_finite(p.speed_mps) ? p.speed_mps : 0.0);
        gi.mu_safe = have_data_ ? est_.last().mu_safe : cfg_.mu_fallback;
        SampleConditions c;
        c.valid = false;
        sm_.on_sample(c);
        if (sm_.state() == State::MINIMUM_RISK) {
            gi.mode = GovernorMode::MINIMUM_RISK;
            gi.mu_safe = std::fmin(gi.mu_safe, cfg_.mu_fallback);
            g = govern(cfg_, gi);
        } else {
            g = reject_output(cfg_, gi, 0);
        }
        reasons |= g.reasons;
        const uint32_t age_us = have_data_ ? uint32_t((now_ns - last_.rx_time_ns) / 1000u) : 0u;
        fill_output(g, reasons, p.hdr.seq, p.hdr.sim_time_ns, now_ns, age_us, out);
        fill_record(g, out, 0, rec);
        prev_accel_ = g.accel;
        prev_steer_ = g.steer;
        have_prev_auth_ = true;
        return;
    }

    // --- PUBLISH: a valid, fresh sample ---
    EstimatorInput ei;
    ei.dt_s = dt;
    ei.v = p.speed_mps;
    ei.ax = p.accel_x_mps2;
    ei.ay = p.accel_y_mps2;
    ei.yaw_rate = p.yaw_rate_rps;
    ei.steer_meas = p.steer_meas_rad;
    ei.slip_ratio_valid = (p.validity & valid::WHEEL_SLIP_RATIO) != 0;
    ei.slip_angle_valid = (p.validity & valid::WHEEL_SLIP_ANGLE) != 0;
    for (int i = 0; i < kWheels; ++i) {
        ei.slip_ratio[i] = p.wheel_slip_ratio[i];
        ei.slip_angle[i] = p.wheel_slip_angle_rad[i];
    }
    ei.rain_valid = (p.validity & valid::RAIN) != 0;
    ei.rain_level = p.rain_level;
    ei.temp_valid = (p.validity & valid::OUTSIDE_TEMP) != 0;
    ei.outside_temp_c = p.outside_temp_c;
    ei.have_prev_auth = have_prev_auth_;
    ei.prev_auth_accel = prev_accel_;
    ei.oracle_valid = oracle_mode_ && (p.validity & valid::ORACLE_MU) != 0;
    ei.oracle_mu = p.oracle_mu;
    const GripEstimate e = est_.update(ei);
    reasons |= e.reasons;

    const bool mismatch = act_.update(dt, p.steer_meas_rad, have_prev_auth_, prev_steer_);
    if (mismatch) reasons |= reason::ACTUATION_MISMATCH;
    const bool low_conf = e.confidence < cfg_.low_conf_threshold;
    const bool bad_now = snap.sim_gap || low_conf || mismatch;

    gi.v = p.speed_mps;
    gi.ay_meas = e.ay_filtered;
    gi.req_accel = p.req_accel_mps2;
    gi.req_steer = p.req_steer_rad;
    gi.req_target_speed = p.req_target_speed_mps;
    gi.mu_safe = e.mu_safe;
    if (p.validity & valid::PREVIEW) {
        gi.preview_count = p.preview_count;
        gi.preview_ds = p.preview_ds_m;
        gi.preview_curvature = p.preview_curvature;
    }

    if (bad_now) {
        gi.mode = GovernorMode::DEGRADED;
    } else {
        switch (prev_state) {
            case State::NORMAL:
            case State::LIMITED: gi.mode = GovernorMode::NORMAL; break;
            case State::DEGRADED:
            case State::MINIMUM_RISK:
            case State::RECOVERY: gi.mode = GovernorMode::RECOVERY; break;
            case State::INITIALIZING:
            case State::FAULT_LATCHED: gi.mode = GovernorMode::MINIMUM_RISK; break;
        }
    }

    SampleConditions c;
    c.sim_gap = snap.sim_gap;
    c.low_confidence = low_conf;
    c.actuation_mismatch = mismatch;

    if (gi.mode != GovernorMode::MINIMUM_RISK &&
        !command_in_range(cfg_, p.req_accel_mps2, p.req_steer_rad, p.req_target_speed_mps)) {
        g = reject_output(cfg_, gi, reason::COMMAND_OUT_OF_RANGE);
        c.constrained = true;
    } else {
        g = govern(cfg_, gi);
        c.constrained = g.decision != Decision::APPROVE;
        c.no_feasible = (g.reasons & reason::NO_FEASIBLE_COMMAND) != 0;
    }
    c.internal_fault = !is_finite(g.accel) || !is_finite(g.steer);

    const State st = sm_.on_sample(c);
    if (st == State::FAULT_LATCHED) {
        GovernorInput mrm = gi;
        mrm.mode = GovernorMode::MINIMUM_RISK;
        mrm.mu_safe = cfg_.mu_fallback;
        g = govern(cfg_, mrm);
        if (!is_finite(g.accel) || !is_finite(g.steer)) {
            g.accel = -1.0;
            g.steer = 0.0;
        }
        reasons |= reason::INTERNAL_FAULT;
    }
    reasons |= g.reasons;
    if (st == State::RECOVERY) reasons |= reason::RECOVERY_IN_PROGRESS;

    last_ = snap;
    last_sim_ns_ = p.hdr.sim_time_ns;
    have_data_ = true;
    fill_output(g, reasons, p.hdr.seq, p.hdr.sim_time_ns, now_ns, uint32_t((now_ns - snap.rx_time_ns) / 1000u), out);
    fill_record(g, out, 0, rec);
    prev_accel_ = g.accel;
    prev_steer_ = g.steer;
    have_prev_auth_ = true;
}

bool Guardian::tick(uint64_t now_ns, OutputPacket& out, DecisionRecord& rec) {
    if (!have_data_ || sm_.state() == State::FAULT_LATCHED) return false;
    const double limit_ms = cfg_.lockstep > 0.5 ? cfg_.lockstep_stale_ms : cfg_.stale_ms;
    const double age_ms = double(now_ns - last_.rx_time_ns) / 1e6;
    if (age_ms <= limit_ms) return false;

    sm_.on_tick(true);
    GovernorInput gi;
    gi.mode = GovernorMode::MINIMUM_RISK;
    gi.v = last_.pkt.speed_mps;
    gi.ay_meas = est_.last().ay_filtered;
    gi.mu_safe = std::fmin(est_.last().mu_safe, cfg_.mu_fallback);  // road unknown: conservative
    gi.have_prev = have_prev_auth_;
    gi.prev_accel = prev_accel_;
    gi.prev_steer = prev_steer_;
    GovernorOutput g = govern(cfg_, gi);
    fill_output(g, g.reasons | reason::STALE_TELEMETRY, last_.pkt.hdr.seq, last_.pkt.hdr.sim_time_ns, now_ns,
                uint32_t((now_ns - last_.rx_time_ns) / 1000u), out);
    fill_record(g, out, 1, rec);
    prev_accel_ = g.accel;
    prev_steer_ = g.steer;
    return true;
}

bool Guardian::shutdown_output(uint64_t now_ns, OutputPacket& out) {
    if (!have_data_) return false;
    GovernorInput gi;
    gi.mode = GovernorMode::MINIMUM_RISK;
    gi.v = last_.pkt.speed_mps;
    gi.mu_safe = std::fmin(est_.last().mu_safe, cfg_.mu_fallback);
    gi.have_prev = have_prev_auth_;
    gi.prev_accel = prev_accel_;
    gi.prev_steer = prev_steer_;
    GovernorOutput g = govern(cfg_, gi);
    fill_output(g, g.reasons | reason::INTERNAL_FAULT, last_.pkt.hdr.seq, last_.pkt.hdr.sim_time_ns, now_ns, 0, out);
    return true;
}

const char* decision_record_csv_header() {
    return "mono_ns,sim_time_ns,source_seq,out_seq,trigger,decision,state,evidence,reasons,exec_us,age_us,"
           "v,ax_meas,ay_meas,yaw_rate,steer_meas,req_accel,req_steer,req_speed,ay_req,auth_accel,auth_steer,ay_auth,"
           "advisory_speed,mu_prior,mu_proven,mu_ceiling,mu_est,mu_safe,confidence,envelope,rho_req,rho_auth,"
           "preview_limit";
}

int decision_record_to_csv(const DecisionRecord& r, char* buf, size_t len) {
    char mono[21], sim[21];
    return std::snprintf(
        buf, len,
        "%s,%s,%u,%u,%u,%s,%s,%s,%u,%u,%u,%.4f,%.4f,%.4f,%.5f,%.5f,%.4f,%.5f,%.3f,%.4f,%.4f,%.5f,%.4f,%.3f,"
        "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f",
        u64_to_dec(r.mono_ns, mono), u64_to_dec(r.sim_time_ns, sim), r.source_seq, r.out_seq, r.trigger,
        decision_name(Decision(r.decision)), state_name(State(r.state)), evidence_name(Evidence(r.evidence)),
        r.reasons, r.exec_us, r.age_us, r.v, r.ax_meas, r.ay_meas, r.yaw_rate, r.steer_meas, r.req_accel,
        r.req_steer, r.req_speed, r.ay_req, r.auth_accel, r.auth_steer, r.ay_auth, r.advisory_speed, r.mu_prior,
        r.mu_proven, r.mu_ceiling, r.mu_est, r.mu_safe, r.confidence, r.envelope, r.rho_req, r.rho_auth,
        r.preview_limit);
}

}  // namespace gg
