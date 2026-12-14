#include "gg/config.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "gg/types.h"

namespace gg {
namespace {

struct Param {
    const char* name;
    double Config::*field;
    double lo, hi;
    const char* unit;
};

#define P(n, lo, hi, unit) {#n, &Config::n, lo, hi, unit}
const Param kParams[] = {
    P(cycle_period_ms, 1, 1000, "ms"), P(stale_ms, 10, 5000, "ms"), P(lockstep, 0, 1, "bool"),
    P(lockstep_stale_ms, 50, 60000, "ms"), P(sim_gap_ms, 10, 5000, "ms"), P(init_samples, 1, 1000, "samples"),
    P(recovery_samples, 1, 10000, "samples"), P(limited_exit_samples, 1, 1000, "samples"),
    P(invalid_to_mrm_samples, 1, 1000, "samples"),
    P(wheelbase_m, 0.5, 10, "m"), P(understeer_gradient, 0, 0.05, "rad/(m/s2)"), P(max_steer_rad, 0.05, 1.2, "rad"),
    P(max_accel_mps2, 0.1, 15, "m/s2"), P(max_decel_mps2, 0.1, 15, "m/s2"),
    P(eta, 0.1, 1.0, "-"), P(lateral_share_saturated, 0.3, 1.0, "-"), P(a_plan_fraction, 0.1, 1.0, "-"),
    P(preview_margin, 0, 0.5, "-"), P(grip_margin_warn, 0.1, 1.0, "-"), P(steer_rate_rad_s, 0.01, 10, "rad/s"),
    P(jerk_mps3, 0.1, 200, "m/s3"), P(degraded_max_accel, 0, 5, "m/s2"), P(drive_traction_fraction, 0.1, 1.0, "-"), P(recovery_eta_factor, 0.1, 1.0, "-"),
    P(mrm_decel_max, 0.1, 10, "m/s2"), P(cmd_max_accel, 0.1, 20, "m/s2"), P(cmd_max_decel, 0.1, 30, "m/s2"),
    P(cmd_max_speed, 1, 120, "m/s"),
    P(mu_prior, 0.05, 1.5, "-"), P(mu_prior_wet, 0.05, 1.5, "-"), P(mu_prior_freezing, 0.05, 1.5, "-"),
    P(rain_threshold, 0, 1, "0..1"), P(freezing_temp_c, -40, 20, "C"), P(mu_floor, 0.01, 0.5, "-"),
    P(mu_max, 0.2, 2.0, "-"), P(mu_fallback, 0.02, 1.0, "-"), P(low_conf_threshold, 0, 1, "0..1"),
    P(proven_half_distance_m, 1, 5000, "m"), P(ceiling_doubling_distance_m, 1, 5000, "m"),
    P(proven_noise_margin, 0, 0.5, "-"), P(ceiling_margin, 0, 0.5, "-"), P(slip_yaw_residual_rel, 0.05, 5, "-"),
    P(slip_yaw_min_speed, 0, 50, "m/s"), P(slip_yaw_min_rate, 0, 1, "rad/s"), P(yaw_ref_tau_s, 0, 2, "s"),
    P(slip_ratio_threshold, 0.01, 1, "-"), P(slip_angle_threshold_rad, 0.01, 1, "rad"),
    P(accel_shortfall_mps2, 0.1, 10, "m/s2"), P(accel_response_tau_s, 0, 2, "s"), P(slip_persist_samples, 1, 100, "samples"),
    P(signal_filter_tau_s, 0, 2, "s"), P(consistency_tol_mps2, 0.1, 20, "m/s2"), P(calibrated_max_speed, 1, 120, "m/s"),
    P(act_tau_s, 0, 2, "s"), P(act_tol_rad, 0.001, 1, "rad"), P(act_samples, 1, 1000, "samples"),
    P(listen_port, 1, 65535, "port"), P(safety_priority, 1, 255, "prio"), P(rx_priority, 1, 255, "prio"),
    P(logger_priority, 1, 255, "prio"), P(safety_runmask, 0, 4294967295.0, "mask"),
};
#undef P

void set_err(char* err, size_t len, const char* msg, const char* a = "", double v = 0) {
    if (err && len) std::snprintf(err, len, msg, a, v);
}

char* trim(char* s) {
    while (*s == ' ' || *s == '\t') ++s;
    char* e = s + std::strlen(s);
    while (e > s && (e[-1] == ' ' || e[-1] == '\t' || e[-1] == '\r' || e[-1] == '\n')) --e;
    *e = '\0';
    return s;
}

}  // namespace

bool load_config(const char* path, Config& cfg, char* err, size_t err_len) {
    FILE* f = std::fopen(path, "r");
    if (!f) {
        set_err(err, err_len, "cannot open config file %s", path);
        return false;
    }
    char line[512];
    int lineno = 0;
    while (std::fgets(line, sizeof line, f)) {
        ++lineno;
        char* hash = std::strchr(line, '#');
        if (hash) *hash = '\0';
        char* s = trim(line);
        if (!*s) continue;
        char* eq = std::strchr(s, '=');
        if (!eq) {
            set_err(err, err_len, "config line %s%.0f: expected key = value", "", lineno);
            std::fclose(f);
            return false;
        }
        *eq = '\0';
        char* key = trim(s);
        char* val = trim(eq + 1);
        if (std::strcmp(key, "peer_ip") == 0) {
            std::snprintf(cfg.peer_ip, sizeof cfg.peer_ip, "%s", val);
            continue;
        }
        if (std::strcmp(key, "log_path") == 0) {
            std::snprintf(cfg.log_path, sizeof cfg.log_path, "%s", val);
            continue;
        }
        bool found = false;
        for (const Param& p : kParams) {
            if (std::strcmp(p.name, key) != 0) continue;
            char* end = nullptr;
            double v = std::strtod(val, &end);
            if (end == val || *trim(end) != '\0' || !is_finite(v)) {
                set_err(err, err_len, "config key %s: not a number", key);
                std::fclose(f);
                return false;
            }
            cfg.*(p.field) = v;
            found = true;
            break;
        }
        if (!found) {
            set_err(err, err_len, "unknown config key %s", key);
            std::fclose(f);
            return false;
        }
    }
    std::fclose(f);
    return validate_config(cfg, err, err_len);
}

bool validate_config(const Config& cfg, char* err, size_t err_len) {
    for (const Param& p : kParams) {
        double v = cfg.*(p.field);
        if (!is_finite(v) || v < p.lo || v > p.hi) {
            set_err(err, err_len, "config %s out of range (value %g)", p.name, v);
            return false;
        }
    }
    // Contradictions (GG-FR-038)
    if (cfg.mu_floor >= cfg.mu_max) return set_err(err, err_len, "mu_floor must be below mu_max%s", ""), false;
    if (cfg.mu_fallback < cfg.mu_floor || cfg.mu_fallback > cfg.mu_max)
        return set_err(err, err_len, "mu_fallback must lie in [mu_floor, mu_max]%s", ""), false;
    if (cfg.mu_prior_wet > cfg.mu_prior || cfg.mu_prior_freezing > cfg.mu_prior)
        return set_err(err, err_len, "context priors must not exceed mu_prior (context may only lower it)%s", ""),
               false;
    if (cfg.stale_ms < cfg.cycle_period_ms)
        return set_err(err, err_len, "stale_ms must be at least one cycle period%s", ""), false;
    if (cfg.lockstep_stale_ms < cfg.stale_ms)
        return set_err(err, err_len, "lockstep_stale_ms must be >= stale_ms%s", ""), false;
    if (cfg.peer_ip[0] == '\0') return set_err(err, err_len, "peer_ip is empty%s", ""), false;
    return true;
}

void print_config(const Config& cfg) {
    for (const Param& p : kParams)
        std::printf("%-32s = %-10g  # %s, range [%g, %g]\n", p.name, cfg.*(p.field), p.unit, p.lo, p.hi);
    std::printf("%-32s = %s\n%-32s = %s\n", "peer_ip", cfg.peer_ip, "log_path", cfg.log_path);
}

}  // namespace gg
