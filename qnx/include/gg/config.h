// Validated Guardian configuration (SRS GG-FR-037/038, Appendix A).
// Every parameter has a unit, a default and a valid range (see config.cpp).
#pragma once

#include <cstddef>

namespace gg {

struct Config {
    // --- timing and freshness ---
    double cycle_period_ms = 20.0;        // safety-cycle timer period
    double stale_ms = 100.0;              // wall-clock stale threshold (real-time mode)
    double lockstep = 0.0;                // 1 = simulator may run slower than real time
    double lockstep_stale_ms = 1000.0;    // wall-clock stale threshold in lockstep mode
    double sim_gap_ms = 100.0;            // simulation-time gap treated as missing data
    double init_samples = 5.0;            // valid samples before leaving INITIALIZING
    double recovery_samples = 20.0;       // valid samples in RECOVERY before NORMAL
    double limited_exit_samples = 10.0;   // APPROVE samples before LIMITED -> NORMAL
    double invalid_to_mrm_samples = 5.0;  // consecutive invalid packets before MINIMUM_RISK

    // --- vehicle model ---
    double wheelbase_m = 2.8;
    double understeer_gradient = 0.00103;  // rad/(m/s^2), linear bicycle reference
    double max_steer_rad = 0.6;            // road-wheel steering limit
    double max_accel_mps2 = 3.0;           // simulator output limits
    double max_decel_mps2 = 8.0;

    // --- envelope and governor ---
    double eta = 0.75;                     // utilization factor
    double lateral_share_saturated = 0.90; // GG-FR-049
    double a_plan_fraction = 0.6;          // look-ahead planned deceleration / (eta*mu*g)
    double preview_margin = 0.03;          // block acceleration within this fraction of v_allow
    double grip_margin_warn = 0.90;        // rho above this adds GRIP_MARGIN_LOW
    double steer_rate_rad_s = 0.6;
    double jerk_mps3 = 10.0;               // limit on increasing acceleration only
    double degraded_max_accel = 0.5;       // positive acceleration cap in DEGRADED/RECOVERY
    double drive_traction_fraction = 0.5;  // share of the envelope usable for positive acceleration
                                           // (~ load share of the driven axle; 1.0 = ideal AWD)
    double recovery_eta_factor = 0.8;      // eta multiplier in RECOVERY
    double mrm_decel_max = 4.0;            // GG-FR-052 (also grip-limited)
    double cmd_max_accel = 6.0;            // request range checks (REJECT outside)
    double cmd_max_decel = 12.0;
    double cmd_max_speed = 70.0;

    // --- grip estimator (evidence ladder) ---
    double mu_prior = 0.50;
    double mu_prior_wet = 0.35;
    double mu_prior_freezing = 0.20;
    double rain_threshold = 0.30;
    double freezing_temp_c = 3.0;
    double mu_floor = 0.05;
    double mu_max = 1.20;
    double mu_fallback = 0.25;
    double low_conf_threshold = 0.60;
    double proven_half_distance_m = 50.0;
    double ceiling_doubling_distance_m = 250.0;  // without new slip evidence the ceiling may at most double per this distance
    double proven_noise_margin = 0.03;     // subtracted from a_tot/g before raising mu_proven
    double ceiling_margin = 0.05;          // ceiling = utilization * (1 + margin)
    double slip_yaw_residual_rel = 0.35;
    double slip_yaw_min_speed = 4.0;
    double slip_yaw_min_rate = 0.04;       // rad/s, reference yaw rate must exceed this
    double yaw_ref_tau_s = 0.12;           // lag applied to the yaw reference
    double slip_ratio_threshold = 0.10;
    double slip_angle_threshold_rad = 0.07;
    double accel_shortfall_mps2 = 0.7;
    double accel_response_tau_s = 0.25;  // expected lag from authorized to achieved acceleration
    double slip_persist_samples = 4.0;
    double signal_filter_tau_s = 0.05;
    double consistency_tol_mps2 = 1.5;     // |ay - v*r| tolerated before confidence drops
    double calibrated_max_speed = 45.0;

    // --- actuation-consistency monitor ---
    double act_tau_s = 0.10;
    double act_tol_rad = 0.05;
    double act_samples = 10.0;

    // --- network and runtime ---
    double listen_port = 45700;
    double safety_priority = 30;   // QNX SCHED_FIFO priority of the safety-cycle thread
    double rx_priority = 25;
    double logger_priority = 8;
    double safety_runmask = 0;     // 0 = no CPU pinning; otherwise bitmask of CPUs
    char peer_ip[64] = "127.0.0.1";  // "any" accepts every peer (testing only)
    char log_path[256] = "gripguard_decisions.csv";
};

// Loads "key = value" lines (# starts a comment). Unknown keys are errors.
// Returns false and writes a message into err on any problem.
bool load_config(const char* path, Config& cfg, char* err, size_t err_len);

// Range and consistency validation (GG-FR-038).
bool validate_config(const Config& cfg, char* err, size_t err_len);

// Prints every parameter with its unit and range (used for --print-config).
void print_config(const Config& cfg);

}  // namespace gg
