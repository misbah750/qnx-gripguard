#include "gg/monitor.h"

#include <cmath>
#include <cstdio>

#include "gg/types.h"

namespace gg {

bool ActuationMonitor::update(double dt_s, double steer_meas, bool have_auth, double last_auth_steer) {
    if (!have_auth) {
        primed_ = false;
        return mismatch_;
    }
    if (!primed_) {
        model_ = steer_meas;
        primed_ = true;
        return mismatch_;
    }
    const double dt = clampd(dt_s, 0.0, 0.2);
    const double a = cfg_.act_tau_s > 0 ? dt / (cfg_.act_tau_s + dt) : 1.0;
    model_ += a * (last_auth_steer - model_);
    const double err = std::fabs(steer_meas - model_);
    if (err > cfg_.act_tol_rad) {
        ++bad_;
        good_ = 0;
        if (bad_ >= uint32_t(cfg_.act_samples)) mismatch_ = true;
    } else {
        bad_ = 0;
        if (++good_ >= 2 * uint32_t(cfg_.act_samples)) mismatch_ = false;  // release after a clean streak
    }
    return mismatch_;
}

void Metrics::record_exec(uint32_t exec_us, double period_ms) {
    ++decisions_;
    uint32_t bin = exec_us / kBinUs;
    ++hist_[bin < kBins ? bin : kBins];
    if (exec_us > exec_max_us_) exec_max_us_ = exec_us;
    if (exec_us > uint32_t(period_ms * 1000.0)) ++missed_;
}

void Metrics::record_tick(uint64_t now_ns, double period_ms) {
    if (ticks_ > 0) {
        const double dt_ms = double(now_ns - last_tick_ns_) / 1e6;
        if (dt_ms < tick_min_ms_) tick_min_ms_ = dt_ms;
        if (dt_ms > tick_max_ms_) tick_max_ms_ = dt_ms;
        tick_sum_ms_ += dt_ms;
        if (dt_ms > 1.5 * period_ms) ++missed_;  // timer cycle late by more than half a period
    }
    last_tick_ns_ = now_ns;
    ++ticks_;
}

uint32_t Metrics::exec_percentile_us(double p) const {
    if (decisions_ == 0) return 0;
    const uint64_t target = uint64_t(std::ceil(p / 100.0 * double(decisions_)));
    uint64_t acc = 0;
    for (uint32_t i = 0; i <= kBins; ++i) {
        acc += hist_[i];
        if (acc >= target) return i < kBins ? (i + 1) * kBinUs : exec_max_us_;
    }
    return exec_max_us_;
}

void Metrics::print_summary(const char* label) const {
    char dec[21];
    std::printf(
        "[%s] decisions=%s exec_us p50<=%u p95<=%u p99<=%u max=%u | timer interval ms min=%.3f mean=%.3f "
        "max=%.3f | missed_deadlines=%u\n",
        label, u64_to_dec(decisions_, dec), exec_percentile_us(50), exec_percentile_us(95),
        exec_percentile_us(99), exec_max_us_, tick_interval_min_ms(), tick_interval_mean_ms(), tick_interval_max_ms(),
        missed_);
}

}  // namespace gg
