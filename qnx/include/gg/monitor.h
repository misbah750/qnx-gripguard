// Actuation-consistency monitor (SRS GG-FR-053) and timing metrics (GG-FR-034).
#pragma once

#include <cstdint>

#include "gg/config.h"

namespace gg {

// Compares the measured road-wheel angle with a first-order-lag model of the
// steering Guardian authorized. A persistent mismatch means the vehicle is not
// executing Guardian's command (for example a bridge that bypasses Guardian).
class ActuationMonitor {
public:
    explicit ActuationMonitor(const Config& cfg) : cfg_(cfg) {}
    void reset() { primed_ = false; bad_ = good_ = 0; mismatch_ = false; }
    // Returns true while a mismatch is latched.
    bool update(double dt_s, double steer_meas, bool have_auth, double last_auth_steer);
    double model() const { return model_; }

private:
    const Config& cfg_;
    bool primed_ = false;
    double model_ = 0;
    uint32_t bad_ = 0, good_ = 0;
    bool mismatch_ = false;
};

class Metrics {
public:
    static constexpr uint32_t kBinUs = 10;
    static constexpr uint32_t kBins = 2000;  // 0..20 ms in 10 us bins, plus overflow

    void record_exec(uint32_t exec_us, double period_ms);
    void record_tick(uint64_t now_ns, double period_ms);
    uint32_t exec_percentile_us(double p) const;
    uint32_t exec_max_us() const { return exec_max_us_; }
    uint64_t decisions() const { return decisions_; }
    uint32_t missed_deadlines() const { return missed_; }
    double tick_interval_min_ms() const { return ticks_ > 1 ? tick_min_ms_ : 0; }
    double tick_interval_max_ms() const { return ticks_ > 1 ? tick_max_ms_ : 0; }
    double tick_interval_mean_ms() const { return ticks_ > 1 ? tick_sum_ms_ / double(ticks_ - 1) : 0; }
    void print_summary(const char* label) const;

private:
    uint32_t hist_[kBins + 1] = {};
    uint64_t decisions_ = 0;
    uint32_t exec_max_us_ = 0;
    uint32_t missed_ = 0;
    uint64_t ticks_ = 0, last_tick_ns_ = 0;
    double tick_min_ms_ = 1e9, tick_max_ms_ = 0, tick_sum_ms_ = 0;
};

}  // namespace gg
