#include "gg/validator.h"

#include <cmath>

namespace gg {

bool PacketValidator::telemetry_ok(const InputPacket& p) const {
    const double vals[] = {p.speed_mps, p.accel_x_mps2, p.accel_y_mps2, p.yaw_rate_rps, p.steer_meas_rad,
                           p.req_target_speed_mps, p.req_accel_mps2, p.req_steer_rad, p.preview_ds_m};
    for (double v : vals)
        if (!is_finite(v)) return false;
    if (p.speed_mps < -1.0 || p.speed_mps > 80.0) return false;
    if (std::fabs(p.accel_x_mps2) > 40.0 || std::fabs(p.accel_y_mps2) > 40.0) return false;
    if (std::fabs(p.yaw_rate_rps) > 6.0 || std::fabs(p.steer_meas_rad) > 1.3) return false;
    if (p.preview_count > kMaxPreview) return false;
    if ((p.validity & valid::PREVIEW) && p.preview_count > 0) {
        if (p.preview_ds_m <= 0.0 || p.preview_ds_m > 50.0) return false;
        for (int i = 0; i < p.preview_count; ++i)
            if (!is_finite(p.preview_curvature[i]) || std::fabs(p.preview_curvature[i]) > 1.0) return false;
    }
    if ((p.validity & valid::RAIN) && (!is_finite(p.rain_level) || p.rain_level < 0 || p.rain_level > 1)) return false;
    if ((p.validity & valid::OUTSIDE_TEMP) && (!is_finite(p.outside_temp_c) || std::fabs(p.outside_temp_c) > 80))
        return false;
    if (p.validity & valid::WHEEL_SLIP_RATIO)
        for (float s : p.wheel_slip_ratio)
            if (!is_finite(s) || std::fabs(s) > 1.5) return false;
    if (p.validity & valid::WHEEL_SLIP_ANGLE)
        for (float a : p.wheel_slip_angle_rad)
            if (!is_finite(a) || std::fabs(a) > 1.6) return false;
    if ((p.validity & valid::ORACLE_MU) && (!is_finite(p.oracle_mu) || p.oracle_mu <= 0 || p.oracle_mu > 2))
        return false;
    return true;
}

RxResult PacketValidator::validate(const uint8_t* data, size_t len, uint64_t now_ns, Snapshot& snap) {
    RxResult res;
    InputPacket pkt;
    DecodeStatus st = decode_input(data, len, pkt);
    if (st != DecodeStatus::OK) {
        ++rejected_;
        pending_reasons_ |= reason::BAD_PACKET_CRC;  // corrupt or malformed (detail in decode status)
        res.action = RxAction::DROP;
        res.reasons = reason::BAD_PACKET_CRC;
        return res;
    }
    if (have_last_ && !seq_newer(pkt.hdr.seq, last_seq_)) {
        ++rejected_;
        pending_reasons_ |= reason::OUT_OF_ORDER_PACKET;
        res.action = RxAction::DROP;
        res.reasons = reason::OUT_OF_ORDER_PACKET;
        return res;
    }
    if (have_last_ && pkt.hdr.sim_time_ns <= last_sim_ns_) {
        // newer sequence but simulation time did not advance: treat as out of order
        ++rejected_;
        pending_reasons_ |= reason::OUT_OF_ORDER_PACKET;
        res.action = RxAction::DROP;
        res.reasons = reason::OUT_OF_ORDER_PACKET;
        return res;
    }

    bool sim_gap = false;
    if (have_last_) {
        uint32_t gap = pkt.hdr.seq - last_seq_ - 1u;
        lost_ += gap;
        double gap_ms = double(pkt.hdr.sim_time_ns - last_sim_ns_) / 1e6;
        sim_gap = gap_ms > cfg_.sim_gap_ms;
    }
    have_last_ = true;
    last_seq_ = pkt.hdr.seq;
    last_sim_ns_ = pkt.hdr.sim_time_ns;

    snap.pkt = pkt;
    snap.rx_time_ns = now_ns;
    snap.sim_gap = sim_gap;

    uint32_t content_reason = 0;
    if ((pkt.validity & valid::ORACLE_MU) && !oracle_mode_)
        content_reason = reason::GROUND_TRUTH_FIELD_REJECTED;
    else if (!telemetry_ok(pkt))
        content_reason = reason::INVALID_TELEMETRY;

    if (content_reason) {
        ++rejected_;
        snap.rx_reasons = pending_reasons_ | content_reason;
        pending_reasons_ = 0;
        snap.packets_rejected = rejected_;
        snap.packets_lost = lost_;
        res.action = RxAction::REPLY_REJECT;
        res.reasons = content_reason;
        return res;
    }

    snap.rx_reasons = pending_reasons_ | (sim_gap ? reason::STALE_TELEMETRY : 0u);
    pending_reasons_ = 0;
    snap.packets_rejected = rejected_;
    snap.packets_lost = lost_;
    res.action = RxAction::PUBLISH;
    return res;
}

}  // namespace gg
