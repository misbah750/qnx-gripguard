#include "gg/protocol.h"

#include <cstring>

namespace gg {
namespace {

// Built once on first use; C++11 guarantees thread-safe initialisation of
// function-local statics, so the RX and safety threads may both call crc32().
struct CrcTable {
    uint32_t v[256];
    CrcTable() {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            v[i] = c;
        }
    }
};

const CrcTable& crc_table() {
    static const CrcTable table;
    return table;
}

// --- big-endian writer / reader with explicit offsets ---
struct Writer {
    uint8_t* p;
    size_t off = 0;
    void u8(uint8_t v) { p[off++] = v; }
    void u16(uint16_t v) { u8(uint8_t(v >> 8)); u8(uint8_t(v)); }
    void u32(uint32_t v) { u16(uint16_t(v >> 16)); u16(uint16_t(v)); }
    void u64(uint64_t v) { u32(uint32_t(v >> 32)); u32(uint32_t(v)); }
    void f32(float v) {
        uint32_t bits;
        std::memcpy(&bits, &v, 4);
        u32(bits);
    }
};

struct Reader {
    const uint8_t* p;
    size_t off = 0;
    uint8_t u8() { return p[off++]; }
    uint16_t u16() { uint16_t hi = u8(); return uint16_t((hi << 8) | u8()); }
    uint32_t u32() { uint32_t hi = u16(); return (hi << 16) | u16(); }
    uint64_t u64() { uint64_t hi = u32(); return (hi << 32) | u32(); }
    float f32() {
        uint32_t bits = u32();
        float v;
        std::memcpy(&v, &bits, 4);
        return v;
    }
};

void write_header(Writer& w, const Header& h, uint8_t type, uint16_t payload_len) {
    w.u8('G'); w.u8('G'); w.u8('R'); w.u8('D');
    w.u8(kProtocolVersion);
    w.u8(type);
    w.u16(h.flags);
    w.u32(h.seq);
    w.u64(h.sim_time_ns);
    w.u64(h.mono_time_ns);
    w.u16(payload_len);
    w.u16(0);  // reserved
}

DecodeStatus read_header(const uint8_t* data, size_t len, size_t expect_len, uint8_t type, uint16_t payload_len,
                         Reader& r, Header& h) {
    if (len != expect_len) return DecodeStatus::BAD_LENGTH;
    if (std::memcmp(data, "GGRD", 4) != 0) return DecodeStatus::BAD_MAGIC;
    uint32_t want = crc32(data, len - 4);
    Reader crc_r{data, len - 4};
    if (crc_r.u32() != want) return DecodeStatus::BAD_CRC;
    r.off = 4;
    h.version = r.u8();
    if (h.version != kProtocolVersion) return DecodeStatus::BAD_VERSION;
    h.msg_type = r.u8();
    if (h.msg_type != type) return DecodeStatus::BAD_TYPE;
    h.flags = r.u16();
    h.seq = r.u32();
    h.sim_time_ns = r.u64();
    h.mono_time_ns = r.u64();
    h.payload_len = r.u16();
    r.u16();  // reserved
    if (h.payload_len != payload_len) return DecodeStatus::BAD_PAYLOAD_LEN;
    return DecodeStatus::OK;
}

}  // namespace

uint32_t crc32(const uint8_t* data, size_t len) {
    const uint32_t* t = crc_table().v;
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) c = t[(c ^ data[i]) & 0xFFu] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

void encode_input(const InputPacket& p, uint8_t* out) {
    Writer w{out};
    write_header(w, p.hdr, kMsgInput, uint16_t(kInputPayloadSize));
    w.u32(p.validity);
    w.f32(p.speed_mps); w.f32(p.accel_x_mps2); w.f32(p.accel_y_mps2); w.f32(p.yaw_rate_rps); w.f32(p.steer_meas_rad);
    w.f32(p.req_target_speed_mps); w.f32(p.req_accel_mps2); w.f32(p.req_steer_rad);
    for (int i = 0; i < kWheels; ++i) w.f32(p.wheel_slip_ratio[i]);
    for (int i = 0; i < kWheels; ++i) w.f32(p.wheel_slip_angle_rad[i]);
    for (int i = 0; i < kWheels; ++i) w.f32(p.wheel_omega_rps[i]);
    w.f32(p.rain_level); w.f32(p.outside_temp_c); w.f32(p.oracle_mu);
    w.u8(p.preview_count); w.u8(0); w.u8(0); w.u8(0);
    w.f32(p.preview_ds_m);
    for (int i = 0; i < kMaxPreview; ++i) w.f32(p.preview_curvature[i]);
    w.u32(crc32(out, w.off));
}

void encode_output(const OutputPacket& p, uint8_t* out) {
    Writer w{out};
    write_header(w, p.hdr, kMsgOutput, uint16_t(kOutputPayloadSize));
    w.u32(p.source_seq);
    w.u8(uint8_t(p.decision)); w.u8(uint8_t(p.state)); w.u8(uint8_t(p.evidence)); w.u8(p.out_flags);
    w.u32(p.reasons);
    w.f32(p.auth_accel_mps2); w.f32(p.auth_steer_rad); w.f32(p.advisory_speed_mps);
    w.f32(p.mu_est); w.f32(p.mu_safe); w.f32(p.confidence); w.f32(p.demand_ratio);
    w.f32(p.mu_proven); w.f32(p.preview_speed_limit_mps);
    w.u32(p.cycle_exec_us); w.u32(p.input_age_us); w.u32(p.missed_deadlines); w.u32(p.packets_rejected);
    w.u32(crc32(out, w.off));
}

DecodeStatus decode_input(const uint8_t* data, size_t len, InputPacket& p) {
    Reader r{data};
    DecodeStatus st = read_header(data, len, kInputPacketSize, kMsgInput, uint16_t(kInputPayloadSize), r, p.hdr);
    if (st != DecodeStatus::OK) return st;
    p.validity = r.u32();
    p.speed_mps = r.f32(); p.accel_x_mps2 = r.f32(); p.accel_y_mps2 = r.f32();
    p.yaw_rate_rps = r.f32(); p.steer_meas_rad = r.f32();
    p.req_target_speed_mps = r.f32(); p.req_accel_mps2 = r.f32(); p.req_steer_rad = r.f32();
    for (int i = 0; i < kWheels; ++i) p.wheel_slip_ratio[i] = r.f32();
    for (int i = 0; i < kWheels; ++i) p.wheel_slip_angle_rad[i] = r.f32();
    for (int i = 0; i < kWheels; ++i) p.wheel_omega_rps[i] = r.f32();
    p.rain_level = r.f32(); p.outside_temp_c = r.f32(); p.oracle_mu = r.f32();
    p.preview_count = r.u8(); r.u8(); r.u8(); r.u8();
    p.preview_ds_m = r.f32();
    for (int i = 0; i < kMaxPreview; ++i) p.preview_curvature[i] = r.f32();
    return DecodeStatus::OK;
}

DecodeStatus decode_output(const uint8_t* data, size_t len, OutputPacket& p) {
    Reader r{data};
    DecodeStatus st = read_header(data, len, kOutputPacketSize, kMsgOutput, uint16_t(kOutputPayloadSize), r, p.hdr);
    if (st != DecodeStatus::OK) return st;
    p.source_seq = r.u32();
    p.decision = Decision(r.u8()); p.state = State(r.u8()); p.evidence = Evidence(r.u8()); p.out_flags = r.u8();
    p.reasons = r.u32();
    p.auth_accel_mps2 = r.f32(); p.auth_steer_rad = r.f32(); p.advisory_speed_mps = r.f32();
    p.mu_est = r.f32(); p.mu_safe = r.f32(); p.confidence = r.f32(); p.demand_ratio = r.f32();
    p.mu_proven = r.f32(); p.preview_speed_limit_mps = r.f32();
    p.cycle_exec_us = r.u32(); p.input_age_us = r.u32(); p.missed_deadlines = r.u32(); p.packets_rejected = r.u32();
    return DecodeStatus::OK;
}

const char* decode_status_name(DecodeStatus s) {
    switch (s) {
        case DecodeStatus::OK: return "OK";
        case DecodeStatus::BAD_LENGTH: return "BAD_LENGTH";
        case DecodeStatus::BAD_MAGIC: return "BAD_MAGIC";
        case DecodeStatus::BAD_VERSION: return "BAD_VERSION";
        case DecodeStatus::BAD_TYPE: return "BAD_TYPE";
        case DecodeStatus::BAD_PAYLOAD_LEN: return "BAD_PAYLOAD_LEN";
        case DecodeStatus::BAD_CRC: return "BAD_CRC";
    }
    return "?";
}

}  // namespace gg
