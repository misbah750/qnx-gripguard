// GG_INPUT_V1 / GG_OUTPUT_V1 wire format (docs/protocol.md).
// Explicit big-endian serialization; floats are IEEE-754 binary32.
// Never memcpy these structs onto the wire.
#pragma once

#include <cstddef>
#include <cstdint>

#include "gg/types.h"

namespace gg {

constexpr uint8_t kProtocolVersion = 1;
constexpr uint8_t kMsgInput = 1;
constexpr uint8_t kMsgOutput = 2;
constexpr size_t kHeaderSize = 32;
constexpr size_t kInputPayloadSize = 168;
constexpr size_t kOutputPayloadSize = 64;
constexpr size_t kInputPacketSize = kHeaderSize + kInputPayloadSize + 4;    // 204
constexpr size_t kOutputPacketSize = kHeaderSize + kOutputPayloadSize + 4;  // 100

// Input validity bits
namespace valid {
enum : uint32_t {
    WHEEL_SLIP_RATIO = 1u << 0,
    WHEEL_SLIP_ANGLE = 1u << 1,
    WHEEL_OMEGA = 1u << 2,
    PREVIEW = 1u << 3,
    RAIN = 1u << 4,
    OUTSIDE_TEMP = 1u << 5,
    ORACLE_MU = 1u << 31  // evaluation only; rejected unless Guardian runs in oracle mode
};
}

// Output flag bits
namespace outflag {
enum : uint8_t { ORACLE_MODE = 1u << 0, LOCKSTEP = 1u << 1, WHEEL_DATA_USED = 1u << 2 };
}

struct Header {
    uint8_t version = kProtocolVersion;
    uint8_t msg_type = 0;
    uint16_t flags = 0;
    uint32_t seq = 0;
    uint64_t sim_time_ns = 0;
    uint64_t mono_time_ns = 0;
    uint16_t payload_len = 0;
};

struct InputPacket {
    Header hdr;
    uint32_t validity = 0;
    // measured telemetry (vehicle frame, ISO: x forward, y left, yaw positive counter-clockwise)
    float speed_mps = 0, accel_x_mps2 = 0, accel_y_mps2 = 0, yaw_rate_rps = 0, steer_meas_rad = 0;
    // planner request
    float req_target_speed_mps = 0, req_accel_mps2 = 0, req_steer_rad = 0;
    // optional wheel telemetry: FL, FR, RL, RR
    float wheel_slip_ratio[kWheels] = {0, 0, 0, 0};
    float wheel_slip_angle_rad[kWheels] = {0, 0, 0, 0};
    float wheel_omega_rps[kWheels] = {0, 0, 0, 0};
    // context signals and evaluation-only oracle
    float rain_level = 0, outside_temp_c = 0, oracle_mu = 0;
    // look-ahead horizon
    uint8_t preview_count = 0;
    float preview_ds_m = 0;
    float preview_curvature[kMaxPreview] = {};
};

struct OutputPacket {
    Header hdr;
    uint32_t source_seq = 0;
    Decision decision = Decision::REJECT;
    State state = State::INITIALIZING;
    Evidence evidence = Evidence::PRIOR;
    uint8_t out_flags = 0;
    uint32_t reasons = 0;
    float auth_accel_mps2 = 0, auth_steer_rad = 0, advisory_speed_mps = 0;
    float mu_est = 0, mu_safe = 0, confidence = 0, demand_ratio = 0;
    float mu_proven = 0, preview_speed_limit_mps = 0;
    uint32_t cycle_exec_us = 0, input_age_us = 0, missed_deadlines = 0, packets_rejected = 0;
};

uint32_t crc32(const uint8_t* data, size_t len);  // CRC-32/IEEE (same as zlib.crc32)

// Encoders write exactly kInputPacketSize / kOutputPacketSize bytes; they set
// magic, version, type and payload length, and append the CRC.
void encode_input(const InputPacket& p, uint8_t* out);
void encode_output(const OutputPacket& p, uint8_t* out);

enum class DecodeStatus { OK, BAD_LENGTH, BAD_MAGIC, BAD_VERSION, BAD_TYPE, BAD_PAYLOAD_LEN, BAD_CRC };
const char* decode_status_name(DecodeStatus s);

DecodeStatus decode_input(const uint8_t* data, size_t len, InputPacket& out);
DecodeStatus decode_output(const uint8_t* data, size_t len, OutputPacket& out);

// Serial-number arithmetic: true if a is newer than b (handles 32-bit wrap).
inline bool seq_newer(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) > 0; }

}  // namespace gg
