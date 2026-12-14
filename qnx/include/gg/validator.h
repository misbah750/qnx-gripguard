// Packet validation for the receive path (SRS GG-FR-001..007, 041, 042).
// Runs in the RX thread on QNX; owns sequence and simulation-time tracking.
#pragma once

#include <cstddef>
#include <cstdint>

#include "gg/config.h"
#include "gg/protocol.h"

namespace gg {

enum class RxAction {
    PUBLISH,       // valid: publish snapshot and trigger a decision
    REPLY_REJECT,  // header/CRC/sequence fine but content not usable: answer with REJECT
    DROP           // malformed, corrupt or old: no reply (its sequence cannot be trusted)
};

// What the safety cycle receives from the RX path.
struct Snapshot {
    InputPacket pkt;
    uint64_t rx_time_ns = 0;
    uint32_t rx_reasons = 0;        // packet-level reasons accumulated since the last publish
    bool sim_gap = false;           // simulation-time gap larger than sim_gap_ms before this packet
    uint32_t packets_rejected = 0;  // running total
    uint32_t packets_lost = 0;      // running total of sequence gaps
};

struct RxResult {
    RxAction action = RxAction::DROP;
    uint32_t reasons = 0;
};

class PacketValidator {
public:
    PacketValidator(const Config& cfg, bool oracle_mode) : cfg_(cfg), oracle_mode_(oracle_mode) {}

    // Validates one datagram. On PUBLISH or REPLY_REJECT, `snap` is filled.
    RxResult validate(const uint8_t* data, size_t len, uint64_t now_ns, Snapshot& snap);

    uint32_t rejected() const { return rejected_; }
    uint32_t lost() const { return lost_; }

private:
    bool telemetry_ok(const InputPacket& p) const;

    const Config& cfg_;
    bool oracle_mode_;
    bool have_last_ = false;
    uint32_t last_seq_ = 0;
    uint64_t last_sim_ns_ = 0;
    uint32_t pending_reasons_ = 0;
    uint32_t rejected_ = 0;
    uint32_t lost_ = 0;
};

}  // namespace gg
