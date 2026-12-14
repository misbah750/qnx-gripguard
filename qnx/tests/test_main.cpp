// Unit tests for the portable Guardian core (SRS 10.1). Build with any C++14
// compiler; no QNX headers needed. Usage: gg_tests [path/to/protocol_vectors.txt]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "gg/config.h"
#include "gg/envelope.h"
#include "gg/estimator.h"
#include "gg/governor.h"
#include "gg/guardian.h"
#include "gg/monitor.h"
#include "gg/protocol.h"
#include "gg/ring.h"
#include "gg/state_machine.h"
#include "gg/validator.h"

using namespace gg;

// ------------------------------------------------------------ mini framework --
static int g_failures = 0, g_checks = 0;
struct TestCase {
    const char* name;
    void (*fn)();
};
static std::vector<TestCase>& registry() {
    static std::vector<TestCase> r;
    return r;
}
struct Register {
    Register(const char* n, void (*f)()) { registry().push_back({n, f}); }
};
#define TEST(name)                          \
    static void name();                     \
    static Register reg_##name(#name, name); \
    static void name()
#define CHECK(c)                                                                  \
    do {                                                                          \
        ++g_checks;                                                               \
        if (!(c)) {                                                               \
            ++g_failures;                                                         \
            std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);           \
        }                                                                         \
    } while (0)
#define CHECK_NEAR(a, b, tol)                                                                          \
    do {                                                                                               \
        ++g_checks;                                                                                    \
        double va_ = (a), vb_ = (b);                                                                   \
        if (!(std::fabs(va_ - vb_) <= (tol))) {                                                       \
            ++g_failures;                                                                              \
            std::printf("  FAIL %s:%d: %s = %.6g, expected %.6g (tol %g)\n", __FILE__, __LINE__, #a, va_, \
                        vb_, double(tol));                                                             \
        }                                                                                              \
    } while (0)

static const char* g_vectors_path = "../test_vectors/protocol_vectors.txt";

// ------------------------------------------------------------------ helpers --
static InputPacket make_input(uint32_t seq, uint64_t sim_ms) {
    InputPacket p;
    p.hdr.seq = seq;
    p.hdr.sim_time_ns = sim_ms * 1000000ull;
    p.hdr.mono_time_ns = 42;
    p.speed_mps = 15.0f;
    p.req_target_speed_mps = 15.0f;
    return p;
}

static std::vector<uint8_t> enc(const InputPacket& p) {
    std::vector<uint8_t> b(kInputPacketSize);
    encode_input(p, b.data());
    return b;
}

// ----------------------------------------------------------------- protocol --
TEST(crc32_known_vector) {
    const char* s = "123456789";
    CHECK(crc32(reinterpret_cast<const uint8_t*>(s), 9) == 0xCBF43926u);
}

TEST(protocol_sizes) {
    CHECK(kInputPacketSize == 204);
    CHECK(kOutputPacketSize == 100);
}

TEST(input_roundtrip) {
    InputPacket p = make_input(77, 1234);
    p.validity = valid::PREVIEW | valid::RAIN;
    p.accel_y_mps2 = -2.5f;
    p.req_steer_rad = 0.07f;
    p.rain_level = 0.8f;
    p.preview_count = 3;
    p.preview_ds_m = 4.0f;
    p.preview_curvature[2] = 0.02f;
    std::vector<uint8_t> b = enc(p);
    CHECK(std::memcmp(b.data(), "GGRD", 4) == 0);
    InputPacket q;
    CHECK(decode_input(b.data(), b.size(), q) == DecodeStatus::OK);
    CHECK(q.hdr.seq == 77 && q.hdr.sim_time_ns == 1234000000ull);
    CHECK(q.validity == (valid::PREVIEW | valid::RAIN));
    CHECK(q.accel_y_mps2 == -2.5f && q.req_steer_rad == 0.07f && q.rain_level == 0.8f);
    CHECK(q.preview_count == 3 && q.preview_curvature[2] == 0.02f);
}

TEST(output_roundtrip) {
    OutputPacket o;
    o.hdr.seq = 9;
    o.source_seq = 77;
    o.decision = Decision::CONSTRAIN;
    o.state = State::LIMITED;
    o.evidence = Evidence::SLIP_LIMITED;
    o.reasons = reason::PREVIEW_SPEED_EXCEEDED | reason::SLIP_EVIDENCE;
    o.auth_accel_mps2 = -1.25f;
    o.mu_safe = 0.3f;
    o.cycle_exec_us = 55;
    uint8_t b[kOutputPacketSize];
    encode_output(o, b);
    OutputPacket q;
    CHECK(decode_output(b, sizeof b, q) == DecodeStatus::OK);
    CHECK(q.source_seq == 77 && q.decision == Decision::CONSTRAIN && q.state == State::LIMITED);
    CHECK(q.evidence == Evidence::SLIP_LIMITED && q.reasons == o.reasons);
    CHECK(q.auth_accel_mps2 == -1.25f && q.mu_safe == 0.3f && q.cycle_exec_us == 55);
}

TEST(decode_rejects_corruption) {
    std::vector<uint8_t> b = enc(make_input(1, 20));
    InputPacket q;
    b[50] ^= 0x01;
    CHECK(decode_input(b.data(), b.size(), q) == DecodeStatus::BAD_CRC);
    CHECK(decode_input(b.data(), b.size() - 1, q) == DecodeStatus::BAD_LENGTH);
    std::vector<uint8_t> c = enc(make_input(1, 20));
    c[0] = 'X';
    CHECK(decode_input(c.data(), c.size(), q) == DecodeStatus::BAD_MAGIC);
}

TEST(sequence_wrap) {
    CHECK(seq_newer(1u, 0xFFFFFFFFu));
    CHECK(!seq_newer(5u, 5u));
    CHECK(!seq_newer(4u, 5u));
    CHECK(seq_newer(6u, 5u));
}

static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

TEST(cross_language_vectors) {
    FILE* f = std::fopen(g_vectors_path, "r");
    if (!f) {
        std::printf("  (skipped: %s not found; run scripts/gen_test_vectors.py)\n", g_vectors_path);
        return;
    }
    char line[4096];
    int n = 0;
    while (std::fgets(line, sizeof line, f)) {
        if (line[0] == '#' || line[0] == '\n') continue;
        char* kind = std::strtok(line, "|");
        char* hex = std::strtok(nullptr, "|");
        char* fields = std::strtok(nullptr, "|\r\n");
        if (!kind || !hex) continue;
        std::vector<uint8_t> bytes;
        for (size_t i = 0; hex[i] && hex[i + 1]; i += 2) bytes.push_back(uint8_t(hexval(hex[i]) * 16 + hexval(hex[i + 1])));
        ++n;
        if (std::strcmp(kind, "input") == 0) {
            InputPacket p;
            CHECK(decode_input(bytes.data(), bytes.size(), p) == DecodeStatus::OK);
            std::vector<uint8_t> again = enc(p);
            CHECK(again == bytes);  // C++ encoder reproduces the Python bytes exactly
            if (fields && std::strstr(fields, "seq=")) {
                CHECK(p.hdr.seq == uint32_t(std::atol(std::strstr(fields, "seq=") + 4)));
            }
        } else if (std::strcmp(kind, "output") == 0) {
            OutputPacket o;
            CHECK(decode_output(bytes.data(), bytes.size(), o) == DecodeStatus::OK);
            uint8_t again[kOutputPacketSize];
            encode_output(o, again);
            CHECK(bytes.size() == kOutputPacketSize && std::memcmp(again, bytes.data(), kOutputPacketSize) == 0);
            if (fields && std::strstr(fields, "source_seq=")) {
                CHECK(o.source_seq == uint32_t(std::atol(std::strstr(fields, "source_seq=") + 11)));
            }
        } else if (std::strcmp(kind, "corrupt") == 0) {
            InputPacket p;
            CHECK(decode_input(bytes.data(), bytes.size(), p) == DecodeStatus::BAD_CRC);
        }
    }
    std::fclose(f);
    CHECK(n >= 3);
}

// ---------------------------------------------------------------- validator --
TEST(validator_sequence_and_gaps) {
    Config cfg;
    PacketValidator v(cfg, false);
    Snapshot s;
    std::vector<uint8_t> b1 = enc(make_input(10, 1000));
    CHECK(v.validate(b1.data(), b1.size(), 0, s).action == RxAction::PUBLISH);
    CHECK(v.validate(b1.data(), b1.size(), 0, s).action == RxAction::DROP);  // duplicate
    std::vector<uint8_t> old = enc(make_input(9, 1020));
    RxResult r = v.validate(old.data(), old.size(), 0, s);
    CHECK(r.action == RxAction::DROP && (r.reasons & reason::OUT_OF_ORDER_PACKET));
    std::vector<uint8_t> b2 = enc(make_input(13, 1060));  // two packets lost, 60 ms sim gap
    CHECK(v.validate(b2.data(), b2.size(), 0, s).action == RxAction::PUBLISH);
    CHECK(v.lost() == 2 && !s.sim_gap);
    CHECK((s.rx_reasons & reason::OUT_OF_ORDER_PACKET) != 0);  // reported with the next valid sample
    std::vector<uint8_t> b3 = enc(make_input(14, 1300));       // 240 ms of simulation time missing
    CHECK(v.validate(b3.data(), b3.size(), 0, s).action == RxAction::PUBLISH);
    CHECK(s.sim_gap && (s.rx_reasons & reason::STALE_TELEMETRY));
}

TEST(validator_ground_truth_field) {
    Config cfg;
    InputPacket p = make_input(1, 20);
    p.validity = valid::ORACLE_MU;
    p.oracle_mu = 0.4f;
    std::vector<uint8_t> b = enc(p);
    Snapshot s;
    PacketValidator normal(cfg, false);
    RxResult r = normal.validate(b.data(), b.size(), 0, s);
    CHECK(r.action == RxAction::REPLY_REJECT && (r.reasons & reason::GROUND_TRUTH_FIELD_REJECTED));
    PacketValidator oracle(cfg, true);
    CHECK(oracle.validate(b.data(), b.size(), 0, s).action == RxAction::PUBLISH);
}

TEST(validator_invalid_telemetry) {
    Config cfg;
    PacketValidator v(cfg, false);
    InputPacket p = make_input(1, 20);
    p.yaw_rate_rps = NAN;
    std::vector<uint8_t> b = enc(p);
    Snapshot s;
    RxResult r = v.validate(b.data(), b.size(), 0, s);
    CHECK(r.action == RxAction::REPLY_REJECT && (r.reasons & reason::INVALID_TELEMETRY));
}

// ----------------------------------------------------------------- envelope --
TEST(envelope_math) {
    CHECK_NEAR(env::curvature(0.1, 2.8), std::tan(0.1) / 2.8, 1e-12);
    CHECK_NEAR(env::lateral_accel(10.0, 0.02), 2.0, 1e-12);
    CHECK_NEAR(env::envelope_radius(0.75, 0.25), 0.75 * 0.25 * kG, 1e-12);
    CHECK_NEAR(env::residual_capacity(3.0, 5.0), 0.0, 0.0);  // negative argument guarded
    CHECK_NEAR(env::residual_capacity(5.0, 3.0), 4.0, 1e-12);
    CHECK(env::curve_speed(3.0, 0.0) > 1e5);                // straight path
    CHECK(env::demand_ratio(1.0, 1.0, 0.0) > 1e5);           // invalid envelope never "safe"
    CHECK_NEAR(env::required_decel(20.0, 10.0, 50.0), 3.0, 1e-12);
    CHECK_NEAR(env::required_decel(8.0, 10.0, 50.0), 0.0, 0.0);
    CHECK_NEAR(env::mrm_decel(0.74, 0.0, 4.0), 0.74, 1e-12);
    CHECK_NEAR(env::allowed_approach_speed(10.0, 2.0, 25.0), std::sqrt(200.0), 1e-12);
}

// ----------------------------------------------------------------- governor --
static GovernorInput gin(double v, double accel, double steer, double mu) {
    GovernorInput g;
    g.v = v;
    g.req_accel = accel;
    g.req_steer = steer;
    g.req_target_speed = v;
    g.mu_safe = mu;
    return g;
}

TEST(governor_approves_inside_envelope) {
    Config cfg;
    GovernorOutput o = govern(cfg, gin(10.0, 1.0, 0.02, 0.9));
    CHECK(o.decision == Decision::APPROVE);
    CHECK_NEAR(o.accel, 1.0, 1e-9);
    CHECK_NEAR(o.steer, 0.02, 1e-9);
    CHECK((o.reasons & reason::OK_WITHIN_ENVELOPE) != 0);
}

TEST(governor_constrains_combined_demand) {
    Config cfg;
    // mu 0.5 -> A = 3.68 m/s^2. Lateral 3.0 alone and braking 4.0 alone are both "plausible";
    // together they exceed the envelope.
    const double v = 10.0;
    const double steer = std::atan(3.0 * cfg.wheelbase_m / (v * v));
    GovernorOutput o = govern(cfg, gin(v, -4.0, steer, 0.5));
    CHECK(o.decision == Decision::CONSTRAIN);
    CHECK((o.reasons & reason::COMBINED_DEMAND_EXCEEDED) != 0);
    CHECK(o.rho_auth <= 1.0 + 1e-6);
    CHECK_NEAR(o.ay_auth, 3.0, 1e-6);  // path preserved, braking reduced
    CHECK(o.accel < 0.0 && o.accel > -4.0);
}

TEST(governor_lateral_saturation_priority) {
    Config cfg;
    const double v = 20.0;
    const double steer = std::atan(6.0 * cfg.wheelbase_m / (v * v));  // 6 m/s^2 requested
    GovernorOutput o = govern(cfg, gin(v, 0.0, steer, 0.5));
    CHECK(o.decision == Decision::CONSTRAIN);
    CHECK_NEAR(std::fabs(o.ay_auth), cfg.lateral_share_saturated * o.A, 1e-6);
    CHECK(o.accel < -0.1);  // remaining capacity used for braking
    CHECK(o.rho_auth <= 1.0 + 1e-6);
}

TEST(governor_envelope_property_random) {
    Config cfg;
    unsigned seed = 12345u;
    auto rnd = [&seed]() {
        seed = seed * 1103515245u + 12345u;
        return double((seed >> 8) & 0xFFFFFF) / double(0xFFFFFF);
    };
    int violations = 0;
    for (int i = 0; i < 20000; ++i) {
        GovernorInput g = gin(1.0 + 34.0 * rnd(), -10.0 + 15.0 * rnd(), -0.55 + 1.1 * rnd(), 0.05 + 1.1 * rnd());
        g.have_prev = rnd() > 0.3;
        g.prev_accel = -8.0 + 10.0 * rnd();
        g.prev_steer = -0.5 + rnd();
        g.preview_count = int(rnd() * 16.0);
        float curv[kMaxPreview];
        for (float& c : curv) c = float(-0.05 + 0.1 * rnd());
        g.preview_curvature = curv;
        g.preview_ds = 1.0 + 7.0 * rnd();
        g.ay_meas = -8.0 + 16.0 * rnd();
        GovernorOutput o = govern(cfg, g);
        if (!(o.rho_auth <= 1.0 + 1e-6) || !is_finite(o.accel) || !is_finite(o.steer)) ++violations;
    }
    CHECK(violations == 0);
}

TEST(governor_lookahead_brakes_before_curve) {
    Config cfg;
    GovernorInput g = gin(20.0, 0.5, 0.0, 0.5);  // straight now, planner still accelerating
    float curv[kMaxPreview] = {};
    for (int i = 7; i < 16; ++i) curv[i] = 1.0f / 50.0f;  // R = 50 m curve from 40 m ahead
    g.preview_count = 16;
    g.preview_ds = 5.0;
    g.preview_curvature = curv;
    GovernorOutput o = govern(cfg, g);
    CHECK(o.decision == Decision::CONSTRAIN);
    CHECK((o.reasons & reason::PREVIEW_SPEED_EXCEEDED) != 0);
    CHECK(o.accel < -1.0);
    CHECK(o.preview_speed_limit > 0.0 && o.preview_speed_limit < 20.0);
    GovernorInput dry = g;
    dry.mu_safe = 1.0;  // same curve on a high-grip road: no intervention needed
    CHECK(govern(cfg, dry).decision == Decision::APPROVE);
}

TEST(governor_uses_measured_lateral_load) {
    Config cfg;
    // curve exit on ice: the planner has unwound the steering, the car still pulls 1.0 m/s^2
    GovernorInput g = gin(8.5, 2.5, 0.0, 0.15);
    const double A = env::envelope_radius(cfg.eta, 0.15);
    GovernorOutput blind = govern(cfg, g);
    g.ay_meas = 1.0;
    GovernorOutput aware = govern(cfg, g);
    CHECK(aware.accel < blind.accel);
    CHECK(aware.accel <= cfg.drive_traction_fraction * std::sqrt(A * A - 1.0) + 1e-9);
    CHECK(aware.decision == Decision::CONSTRAIN);
}

TEST(governor_traction_fraction_limits_acceleration) {
    Config cfg;
    GovernorOutput o = govern(cfg, gin(10.0, 1.5, 0.0, 0.15));  // straight, ice
    const double A = env::envelope_radius(cfg.eta, 0.15);
    CHECK_NEAR(o.accel, cfg.drive_traction_fraction * A, 1e-9);
    GovernorOutput b = govern(cfg, gin(10.0, -1.5, 0.0, 0.15));  // braking uses all four wheels
    CHECK_NEAR(b.accel, -A, 1e-9);
}

TEST(governor_reject_output) {
    Config cfg;
    GovernorInput g = gin(12.0, 0.0, 0.0, 0.5);
    g.have_prev = true;
    g.prev_accel = 1.5;
    g.prev_steer = 0.03;
    GovernorOutput o = reject_output(cfg, g, reason::COMMAND_OUT_OF_RANGE);
    CHECK(o.decision == Decision::REJECT);
    CHECK_NEAR(o.steer, 0.03, 1e-9);
    CHECK(o.accel <= 0.0);
    CHECK(!command_in_range(cfg, 0.0, 2.0, 10.0));
    CHECK(!command_in_range(cfg, NAN, 0.0, 10.0));
    CHECK(command_in_range(cfg, -3.0, 0.1, 10.0));
}

TEST(governor_grip_aware_minimum_risk) {
    Config cfg;
    GovernorInput g = gin(15.0, -6.0, 0.0, 0.10);
    g.mode = GovernorMode::MINIMUM_RISK;
    GovernorOutput o = govern(cfg, g);
    CHECK(o.decision == Decision::MINIMUM_RISK);
    CHECK(o.accel < 0.0);
    CHECK(-o.accel <= env::envelope_radius(cfg.eta, 0.10) + 1e-9);  // ~0.74 m/s^2, not 4
}

TEST(governor_invalid_model_never_approves) {
    Config cfg;
    GovernorOutput o = govern(cfg, gin(10.0, 0.5, 0.0, 0.0));
    CHECK(o.decision == Decision::MINIMUM_RISK);
    CHECK((o.reasons & reason::MODEL_PARAMETER_INVALID) != 0);
}

// ---------------------------------------------------------------- estimator --
static EstimatorInput steady(double v, double ay, const Config& cfg) {
    EstimatorInput e;
    e.v = v;
    e.ay = ay;
    e.yaw_rate = ay / v;
    // steering consistent with the linear bicycle reference
    e.steer_meas = e.yaw_rate * (cfg.wheelbase_m + cfg.understeer_gradient * v * v) / v;
    return e;
}

TEST(estimator_prior_and_context) {
    Config cfg;
    GripEstimator est(cfg);
    GripEstimate g;
    for (int i = 0; i < 20; ++i) g = est.update(steady(15.0, 0.5, cfg));
    CHECK(g.evidence == Evidence::PRIOR);
    CHECK_NEAR(g.mu_safe, cfg.mu_prior, 1e-9);
    EstimatorInput wet = steady(15.0, 0.5, cfg);
    wet.rain_valid = true;
    wet.rain_level = 0.9;
    g = est.update(wet);
    CHECK_NEAR(g.mu_prior, cfg.mu_prior_wet, 1e-9);
    CHECK((g.reasons & reason::CONTEXT_PRIOR_LOWERED) != 0);
    EstimatorInput cold = wet;
    cold.temp_valid = true;
    cold.outside_temp_c = -2.0;
    g = est.update(cold);
    CHECK_NEAR(g.mu_prior, cfg.mu_prior_freezing, 1e-9);
    Config bad = cfg;
    bad.mu_prior_wet = 0.9;  // a context prior above the base prior would raise grip
    char err[128];
    CHECK(!validate_config(bad, err, sizeof err));
}

TEST(estimator_proven_bound_and_decay) {
    Config cfg;
    GripEstimator est(cfg);
    GripEstimate g;
    for (int i = 0; i < 50; ++i) g = est.update(steady(15.0, 6.0, cfg));  // 0.61 g without slip
    CHECK(g.mu_proven > 0.55);
    CHECK(g.evidence == Evidence::PROVEN);
    CHECK(g.mu_safe > cfg.mu_prior);
    // unwind over 1 s like a real vehicle (both speed and lateral acceleration), ~12.5 m
    double travelled = 0.0;
    for (int i = 1; i <= 50; ++i) {
        const double f = i / 50.0;
        EstimatorInput e = steady(15.0 - 5.0 * f, 6.0 - 5.8 * f, cfg);
        e.dt_s = 0.02;
        g = est.update(e);
        travelled += e.v * e.dt_s;
    }
    CHECK(!g.slip_evidence);
    const double excess = g.mu_proven - cfg.mu_floor;
    // drive 50 m gently: excess above the floor halves
    EstimatorInput gentle = steady(10.0, 0.2, cfg);
    gentle.dt_s = 0.02;
    for (int i = 0; i < 250; ++i) g = est.update(gentle);  // 250 * 0.2 m = 50 m
    CHECK_NEAR(g.mu_proven - cfg.mu_floor, 0.5 * excess, 0.03);
    (void)travelled;
}

TEST(estimator_slip_ceiling_from_wheel_slip) {
    Config cfg;
    GripEstimator est(cfg);
    GripEstimate g;
    for (int i = 0; i < 20; ++i) g = est.update(steady(12.0, 1.0, cfg));
    EstimatorInput slip = steady(12.0, 1.4, cfg);
    slip.slip_ratio_valid = true;
    slip.slip_ratio[0] = slip.slip_ratio[1] = -0.35f;
    for (int i = 0; i < 6; ++i) g = est.update(slip);
    CHECK(g.slip_evidence);
    CHECK((g.reasons & reason::SLIP_EVIDENCE) != 0);
    CHECK(g.evidence == Evidence::SLIP_LIMITED);
    CHECK(g.mu_safe < 0.2 && g.mu_safe > 0.1);
    // the driver eases off while the evidence is still active: the ceiling must not follow
    EstimatorInput eased = slip;
    eased.ay = 0.1;
    eased.yaw_rate = 0.1 / 12.0;
    eased.steer_meas = eased.yaw_rate * (cfg.wheelbase_m + cfg.understeer_gradient * 144.0) / 12.0;
    for (int i = 0; i < 4; ++i) g = est.update(eased);
    CHECK(g.slip_evidence);
    CHECK(g.mu_ceiling > 0.1);
}

TEST(estimator_sudden_grip_drop_not_optimistic) {
    Config cfg;
    GripEstimator est(cfg);
    GripEstimate g;
    // accelerate hard on dry (0.19 g), then hit ice that only gives 0.09 g
    for (int i = 0; i < 30; ++i) {
        EstimatorInput e = steady(14.0, 0.0, cfg);
        e.ax = 1.84;
        e.have_prev_auth = true;
        e.prev_auth_accel = 1.84;
        g = est.update(e);
    }
    for (int i = 0; i < 25; ++i) {
        EstimatorInput e = steady(14.0, 0.0, cfg);
        e.ax = 0.9;
        e.have_prev_auth = true;
        e.prev_auth_accel = 1.84;
        e.slip_ratio_valid = true;
        e.slip_ratio[2] = e.slip_ratio[3] = 0.2f;  // driven wheels spinning
        g = est.update(e);
    }
    CHECK(g.slip_evidence);
    CHECK(g.mu_safe < 0.12);  // from the ice samples (0.092 g + margin), not the dry ones (0.19 g)
}

TEST(estimator_slip_from_yaw_residual) {
    Config cfg;
    GripEstimator est(cfg);
    GripEstimate g;
    EstimatorInput e = steady(15.0, 2.0, cfg);
    for (int i = 0; i < 20; ++i) g = est.update(e);
    CHECK(!g.slip_evidence);
    e.yaw_rate *= 0.3;  // vehicle turns far less than the steering asks: understeer slide
    e.ay *= 0.3;        // consistent with the lower yaw rate, so confidence stays high
    for (int i = 0; i < 20; ++i) g = est.update(e);
    CHECK(g.slip_evidence);
    CHECK(g.mu_ceiling < 0.3);
}

TEST(estimator_accel_shortfall_is_lag_aware) {
    Config cfg;
    // (a) the vehicle follows a -4 m/s^2 brake command with a normal 0.15 s lag: no evidence
    GripEstimator est(cfg);
    GripEstimate g;
    double ax = 0.0;
    for (int i = 0; i < 100; ++i) {
        EstimatorInput e = steady(15.0, 0.0, cfg);
        e.have_prev_auth = true;
        e.prev_auth_accel = -4.0;
        ax += (-4.0 - ax) * 0.02 / (0.15 + 0.02);
        e.ax = ax;
        g = est.update(e);
        CHECK(!g.slip_evidence);
    }
    // (b) same command, but the tyres only deliver -1.2 m/s^2 (saturated on ice): evidence
    GripEstimator est2(cfg);
    for (int i = 0; i < 50; ++i) {
        EstimatorInput e = steady(15.0, 0.0, cfg);
        e.have_prev_auth = true;
        e.prev_auth_accel = -4.0;
        e.ax = -1.2;
        g = est2.update(e);
    }
    CHECK(g.slip_evidence);
    CHECK(g.mu_ceiling < 0.2);
}

TEST(estimator_ceiling_relaxes_multiplicatively) {
    Config cfg;
    GripEstimator est(cfg);
    GripEstimate g;
    for (int i = 0; i < 20; ++i) {  // braking shortfall on ice sets a low ceiling
        EstimatorInput e = steady(10.0, 0.0, cfg);
        e.have_prev_auth = true;
        e.prev_auth_accel = -4.0;
        e.ax = -1.0;
        g = est.update(e);
    }
    CHECK(g.slip_evidence);
    const double c0 = g.mu_ceiling;
    EstimatorInput cruise = steady(10.0, 0.0, cfg);  // then cruise without evidence
    for (int i = 0; i < 20; ++i) g = est.update(cruise);  // let the evidence clear (persistence)
    const double c1 = g.mu_ceiling;
    for (int i = 0; i < 500; ++i) g = est.update(cruise);  // 500 * 0.2 m = 100 m
    CHECK_NEAR(g.mu_ceiling / c1, std::pow(2.0, 100.0 / cfg.ceiling_doubling_distance_m), 0.02);
    CHECK(c1 < 1.1 * c0);
}

TEST(estimator_low_confidence_fallback) {
    Config cfg;
    GripEstimator est(cfg);
    GripEstimate g;
    EstimatorInput e;
    e.v = 15.0;
    e.ay = 5.0;
    e.yaw_rate = 0.0;  // contradicts the lateral acceleration
    for (int i = 0; i < 100; ++i) g = est.update(e);
    CHECK(g.confidence < cfg.low_conf_threshold);
    CHECK(g.evidence == Evidence::FALLBACK);
    CHECK(g.mu_safe <= cfg.mu_fallback + 1e-9);
}

TEST(estimator_oracle_mode) {
    Config cfg;
    GripEstimator est(cfg);
    EstimatorInput e = steady(15.0, 1.0, cfg);
    e.oracle_valid = true;
    e.oracle_mu = 0.15;
    GripEstimate g = est.update(e);
    CHECK(g.evidence == Evidence::ORACLE);
    CHECK_NEAR(g.mu_safe, 0.15, 1e-9);
}

// ------------------------------------------------------------ state machine --
TEST(state_machine_transitions) {
    Config cfg;
    SafetyStateMachine sm(cfg);
    SampleConditions ok;
    for (int i = 0; i < 4; ++i) sm.on_sample(ok);
    CHECK(sm.state() == State::INITIALIZING);
    sm.on_sample(ok);
    CHECK(sm.state() == State::NORMAL);
    SampleConditions con;
    con.constrained = true;
    sm.on_sample(con);
    CHECK(sm.state() == State::LIMITED);
    for (int i = 0; i < 9; ++i) sm.on_sample(ok);
    CHECK(sm.state() == State::LIMITED);
    sm.on_sample(ok);
    CHECK(sm.state() == State::NORMAL);
    // stale input: DEGRADED on the first timer cycle, MINIMUM_RISK on the next (GG-NFR-004)
    sm.on_tick(true);
    CHECK(sm.state() == State::DEGRADED);
    sm.on_tick(true);
    CHECK(sm.state() == State::MINIMUM_RISK);
    // recovery needs recovery_samples consecutive good samples, not one packet
    sm.on_sample(ok);
    CHECK(sm.state() == State::RECOVERY);
    for (int i = 0; i < 18; ++i) sm.on_sample(ok);
    CHECK(sm.state() == State::RECOVERY);
    sm.on_sample(ok);
    CHECK(sm.state() == State::NORMAL);
    SampleConditions bad;
    bad.low_confidence = true;
    sm.on_sample(bad);
    CHECK(sm.state() == State::DEGRADED);
}

TEST(state_machine_invalid_and_fault) {
    Config cfg;
    SafetyStateMachine sm(cfg);
    SampleConditions ok, inv, fault;
    inv.valid = false;
    fault.internal_fault = true;
    for (int i = 0; i < 6; ++i) sm.on_sample(ok);
    for (int i = 0; i < 5; ++i) sm.on_sample(inv);
    CHECK(sm.state() == State::MINIMUM_RISK);
    sm.on_sample(fault);
    CHECK(sm.state() == State::FAULT_LATCHED);
    for (int i = 0; i < 50; ++i) sm.on_sample(ok);
    CHECK(sm.state() == State::FAULT_LATCHED);  // latched until restart
}

// ------------------------------------------------------- monitor and metrics --
TEST(actuation_monitor) {
    Config cfg;
    ActuationMonitor m(cfg);
    double meas = 0.0;
    bool mismatch = false;
    for (int i = 0; i < 100; ++i) {  // vehicle follows a 0.1 rad command with a lag
        meas += (0.1 - meas) * 0.02 / (cfg.act_tau_s + 0.02);
        mismatch = m.update(0.02, meas, true, 0.1);
    }
    CHECK(!mismatch);
    for (int i = 0; i < 15; ++i) mismatch = m.update(0.02, 0.0, true, 0.1);  // wheels stay straight
    CHECK(mismatch);
}

TEST(metrics_percentiles) {
    Metrics m;
    for (uint32_t i = 1; i <= 100; ++i) m.record_exec(i * 10, 20.0);
    CHECK(m.exec_percentile_us(50) >= 500 && m.exec_percentile_us(50) <= 510);
    CHECK(m.exec_max_us() == 1000);
    m.record_exec(25000, 20.0);
    CHECK(m.missed_deadlines() == 1);
}

TEST(u64_formatting) {
    char b[21];
    CHECK(std::strcmp(u64_to_dec(0, b), "0") == 0);
    CHECK(std::strcmp(u64_to_dec(18446744073709551615ull, b), "18446744073709551615") == 0);
    DecisionRecord r;
    r.mono_ns = 1234567890123456789ull;
    char line[1024];
    decision_record_to_csv(r, line, sizeof line);
    CHECK(std::strncmp(line, "1234567890123456789,0,", 22) == 0);
}

TEST(ring_buffer_bounded) {
    SpscRing<int, 4> r;
    for (int i = 0; i < 4; ++i) CHECK(r.push(i));
    CHECK(!r.push(99));
    CHECK(r.overflow() == 1);
    int v = -1;
    CHECK(r.pop(v) && v == 0);
}

// ------------------------------------------------------------------- config --
TEST(config_file_loading) {
    const char* path = "gg_test_config.tmp";
    FILE* f = std::fopen(path, "w");
    std::fputs("# test\neta = 0.7\nmu_prior = 0.6  # comment\npeer_ip = 10.0.0.2\n", f);
    std::fclose(f);
    Config cfg;
    char err[256];
    CHECK(load_config(path, cfg, err, sizeof err));
    CHECK_NEAR(cfg.eta, 0.7, 1e-12);
    CHECK(std::strcmp(cfg.peer_ip, "10.0.0.2") == 0);
    f = std::fopen(path, "w");
    std::fputs("not_a_key = 1\n", f);
    std::fclose(f);
    Config c2;
    CHECK(!load_config(path, c2, err, sizeof err));
    f = std::fopen(path, "w");
    std::fputs("eta = 3\n", f);
    std::fclose(f);
    Config c3;
    CHECK(!load_config(path, c3, err, sizeof err));
    std::remove(path);
}

// ------------------------------------------------------------ guardian core --
static void feed(Guardian& g, PacketValidator& v, InputPacket p, uint64_t now_ns, OutputPacket& out) {
    std::vector<uint8_t> b = enc(p);
    Snapshot s;
    RxResult r = v.validate(b.data(), b.size(), now_ns, s);
    DecisionRecord rec;
    if (r.action != RxAction::DROP) g.decide(s, r.action, s.rx_reasons, now_ns, out, rec);
}

TEST(guardian_dry_cruise_and_stale) {
    Config cfg;
    Guardian g(cfg, false);
    PacketValidator v(cfg, false);
    OutputPacket out;
    int approvals = 0;
    float achieved = 0.0f;
    for (uint32_t i = 1; i <= 100; ++i) {
        InputPacket p = make_input(i, 20 * i);
        p.req_accel_mps2 = 0.2f;
        p.accel_x_mps2 = achieved;  // the vehicle follows the authorized acceleration
        feed(g, v, p, uint64_t(i) * 20000000ull, out);
        achieved += (out.auth_accel_mps2 - achieved) * 0.02f / 0.17f;
        if (i <= uint32_t(cfg.init_samples)) CHECK(out.decision == Decision::MINIMUM_RISK);  // not yet initialised
        if (out.decision == Decision::APPROVE) ++approvals;
        CHECK(out.source_seq == i);
    }
    CHECK(g.state() == State::NORMAL);
    // after initialisation, the jerk limit brings the command back from the start-up braking
    // within (A + 0.2) / (jerk * dt) ~ 20 samples; everything after that is approved
    CHECK(approvals >= 100 - int(cfg.init_samples) - 21);
    CHECK(out.decision == Decision::APPROVE);
    DecisionRecord rec;
    const uint64_t last = 100ull * 20000000ull;
    CHECK(!g.tick(last + 50000000ull, out, rec));  // 50 ms: still fresh
    CHECK(g.tick(last + 120000000ull, out, rec));  // 120 ms: stale
    CHECK(out.decision == Decision::MINIMUM_RISK && (out.reasons & reason::STALE_TELEMETRY));
    CHECK(out.auth_accel_mps2 < 0.0f);
    CHECK(g.state() == State::DEGRADED);
    CHECK(g.tick(last + 140000000ull, out, rec));
    CHECK(g.state() == State::MINIMUM_RISK);
}

TEST(guardian_replay_is_deterministic) {
    Config cfg;
    std::vector<std::vector<uint8_t>> outs[2];
    for (int run = 0; run < 2; ++run) {
        Guardian g(cfg, false);
        PacketValidator v(cfg, false);
        for (uint32_t i = 1; i <= 200; ++i) {
            InputPacket p = make_input(i, 20 * i);
            p.req_steer_rad = float(0.1 * std::sin(i * 0.05));
            p.steer_meas_rad = p.req_steer_rad;
            p.accel_y_mps2 = float(p.speed_mps * p.speed_mps * std::tan(p.req_steer_rad) / 2.8);
            p.yaw_rate_rps = p.accel_y_mps2 / p.speed_mps;
            p.req_accel_mps2 = float(-2.0 * std::cos(i * 0.03));
            OutputPacket out;
            feed(g, v, p, uint64_t(i) * 20000000ull, out);
            out.hdr.mono_time_ns = 0;
            std::vector<uint8_t> b(kOutputPacketSize);
            encode_output(out, b.data());
            outs[run].push_back(b);
        }
    }
    CHECK(outs[0] == outs[1]);
}

// --------------------------------------------------------------------- main --
int main(int argc, char** argv) {
    if (argc > 1) g_vectors_path = argv[1];
    for (const TestCase& t : registry()) {
        const int before = g_failures;
        t.fn();
        std::printf("%s %s\n", g_failures == before ? "[ ok ]" : "[FAIL]", t.name);
    }
    std::printf("\n%d checks, %d failures, %u tests\n", g_checks, g_failures, unsigned(registry().size()));
    return g_failures == 0 ? 0 : 1;
}
