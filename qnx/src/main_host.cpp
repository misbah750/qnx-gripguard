// Host runtime (Windows / Linux) for development, tests and the light-simulator demo.
// Single-threaded: select() with a timeout implements the same two triggers as the
// QNX runtime (new data -> decide now; period elapsed -> timer step). It is NOT a
// real-time runtime; timing numbers from it are only indicative.
#include <csignal>
#include <cstdio>

#include "gg/guardian.h"
#include "gg/platform.h"
#include "gg/runtime_common.h"

using namespace gg;

namespace {
volatile std::sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

void send_output(plat::UdpSocket& sock, OutputPacket& out, const plat::Peer& peer) {
    uint8_t buf[kOutputPacketSize];
    encode_output(out, buf);
    plat::udp_send(sock, buf, sizeof buf, peer);
}

void log_record(FILE* f, const DecisionRecord& r) {
    if (!f) return;
    char line[1024];
    decision_record_to_csv(r, line, sizeof line);
    std::fputs(line, f);
    std::fputc('\n', f);
}
}  // namespace

int main(int argc, char** argv) {
    Config cfg;
    RuntimeOptions opt;
    int rc = setup_runtime(argc, argv, cfg, opt);
    if (rc == -1) return 0;
    if (rc != 0) return rc;

    uint32_t allowed_ip = 0;
    if (!plat::parse_ipv4(cfg.peer_ip, allowed_ip)) {
        std::fprintf(stderr, "configuration error: bad peer_ip %s\n", cfg.peer_ip);
        return 2;
    }
    if (!plat::net_init()) {
        std::fprintf(stderr, "network init failed\n");
        return 3;
    }
    plat::UdpSocket sock;
    if (!plat::udp_bind(sock, uint16_t(cfg.listen_port))) {
        std::fprintf(stderr, "cannot bind UDP port %g\n", cfg.listen_port);
        return 3;
    }
    FILE* log = std::fopen(cfg.log_path, "w");
    if (log) {
        std::setvbuf(log, nullptr, _IOFBF, 1 << 16);
        std::fprintf(log, "%s\n", decision_record_csv_header());
    } else {
        std::fprintf(stderr, "warning: cannot open log %s\n", cfg.log_path);
    }
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    Guardian guardian(cfg, opt.oracle_mode);
    PacketValidator validator(cfg, opt.oracle_mode);
    Metrics metrics;
    plat::Peer peer;
    bool have_peer = false;
    uint32_t peer_rejects = 0;
    const uint64_t period_ns = uint64_t(cfg.cycle_period_ms * 1e6);
    uint64_t next_tick = plat::mono_ns() + period_ns;
    uint64_t last_packet = plat::mono_ns();

    std::printf("gripguard host runtime: port %g, period %g ms, %s%s, log %s\n", cfg.listen_port,
                cfg.cycle_period_ms, cfg.lockstep > 0.5 ? "lockstep" : "real-time",
                opt.oracle_mode ? ", EVALUATION ORACLE MODE" : "", cfg.log_path);
    std::fflush(stdout);

    uint8_t buf[512];
    OutputPacket out;
    DecisionRecord rec;
    while (!g_stop) {
        uint64_t now = plat::mono_ns();
        int wait_ms = now >= next_tick ? 0 : int((next_tick - now + 999999) / 1000000);
        plat::Peer from;
        int n = plat::udp_recv(sock, buf, sizeof buf, wait_ms, from);
        if (n > 0) {
            last_packet = plat::mono_ns();
            if (allowed_ip != 0 && from.ip != allowed_ip) {
                ++peer_rejects;
            } else {
                const uint64_t t0 = plat::mono_ns();
                Snapshot snap;
                RxResult r = validator.validate(buf, size_t(n), t0, snap);
                if (r.action != RxAction::DROP) {
                    guardian.decide(snap, r.action, snap.rx_reasons, t0, out, rec);
                    const uint32_t exec_us = uint32_t((plat::mono_ns() - t0) / 1000u);
                    metrics.record_exec(exec_us, cfg.cycle_period_ms);
                    out.cycle_exec_us = exec_us;
                    out.missed_deadlines = metrics.missed_deadlines();
                    rec.exec_us = exec_us;
                    peer = from;
                    have_peer = true;
                    send_output(sock, out, peer);
                    log_record(log, rec);
                }
            }
        }
        now = plat::mono_ns();
        if (now >= next_tick) {
            metrics.record_tick(now, cfg.cycle_period_ms);
            next_tick += period_ns;
            if (now > next_tick + period_ns) next_tick = now + period_ns;  // host overload: resynchronise
            if (have_peer && guardian.tick(now, out, rec)) {
                out.missed_deadlines = metrics.missed_deadlines();
                send_output(sock, out, peer);
                log_record(log, rec);
            }
            if (opt.exit_after_idle_s > 0 && double(now - last_packet) / 1e9 > opt.exit_after_idle_s) break;
        }
    }

    if (have_peer && guardian.shutdown_output(plat::mono_ns(), out)) send_output(sock, out, peer);
    metrics.print_summary("host");
    if (peer_rejects) std::printf("rejected %u packets from non-allowed peers\n", peer_rejects);
    if (log) std::fclose(log);
    plat::udp_close(sock);
    plat::net_shutdown();
    return 0;
}
