// QNX SDP 8.0 runtime for GripGuard.
//
// STATUS: built with QNX SDP 8.0 (q++ -Vgcc_ntox86_64, gcc 12.2.0) and run on QNX 8.0.0
// in a QEMU x86_64 VM (docs/qnx-qemu-wsl2.md, scripts/qnx_eval.sh). Not yet run on
// target hardware (Raspberry Pi 4/5: make ARCH=aarch64le).
//
// Threads (proposal 10.1/10.2):
//   rx       : blocks in the UDP socket, validates packets, publishes the latest
//              snapshot and sends a NEW_DATA pulse to the safety thread.
//   safety   : (main thread) MsgReceive() on a private channel. NEW_DATA pulse ->
//              decide immediately; TIMER pulse (periodic, CLOCK_MONOTONIC) ->
//              deadline/freshness check and stale handling. Never does file I/O.
//   logger   : low priority; drains a lock-free ring buffer to the CSV log.
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/neutrino.h>
#include <time.h>

#include <atomic>

#include "gg/guardian.h"
#include "gg/platform.h"
#include "gg/ring.h"
#include "gg/runtime_common.h"

using namespace gg;

namespace {

enum : int {
    kPulseTimer = _PULSE_CODE_MINAVAIL,
    kPulseNewData = _PULSE_CODE_MINAVAIL + 1,
};

std::atomic<bool> g_stop{false};
void on_signal(int) { g_stop.store(true); }

struct App {
    Config cfg;
    RuntimeOptions opt;
    plat::UdpSocket sock;
    int coid = -1;
    uint32_t allowed_ip = 0;
    // RX -> safety hand-over (latest-valid snapshot, GG-FR-006)
    pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
    bool pending = false;
    Snapshot snap;
    RxAction action = RxAction::DROP;
    plat::Peer peer;
    uint32_t overwritten = 0;
    std::atomic<uint32_t> peer_rejects{0};
    // safety -> logger
    SpscRing<DecisionRecord, 4096> log_ring;
};

void set_sched(int prio, const char* name) {
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = prio;
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != EOK)
        fprintf(stderr, "warning: %s thread: SCHED_FIFO priority %d not set (%s); check the allowed range\n", name,
                prio, strerror(rc));
}

void* rx_main(void* arg) {
    App* app = static_cast<App*>(arg);
    set_sched(int(app->cfg.rx_priority), "rx");
    PacketValidator validator(app->cfg, app->opt.oracle_mode);
    uint8_t buf[512];
    while (!g_stop.load()) {
        plat::Peer from;
        int n = plat::udp_recv(app->sock, buf, sizeof buf, 100, from);  // wake every 100 ms to see g_stop
        if (n <= 0) continue;
        if (app->allowed_ip != 0 && from.ip != app->allowed_ip) {
            app->peer_rejects.fetch_add(1);
            continue;
        }
        Snapshot snap;
        RxResult r = validator.validate(buf, size_t(n), plat::mono_ns(), snap);
        if (r.action == RxAction::DROP) continue;
        pthread_mutex_lock(&app->mu);
        if (app->pending) ++app->overwritten;  // safety thread had not taken the previous one
        app->snap = snap;
        app->action = r.action;
        app->peer = from;
        app->pending = true;
        pthread_mutex_unlock(&app->mu);
        if (MsgSendPulse(app->coid, int(app->cfg.safety_priority), kPulseNewData, 0) == -1)
            fprintf(stderr, "MsgSendPulse failed: %s\n", strerror(errno));
    }
    return nullptr;
}

void* logger_main(void* arg) {
    App* app = static_cast<App*>(arg);
    set_sched(int(app->cfg.logger_priority), "logger");
    FILE* f = fopen(app->cfg.log_path, "w");
    if (!f) {
        fprintf(stderr, "warning: cannot open log %s\n", app->cfg.log_path);
        return nullptr;
    }
    fprintf(f, "%s\n", decision_record_csv_header());
    char line[1024];
    DecisionRecord r;
    for (;;) {
        bool any = false;
        while (app->log_ring.pop(r)) {
            decision_record_to_csv(r, line, sizeof line);
            fputs(line, f);
            fputc('\n', f);
            any = true;
        }
        if (!any) {
            if (g_stop.load()) break;
            struct timespec ts = {0, 20 * 1000 * 1000};
            nanosleep(&ts, nullptr);
        } else {
            fflush(f);
        }
    }
    fprintf(f, "# log ring overflow count: %u\n", app->log_ring.overflow());
    fclose(f);
    return nullptr;
}

void send_output(App& app, OutputPacket& out, const plat::Peer& peer) {
    uint8_t buf[kOutputPacketSize];
    encode_output(out, buf);
    plat::udp_send(app.sock, buf, sizeof buf, peer);
}

}  // namespace

int main(int argc, char** argv) {
    static App app;  // large (ring buffer): keep it off the stack
    int rc = setup_runtime(argc, argv, app.cfg, app.opt);
    if (rc == -1) return 0;
    if (rc != 0) return rc;  // invalid configuration never reaches NORMAL (GG-FR-038)
    if (!plat::parse_ipv4(app.cfg.peer_ip, app.allowed_ip)) {
        fprintf(stderr, "configuration error: bad peer_ip %s\n", app.cfg.peer_ip);
        return 2;
    }

    // --- startup self-check (GG-FR-039) ---
    if (!plat::net_init() || !plat::udp_bind(app.sock, uint16_t(app.cfg.listen_port))) {
        fprintf(stderr, "self-check failed: cannot bind UDP port %g: %s\n", app.cfg.listen_port, strerror(errno));
        return 3;
    }
    int chid = ChannelCreate(0);  // SDP 8.0: consider _NTO_CHF_PRIVATE so other processes cannot connect
    if (chid == -1) {
        fprintf(stderr, "self-check failed: ChannelCreate: %s\n", strerror(errno));
        return 3;
    }
    app.coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (app.coid == -1) {
        fprintf(stderr, "self-check failed: ConnectAttach: %s\n", strerror(errno));
        return 3;
    }
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, app.coid, int(app.cfg.safety_priority), kPulseTimer, 0);
    timer_t timer_id;
    if (timer_create(CLOCK_MONOTONIC, &ev, &timer_id) == -1) {
        fprintf(stderr, "self-check failed: timer_create: %s\n", strerror(errno));
        return 3;
    }
    const long period_ns = long(app.cfg.cycle_period_ms * 1e6);
    struct itimerspec its;
    its.it_value.tv_sec = period_ns / 1000000000L;
    its.it_value.tv_nsec = period_ns % 1000000000L;
    its.it_interval = its.it_value;

    set_sched(int(app.cfg.safety_priority), "safety");
    if (app.cfg.safety_runmask > 0) {
        uintptr_t mask = uintptr_t(app.cfg.safety_runmask);
        if (ThreadCtl(_NTO_TCTL_RUNMASK, reinterpret_cast<void*>(mask)) == -1)
            fprintf(stderr, "warning: runmask 0x%lx not applied: %s\n", (unsigned long)mask, strerror(errno));
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    pthread_t rx_tid, log_tid;
    if (pthread_create(&log_tid, nullptr, logger_main, &app) != EOK ||
        pthread_create(&rx_tid, nullptr, rx_main, &app) != EOK) {
        fprintf(stderr, "self-check failed: pthread_create\n");
        return 3;
    }
    if (timer_settime(timer_id, 0, &its, nullptr) == -1) {
        fprintf(stderr, "self-check failed: timer_settime: %s\n", strerror(errno));
        return 3;
    }
    printf("gripguard QNX runtime: port %g, period %g ms, safety prio %g, runmask 0x%lx%s\n", app.cfg.listen_port,
           app.cfg.cycle_period_ms, app.cfg.safety_priority, (unsigned long)app.cfg.safety_runmask,
           app.opt.oracle_mode ? ", EVALUATION ORACLE MODE" : "");
    fflush(stdout);

    Guardian guardian(app.cfg, app.opt.oracle_mode);
    Metrics metrics;
    plat::Peer peer;
    bool have_peer = false;
    OutputPacket out;
    DecisionRecord rec;

    union {
        struct _pulse pulse;
        char raw[64];
    } msg;
    uint64_t last_packet = plat::mono_ns();  // for --exit-after-idle (evaluation runs)

    while (!g_stop.load()) {
        int rcvid = MsgReceive(chid, &msg, sizeof msg, nullptr);
        if (rcvid == -1) {
            if (errno == EINTR) continue;
            fprintf(stderr, "MsgReceive: %s\n", strerror(errno));
            guardian.latch_fault();
            break;
        }
        if (rcvid > 0) {  // nobody should send us messages on this channel
            MsgError(rcvid, ENOSYS);
            continue;
        }
        const uint64_t now = plat::mono_ns();
        if (msg.pulse.code == kPulseNewData) {
            Snapshot snap;
            RxAction action;
            bool got = false;
            pthread_mutex_lock(&app.mu);
            if (app.pending) {
                snap = app.snap;
                action = app.action;
                peer = app.peer;
                app.pending = false;
                got = true;
            }
            pthread_mutex_unlock(&app.mu);
            if (!got) continue;
            last_packet = now;
            guardian.decide(snap, action, snap.rx_reasons, now, out, rec);
            const uint32_t exec_us = uint32_t((plat::mono_ns() - now) / 1000u);
            metrics.record_exec(exec_us, app.cfg.cycle_period_ms);
            out.cycle_exec_us = exec_us;
            out.missed_deadlines = metrics.missed_deadlines();
            rec.exec_us = exec_us;
            have_peer = true;
            send_output(app, out, peer);
            app.log_ring.push(rec);  // never blocks; overflow is counted
        } else if (msg.pulse.code == kPulseTimer) {
            metrics.record_tick(now, app.cfg.cycle_period_ms);
            if (have_peer && guardian.tick(now, out, rec)) {
                out.missed_deadlines = metrics.missed_deadlines();
                send_output(app, out, peer);
                app.log_ring.push(rec);
            }
            if (app.opt.exit_after_idle_s > 0 && double(now - last_packet) / 1e9 > app.opt.exit_after_idle_s) break;
        }
    }

    // --- controlled shutdown (GG-FR-040) ---
    g_stop.store(true);
    if (have_peer && guardian.shutdown_output(plat::mono_ns(), out)) send_output(app, out, peer);
    timer_delete(timer_id);
    pthread_join(rx_tid, nullptr);
    pthread_join(log_tid, nullptr);
    metrics.print_summary("qnx");
    printf("snapshots overwritten before decision: %u, packets from non-allowed peers: %u\n", app.overwritten,
           app.peer_rejects.load());
    ConnectDetach(app.coid);
    ChannelDestroy(chid);
    plat::udp_close(app.sock);
    return 0;
}
