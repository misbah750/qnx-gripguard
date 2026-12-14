#include "gg/runtime_common.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace gg {

namespace {
void usage(const char* prog) {
    std::fprintf(stderr,
                 "usage: %s [--config FILE] [--port N] [--log FILE] [--peer IP|any] [--lockstep]\n"
                 "          [--oracle] [--exit-after-idle SECONDS] [--print-config]\n"
                 "  --oracle   evaluation-oracle baseline: accept the ground-truth grip field.\n"
                 "             Never use for normal runs; every output is flagged ORACLE_MODE.\n",
                 prog);
}
}  // namespace

int setup_runtime(int argc, char** argv, Config& cfg, RuntimeOptions& opt) {
    char err[256] = {0};
    // First pass: config file (so command-line overrides win).
    for (int i = 1; i < argc; ++i)
        if (std::strcmp(argv[i], "--config") == 0 && i + 1 < argc) opt.config_path = argv[i + 1];
    if (opt.config_path && !load_config(opt.config_path, cfg, err, sizeof err)) {
        std::fprintf(stderr, "configuration error: %s\n", err);
        return 2;
    }
    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        const bool has_val = i + 1 < argc;
        if (std::strcmp(a, "--config") == 0 && has_val) {
            ++i;
        } else if (std::strcmp(a, "--port") == 0 && has_val) {
            cfg.listen_port = std::atof(argv[++i]);
        } else if (std::strcmp(a, "--log") == 0 && has_val) {
            std::snprintf(cfg.log_path, sizeof cfg.log_path, "%s", argv[++i]);
        } else if (std::strcmp(a, "--peer") == 0 && has_val) {
            std::snprintf(cfg.peer_ip, sizeof cfg.peer_ip, "%s", argv[++i]);
        } else if (std::strcmp(a, "--lockstep") == 0) {
            cfg.lockstep = 1.0;
        } else if (std::strcmp(a, "--oracle") == 0) {
            opt.oracle_mode = true;
        } else if (std::strcmp(a, "--exit-after-idle") == 0 && has_val) {
            opt.exit_after_idle_s = std::atof(argv[++i]);
        } else if (std::strcmp(a, "--print-config") == 0) {
            opt.print_config = true;
        } else {
            usage(argv[0]);
            return 1;
        }
    }
    if (!validate_config(cfg, err, sizeof err)) {
        std::fprintf(stderr, "configuration error: %s\n", err);
        return 2;
    }
    if (opt.print_config) {
        print_config(cfg);
        return -1;  // caller exits with 0
    }
    return 0;
}

}  // namespace gg
