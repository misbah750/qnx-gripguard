// Command-line handling shared by the QNX and host runtimes.
#pragma once

#include "gg/config.h"

namespace gg {

struct RuntimeOptions {
    const char* config_path = nullptr;
    bool oracle_mode = false;        // evaluation-oracle baseline only
    bool print_config = false;
    double exit_after_idle_s = 0.0;  // exit when no packet arrives for this long (0 = never); used by evaluation runs
};

// Parses argv, loads and validates the configuration. Prints errors to stderr.
// Returns 0 to continue, or a process exit code (1 = usage, 2 = invalid configuration).
int setup_runtime(int argc, char** argv, Config& cfg, RuntimeOptions& opt);

}  // namespace gg
