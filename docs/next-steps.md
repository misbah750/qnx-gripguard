# Next steps: QNX target, CARLA, license

**Done (14 December 2026).** The Guardian builds with QNX SDP 8.0 and runs on QNX 8.0.0 in a QEMU VM: unit tests, every scenario, real time with and without CPU load. The exact setup is in [qnx-qemu-wsl2.md](qnx-qemu-wsl2.md); the results are in `results_qnx/`.

**Still open:**
- Raspberry Pi hardware;
- a kernel trace;
- a 10-minute soak;
- CARLA;

The CARLA and Raspberry Pi commands below have not been run. Check them against the official guides linked at the end.

## 1. Build and time the Guardian on QNX

### 1a. Get QNX SDP 8.0 (free for non-commercial use)

1. Create a myQNX account and accept the non-commercial license at qnx.com/getqnx.
2. Install the QNX Software Center, then use it to install **QNX SDP 8.0**.
3. Choose a host. WSL2 Ubuntu 22.04 on Windows works and was used here ([qnx-qemu-wsl2.md](qnx-qemu-wsl2.md)). The Makefile assumes a POSIX shell (`mkdir -p`, `rm -rf`).

### 1b. Choose a target

| Target | How | Notes |
|---|---|---|
| **Raspberry Pi 4 or 5** (recommended for the demo) | In the Software Center, install the Quick Start Target Image package: `com.qnx.qnx800.quickstart.rpi4` or `...rpi5`. Write the `.img` to an SD card with Raspberry Pi Imager. | QNX recommends a Pi with 8 GB of RAM. Follow the QSTI guide for first boot, network and SSH login. |
| **QEMU virtual machine** (no hardware), **done** | On Linux or WSL2: `mkqnximage --type=qemu --ssh-ident=$HOME/.ssh/id_ed25519.pub --build`, then `mkqnximage --run` | Needs the `virbr0` bridge; see [qnx-qemu-wsl2.md](qnx-qemu-wsl2.md). |

### 1c. Build

```sh
source ~/qnx800/qnxsdp-env.sh    # your SDP install folder may differ
cd gripguard/qnx
make                             # x86_64  -> build-x86_64/gripguard, build-x86_64/gg_tests
make ARCH=aarch64le              # Pi 4/5  -> build-aarch64le/gripguard, build-aarch64le/gg_tests
```

The x86_64 build compiles with no warnings under SDP 8.0. The `aarch64le` build has not been tried yet.

### 1d. Run the unit tests on the target

Copy the files to a writable folder on the target (the QSTI guide names the user account):

```sh
scp build-aarch64le/gripguard build-aarch64le/gg_tests ../test_vectors/protocol_vectors.txt config/gripguard.conf <user>@<target-ip>:<folder>/
ssh <user>@<target-ip>
cd <folder> && ./gg_tests protocol_vectors.txt     # expect: 373 checks, 0 failures, 39 tests
```

### 1e. Run the Guardian and drive it from the PC

On the target:

```sh
./gripguard --config gripguard.conf --peer <PC-ip> --log /tmp/gg_decisions.csv
```

Ctrl+C stops it. On exit it prints the cycle-time percentiles (p50, p95, p99, max) and timer-interval statistics. The CSV log has `exec_us` for every cycle.

Driving it from the PC:
- `bash scripts/qnx_eval.sh <user>@<target-ip>` builds the Guardian, copies it to the target, runs `gg_tests` there and runs every scenario against it.
- For each run, the script starts `gripguard --exit-after-idle 1.0` on the target over SSH (`run_all --ssh`), so sequence numbers never clash.
- `run_all --guardian-host <ip>` drives a Guardian you started yourself.
- There is still no 10-minute "soak" sender for the timing run.

### 1f. Timing evidence (proposal §10.5)

Done in the QEMU VM: scenario G at 50 Hz, idle and with two priority-10 busy loops; the "kill test" (the Guardian reaches MINIMUM_RISK on its timer when the sender stops). Under load the VM missed 6 deadlines, so the trace (step 4) and a hardware run matter.

1. **Baseline.** Run for 10 minutes at 50 Hz. Record p50, p99 and max cycle time and missed deadlines. The target is p99 ≤ 5 ms.
2. **Pin the safety thread.** Set `safety_runmask = 0x2` in `gripguard.conf`, which pins it to CPU 1. Repeat the run.
3. **Add load.** Start a CPU hog at a lower priority, for example `on -p 10 sh -c 'while :; do :; done' &`, and repeat. The safety thread (SCHED_FIFO 30) should be unaffected.
4. **Kernel trace.** Capture a trace with `tracelogger` and open it in Momentics System Profiler. It should show the safety thread pre-empting the logger.
5. **Kill test.** Stop the PC sender mid-run. The Guardian should reach MINIMUM_RISK on its own timer.

## 2. Run CARLA on a capable PC

CARLA needs a dedicated GPU with about 8 GB (around an RTX 2070) and about 20 GB of disk. The development laptop's RTX 2050 (4 GB) is not enough. Use a lab PC or a rented GPU machine.

1. Download the CARLA 0.9.15 package for Windows or Ubuntu from the GitHub releases page and extract it. Start the server with `CarlaUE4.exe` (Windows) or `./CarlaUE4.sh` (Linux).
2. Install the Python client that matches the server. Use the wheel in `PythonAPI/carla/dist` for your Python version, or `pip install carla==0.9.15` if PyPI has a wheel for it.
3. Build and start the Guardian in **lockstep** (CARLA synchronous mode can run slower than real time):
   ```sh
   sh scripts/build_host.sh
   ./build/gg_guardian_host --lockstep --log carla_decisions.csv
   ```
4. Run the adapter twice and compare the logs. Use the same `--spawn-index` for both runs so the route is the same:
   ```sh
   cd host
   python -m carla_adapter.carla_bridge --mode none      --town Town04 --log carla_none.csv
   python -m carla_adapter.carla_bridge --mode gripguard --town Town04 --log carla_gg.csv
   ```
5. The adapter has never run. Check these first, at low speed on a dry road:
   - The steering sign: the car must turn the way the planner asks.
   - The yaw-rate and lateral-acceleration signs: positive should mean left in the logged values.
   - The throttle/brake controller follows the authorized acceleration. Tune `AccelController`.
6. **Calibrate grip.** CARLA's `tire_friction` is not μ. For each setting, drive a steady circle, raise the speed until the car slides, and record the peak lateral g. That peak is the μ to pass with `--oracle-mu`. The oracle run also needs the Guardian started with `--oracle`.
7. **Expect the no-wheel-data case.** CARLA's Python API gives no wheel slip, so the black-ice limitation applies (`docs/limitations.md`).

## 3. License (done: MIT, see `LICENSE`)

1. The QNX Global Hackathon **requires** a public repository with an open-source license file that GitHub detects (shown in the About section).
2. **Common choices:**
   - **MIT.** Shortest; lets anyone use the code with attribution.
   - **Apache-2.0.** Like MIT, plus an explicit patent grant. A common choice for automotive and embedded code.
   - **GPL-3.0.** Anyone who distributes changes must publish them.
3. Your own code can use any of these. QNX SDP's non-commercial license governs QNX itself, not your source files. CARLA is MIT-licensed. Shipping a QNX build commercially would need a commercial QNX license.
4. Add a `LICENSE` file with the full license text and a line such as "Copyright 2026 <team names>", and update the README's License section.

## Sources

- QNX free non-commercial license: https://qnx.com/getqnx
- QNX SDP 8.0 installation: https://qnx.com/developers/docs/8.0/com.qnx.doc.qnxsdp.quickstart/topic/install_host.html
- Raspberry Pi Quick Start Target Image: https://www.qnx.com/developers/docs/qnxeverywhere/com.qnx.doc.target_images/topic/qsti/install.html
- QNX Everywhere release notes (Pi 5 support): https://www.qnx.com/developers/docs/qnxeverywhere/rel_notes.html
- `mkqnximage`: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/m/mkqnximage.html
- QEMU getting started: https://www.qnx.com/developers/docs/qnxeverywhere/com.qnx.doc.target_images/topic/qsti_qemu/getting_started.html
- CARLA quick start and requirements: https://carla.readthedocs.io/en/latest/getting_started/
- CARLA releases: https://github.com/carla-simulator/carla/releases
