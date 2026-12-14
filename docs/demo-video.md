# Making the hackathon video (no vehicle hardware)

The QNX Global Hackathon rules for the video:
- under **3 minutes**; judges may stop watching at 3:00;
- **show the project working on the device it was built for**, which for us is QNX 8.0 in QEMU;
- public on **YouTube**;
- no third-party trademarks or copyrighted music without permission.

The video combines two kinds of footage:
1. **The generated video** (`media/gripguard_demo.mp4`, about 1 min 48 s). It animates the real runs: the simulated car and road, with every Guardian decision taken from the QNX run in `results_qnx/`.
2. **A screen recording** of `scripts/qnx_demo.sh` running live against the QNX VM, about 75 s. This is the "functioning on the device" footage.

## 1. Regenerate the generated video (optional; it is already in `media/`)

In WSL2 Ubuntu, with the QNX VM running:

```sh
cd ~/gripguard && bash scripts/qnx_eval.sh root@192.168.122.223     # about 4 minutes
cd host && ~/venv/bin/python -m evaluator.video --results ../results_qnx --out ../media/gripguard_demo.mp4
```

The video step needs `ffmpeg`. On Windows, run it from PowerShell in `host\` with the same arguments.

Scenes, in order:
1. title
2. the problem (friction circle)
3. how it is wired
4. wet curve, side by side
5. black ice, side by side
6. telemetry dropout
7. **runs on QNX 8.0**: real terminal output plus how it uses QNX
8. results table
9. real-car concept
10. end card

`--stills DIR` writes two PNGs per scene for slides or the Devpost image gallery. `--only qnx` renders one scene.

## 2. Record the live QNX demo

1. Start the VM if it is not running. In Ubuntu: `source ~/qnx800/qnxsdp-env.sh && cd ~/qnx-vm && mkqnximage --run`. Leave that terminal open.
2. Open a second Ubuntu terminal in **Windows Terminal**. Make it large: about 120 × 32 characters, font size 14 or more.
3. Start the recorder: **Win + Alt + R** (Xbox Game Bar records the active window), or OBS Studio with a "Window capture" of the terminal.
4. Run:
   ```sh
   cd ~/gripguard && bash scripts/qnx_demo.sh root@192.168.122.223
   ```
   It pauses between steps. Use `PAUSE=3` for more time to talk.
5. Stop recording when it prints "Done". The clip is saved in `Videos\Captures`.

What the clip shows, in order:
1. `uname` on QNX 8.0.0;
2. the binary is a QNX executable (`ldqnx-64.so.2`);
3. the unit tests passing on QNX;
4. the wet curve: no guard crashes, GripGuard on QNX completes;
5. the real-time run, with `pidin` showing the Guardian's three threads at priorities 30, 25 and 8 (`f` = FIFO);
6. the state changes the Guardian logged, with timer-triggered DEGRADED → MINIMUM_RISK when packets stop;
7. its timing report.

Before recording, stop any old `gripguard` still running on the VM: `ssh root@<vm-ip> slay gripguard`.

## 3. Edit (Clipchamp, included in Windows 11)

Target length 2:45, leaving a margin under 3:00.

| Time | Content | Source |
|---|---|---|
| 0:00–0:10 | Hook: the same command is safe on a dry road and a crash on ice | generated, scene 2 (trim) |
| 0:10–0:22 | What GripGuard is; simulator ↔ Guardian on QNX | generated, scene 3 |
| 0:22–0:48 | Wet curve and black ice, side by side | generated, scenes 4 and 5 (speed up 1.5× if needed) |
| 0:48–1:55 | **Live on QNX**: uname, unit tests, wet curve, `pidin` priorities, state log, timing | screen recording; cut or speed up the 26 s wait |
| 1:55–2:12 | Dropout handled by the Guardian's own timer | generated, scene 6 |
| 2:12–2:25 | Results, plus the honest limits (black ice without wheel data; VM timing) | generated, scene 8 |
| 2:25–2:40 | Why QNX: pulses, SCHED_FIFO, timer; next step Raspberry Pi | generated, scene 7 or 9 |
| 2:40–2:45 | End card with the repository URL | generated, scene 10 |

Steps:
1. Import both MP4s. Drag them onto the timeline in the order above.
2. Use **Split** (S) to cut, and **Speed** for the long waits.
3. **Voice-over:** Record → "Record voiceover", or write the script and use Clipchamp's text-to-speech. Speak over each section with the short script below.
4. **Music:** none, or a track from Clipchamp's royalty-free library. Never commercial music.
5. **Export** at 1080p. Upload to YouTube: Create → Upload video. Set **Visibility: Public**, and set "made for kids" to No. Copy the link for Devpost.

## 4. Voice-over script (about 330 words, 2:40 at a calm pace)

> On a dry road, a car can brake and turn hard. On ice, the same command puts it into a slide. An automated-driving planner that doesn't know the grip will happily ask for that.
>
> GripGuard is a safety Guardian that sits between the planner and the vehicle. Fifty times a second it estimates how much grip the road really has: from rain and temperature, from the grip the car has already proven, and from wheel slip. It checks every command against that grip, including the curves ahead, and approves, trims or replaces it, always with a reason.
>
> Here the planner drives into a wet curve as if it were dry. Without a guard, the car slides off. With GripGuard, it brakes before the curve and gets through. On black ice with no warning, GripGuard notices the wheels slipping, cuts its grip estimate and takes the curve slowly.
>
> This is not just a simulation on a PC. The Guardian is built with the QNX SDP 8.0 toolchain and runs on QNX 8.0 in a virtual machine. Here are its unit tests passing on QNX, and the same wet curve driven by the Guardian on QNX. While it runs, pidin shows its three threads at fixed FIFO priorities: safety at 30, network at 25, logging at 8.
>
> The safety thread waits for QNX pulses: one when new data arrives, and one from a 20-millisecond monotonic timer. So when the data stops, the Guardian notices on its own and moves the car to a minimum-risk state, without any help from the simulator.
>
> Across every scenario, the results on QNX match the PC build exactly. GripGuard keeps control wherever the unguarded planner loses it, and costs little time on dry roads. We are honest about the limits: black ice without wheel-slip data still fails, and timing inside a VM is only indicative.
>
> Next: a Raspberry Pi running QNX, then the CARLA simulator. GripGuard: know the grip, keep control.
