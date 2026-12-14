# Making the hackathon video (no vehicle hardware)

The QNX Global Hackathon rules for the video:
- under **3 minutes**; judges may stop watching at 3:00;
- **show the project working on the device it was built for**, which for us is QNX 8.0 in QEMU;
- public on **YouTube**;
- no third-party trademarks or copyrighted music without permission.

`media/gripguard_demo.mp4` is ready to upload as it is. It is 1080p, 30 fps, 2 min 11 s, with an original music track.

## What is in it

| Time | Chapter | What it shows | Where it comes from |
|---|---|---|---|
| 0:00 | Cold open, title | A car on an icy road; what GripGuard is | 3D, drawn from the black-ice runs |
| 0:11 | 01 The problem | The friction circle shrinking from dry to ice | animation |
| 0:21 | 02 How it works | Planner → GripGuard on QNX → actuators; the five checks | diagram |
| 0:32 | 03 Demos: rain, black ice | Side by side in 3D: no guard against GripGuard on QNX, with speed, grip estimate, decision, state and reason | `results_qnx/*__trace.csv` |
| 0:57 | 04 Live on QNX | The real terminal session on the QNX VM: `uname`, the QNX binary, unit tests, the wet curve, `pidin` priorities, the timer-driven safe stop, the timing report. A checklist ticks each result as it appears | `media/qnx_session/` |
| 1:23 | 03 Demo: link dropout | The Guardian's own 20 ms timer reacting when packets stop | `results_qnx/link_dropout__gripguard__decisions.csv` |
| 1:34 | 05 Results | Dashboard: loss of control, QNX vs PC outcomes, decision time, missed deadlines; the results table and its known gap | `results_qnx/summary.json`, `results/summary.json`, `*__guardian.txt` |
| 1:45 | 06 Why QNX | Message passing and pulses, SCHED_FIFO threads, the timer, the lock-free logger, with line numbers in `main_qnx.cpp` | the source |
| 1:55 | 07 Real car | An X-ray view: sensors, the QNX safety computer, actuators (concept) | 3D illustration |
| 2:04 | End card | Name, tagline, "link in the description" | 3D, drawn from the wet-curve run |

Notes on honesty, all shown on screen:
- the car, road and sensors are simulated;
- the 3D views are drawn from the simulator's state every 20 ms; the scenery and weather are illustration;
- the "Live on QNX" chapter replays a real recording with long waits shortened, and says so with a "real time shortened" marker;
- timing inside a VM is indicative only, and black ice without wheel-slip data still fails.

The rules ask for footage of the project *functioning on the device it was built for*. The "Live on QNX" chapter is that: the output of the QNX VM, recorded with timing. If you want camera-style footage as well, screen-record the demo script (section 3) and put it in place of that chapter.

## 1. Upload it

1. On YouTube: **Create → Upload video**, and pick `media/gripguard_demo.mp4`.
2. Title: "QNX GripGuard: grip-aware safety Guardian on QNX 8.0 (QNX Global Hackathon 2026)".
3. Description: the elevator pitch from `docs/submission/Devpost_Description.md`, then the GitHub link. The end card says "link in the description".
4. "Made for kids": No. **Visibility: Public.** Copy the link for Devpost.

The music is synthesized by `host/evaluator/music.py` from sine waves, so there is no copyright claim to worry about. To use your own voice-over instead, see section 4.

## 2. Regenerate it

From PowerShell, in `host\` (Panda3D needs a graphics driver, so use Windows rather than WSL):

```powershell
pip install -r requirements.txt
```
```powershell
python -m evaluator.promo --results ..\results_qnx --out ..\media\gripguard_demo.mp4
```

It takes about 30 minutes. Options:
- `--stills DIR` writes two PNGs per scene, for the Devpost gallery or a thumbnail;
- `--no-music` leaves the soundtrack out;
- `--session DIR` uses another terminal recording.

To refresh the results first, run `bash scripts/qnx_eval.sh root@<vm-ip>` in WSL2. To record a new terminal session, run this in WSL2 with the VM up:

```sh
cd ~/gripguard && mkdir -p media/qnx_session
script -q -T media/qnx_session/timing.log -c "bash scripts/qnx_demo.sh root@<vm-ip>" media/qnx_session/typescript.log
```

Stop any old `gripguard` on the VM first (`ssh root@<vm-ip> slay gripguard`), or set `PORT=45710` so the two do not share a port.

`python -m evaluator.video` still renders the older, technical cut (1280×720, no music).

## 3. Optional: screen-record the QNX demo

1. Start the VM if it is not running. In Ubuntu: `source ~/qnx800/qnxsdp-env.sh && cd ~/qnx-vm && mkqnximage --run`. Leave that terminal open.
2. Open a second Ubuntu terminal in **Windows Terminal**, about 120 × 32 characters, font size 14 or more.
3. Start recording with **Win + Alt + R**, or OBS Studio with a "Window capture".
4. Run `cd ~/gripguard && bash scripts/qnx_demo.sh root@192.168.122.223`. It pauses between steps; `PAUSE=3` gives more time to talk.
5. Stop recording when it prints "Done". The clip is saved in `Videos\Captures`.

To use it, open `media/gripguard_demo.mp4` in Clipchamp, cut out 0:57–1:23 (the replayed session) and drop the clip in. Keep the total under 3:00.

## 4. Optional: voice-over (about 290 words for 2:11)

Record it in Clipchamp (**Record → Record voiceover**) or use its text-to-speech, and lower the music track to about 30 %.

> **0:00** Automated cars plan for the road they expect, not always the road they get.
>
> **0:07** This is GripGuard: a safety Guardian for automated driving, running on QNX 8.0.
>
> **0:11** Tyre grip limits braking and turning together. On ice the limit shrinks, and a command that was safe on a dry road now makes the car slide.
>
> **0:21** GripGuard sits between the planner and the car. Fifty times a second it checks the data, estimates the grip from rain, temperature and wheel slip, and lets through only what the road can take, always with a reason.
>
> **0:32** In the rain, the planner drives as if the road were dry. Without a guard, the car slides out of the curve. With GripGuard, it brakes early and stays in lane.
>
> **0:45** On black ice with no warning, GripGuard notices the wheels slipping, cuts its grip estimate and takes the curve slowly.
>
> **0:57** And this runs on QNX. Here is the real session: QNX 8.0 in a virtual machine, the unit tests passing on target, the same wet curve driven by the Guardian on QNX, and its threads at fixed FIFO priorities.
>
> **1:23** When the data stops, the Guardian's own 20-millisecond QNX timer notices and brings the car to a minimum-risk stop.
>
> **1:34** On QNX, every run has the same outcome as on the PC, with no missed deadlines on an idle VM. Black ice without wheel data is still an open gap.
>
> **1:45** It is built on QNX message passing, pulses, priority scheduling and timers.
>
> **1:55** Next, the same Guardian on a Raspberry Pi with QNX, then in a real car's sensor loop.
>
> **2:04** QNX GripGuard: know the grip, keep control.
