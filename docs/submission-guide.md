# How to submit GripGuard to the QNX Global Hackathon

Source: the official rules at https://qnx.devpost.com/rules (read 14 December 2026).

## Deadline

**15 December 2026, 2:00 pm Eastern Time.** Devpost shows this as **16 December, 00:00** in GMT+5. Aim to press Submit by the evening of 15 December. Drafts can be edited until the deadline, but nothing can be changed after it.

## What the rules require, and where we stand

| Requirement (official rules) | Our answer | Status |
|---|---|---|
| Runs on or targets QNX 8.0 | Guardian built with QNX SDP 8.0; runs on QNX 8.0.0 in QEMU | Done |
| Public repository on GitHub, GitLab or Bitbucket, with all source and instructions | This folder | **To do: push** |
| Open-source license file, detected in the repository's About section | `LICENSE` (MIT) | Done; check About after pushing |
| Repository shows it *genuinely* builds for or runs on QNX 8.0 | `qnx/Makefile`, `qnx/src/main_qnx.cpp`, `scripts/qnx_eval.sh`, `results_qnx/` | Done |
| Build and run instructions naming the QNX version, the target and the toolchain | README, `docs/qnx-qemu-wsl2.md`, Devpost text | Done |
| Text description of features | `docs/submission/Devpost_Description.md` | Done (fill placeholders) |
| Video under 3 minutes, showing it functioning on the device, public on YouTube, no copyrighted music | `media/gripguard_demo.mp4` (2:11, includes the recorded QNX session, original music) | **To do: upload** |
| Choose one category | Automotive & Mobility | Choose on the form |
| Explain how the project uses QNX, naming files and functions | "How it uses QNX" section of the Devpost text | Done |
| New work during 2 Nov – 15 Dec 2026 | The whole project was made in this period | Done |
| English | Yes | Done |

## Step by step

### 1. Register (5 min)

Open https://qnx.devpost.com and click **Join hackathon**. Sign in or create a free Devpost account. Only the team representative submits; add teammates on the submission form.

### 2. Add a license and publish the repository (20 min)

1. **License: done.** `LICENSE` holds the MIT license, "Copyright (c) 2026 QNX GripGuard Team". You can replace the team name with your names.
2. **Create an empty public repository** on https://github.com/new. Name it, for example, `qnx-gripguard`. Set it to Public. Do not add a README, .gitignore or license there, because they are already in this folder.
3. **Commit and push** from PowerShell:
   ```powershell
   cd $HOME\Downloads\gripguard
   git add -A
   git commit -m "QNX GripGuard: grip-aware safety Guardian on QNX 8.0"
   git branch -M main
   git remote add origin https://github.com/<user>/qnx-gripguard.git
   git push -u origin main
   ```
   The first push opens a GitHub sign-in window; sign in there.
4. **Fill in the About section.** On the repository page, click the ⚙ next to "About".
   - Description: "Grip-aware real-time safety Guardian for automated driving, on QNX 8.0".
   - Topics: `qnx`, `qnx-8`, `automotive`, `real-time`, `safety`, `qemu`.
   - Check that the license name appears there. If it doesn't, the `LICENSE` file is not at the top level.
5. **Check it on GitHub.** The README shows the results tables and figures, and `results_qnx/summary.md` opens.

### 3. Upload the video (15 min)

`media/gripguard_demo.mp4` is finished: 2 min 11 s, 1080p, original music. Its "Live on QNX" chapter replays a real terminal recording from the QNX VM, which is the footage of the project *functioning on the device* that the rules ask for.
1. Upload it to YouTube with **Visibility: Public**, and paste the GitHub link into the description.
2. Copy the YouTube link for Devpost.

Optional: add a voice-over, or swap in your own screen recording of the QNX demo. `docs/demo-video.md` has the script and steps.

### 4. Fill in the Devpost form (30 min)

On qnx.devpost.com, click **Start project** in the sidebar. The form has five steps (Manage team, Project overview, Project details, Additional details, Submit). Copy each field from `docs/submission/Devpost_Description.md`:

| Form field | What to enter |
|---|---|
| Project name | QNX GripGuard |
| Elevator pitch | The short tagline |
| Thumbnail / image gallery | Stills: run `python -m evaluator.promo --results ../results_qnx --stills ../media/stills` in `host\`. Good picks: `title_80.png`, `demo_wet_80.png`, `live_qnx_80.png`, `results_80.png`, `why_qnx_80.png`. |
| About the project | The whole "About the project" section (Devpost accepts Markdown) |
| Built with | The tags |
| Try it out / repository URL | Your GitHub URL |
| Video demo link | Your YouTube URL |
| Category | **Automotive & Mobility** |
| Codelab / tutorial URL (optional bonus) | The GitHub link to `docs/qnx-qemu-wsl2.md` |
| Team members | Invite your teammate by email or username |

Then:
1. Accept the rules checkbox.
2. Click **Submit project**. Saving a draft is not enough: **My projects** must show the project as **Submitted**.
3. Open the project page while logged out, or in a private window, to check that the video and links work.

## What to show the judges

The judging criteria are equally weighted. Point each one to its evidence:

| Criterion | What answers it |
|---|---|
| **Technological implementation:** non-trivial, genuinely runs on QNX | Unit tests passing on QNX. 31 closed-loop runs on QNX that match the PC exactly. Pulses, the timer, `SCHED_FIFO` and the lock-free logger in `main_qnx.cpp`. One-command reproduction (`qnx_eval.sh`). |
| **Design:** complete, coherent product | One clear job (keep commands inside the grip the road can give). Every decision carries a reason. Real-car concept scene, config file, documentation set, demo script. |
| **Potential impact:** real problem in a QNX market, and why real time | Loss of control on low-grip roads; automated driving with ML planners; a small deterministic Guardian is the classic place for a real-time OS. The timer-only fail-safe needs guaranteed scheduling. |
| **Innovation and AI creativity:** non-obvious use, understanding of the domain | Evidence-ladder grip estimate (prior / proven / slip ceiling). Look-ahead braking for curves. A Guardian that makes ML planners safer instead of replacing them. Honest limitations. |

Bonus prizes:
- **Best use of QNX-specific technologies:** pulses plus a pulse-delivering timer on one channel, and `SCHED_FIFO` priorities. Say so in the text.
- **Best Codelab / Tutorial:** `docs/qnx-qemu-wsl2.md` is a complete "QNX 8.0 in QEMU on a Windows laptop" guide, written during the submission period.

## Last checks before pressing Submit

- [ ] Repository is public and shows the license in About.
- [ ] README opens with the QNX status and category; no "not compiled" statements remain.
- [ ] No secrets or personal files are in the repository (`git status` before committing; `.gitignore` excludes build output and large logs).
- [ ] Video is public, under 3:00, shows the QNX VM, has no copyrighted music.
- [ ] Devpost placeholders (`<...>`) are filled in; category is Automotive & Mobility.
- [ ] Submitted before 15 December, 2:00 pm Eastern (16 December, 00:00 GMT+5).
