"""Render the GripGuard demo video (MP4) from the evaluation results.

The car, road and sensors are simulated (light vehicle simulator). The Guardian's decisions
come from whichever run --results points at: results_qnx/ (Guardian on QNX 8.0 in a VM,
written by scripts/qnx_eval.sh) or results/ (Guardian host build on the PC). The on-screen
wording follows that choice. The "real car" scene is a concept and says so on screen.

Usage (after scripts/qnx_eval.sh, or `python -m evaluator.run_all --out ../results`):
    python -m evaluator.video --results ../results_qnx --out ../media/gripguard_demo.mp4
    python -m evaluator.video --results ../results --out ../media/gripguard_demo_pc.mp4
    python -m evaluator.video --stills ../media/stills     # one PNG per scene, for checking
Needs ffmpeg on PATH (or --ffmpeg PATH).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch, Polygon, Rectangle  # noqa: E402

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from gripguard_bridge.protocol import DECISIONS, STATES, reasons_to_names  # noqa: E402
from scenarios.library import library  # noqa: E402

W, H, DPI, FPS = 1280, 720, 100, 30
CTX = {"qnx": False, "results_name": "results", "results": "results"}  # set in main() from --results
G = 9.81
ETA = 0.75

# Dark theme (reference palette, dark-mode steps). Text always uses the inks, never series colours.
BG = "#191919"
PLANE = "#0b0b0b"
INK = "#efefef"
INK2 = "#9c9c9c"
GRID = "#303030"
AXIS = "#474747"
BLUE = "#338ced"     # series 1: GripGuard
ORANGE = "#e76624"   # series 2: no guard
GOOD, WARN, SERIOUS, CRIT = "#0aac23", "#fbb315", "#f18a59", "#dc3c3d"
GRASS = "#16201a"
ROAD = "#2f2f2f"
EDGE = "#9a9a9a"
ICE = "#84b9f3"
WET = "#1b64be"
BOX = "#242424"
BOX_EDGE = "#474747"

STATE_COLOR = {"INITIALIZING": INK2, "NORMAL": GOOD, "LIMITED": WARN, "DEGRADED": SERIOUS,
               "MINIMUM_RISK": CRIT, "RECOVERY": WARN, "FAULT_LATCHED": CRIT}
DECISION_COLOR = {"APPROVE": GOOD, "CONSTRAIN": WARN, "REJECT": SERIOUS, "MINIMUM_RISK": CRIT}
REASON_WORDS = [  # most informative first
    ("SLIP_EVIDENCE", "slip detected"),
    ("PREVIEW_SPEED_EXCEEDED", "curve ahead too fast"),
    ("STALE_TELEMETRY", "no fresh data"),
    ("RECOVERY_IN_PROGRESS", "recovering"),
    ("CONTEXT_PRIOR_LOWERED", "rain/cold: assume less grip"),
    ("COMBINED_DEMAND_EXCEEDED", "brake + turn over the limit"),
    ("GRIP_MARGIN_LOW", "close to the grip limit"),
    ("OK_WITHIN_ENVELOPE", "within limits"),
]

plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11, "text.color": INK,
                     "axes.edgecolor": AXIS, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2})


# ------------------------------------------------------------------ data
def load_csv(path: str) -> Dict[str, np.ndarray]:
    with open(path, newline="") as f:  # the QNX runtime ends its log with a "# ..." comment line
        rows = list(csv.DictReader(ln for ln in f if not ln.startswith("#")))
    out: Dict[str, np.ndarray] = {}
    for k in rows[0].keys():
        try:
            out[k] = np.array([float(r[k]) for r in rows])
        except ValueError:
            out[k] = np.array([r[k] for r in rows])
    return out


def load_trace(results: str, scenario: str, mode: str) -> Dict[str, np.ndarray]:
    d = load_csv(os.path.join(results, f"{scenario}__{mode}__trace.csv"))
    dx, dy = np.gradient(d["x"]), np.gradient(d["y"])
    course = np.arctan2(dy, dx)
    moving = np.hypot(dx, dy) > 1e-3
    for i in range(1, len(course)):
        if not moving[i]:
            course[i] = course[i - 1]
    d["psi"] = course - d["beta"]  # course = heading + sideslip
    return d


def at(d: Dict[str, np.ndarray], t: float) -> int:
    return int(min(max(round(t / 0.02), 0), len(d["t"]) - 1))


def reason_words(bits: int, n: int = 2) -> str:
    names = set(reasons_to_names(int(bits)))
    words = [w for k, w in REASON_WORDS if k in names]
    return " · ".join(words[:n]) if words else "-"


# ------------------------------------------------------------------ drawing helpers
def text(fig, x, y, s, size=12, color=INK, weight="normal", ha="left", va="baseline", **kw):
    return fig.text(x, y, s, fontsize=size, color=color, fontweight=weight, ha=ha, va=va, **kw)


def header(fig, title: str, sub: str = ""):
    text(fig, 0.035, 0.925, title, size=22, weight="bold")
    if sub:
        text(fig, 0.035, 0.88, sub, size=12.5, color=INK2)


def footer(fig, s: str):
    text(fig, 0.035, 0.03, s, size=10, color=INK2)


def box(fig, x, y, w, h, label="", sub="", face=BOX, edge=BOX_EDGE, lw=1.2, size=12, glow=0.0, color=INK):
    if glow > 0:
        fig.add_artist(FancyBboxPatch((x - 0.004, y - 0.007), w + 0.008, h + 0.014, transform=fig.transFigure,
                                          boxstyle="round,pad=0,rounding_size=0.012", facecolor="none",
                                          edgecolor=BLUE, lw=2.5, alpha=glow, zorder=2))
    fig.add_artist(FancyBboxPatch((x, y), w, h, transform=fig.transFigure, boxstyle="round,pad=0,rounding_size=0.01",
                                      facecolor=face, edgecolor=edge, lw=lw, zorder=3))
    if label:
        dy = 0.018 if sub else 0.0
        text(fig, x + w / 2, y + h / 2 + dy, label, size=size, ha="center", va="center", weight="bold", color=color,
             zorder=4)
    if sub:
        text(fig, x + w / 2, y + h / 2 - 0.022, sub, size=size - 2.5, ha="center", va="center", color=INK2, zorder=4)


def arrow(fig, p0, p1, color=INK2, lw=1.6, style="-|>"):
    fig.add_artist(FancyArrowPatch(p0, p1, transform=fig.transFigure, arrowstyle=style, mutation_scale=14,
                                       color=color, lw=lw, zorder=2))


def dot(fig, x, y, color, ms=11):
    """A round marker in figure coordinates (a Circle patch would be stretched by the 16:9 frame)."""
    fig.add_artist(Line2D([x], [y], transform=fig.transFigure, marker="o", ms=ms, color=color, mec=BG, mew=2,
                          ls="none", zorder=5))


def packet(fig, p0, p1, u, color=BLUE, r=0.0065):
    x = p0[0] + (p1[0] - p0[0]) * u
    y = p0[1] + (p1[1] - p0[1]) * u
    dot(fig, x, y, color, ms=r * 1800)


def fade(fig, t, dur, inn=0.45, out=0.45):
    a = 0.0
    if t < inn:
        a = 1 - t / inn
    elif t > dur - out:
        a = (t - (dur - out)) / out
    if a > 0:
        fig.add_artist(Rectangle((0, 0), 1, 1, transform=fig.transFigure, facecolor="black", alpha=min(a, 1),
                                     zorder=1000))


def appear(t, t0, d=0.4):
    return float(np.clip((t - t0) / d, 0, 1))


def view3d(fig, rect, img, zorder=0):
    """Show a rendered 3D image in a figure rectangle (x, y, w, h in figure fractions)."""
    ax = fig.add_axes(rect)
    ax.imshow(img, extent=(0, 1, 0, 1), aspect="auto", interpolation="antialiased")
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.set_axis_off()
    ax.set_zorder(zorder)
    return ax


def fit(img, rect) -> np.ndarray:
    import cv2
    pw, ph = int(round(rect[2] * W)), int(round(rect[3] * H))
    return cv2.resize(img, (pw, ph), interpolation=cv2.INTER_AREA)


def shade(img, ramp) -> np.ndarray:
    """Darken a background frame so text on it stays readable. ramp: (row from the top 0..1, brightness)."""
    y = np.linspace(0.0, 1.0, img.shape[0])
    f = np.interp(y, [p for p, _ in ramp], [v for _, v in ramp])[:, None, None]
    return (img * f).astype(np.uint8)


def car_polygon(x, y, psi, L=4.6, Wd=1.9):
    hl, hw, c = L / 2, Wd / 2, 0.45
    pts = np.array([(hl - c, hw), (hl, hw - c), (hl, -hw + c), (hl - c, -hw), (-hl, -hw), (-hl, hw)])
    rot = np.array([[math.cos(psi), -math.sin(psi)], [math.sin(psi), math.cos(psi)]])
    return pts @ rot.T + np.array([x, y])


def windshield(x, y, psi, L=4.6, Wd=1.9):
    pts = np.array([(0.55, Wd / 2 - 0.2), (1.15, Wd / 2 - 0.3), (1.15, -Wd / 2 + 0.3), (0.55, -Wd / 2 + 0.2)])
    rot = np.array([[math.cos(psi), -math.sin(psi)], [math.sin(psi), math.cos(psi)]])
    return pts @ rot.T + np.array([x, y])


class RoadArt:
    """Precomputed road geometry for one scenario."""

    def __init__(self, scenario: str):
        sc = library()[scenario]
        self.sc = sc
        self.track = tr = sc.make_track()
        self.lx, self.ly, self.rx, self.ry = tr.edges()
        self.road = np.column_stack([np.concatenate([self.lx, self.rx[::-1]]),
                                     np.concatenate([self.ly, self.ry[::-1]])])
        self.zones = []
        for z in tr.zones:
            i0, i1 = np.searchsorted(tr.s, [z.s0, min(z.s1, tr.length)])
            poly = np.column_stack([np.concatenate([self.lx[i0:i1], self.rx[i0:i1][::-1]]),
                                    np.concatenate([self.ly[i0:i1], self.ry[i0:i1][::-1]])])
            self.zones.append((poly, z))
        self.wet = tr.base_mu < 0.5 and not tr.zones

    def draw(self, ax):
        ax.set_facecolor(GRASS)
        ax.add_patch(Polygon(self.road, closed=True, facecolor=ROAD, edgecolor="none", zorder=1))
        if self.wet:
            ax.add_patch(Polygon(self.road, closed=True, facecolor=WET, alpha=0.28, edgecolor="none", zorder=1.5))
        for poly, z in self.zones:
            ax.add_patch(Polygon(poly, closed=True, facecolor=ICE, alpha=0.22, edgecolor="none", zorder=1.5))
        ax.plot(self.lx, self.ly, color=EDGE, lw=1.2, zorder=2)
        ax.plot(self.rx, self.ry, color=EDGE, lw=1.2, zorder=2)
        ax.plot(self.track.x, self.track.y, color="#cfcfcf", lw=1.0, dashes=(6, 9), zorder=2, alpha=0.6)


# ------------------------------------------------------------------ scenes
CINE: Dict[str, object] = {}


def cine_trace(results: str, scenario: str, mode: str):
    key = f"{scenario}/{mode}"
    if key not in CINE:
        from evaluator.scene3d import camera_course, get_world
        d = load_trace(results, scenario, mode)
        CINE[key] = (get_world(scenario), d, camera_course(d))
    return CINE[key]


def scene_title(fig, t, dur):
    fig.patch.set_facecolor(BG)
    world, d, _ = cine_trace(CTX["results"], "black_ice_curve", "gripguard")
    i = at(d, 0.6 + 0.9 * t)
    img = world.render_orbit(d, i, t, BLUE, "title", 2.55 - 0.12 * t, W / H, radius=9.5, height=1.5, fov=40,
                             look_z=1.35)
    view3d(fig, [0, 0, 1, 1], shade(fit(img, [0, 0, 1, 1]), [(0, 0.30), (0.38, 0.45), (0.55, 0.9), (0.84, 0.9),
                                                            (1.0, 0.35)]))
    a = appear(t, 0.2, 0.6)
    text(fig, 0.5, 0.80, "QNX GripGuard", size=44, weight="bold", ha="center", alpha=a)
    text(fig, 0.5, 0.735, "A grip-aware safety Guardian for automated driving", size=18, color=INK, ha="center",
         alpha=appear(t, 0.7, 0.6))
    text(fig, 0.5, 0.685, "QNX Global Hackathon 2026  ·  " + ("simulated car, Guardian on QNX 8.0" if CTX["qnx"]
                                                            else "simulation demo"),
         size=13, color=INK, ha="center", alpha=appear(t, 1.2, 0.6))
    note = ("The car, the road and the sensors are simulated. Every Guardian decision in this video was made by the "
            "QNX 8.0 runtime\nin a virtual machine on a laptop. No real vehicle or vehicle hardware was used."
            if CTX["qnx"] else "Everything in this video is simulated: a light vehicle simulator driven through the "
            "C++ Guardian.\nNo real vehicle or hardware was used.")
    text(fig, 0.5, 0.075, note, size=11, color=INK, ha="center", va="center",
         alpha=appear(t, 1.8, 0.6), linespacing=1.5)
    fade(fig, t, dur)


def scene_problem(fig, t, dur):
    fig.patch.set_facecolor(BG)
    header(fig, "The problem", "A self-driving planner can ask for more grip than the road has")
    lines = [
        (0.6, "The planner drives as if the road were dry."),
        (2.4, "Tyre grip (μ) limits braking and turning together:\nthe combined demand must stay inside a circle\nof radius μ·g."),
        (4.6, "On ice the circle shrinks. The same command\nnow lies outside it, and the car slides."),
        (6.8, "GripGuard checks every command against the grip\nthe road has actually shown, before it reaches the car."),
    ]
    y = 0.73
    for t0, s in lines:
        a = appear(t, t0)
        if a > 0:
            text(fig, 0.05, y, s, size=15, alpha=a, va="top", linespacing=1.45)
        y -= 0.15
    # friction circle
    ax = fig.add_axes([0.62, 0.12, 0.34, 0.6])
    ax.set_facecolor(BG)
    mu = float(np.interp(t, [0, 2.2, 3.6, 4.6, 5.6, dur], [0.9, 0.9, 0.33, 0.33, 0.12, 0.12]))
    lim = 10
    ax.add_patch(Circle((0, 0), mu * G, facecolor=BLUE, alpha=0.14, edgecolor=BLUE, lw=2))
    for r in (2.5, 5, 7.5):
        ax.add_patch(Circle((0, 0), r, facecolor="none", edgecolor=GRID, lw=0.8))
    ax.axhline(0, color=GRID, lw=0.8)
    ax.axvline(0, color=GRID, lw=0.8)
    dem = (4.0, -2.5)  # cornering 4 m/s2 while braking 2.5 m/s2 (0.48 g)
    inside = math.hypot(*dem) <= mu * G
    ax.plot([dem[0]], [dem[1]], "o", ms=12, color=INK, mec=BG, mew=2.5, zorder=5)
    ax.annotate("planner's command\n(turn + brake)", dem, xytext=(10, -26), textcoords="offset points", fontsize=10,
                color=INK2)
    surface = "dry road" if mu > 0.6 else ("wet road" if mu > 0.2 else "ice")
    ax.text(0, lim * 0.92, f"{surface}: μ = {mu:.2f}", ha="center", fontsize=14, color=INK, weight="bold")
    mark, col, msg = ("✓", GOOD, "inside the circle: the tyres grip") if inside else \
        ("✗", CRIT, "outside the circle: the tyres slide")
    ax.text(-lim * 0.95, -lim * 0.95, mark, fontsize=16, color=col, weight="bold", va="bottom")
    ax.text(-lim * 0.80, -lim * 0.95, msg, fontsize=11.5, color=INK, va="bottom")
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect("equal")
    ax.set_xlabel("turning (m/s²)")
    ax.set_ylabel("braking  ←  →  accelerating (m/s²)")
    for sp in ax.spines.values():
        sp.set_visible(False)
    ax.set_xticks([-8, -4, 0, 4, 8])
    ax.set_yticks([-8, -4, 0, 4, 8])
    ax.tick_params(labelsize=8.5, length=0)
    fade(fig, t, dur)


PIPE = ["1  Check the packet: CRC, sequence, freshness",
        "2  Estimate grip: prior · proven · slip ceiling",
        "3  Envelope: A = 0.75 × μ_safe × g",
        "4  Governor: steer → brake → look-ahead → clamp",
        "5  State machine + reason code for every decision"]


def scene_setup(fig, t, dur):
    fig.patch.set_facecolor(BG)
    header(fig, "How the simulation is wired", "Two programs, one fixed binary protocol over UDP, 50 times a second")
    # simulator side
    box(fig, 0.04, 0.17, 0.33, 0.62, face="#1f1f1f")
    text(fig, 0.205, 0.745, "Simulator  (Python, laptop)", size=13.5, weight="bold", ha="center")
    box(fig, 0.065, 0.56, 0.28, 0.12, "Vehicle model", "tyre physics + noisy sensors")
    box(fig, 0.065, 0.40, 0.28, 0.12, "Planner", "drives as if the road were dry")
    box(fig, 0.065, 0.24, 0.28, 0.12, "Actuators", "throttle · brake · steering")
    # guardian side
    box(fig, 0.60, 0.17, 0.36, 0.62, face="#1f1f1f")
    text(fig, 0.78, 0.745, "GripGuard  (C++, on QNX 8.0)" if CTX["qnx"] else "GripGuard  (C++, designed for QNX)",
         size=13.5, weight="bold", ha="center")
    cyc = (t % 3.0) / 3.0
    for i, s in enumerate(PIPE):
        y = 0.64 - i * 0.095
        active = 0.35 + i * 0.1 <= cyc < 0.45 + i * 0.1
        box(fig, 0.62, y, 0.32, 0.075, face="#2a3442" if active else BOX, edge=BLUE if active else BOX_EDGE)
        text(fig, 0.635, y + 0.0375, s, size=10.5, va="center", color=INK)
    # links
    p0, p1 = (0.375, 0.62), (0.595, 0.62)
    q0, q1 = (0.595, 0.30), (0.375, 0.30)
    arrow(fig, p0, p1, color=INK2)
    arrow(fig, q0, q1, color=INK2)
    text(fig, 0.485, 0.665, "GG_INPUT  ·  204 bytes", size=10.5, ha="center", weight="bold")
    text(fig, 0.485, 0.565, "speed, acceleration, yaw rate,\nplanner's request,\n16-point look-ahead",
         size=9.5, color=INK2, ha="center", va="top", linespacing=1.35)
    text(fig, 0.485, 0.345, "GG_OUTPUT  ·  100 bytes", size=10.5, ha="center", weight="bold")
    text(fig, 0.485, 0.245, "authorized acceleration\n+ steering, decision, reason",
         size=9.5, color=INK2, ha="center", va="top", linespacing=1.35)
    if cyc < 0.35:
        packet(fig, p0, p1, cyc / 0.35)
    if cyc > 0.85:
        packet(fig, q0, q1, (cyc - 0.85) / 0.15, color=GOOD)
    where = ("In this demo the simulator runs on the laptop and the Guardian runs on QNX 8.0 in a virtual machine "
             "on the same laptop.\nThe same packets could go to a Raspberry Pi running QNX; the simulator does not "
             "change." if CTX["qnx"] else
             "In this demo both programs run on one laptop (the Guardian's Windows build). The same packets can go "
             "to the\nGuardian running on QNX in a virtual machine or on a Raspberry Pi; the simulator does not "
             "change.")
    text(fig, 0.5, 0.085, where, size=11, color=INK2, ha="center", va="center", linespacing=1.5,
         alpha=appear(t, 2.0, 0.6))
    footer(fig, "Animation slowed down: the real loop runs every 20 ms.")
    fade(fig, t, dur)


class Demo:
    def __init__(self, results: str, scenario: str, title: str, sub: str, t0: float, t1: float, speed: float,
                 captions: List[Tuple[float, str]], note: str = ""):
        from evaluator.scene3d import camera_course, get_world
        self.art = RoadArt(scenario)
        self.world = get_world(scenario)
        self.left = load_trace(results, scenario, "none")
        self.right = load_trace(results, scenario, "gripguard")
        self.cc = {"none": camera_course(self.left), "gripguard": camera_course(self.right)}
        self.title, self.sub, self.t0, self.t1, self.speed = title, sub, t0, t1, speed
        self.captions, self.note = captions, note
        self.duration = (t1 - t0) / speed + 1.2

    def sim_time(self, t):
        return min(self.t0 + max(t - 0.3, 0) * self.speed, self.t1)

    def panel(self, fig, x0, d, label, color, guarded, ts, t):
        ended = ts > d["t"][-1] + 1e-6
        i = at(d, ts)
        mode = "gripguard" if guarded else "none"
        # 3D chase view, drawn from this run's simulator state
        vx, vy, vw, vh = x0, 0.335, 0.445, 0.515
        img = self.world.render(d, i, t, color, mode, (vw * W) / (vh * H), self.cc[mode])
        view3d(fig, [vx, vy, vw, vh], fit(img, [vx, vy, vw, vh]))
        fig.add_artist(Rectangle((vx, vy), vw, vh, transform=fig.transFigure, facecolor="none", edgecolor=color,
                                 lw=2.2, zorder=6))
        # HUD: who is driving, and the speed
        fig.add_artist(FancyBboxPatch((vx + 0.012, vy + vh - 0.142), 0.145, 0.128, transform=fig.transFigure,
                                      boxstyle="round,pad=0,rounding_size=0.008", facecolor="#000000", alpha=0.58,
                                      edgecolor="none", zorder=4.5))
        dot(fig, vx + 0.027, vy + vh - 0.043, color, ms=11)
        text(fig, vx + 0.041, vy + vh - 0.051, label, size=13.5, weight="bold", zorder=7)
        text(fig, vx + 0.022, vy + vh - 0.125, f"{d['v'][i] * 3.6:3.0f}", size=27, weight="bold", zorder=7)
        text(fig, vx + 0.093, vy + vh - 0.125, "km/h", size=11.5, color=INK2, zorder=7)
        if d["cmd_accel"][i] < -0.4 and not ended:
            text(fig, vx + 0.093, vy + vh - 0.097, "braking", size=10, color=SERIOUS, weight="bold", zorder=7)
        # mini map
        mm = fig.add_axes([vx + vw - 0.098, vy + vh - 0.17, 0.09, 0.16])
        mm.set_zorder(8)
        mm.patch.set_facecolor("#000000")
        mm.patch.set_alpha(0.55)
        mm.plot(self.art.track.x, self.art.track.y, color="#cfcfcf", lw=1.3)
        for poly, z in self.art.zones:
            i0, i1 = np.searchsorted(self.art.track.s, [z.s0, min(z.s1, self.art.track.length)])
            mm.plot(self.art.track.x[i0:i1], self.art.track.y[i0:i1], color=ICE, lw=2.6)
        mm.plot([d["x"][i]], [d["y"][i]], "o", ms=6, color=color, mec="black", mew=1)
        if self.art.zones:
            mm.text(0.5, 0.04, "blue = ice", transform=mm.transAxes, fontsize=7.5, color=INK2, ha="center")
        mm.set_aspect("equal", adjustable="datalim")
        mm.set_xticks([])
        mm.set_yticks([])
        for sp in mm.spines.values():
            sp.set_visible(False)
        # grip circle (g-g)
        gg = fig.add_axes([x0 + 0.004, 0.06, 0.13, 0.245])
        gg.set_facecolor(BG)
        lim = 9.5
        mu_true = d["mu_true"][i]
        for r in (3, 6, 9):
            gg.add_patch(Circle((0, 0), r, facecolor="none", edgecolor=GRID, lw=0.7))
        gg.add_patch(Circle((0, 0), mu_true * G, facecolor="none", edgecolor=INK2, lw=1.4, ls=(0, (4, 3))))
        if guarded and np.isfinite(d["mu_safe"][i]):
            gg.add_patch(Circle((0, 0), ETA * d["mu_safe"][i] * G, facecolor=color, alpha=0.15, edgecolor=color,
                                lw=1.8))
        k0 = max(0, i - 40)
        gg.plot(d["ay"][k0:i + 1], d["ax"][k0:i + 1], color=INK, lw=1, alpha=0.4)
        gg.plot([d["ay"][i]], [d["ax"][i]], "o", ms=7, color=INK, mec=BG, mew=2)
        gg.set_xlim(-lim, lim)
        gg.set_ylim(-lim, lim)
        gg.set_aspect("equal")
        gg.set_xticks([])
        gg.set_yticks([])
        for sp in gg.spines.values():
            sp.set_visible(False)
        # readouts
        tx = x0 + 0.15
        text(fig, tx, 0.272, f"true road grip  μ {mu_true:.2f}", size=11, color=INK2)
        if guarded:
            dec = DECISIONS[int(d["decision"][i])] if d["decision"][i] >= 0 else "-"
            st = STATES[int(d["state"][i])] if d["state"][i] >= 0 else "-"
            text(fig, tx, 0.228, f"Guardian assumes μ {d['mu_safe'][i]:.2f}", size=13, weight="bold")
            fig.add_artist(Rectangle((tx, 0.180), 0.012, 0.022, transform=fig.transFigure,
                                     facecolor=DECISION_COLOR.get(dec, INK2), zorder=4))
            text(fig, tx + 0.018, 0.184, f"{dec}", size=12)
            fig.add_artist(Rectangle((tx + 0.14, 0.180), 0.012, 0.022, transform=fig.transFigure,
                                     facecolor=STATE_COLOR.get(st, INK2), zorder=4))
            text(fig, tx + 0.158, 0.184, st, size=12)
            text(fig, tx, 0.152, "why: " + reason_words(d["reasons"][i]).replace(" · ", "\n         "), size=11,
                 color=INK2, va="top", linespacing=1.35)
        else:
            text(fig, tx, 0.228, "No Guardian", size=13, weight="bold")
            text(fig, tx, 0.192, "planner commands go straight\nto the car", size=11, color=INK2, va="top",
                 linespacing=1.35)
        text(fig, tx, 0.072, "circle: dot = grip in use · dashed = road limit" +
             (" ·\nfilled = Guardian's limit" if guarded else ""), size=8.5, color=INK2, va="top", linespacing=1.3)
        if ended:
            fig.add_artist(FancyBboxPatch((vx + 0.1, vy + vh / 2 - 0.045), vw - 0.2, 0.09, transform=fig.transFigure,
                                          boxstyle="round,pad=0,rounding_size=0.01", facecolor="#000000",
                                          alpha=0.78, edgecolor=CRIT, lw=1.8, zorder=8))
            text(fig, vx + 0.135, vy + vh / 2, "✗", size=24, color=CRIT, weight="bold", va="center", zorder=9)
            text(fig, vx + 0.172, vy + vh / 2, "LOST CONTROL", size=19, weight="bold", va="center", zorder=9)

    def __call__(self, fig, t, dur):
        fig.patch.set_facecolor(BG)
        header(fig, self.title, self.sub)
        ts = self.sim_time(t)
        self.panel(fig, 0.035, self.left, "No guard", ORANGE, False, ts, t)
        self.panel(fig, 0.52, self.right, "GripGuard", BLUE, True, ts, t)
        cap = ""
        for ct, s in self.captions:
            if ts >= ct:
                cap = s
        text(fig, 0.965, 0.925, f"t = {ts:4.1f} s   ·   {self.speed:g}× speed", size=11, color=INK2, ha="right")
        if cap:
            text(fig, 0.5, 0.352, cap, size=13, ha="center", va="bottom", weight="bold", zorder=12,
                 bbox=dict(boxstyle="round,pad=0.45", facecolor="#000000", edgecolor=AXIS, alpha=0.85))
        if self.note:
            text(fig, 0.965, 0.885, self.note, size=9.5, color=INK2, ha="right")
        text(fig, 0.5, 0.012, "3D view drawn from the simulator's state every 20 ms. Scenery and weather are "
             "illustration; the road, speed, steering and grip are the simulation's.", size=8.5, color=INK2,
             ha="center")
        fade(fig, t, dur)


def first_time(d, mask) -> Optional[float]:
    idx = np.flatnonzero(mask)
    return float(d["t"][idx[0]]) if len(idx) else None


def make_demos(results: str) -> List[Demo]:
    demos = []
    # wet curve
    wl = load_trace(results, "wet_curve", "none")
    wr = load_trace(results, "wet_curve", "gripguard")
    preview_bit = 1 << 13
    t_prev = first_time(wr, (wr["reasons"].astype(int) & preview_bit) > 0) or 6.0
    beta_max = float(np.degrees(np.max(np.abs(wl["beta"]))))
    caps = [(0.0, "Rain sensor on: the Guardian assumes less grip (μ 0.35) before anything slips"),
            (t_prev, "Look-ahead: the curve ahead is too fast for wet grip, so braking starts early"),
            (wl["t"][-1] - 1.5, f"No guard: planned for a dry road, slides out of the curve ({beta_max:.0f}° sideslip)"),
            (wl["t"][-1] + 1.0, "GripGuard: through the curve inside its grip limit")]
    demos.append(Demo(results, "wet_curve", "Demo 1 · Wet curve", "Same planner, same road (μ 0.33). Left: no guard. "
                      "Right: through GripGuard.", 5.0, 23.0, 1.5, caps))
    # black ice
    bl = load_trace(results, "black_ice_curve", "none")
    br = load_trace(results, "black_ice_curve", "gripguard")
    t_ice = first_time(br, br["s"] >= 30.0) or 2.0
    t_slip = first_time(br, br["evidence"] == 2) or t_ice
    t_curve = first_time(br, br["s"] >= 220.0) or 25.0
    caps = [(0.0, "Black ice from 30 m: invisible, and the thermometer says +4 °C, so no warning"),
            (t_ice, "On the ice: the planner keeps accelerating"),
            (t_slip, "Wheels slip on the ice: the Guardian cuts its grip estimate and slows down"),
            (bl["t"][-1] - 1.0, "No guard: arrives at the curve far too fast and slides off"),
            (t_curve, "GripGuard: takes the icy curve slowly, inside the grip it has measured")]
    demos.append(Demo(results, "black_ice_curve", "Demo 2 · Black ice, no warning",
                      "Ice (μ 0.12) from 30 m to the end of the curve. Only slip can reveal it.", 0.0, 36.0, 3.0, caps,
                      note="This run uses wheel-slip data. Without it, this case still fails (see limitations)."))
    return demos


class Dropout:
    def __init__(self, results: str):
        d = load_csv(os.path.join(results, "link_dropout__gripguard__decisions.csv"))
        self.t = (d["mono_ns"] - d["mono_ns"][0]) / 1e9
        self.trig = d["trigger"].astype(int)
        self.state = d["state"]
        self.dec = d["decision"]
        self.acc = d["auth_accel"]
        self.w0, self.w1 = 5.85, 7.2
        self.duration = 12.0
        pk = self.t[(self.trig == 0) & (self.t > self.w0) & (self.t < self.w1)]
        gaps = np.diff(pk)
        k = int(np.argmax(gaps))
        self.gap = (pk[k], pk[k + 1])

    def __call__(self, fig, t, dur):
        fig.patch.set_facecolor(BG)
        header(fig, "Demo 3 · The simulator link drops out for 0.4 s",
               "Real-time run on a dry curve. No packets arrive, so only the Guardian's own 20 ms timer can react.")
        ph = self.w0 + np.clip((t - 0.5) / (dur - 1.5), 0, 1) * (self.w1 - self.w0)
        ax = fig.add_axes([0.2, 0.42, 0.76, 0.36])
        ax.set_facecolor(BG)
        ax.axvspan(self.gap[0], self.gap[1], color=CRIT, alpha=0.10, lw=0)
        ax.text((self.gap[0] + self.gap[1]) / 2, 3.35, "no packets for 0.4 s", ha="center", fontsize=10.5, color=INK)
        sel = (self.t >= self.w0) & (self.t <= ph)
        pk = sel & (self.trig == 0)
        ax.vlines(self.t[pk], 2.25, 2.85, color=INK2, lw=1.6)
        for i in np.flatnonzero(sel):
            st = str(self.state[i])
            ax.vlines(self.t[i], 1.25, 1.85, color=STATE_COLOR[st], lw=2.2 if self.trig[i] else 1.6)
        # state band
        idx = np.flatnonzero((self.t >= self.w0) & (self.t <= self.w1))
        segs = []
        for i in idx:
            st = str(self.state[i])
            if segs and segs[-1][0] == st:
                segs[-1][2] = self.t[i]
            else:
                segs.append([st, self.t[i], self.t[i]])
        for st, a, b in segs:
            b2 = min(b + 0.02, ph)
            if b2 <= a:
                continue
            ax.add_patch(Rectangle((a, 0.2), b2 - a, 0.6, facecolor=STATE_COLOR[st], alpha=0.85, lw=0))
            if b2 - a > 0.09:
                ax.text((a + b2) / 2, 0.5, st.replace("_", " "), ha="center", va="center", fontsize=9,
                        color="#0b0b0b", weight="bold")
        ax.axvline(ph, color=INK, lw=1)
        ax.set_xlim(self.w0, self.w1)
        ax.set_ylim(0, 3.6)
        ax.set_yticks([0.5, 1.55, 2.55])
        ax.set_yticklabels(["Guardian state", "Guardian outputs\n(timer ticks thicker)", "Packets from\nsimulator"],
                           fontsize=10.5, color=INK)
        ax.set_xlabel("time (s)")
        for sp in ("top", "right", "left"):
            ax.spines[sp].set_visible(False)
        ax.tick_params(length=0)
        # acceleration command
        ax2 = fig.add_axes([0.2, 0.13, 0.76, 0.2])
        ax2.set_facecolor(BG)
        m = (self.t >= self.w0) & (self.t <= ph)
        ax2.plot(self.t[m], self.acc[m], color=BLUE, lw=2, drawstyle="steps-post")
        ax2.axhline(0, color=AXIS, lw=1)
        ax2.set_xlim(self.w0, self.w1)
        ax2.set_ylim(-5, 2)
        ax2.set_xticks([])
        ax2.grid(True, axis="y", color=GRID, lw=0.8)
        for sp in ("top", "right", "bottom"):
            ax2.spines[sp].set_visible(False)
        ax2.tick_params(labelsize=9, length=0)
        text(fig, 0.035, 0.27, "Guardian's\nacceleration\ncommand (m/s²)", size=10.5, va="center", linespacing=1.3)
        i = int(np.searchsorted(self.t, ph)) - 1
        st = str(self.state[max(i, 0)])
        expl = {"NORMAL": "Fresh data every 20 ms: normal checks.",
                "LIMITED": "Back inside normal limits.",
                "DEGRADED": "100 ms without data: the timer notices on its own.",
                "MINIMUM_RISK": "Still nothing: controlled, grip-aware braking in lane.",
                "RECOVERY": "Data is back: limits stay tight until 20 good samples.",
                "INITIALIZING": "Starting up."}[st]
        fig.add_artist(Rectangle((0.035, 0.815), 0.012, 0.024, transform=fig.transFigure,
                                     facecolor=STATE_COLOR[st]))
        text(fig, 0.055, 0.818, st.replace("_", " "), size=15, weight="bold")
        text(fig, 0.25, 0.818, expl, size=13, color=INK)
        footer(fig, f"Slowed down about 8×. From {CTX['results_name']}/link_dropout__gripguard__decisions.csv"
               + (", written by the Guardian on QNX 8.0." if CTX["qnx"] else "."))
        fade(fig, t, dur)


def scene_results(results: str):
    data = json.load(open(os.path.join(results, "summary.json")))
    idx = {(r["scenario"], r["mode"]): r for r in data}
    rows = [("dry_curve", "Dry curve, μ 0.9"), ("wet_curve", "Wet curve, μ 0.33"), ("ice_curve", "Icy curve, μ 0.15"),
            ("black_ice_curve", "Black ice, no warning"), ("ice_brake_in_curve", "Emergency stop on ice")]
    cols = [("none", "No guard"), ("fixed_ice", "Fixed ice limit"), ("gripguard", "GripGuard"),
            ("oracle", "Oracle (true μ)")]

    def draw(fig, t, dur):
        fig.patch.set_facecolor(BG)
        header(fig, "Results: 5 scenarios, same planner",
               ("Light simulator on the laptop, Guardian on QNX 8.0 (VM). " if CTX["qnx"] else
                "Light simulator, C++ Guardian in lockstep. ") +
               "Time to finish the route (or to stop, for the emergency stop).")
        x0, xs = 0.05, [0.31, 0.47, 0.63, 0.79]
        y = 0.72
        for (m, lab), x in zip(cols, xs):
            text(fig, x, y, lab, size=12.5, weight="bold", color=INK)
        for k, (sc, lab) in enumerate(rows):
            yy = y - 0.1 * (k + 1)
            a = appear(t, 0.4 + 0.35 * k)
            if a <= 0:
                continue
            text(fig, x0, yy, lab, size=13, alpha=a)
            for (m, _), x in zip(cols, xs):
                r = idx.get((sc, m))
                if r is None:
                    continue
                ok = not r["loss_of_control"]
                word = (f"stopped, {r['duration_s']:.1f} s" if r["status"] == "stopped" else
                        f"{r['duration_s']:.1f} s") if ok else "lost control"
                text(fig, x, yy, "✓" if ok else "✗", size=15, color=GOOD if ok else CRIT, weight="bold", alpha=a)
                text(fig, x + 0.022, yy, word, size=12.5, alpha=a,
                     weight="bold" if m == "gripguard" else "normal")
            fig.add_artist(Rectangle((x0, yy - 0.035), 0.9, 0.0015, transform=fig.transFigure, facecolor=GRID))
        a = appear(t, 2.6)
        text(fig, 0.05, 0.105, "GripGuard keeps control wherever the unguarded planner loses it. It is much faster than a "
             "fixed ice limit,\nexcept on black ice, where both are slow. Oracle = the same Guardian given the true "
             "grip (evaluation only).",
             size=11.5, color=INK2, alpha=a, linespacing=1.5)
        text(fig, 0.05, 0.035, "Known gap: black ice without wheel-slip data still fails. See docs/limitations.md.",
             size=11.5, color=INK, alpha=appear(t, 3.4))
        fade(fig, t, dur)
    return draw


def scene_qnx(results: str):
    """Real output from the QNX run (scripts/qnx_eval.sh), typed out line by line."""
    from evaluator.runner import runtime_summary
    unit = open(os.path.join(results, "qnx_target_unit_tests.txt"), encoding="utf-8").read().splitlines()
    uname = next((ln for ln in unit if ln.startswith("QNX ")), "QNX 8.0.0")
    tests = next((ln for ln in reversed(unit) if "checks" in ln and "failures" in ln), "")
    summ = {(r["scenario"], r["mode"]): r for r in json.load(open(os.path.join(results, "summary.json")))}
    n_runs = sum(1 for k in summ if k[1] != "none")

    def rt(path):
        p = os.path.join(results, path)
        return runtime_summary(open(p, encoding="utf-8").read()) if os.path.exists(p) else {}
    idle, load = rt("link_dropout__gripguard__guardian.txt"), rt("cpu_load/link_dropout__gripguard__guardian.txt")

    lines = [("$ ssh root@qnx-vm uname -a", INK2), (uname, INK),
             ("$ ./gg_tests protocol_vectors.txt              # unit tests, on QNX", INK2), (tests, GOOD),
             ("$ run_all --ssh root@qnx-vm     # simulator on the laptop, gripguard on QNX", INK2)]
    for sc, m in [("wet_curve", "none"), ("wet_curve", "gripguard"), ("black_ice_curve", "none"),
                  ("black_ice_curve", "gripguard"), ("link_dropout", "gripguard")]:
        r = summ.get((sc, m))
        if r:
            word = "lost control" if r["loss_of_control"] else r["status"]
            lines.append((f"  {sc:16s} {m:10s} {word:13s} t = {r['duration_s']:4.1f} s",
                          CRIT if r["loss_of_control"] else INK))
    if idle:
        lines += [("[qnx] real time, 50 Hz: decision time p99 <= %d us, max %d us" % (idle["exec_p99_us"],
                                                                               idle["exec_max_us"]), INK),
                  ("      20 ms timer: %.1f to %.1f ms, missed deadlines: %d" % (idle["timer_min_ms"],
                                                                        idle["timer_max_ms"],
                                                                        idle["missed_deadlines"]), INK)]
    mono = {"family": "DejaVu Sans Mono"}

    def draw(fig, t, dur):
        fig.patch.set_facecolor(BG)
        header(fig, "The Guardian runs on QNX 8.0",
               "QNX 8.0.0 in a QEMU virtual machine on the laptop. Real output from the run, 14 December 2026.")
        box(fig, 0.035, 0.2, 0.585, 0.64, face=PLANE, edge=BOX_EDGE)
        y = 0.795
        for k, (ln, col) in enumerate(lines):
            t0 = 0.5 + 0.55 * k
            if t < t0:
                break
            shown = ln[: int(len(ln) * min(1.0, (t - t0) / 0.35))]
            text(fig, 0.05, y, shown, size=10.5, color=col, fontdict=mono, zorder=5)
            y -= 0.047
        bx = [("Safety thread, SCHED_FIFO 30", "blocks in MsgReceive() on its own channel"),
              ("Woken by two kinds of pulse", "new data from the receive thread · 20 ms timer"),
              ("Receive 25 · logger 8", "lock-free ring: file I/O never blocks a decision"),
              ("Silence is caught by the timer", "no packets: DEGRADED, then MINIMUM_RISK")]
        text(fig, 0.81, 0.80, "How it uses QNX", size=13.5, weight="bold", ha="center", alpha=appear(t, 1.0))
        for i, (l1, l2) in enumerate(bx):
            a = appear(t, 1.3 + 0.5 * i)
            if a > 0:
                box(fig, 0.655, 0.64 - i * 0.135, 0.31, 0.11, l1, l2, size=11.5,
                    glow=0.35 if i == 1 else 0.0)
        a = appear(t, 8.5, 0.6)
        if a > 0 and idle:
            msg = (f"{n_runs} Guardian runs on QNX: every outcome identical to the PC build. "
                   f"Real time on an idle VM: {idle['missed_deadlines']:.0f} missed deadlines.")
            if load:
                msg += (f"\nWith both CPUs busy (two normal-priority loops): same outcome, "
                        f"{load['missed_deadlines']:.0f} missed deadlines (timer up to {load['timer_max_ms']:.0f} ms).")
            text(fig, 0.035, 0.12, msg, size=11.5, color=INK, alpha=a, linespacing=1.5, va="center")
        footer(fig, "Timing inside a virtual machine on a laptop is indicative only. Raspberry Pi hardware is next.")
        fade(fig, t, dur)
    return draw


XRAY_T = 8.0
SENSOR_LABELS = [  # (part, label, side, row, appears at)
    ("wheel_fl", "Wheel-speed sensors (×4)", "L", 0, 0.8),
    ("imu", "IMU: yaw rate + acceleration", "L", 1, 1.3),
    ("steer", "Steering-angle sensor", "L", 2, 1.8),
    ("rain", "Rain + temperature sensors", "L", 3, 2.3),
    ("qnx", "QNX safety computer\nGripGuard runs here", "R", 0, 3.2),
    ("wheel_fr", "Brakes (ABS/ESC) at each wheel", "R", 1, 4.4),
    ("eps", "Electric power steering", "R", 2, 4.9),
    ("motor", "Drive motor", "R", 3, 5.4),
]


def scene_real_car(fig, t, dur):
    if t < XRAY_T:
        real_car_xray(fig, t, dur)
    else:
        real_car_diagram(fig, t - XRAY_T, dur - XRAY_T)
    if abs(t - XRAY_T) < 0.35:
        fig.add_artist(Rectangle((0, 0), 1, 1, transform=fig.transFigure, facecolor="black",
                                 alpha=1 - abs(t - XRAY_T) / 0.35, zorder=1000))
    fade(fig, t, dur)


XRAY_CAM = dict(radius=10.0, height=4.6, look_z=0.35, fov=34, xray=True, rain=False)
XRAY_LAYOUT: Dict[str, Tuple[str, float]] = {}


def xray_angle(t):
    return 2.05 - 0.085 * t


def xray_layout(world, d, car_color):
    """Side and height of each label, from where its part appears mid-shot (fixed, so labels never jump)."""
    if not XRAY_LAYOUT:
        from evaluator.scene3d import World
        img = world.render_orbit(d, 0, 0.0, car_color, "xray", xray_angle(XRAY_T / 2), W / H, **XRAY_CAM)
        car = world.cars[car_color]
        names = [p for p, *_ in SENSOR_LABELS]
        pts = world.project(car, [World.PARTS[n] for n in names], *img.shape[1::-1])
        iw = img.shape[1]
        cx = np.median([x for x, _, _ in pts])
        for side in ("L", "R"):
            group = sorted([(y, n) for n, (x, y, _) in zip(names, pts) if (x < cx) == (side == "L")])
            for k, (_, n) in enumerate(group):
                ys = np.linspace(0.70, 0.26, max(len(group), 4))
                XRAY_LAYOUT[n] = (side, float(ys[k]))
    return XRAY_LAYOUT


def real_car_xray(fig, t, dur):
    fig.patch.set_facecolor(BG)
    world, d, _ = cine_trace(CTX["results"], "dry_curve", "gripguard")
    car_color = BLUE
    layout = xray_layout(world, d, car_color)
    img = world.render_orbit(d, 0, t, car_color, "xray", xray_angle(t), W / H, **XRAY_CAM)
    view3d(fig, [0, 0, 1, 1], shade(fit(img, [0, 0, 1, 1]), [(0, 0.35), (0.2, 0.8), (0.8, 0.8), (1, 0.45)]))
    header(fig, "From simulation to a real car", "Concept only: this has not been built or tested on hardware")
    from evaluator.scene3d import World
    car = world.cars[car_color]
    names = [p for p, *_ in SENSOR_LABELS]
    pts = world.project(car, [World.PARTS[n] for n in names], *img.shape[1::-1])
    ih, iw = img.shape[:2]
    for (part, label, _side, _row, t0), (px, py, ok) in zip(SENSOR_LABELS, pts):
        a = appear(t, t0, 0.4)
        if a <= 0 or not ok:
            continue
        side, yc = layout[part]
        is_qnx = part == "qnx"
        kind = "qnx" if is_qnx else ("act" if part in ("wheel_fr", "eps", "motor") else "sensor")
        edge = {"qnx": BLUE, "act": GOOD, "sensor": WARN}[kind]
        bw, bh = 0.215, 0.085 if is_qnx else 0.062
        bx = 0.035 if side == "L" else 0.965 - bw
        by = yc - bh / 2
        fig.add_artist(FancyBboxPatch((bx, by), bw, bh, transform=fig.transFigure,
                                      boxstyle="round,pad=0,rounding_size=0.008", facecolor="#0d0d0d",
                                      edgecolor=edge, lw=2.2 if is_qnx else 1.3, alpha=0.9 * a, zorder=6))
        text(fig, bx + bw / 2, yc, label, size=11.5 if is_qnx else 10.5, ha="center", va="center",
             weight="bold" if is_qnx else "normal", alpha=a, zorder=7, linespacing=1.3)
        tx, ty = px / iw, 1 - py / ih
        sx = bx + bw if side == "L" else bx
        fig.add_artist(Line2D([sx, tx], [yc, ty], transform=fig.transFigure, color=edge, lw=1.4,
                              alpha=0.9 * a, zorder=5))
        fig.add_artist(Line2D([tx], [ty], transform=fig.transFigure, marker="o", ms=6, color=edge, mec="black",
                              mew=1, alpha=a, zorder=6))
    text(fig, 0.5, 0.105, "Sensors (amber) report to the QNX safety computer (blue). Only commands it authorizes "
         "reach the brakes,\nsteering and motor (green). Today, the simulator plays every one of these parts.",
         size=11.5, color=INK, ha="center", va="center", linespacing=1.5, alpha=appear(t, 5.8, 0.6))
    text(fig, 0.965, 0.03, "Concept illustration", size=9, color=INK2, ha="right")


def real_car_diagram(fig, t, dur):
    fig.patch.set_facecolor(BG)
    header(fig, "From simulation to a real car", "Concept only: this has not been built or tested on hardware")
    sens = ["IMU: yaw rate, acceleration", "Wheel-speed sensors", "Steering-angle sensor", "Rain + temperature"]
    acts = ["Brake system (ABS/ESC)", "Electric power steering", "Drive motor / engine"]
    for i, s in enumerate(sens):
        box(fig, 0.03, 0.62 - i * 0.12, 0.22, 0.09, s, size=10.5)
    for i, s in enumerate(acts):
        box(fig, 0.76, 0.56 - i * 0.14, 0.21, 0.1, s, size=10.5)
    box(fig, 0.30, 0.22, 0.12, 0.46, "", face="#1f1f1f")
    text(fig, 0.36, 0.45, "Vehicle\nnetwork\n\nCAN /\nautomotive\nEthernet", size=10.5, ha="center", va="center",
         linespacing=1.3)
    box(fig, 0.47, 0.33, 0.24, 0.22, "QNX safety computer", "GripGuard: same decision logic", glow=0.6, size=12.5)
    box(fig, 0.47, 0.67, 0.24, 0.1, "AI driving planner", "proposes speed and path", size=11.5)
    cyc = (t % 2.4) / 2.4
    for i in range(4):
        y = 0.665 - i * 0.12
        arrow(fig, (0.25, y), (0.30, y))
        if cyc < 0.3:
            packet(fig, (0.25, y), (0.30, y), cyc / 0.3, color=INK2, r=0.005)
    arrow(fig, (0.42, 0.44), (0.47, 0.44))
    arrow(fig, (0.59, 0.67), (0.59, 0.55))
    if 0.3 <= cyc < 0.5:
        packet(fig, (0.42, 0.44), (0.47, 0.44), (cyc - 0.3) / 0.2, color=INK2)
        packet(fig, (0.59, 0.67), (0.59, 0.55), (cyc - 0.3) / 0.2, color=ORANGE)
    for i in range(3):
        y = 0.61 - i * 0.14
        arrow(fig, (0.71, 0.44), (0.76, y))
        if cyc >= 0.6:
            packet(fig, (0.71, 0.44), (0.76, y), (cyc - 0.6) / 0.4, color=GOOD, r=0.005)
    text(fig, 0.59, 0.30, "only authorized commands reach the actuators", size=10, color=INK2, ha="center", va="top")
    text(fig, 0.5, 0.11, "The simulator link becomes the vehicle network. GripGuard would sit on top of ABS/ESC, "
         "not replace them.\nNext step: the same Guardian on a Raspberry Pi running QNX, then the CARLA simulator.", size=11.5, color=INK2, ha="center", va="center", linespacing=1.5,
         alpha=appear(t, 1.5, 0.6))


def scene_end(fig, t, dur):
    fig.patch.set_facecolor(BG)
    world, d, cc = cine_trace(CTX["results"], "wet_curve", "gripguard")
    i = at(d, 14.0 + t)
    img = world.render(d, i, t, BLUE, "end", W / H, cc)
    view3d(fig, [0, 0, 1, 1], shade(fit(img, [0, 0, 1, 1]), [(0, 0.40), (0.3, 0.30), (0.78, 0.30), (1, 0.5)]))
    text(fig, 0.5, 0.58, "QNX GripGuard", size=40, weight="bold", ha="center", alpha=appear(t, 0.2, 0.6))
    text(fig, 0.5, 0.49, "Grip-aware runtime assurance for automated driving", size=16, color=INK2, ha="center",
         alpha=appear(t, 0.6, 0.6))
    text(fig, 0.5, 0.33, "Prototype · " + ("simulated car, Guardian on QNX 8.0" if CTX["qnx"] else "simulation only")
         + " · not a vehicle safety system", size=13, color=INK, ha="center", alpha=appear(t, 1.0, 0.6))
    text(fig, 0.5, 0.27, "Code, tests and full results: README.md · docs/limitations.md", size=12, color=INK2,
         ha="center", alpha=appear(t, 1.3, 0.6))
    fade(fig, t, dur)


# ------------------------------------------------------------------ render
def build_scenes(results: str) -> List[Tuple[str, float, Callable]]:
    demos = make_demos(results)
    drop = Dropout(results)
    return [("title", 5.0, scene_title),
            ("problem", 10.0, scene_problem),
            ("setup", 12.0, scene_setup),
            ("demo_wet", demos[0].duration, demos[0]),
            ("demo_black_ice", demos[1].duration, demos[1]),
            ("dropout", drop.duration, drop)] + \
           ([("qnx", 17.0, scene_qnx(results))] if CTX["qnx"] else []) + \
           [("results", 9.0, scene_results(results)),
            ("real_car", XRAY_T + 9.0, scene_real_car),
            ("end", 5.0, scene_end)]


def render_frame(fig, draw, t, dur) -> np.ndarray:
    fig.clf()
    draw(fig, t, dur)
    fig.canvas.draw()
    return np.asarray(fig.canvas.buffer_rgba())


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", default=os.path.join(HERE, "..", "results"))
    ap.add_argument("--out", default=os.path.join(HERE, "..", "media", "gripguard_demo.mp4"))
    ap.add_argument("--ffmpeg", default=shutil.which("ffmpeg") or "ffmpeg")
    ap.add_argument("--stills", help="write one PNG per scene (at 60 %% of each scene) into this folder and exit")
    ap.add_argument("--only", nargs="*", help="render only these scenes")
    a = ap.parse_args(argv)

    CTX["qnx"] = os.path.exists(os.path.join(a.results, "runtime_timing.csv"))  # written only for QNX runs
    CTX["results_name"] = os.path.basename(os.path.normpath(a.results))
    CTX["results"] = a.results
    scenes = build_scenes(a.results)
    if a.only:
        scenes = [s for s in scenes if s[0] in a.only]
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI)

    if a.stills:
        os.makedirs(a.stills, exist_ok=True)
        for name, dur, draw in scenes:
            for frac in (0.35, 0.8):
                render_frame(fig, draw, dur * frac, dur)
                p = os.path.join(a.stills, f"{name}_{int(frac * 100)}.png")
                fig.savefig(p, dpi=DPI, facecolor=fig.get_facecolor())
                print("wrote", p)
        return

    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    cmd = [a.ffmpeg, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{W}x{H}",
           "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-preset", "medium",
           "-movflags", "+faststart", a.out]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    total = sum(int(round(d * FPS)) for _, d, _ in scenes)
    done = 0
    for name, dur, draw in scenes:
        n = int(round(dur * FPS))
        for k in range(n):
            frame = render_frame(fig, draw, k / FPS, dur)
            proc.stdin.write(frame.tobytes())
            done += 1
        print(f"{name}: {n} frames ({done}/{total})", flush=True)
    proc.stdin.close()
    if proc.wait() != 0:
        sys.exit("ffmpeg failed")
    print(f"wrote {os.path.abspath(a.out)}  ({total / FPS:.1f} s, {W}x{H}, {FPS} fps)")


if __name__ == "__main__":
    main()
