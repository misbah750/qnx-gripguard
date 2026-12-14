"""QNX GripGuard: the product video for YouTube (1080p, 30 fps, under 3 minutes, original music).

    cd host
    python -m evaluator.promo --results ../results_qnx --out ../media/gripguard_demo.mp4
    python -m evaluator.promo --results ../results_qnx --stills ../media/stills     # two PNGs per scene

Every number on screen is read from files in the repository:
- results_qnx/: scripts/qnx_eval.sh, the Guardian on QNX 8.0 in QEMU, driven by the simulator;
- results/: the same runs with the Guardian built for the PC (for the "same outcome on QNX" count);
- media/qnx_session/: a timed recording of scripts/qnx_demo.sh against the QNX VM (`script -T`),
  replayed in the "Live on QNX" chapter with long waits shortened.
The 3D views are drawn from the simulator's state (evaluator/scene3d.py). The scenery and weather are
illustration. The music is synthesized from sine waves (evaluator/music.py), so nobody else holds rights to it.
Needs ffmpeg, panda3d and opencv-python.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from evaluator import video as V  # noqa: E402  (data helpers; also selects the Agg backend)
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Arc, Circle, FancyArrowPatch, FancyBboxPatch, PathPatch, Rectangle  # noqa: E402
from matplotlib.path import Path  # noqa: E402

W, H, DPI, FPS = 1920, 1080, 150, 30
XF = 0.5  # crossfade between scenes (s)
ASPECT = W / H

# ------------------------------------------------------------------ brand
BG = "#070B14"
SURF = "#0E1524"
SURF2 = "#131C2E"
LINE = "#24314A"
INK = "#F4F7FC"
INK2 = "#A7B2C6"
INK3 = "#6E7B94"
BLUE = "#3B82F6"
CYAN = "#38BDF8"
ORANGE = "#F97316"
GOOD = "#22C55E"
WARN = "#F59E0B"
SERIOUS = "#FB923C"
CRIT = "#EF4444"
ICE = "#93C5FD"
FONT = ["Segoe UI", "Segoe UI Symbol", "DejaVu Sans"]
MONO = ["Consolas", "DejaVu Sans Mono"]
STATE_COLOR = {"INITIALIZING": INK3, "NORMAL": GOOD, "LIMITED": WARN, "DEGRADED": SERIOUS,
               "MINIMUM_RISK": CRIT, "RECOVERY": WARN, "FAULT_LATCHED": CRIT}
DECISION_COLOR = {"APPROVE": GOOD, "CONSTRAIN": WARN, "REJECT": SERIOUS, "MINIMUM_RISK": CRIT}
CHAPTERS = ["The problem", "How it works", "Demos", "Live on QNX", "Results", "Why QNX", "Real car"]

plt.rcParams.update({"font.family": FONT, "font.size": 11, "text.color": INK, "axes.edgecolor": LINE,
                     "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2})
CTX = {"results": "results", "pc_results": None, "session": None, "total": 1.0}


def rgb(h: str) -> np.ndarray:
    h = h.lstrip("#")
    return np.array([int(h[i:i + 2], 16) for i in (0, 2, 4)], np.float32)


def make_background() -> np.ndarray:
    y, x = np.mgrid[0:H, 0:W].astype(np.float32)
    img = np.ones((H, W, 3), np.float32) * rgb(BG)

    def glow(cx, cy, r, col, k):
        d2 = ((x - cx * W) ** 2 + (y - cy * H) ** 2) / (r * W) ** 2
        img[:] += np.exp(-d2)[..., None] * rgb(col) * k

    glow(0.10, 0.02, 0.42, BLUE, 0.20)
    glow(0.96, 1.02, 0.38, CYAN, 0.08)
    grid = ((x % 40) < 1.6) & ((y % 40) < 1.6)
    img[grid] += 10
    return np.clip(img, 0, 255).astype(np.uint8)


BGIMG = make_background()


# ------------------------------------------------------------------ drawing helpers
def ease(u: float) -> float:
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


def appear(t, t0, d=0.45) -> float:
    return ease((t - t0) / d)


def tx(fig, x, y, s, size=12, color=INK, weight="normal", ha="left", va="baseline", alpha=1.0, family=None, z=3,
       **kw):
    return fig.text(x, y, s, fontsize=size, color=color, fontweight=weight, ha=ha, va=va, alpha=alpha,
                    family=family or FONT, zorder=z, **kw)


def card(fig, x, y, w, h, face=SURF, edge=LINE, lw=1.0, r=0.010, alpha=1.0, z=2, glow=None, glow_a=0.35):
    if glow:
        fig.add_artist(FancyBboxPatch((x, y), w, h, transform=fig.transFigure, mutation_aspect=ASPECT,
                                      boxstyle=f"round,pad=0,rounding_size={r}", facecolor="none", edgecolor=glow,
                                      lw=7, alpha=glow_a * alpha, zorder=z - 0.1))
    fig.add_artist(FancyBboxPatch((x, y), w, h, transform=fig.transFigure, mutation_aspect=ASPECT,
                                  boxstyle=f"round,pad=0,rounding_size={r}", facecolor=face, edgecolor=edge, lw=lw,
                                  alpha=alpha, zorder=z))


def pill(fig, x, y, s, fc, color=INK, size=11, weight="semibold", ha="left", va="center", alpha=1.0, ec="none", z=8,
         pad=0.42):
    return tx(fig, x, y, s, size=size, color=color, weight=weight, ha=ha, va=va, alpha=alpha, z=z,
              bbox=dict(boxstyle=f"round,pad={pad},rounding_size=0.9", fc=fc, ec=ec, alpha=alpha, lw=1))


def text_width(s: str, size: float) -> float:
    """Rough width of a Segoe UI string as a figure fraction."""
    return len(s) * size * 0.54 / 72 * DPI / W


def pills_row(fig, y, items, size=11.5, gap=0.014, alpha=1.0, x_center=0.5):
    widths = [text_width(s, size) + 2 * 0.42 * size / 72 * DPI / W for s, _ in items]
    total = sum(widths) + gap * (len(items) - 1)
    x = x_center - total / 2
    for (s, fc), w in zip(items, widths):
        pill(fig, x + w / 2, y, s, fc, size=size, ha="center", alpha=alpha, ec=LINE)
        x += w + gap


def arrow(fig, p0, p1, color=INK3, lw=1.8, alpha=1.0, z=3):
    fig.add_artist(FancyArrowPatch(p0, p1, transform=fig.transFigure, arrowstyle="-|>", mutation_scale=16,
                                   color=color, lw=lw, alpha=alpha, zorder=z))


def dot(fig, x, y, color, ms=10, z=9, alpha=1.0, mec=BG):
    fig.add_artist(Line2D([x], [y], transform=fig.transFigure, marker="o", ms=ms, color=color, mec=mec, mew=1.5,
                          ls="none", zorder=z, alpha=alpha))


def logo(fig, x, y, h, alpha=1.0, z=20):
    """GripGuard mark: a shield with a G-shaped track. Original artwork."""
    w = h / ASPECT
    ax = fig.add_axes([x, y, w, h])
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.set_axis_off()
    ax.set_zorder(z)
    verts = [(0.5, 1.0), (0.94, 0.85), (0.94, 0.52), (0.94, 0.24), (0.72, 0.08), (0.5, 0.0), (0.28, 0.08),
             (0.06, 0.24), (0.06, 0.52), (0.06, 0.85), (0.5, 1.0)]
    codes = [Path.MOVETO, Path.LINETO, Path.LINETO, Path.CURVE4, Path.CURVE4, Path.CURVE4, Path.CURVE4, Path.CURVE4,
             Path.CURVE4, Path.LINETO, Path.CLOSEPOLY]
    ax.add_patch(PathPatch(Path(verts, codes), facecolor=BLUE, edgecolor="none", alpha=alpha))
    pts = h * 7.2 * 72
    ax.add_patch(Arc((0.5, 0.50), 0.48, 0.48, theta1=35, theta2=325, color="white", lw=pts * 0.075, alpha=alpha,
                     capstyle="round"))
    ax.plot([0.52, 0.74], [0.50, 0.50], color="white", lw=pts * 0.075, alpha=alpha, solid_capstyle="round")
    return ax


def heading(fig, t, kicker, title, sub=None, y=0.865, size=25):
    a = appear(t, 0.05, 0.5)
    dy = (1 - a) * 0.012
    tx(fig, 0.035, y - dy, kicker, size=12, color=CYAN, weight="semibold", alpha=a)
    tx(fig, 0.035, y - 0.058 - dy, title, size=size, weight="bold", alpha=a)
    if sub:
        a2 = appear(t, 0.35, 0.5)
        tx(fig, 0.035, y - 0.102, sub, size=13, color=INK2, alpha=a2)


def chrome(fig, gt: float, chapter: int):
    logo(fig, 0.035, 0.925, 0.034)
    tx(fig, 0.035 + 0.034 / ASPECT + 0.006, 0.934, "GripGuard", size=12, weight="semibold", z=20)
    tx(fig, 0.965, 0.934, f"{chapter + 1:02d}   {CHAPTERS[chapter]}", size=11, color=INK3, ha="right", z=20)
    total = CTX["total"]
    fig.add_artist(Rectangle((0, 0), 1, 0.0045, transform=fig.transFigure, facecolor=LINE, zorder=20))
    fig.add_artist(Rectangle((0, 0), min(gt / total, 1), 0.0045, transform=fig.transFigure, facecolor=BLUE,
                             zorder=21))


def fit(img, rect) -> np.ndarray:
    import cv2
    pw, ph = int(round(rect[2] * W)), int(round(rect[3] * H))
    return cv2.resize(img, (pw, ph), interpolation=cv2.INTER_AREA)


def shade(img, v=((0, 1), (1, 1)), h=((0, 1), (1, 1))) -> np.ndarray:
    """Darken a frame for text: v ramps over rows (0 = top), h over columns (0 = left)."""
    fy = np.interp(np.linspace(0, 1, img.shape[0]), [p for p, _ in v], [q for _, q in v])
    fx = np.interp(np.linspace(0, 1, img.shape[1]), [p for p, _ in h], [q for _, q in h])
    return (img * (fy[:, None] * fx[None, :])[..., None]).astype(np.uint8)


def image(fig, rect, img, z=1, rounded=None):
    ax = fig.add_axes(rect)
    im = ax.imshow(img, extent=(0, 1, 0, 1), aspect="auto", interpolation="antialiased")
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.set_axis_off()
    ax.set_zorder(z)
    if rounded:
        clip = FancyBboxPatch((rect[0], rect[1]), rect[2], rect[3], transform=fig.transFigure, mutation_aspect=ASPECT,
                              boxstyle=f"round,pad=0,rounding_size={rounded}", facecolor="none")
        im.set_clip_path(clip)
    return ax


def full_bleed(fig, img):
    image(fig, [0, 0, 1, 1], fit(img, [0, 0, 1, 1]), z=0)


def cine(scenario: str, mode: str):
    V.CTX["results"] = CTX["results"]
    return V.cine_trace(CTX["results"], scenario, mode)


# ------------------------------------------------------------------ scenes
def scene_cold_open(fig, t, dur):
    world, d, _ = cine("black_ice_curve", "none")
    i = V.at(d, 2.5 + t)
    img = world.render_orbit(d, i, t, "#E3E7EE", "cold", 2.05 - 0.07 * t, ASPECT, radius=12.5, height=1.6, fov=36,
                             look_z=1.25)
    full_bleed(fig, shade(img, v=[(0, 0.85), (1, 0.75)], h=[(0, 0.32), (0.55, 0.75), (1, 1.0)]))
    a1, a2, a3 = appear(t, 0.5, 0.6), appear(t, 2.4, 0.6), appear(t, 4.0, 0.6)
    tx(fig, 0.06, 0.60 - (1 - a1) * 0.015, "Automated cars plan for\nthe road they expect.", size=30, weight="bold",
       alpha=a1, va="bottom", linespacing=1.15)
    tx(fig, 0.06, 0.52 - (1 - a2) * 0.015, "Not always the road they get.", size=30, weight="bold", color=CYAN,
       alpha=a2, va="top")
    tx(fig, 0.06, 0.40, "Rain. Ice. Black ice nobody can see.", size=15, color=INK2, alpha=a3, va="top")


def scene_title(fig, t, dur):
    world, d, _ = cine("black_ice_curve", "gripguard")
    i = V.at(d, 0.6 + 0.9 * t)
    img = world.render_orbit(d, i, t, BLUE, "title", 2.55 - 0.10 * t, ASPECT, radius=9.5, height=1.5, fov=40,
                             look_z=1.35)
    full_bleed(fig, shade(img, v=[(0, 0.28), (0.40, 0.42), (0.56, 0.9), (0.84, 0.9), (1, 0.35)]))
    a = appear(t, 0.15, 0.6)
    logo(fig, 0.5 - 0.075 / ASPECT / 2, 0.815, 0.075, alpha=a)
    tx(fig, 0.5, 0.72, "QNX GripGuard", size=44, weight="bold", ha="center", alpha=a)
    tx(fig, 0.5, 0.665, "Grip-aware runtime assurance for automated driving", size=18, ha="center",
       alpha=appear(t, 0.6, 0.6))
    pills_row(fig, 0.60, [("Runs on QNX 8.0", SURF2), ("Real time · 50 Hz", SURF2), ("C++ safety Guardian", SURF2),
                          ("Open source · MIT", SURF2)], size=11.5, alpha=appear(t, 1.1, 0.6))
    tx(fig, 0.5, 0.07, "Simulated car, road and sensors. Every Guardian decision in this video was made by the "
       "QNX 8.0 runtime in a virtual machine on a laptop.\nNo real vehicle or vehicle hardware was used.",
       size=10.5, color=INK2, ha="center", va="center", alpha=appear(t, 1.8, 0.6), linespacing=1.5)


def scene_problem(fig, t, dur):
    heading(fig, t, "The problem", "A planner can ask for more grip than the road has")
    items = [(1.0, "1", "Grip limits braking and turning together",
              "The combined demand must stay inside a circle\nof radius μ·g, where μ is the road's grip."),
             (3.4, "2", "Rain and ice shrink the circle",
              "The same command that is safe on a dry road\nnow lies outside it, and the tyres slide."),
             (5.8, "3", "GripGuard checks every command first",
              "Against the grip the road has actually shown,\nbefore the command reaches the car.")]
    for k, (t0, num, title, body) in enumerate(items):
        a = appear(t, t0, 0.5)
        if a <= 0:
            continue
        y = 0.56 - k * 0.175 - (1 - a) * 0.012
        card(fig, 0.035, y, 0.47, 0.15, alpha=a, glow=CYAN if k == 2 else None, glow_a=0.25)
        fig.add_artist(Circle((0.062, y + 0.105), 0.016, transform=fig.transFigure, facecolor=BLUE if k == 2 else SURF2,
                              edgecolor=LINE, alpha=a, zorder=3))
        tx(fig, 0.062, y + 0.105, num, size=12, weight="bold", ha="center", va="center", alpha=a, z=4)
        tx(fig, 0.09, y + 0.098, title, size=15, weight="semibold", alpha=a)
        tx(fig, 0.09, y + 0.075, body, size=11.5, color=INK2, va="top", alpha=a, linespacing=1.4)
    # friction circle
    card(fig, 0.545, 0.075, 0.42, 0.66)
    ax = fig.add_axes([0.575, 0.11, 0.36, 0.53])
    ax.set_zorder(5)
    ax.patch.set_alpha(0)
    mu = float(np.interp(t, [0, 2.6, 4.0, 5.0, 6.0, dur], [0.9, 0.9, 0.33, 0.33, 0.12, 0.12]))
    lim = 10
    for r in (2.5, 5, 7.5):
        ax.add_patch(Circle((0, 0), r, facecolor="none", edgecolor=LINE, lw=0.8))
    ax.axhline(0, color=LINE, lw=0.8)
    ax.axvline(0, color=LINE, lw=0.8)
    ax.add_patch(Circle((0, 0), mu * V.G, facecolor=BLUE, alpha=0.16, edgecolor=BLUE, lw=2.2))
    dem = (4.0, -2.5)
    inside = math.hypot(*dem) <= mu * V.G
    ax.plot([dem[0]], [dem[1]], "o", ms=12, color=INK, mec=SURF, mew=2.5, zorder=5)
    ax.annotate("planner's command\n(turn + brake)", dem, xytext=(12, -28), textcoords="offset points", fontsize=10,
                color=INK2)
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect("equal")
    ax.set_xlabel("turning (m/s²)", fontsize=10)
    ax.set_ylabel("braking  ←  →  accelerating (m/s²)", fontsize=10)
    for sp in ax.spines.values():
        sp.set_visible(False)
    ax.set_xticks([-8, -4, 0, 4, 8])
    ax.set_yticks([-8, -4, 0, 4, 8])
    ax.tick_params(labelsize=8.5, length=0)
    surface = "Dry road" if mu > 0.6 else ("Wet road" if mu > 0.2 else "Ice")
    tx(fig, 0.57, 0.69, f"{surface}", size=16, weight="bold")
    tx(fig, 0.57 + text_width(surface, 16) + 0.01, 0.69, f"μ = {mu:.2f}", size=14, color=INK2)
    pill(fig, 0.94, 0.70, "✓  tyres grip" if inside else "✗  tyres slide", GOOD if inside else CRIT, size=11,
         ha="right", color="#05140A" if inside else INK)


PIPE = [("Validate", "CRC · sequence · freshness"),
        ("Estimate grip", "context prior · proven grip · slip ceiling"),
        ("Envelope", "use at most 75 % of the grip it can prove"),
        ("Govern", "steer → brake → look-ahead → clamp"),
        ("Decide + log", "state machine · reason code on every output")]


def scene_how(fig, t, dur):
    heading(fig, t, "How it works", "A safety Guardian between the AI planner and the car",
            "Every 20 ms the planner proposes; GripGuard, running on QNX 8.0, authorizes what reaches the actuators.")
    a = appear(t, 0.5, 0.5)
    # planner
    card(fig, 0.035, 0.42, 0.20, 0.17, alpha=a)
    tx(fig, 0.135, 0.535, "AI driving planner", size=14, weight="semibold", ha="center", alpha=a)
    tx(fig, 0.135, 0.495, "proposes speed and path,\nassuming a dry road", size=10.5, color=INK2, ha="center",
       va="top", alpha=a, linespacing=1.35)
    # guardian
    b = appear(t, 0.9, 0.5)
    card(fig, 0.30, 0.255, 0.40, 0.475, face=SURF2, edge=BLUE, lw=1.5, alpha=b, glow=BLUE, glow_a=0.3)
    logo(fig, 0.318, 0.672, 0.04, alpha=b)
    tx(fig, 0.318 + 0.04 / ASPECT + 0.008, 0.683, "GripGuard", size=15, weight="bold", alpha=b)
    pill(fig, 0.685, 0.69, "QNX 8.0", BLUE, size=10, ha="right", alpha=b)
    cyc = (t % 4.0) / 4.0
    for k, (name, desc) in enumerate(PIPE):
        y = 0.585 - k * 0.07
        active = 0.12 + k * 0.15 <= cyc < 0.27 + k * 0.15
        ak = appear(t, 1.2 + 0.18 * k, 0.4)
        card(fig, 0.318, y, 0.364, 0.058, face="#1B2A45" if active else SURF, edge=BLUE if active else LINE,
             alpha=ak, z=3, r=0.008)
        tx(fig, 0.333, y + 0.029, f"{k + 1}", size=11, weight="bold", color=CYAN if active else INK3, va="center",
           alpha=ak, z=4)
        tx(fig, 0.352, y + 0.029, name, size=12, weight="semibold", va="center", alpha=ak, z=4)
        tx(fig, 0.45, y + 0.029, desc, size=10.5, color=INK2, va="center", alpha=ak, z=4)
    # actuators
    c = appear(t, 1.3, 0.5)
    card(fig, 0.765, 0.42, 0.20, 0.17, alpha=c)
    tx(fig, 0.865, 0.535, "Brakes · steering · motor", size=13.5, weight="semibold", ha="center", alpha=c)
    tx(fig, 0.865, 0.495, "receive only commands\nthe Guardian authorized", size=10.5, color=INK2, ha="center",
       va="top", alpha=c, linespacing=1.35)
    # sensors
    s = appear(t, 1.6, 0.5)
    card(fig, 0.30, 0.10, 0.40, 0.095, alpha=s)
    tx(fig, 0.50, 0.163, "Vehicle sensors", size=12.5, weight="semibold", ha="center", alpha=s)
    tx(fig, 0.50, 0.125, "speed · IMU · wheel speeds · steering angle · rain · temperature", size=10.5, color=INK2,
       ha="center", alpha=s)
    if b > 0.5:
        arrow(fig, (0.235, 0.505), (0.298, 0.505), alpha=b)
        arrow(fig, (0.702, 0.505), (0.763, 0.505), alpha=c)
        arrow(fig, (0.50, 0.197), (0.50, 0.253), alpha=s)
        u = (t % 2.0) / 2.0
        if u < 0.35:
            dot(fig, 0.235 + 0.063 * u / 0.35, 0.505, ORANGE, ms=9)
            dot(fig, 0.50, 0.197 + 0.056 * u / 0.35, INK2, ms=7)
        if 0.65 <= u:
            dot(fig, 0.702 + 0.061 * (u - 0.65) / 0.35, 0.505, GOOD, ms=9)
    pills_row(fig, 0.045, [("50 decisions per second", SURF), ("204-byte input · 100-byte output", SURF),
                           ("CRC-checked UDP link", SURF), ("Reason code on every decision", SURF)],
              size=10.5, alpha=appear(t, 2.4, 0.5))


class PDemo:
    """Side-by-side 3D demo of one scenario: no guard against GripGuard, from the recorded runs."""

    def __init__(self, base: V.Demo, kicker: str):
        self.b = base
        self.kicker = kicker
        self.duration = base.duration

    def panel(self, fig, x0, d, label, color, guarded, ts, t):
        b = self.b
        ended = ts > d["t"][-1] + 1e-6
        i = V.at(d, ts)
        mode = "gripguard" if guarded else "none"
        vx, vy, vw, vh = x0, 0.345, 0.45, 0.42
        img = b.world.render(d, i, t, color, mode, (vw * W) / (vh * H), b.cc[mode])
        image(fig, [vx, vy, vw, vh], fit(img, [vx, vy, vw, vh]), z=1, rounded=0.010)
        card(fig, vx, vy, vw, vh, face="none", edge=color, lw=2.0, z=6)
        # HUD
        pill(fig, vx + 0.016, vy + vh - 0.04, label, color, size=12, color="white", z=9)
        card(fig, vx + 0.012, vy + vh - 0.165, 0.12, 0.09, face="#000000", edge="none", alpha=0.55, z=6, r=0.008)
        tx(fig, vx + 0.022, vy + vh - 0.143, f"{d['v'][i] * 3.6:3.0f}", size=27, weight="bold", z=9)
        tx(fig, vx + 0.083, vy + vh - 0.143, "km/h", size=11, color=INK2, z=9)
        if d["cmd_accel"][i] < -0.4 and not ended:
            tx(fig, vx + 0.083, vy + vh - 0.112, "braking", size=10, color=SERIOUS, weight="bold", z=9)
        mm = fig.add_axes([vx + vw - 0.10, vy + vh - 0.175, 0.09, 0.16])
        mm.set_zorder(8)
        mm.patch.set_facecolor("#000000")
        mm.patch.set_alpha(0.5)
        art = b.art
        mm.plot(art.track.x, art.track.y, color="#D6DCE6", lw=1.4)
        for poly, z in art.zones:
            i0, i1 = np.searchsorted(art.track.s, [z.s0, min(z.s1, art.track.length)])
            mm.plot(art.track.x[i0:i1], art.track.y[i0:i1], color=ICE, lw=2.8)
        mm.plot([d["x"][i]], [d["y"][i]], "o", ms=6, color=color, mec="black", mew=1)
        if art.zones:
            mm.text(0.5, 0.04, "blue = ice", transform=mm.transAxes, fontsize=7.5, color=INK2, ha="center")
        mm.set_aspect("equal", adjustable="datalim")
        mm.set_xticks([])
        mm.set_yticks([])
        for sp in mm.spines.values():
            sp.set_visible(False)
        if ended:
            card(fig, vx + 0.11, vy + vh / 2 - 0.045, vw - 0.22, 0.09, face="#000000", edge=CRIT, lw=1.8, alpha=0.8,
                 z=9)
            tx(fig, vx + vw / 2, vy + vh / 2, "✗  LOST CONTROL", size=19, weight="bold", ha="center", va="center", z=10)
        # telemetry card
        card(fig, x0, 0.06, vw, 0.255)
        gg = fig.add_axes([x0 + 0.012, 0.075, 0.12, 0.225])
        gg.set_zorder(5)
        gg.patch.set_alpha(0)
        lim = 9.5
        mu_true = d["mu_true"][i]
        for r in (3, 6, 9):
            gg.add_patch(Circle((0, 0), r, facecolor="none", edgecolor=LINE, lw=0.8))
        gg.add_patch(Circle((0, 0), mu_true * V.G, facecolor="none", edgecolor=INK2, lw=1.4, ls=(0, (4, 3))))
        if guarded and np.isfinite(d["mu_safe"][i]):
            gg.add_patch(Circle((0, 0), V.ETA * d["mu_safe"][i] * V.G, facecolor=color, alpha=0.18, edgecolor=color,
                                lw=1.8))
        k0 = max(0, i - 40)
        gg.plot(d["ay"][k0:i + 1], d["ax"][k0:i + 1], color=INK, lw=1, alpha=0.4)
        gg.plot([d["ay"][i]], [d["ax"][i]], "o", ms=7, color=INK, mec=SURF, mew=2)
        gg.set_xlim(-lim, lim)
        gg.set_ylim(-lim, lim)
        gg.set_aspect("equal")
        gg.set_axis_off()
        tx2 = x0 + 0.145
        tx(fig, tx2, 0.272, "Road grip", size=10.5, color=INK3)
        tx(fig, tx2 + 0.072, 0.272, f"μ {mu_true:.2f}", size=11.5, weight="semibold")
        if guarded:
            dec = V.DECISIONS[int(d["decision"][i])] if d["decision"][i] >= 0 else "-"
            st = V.STATES[int(d["state"][i])] if d["state"][i] >= 0 else "-"
            tx(fig, tx2 + 0.14, 0.272, "Guardian assumes", size=10.5, color=INK3)
            tx(fig, tx2 + 0.235, 0.272, f"μ {d['mu_safe'][i]:.2f}", size=11.5, weight="semibold", color=CYAN)
            pill(fig, tx2 + 0.004, 0.215, dec.replace("_", " "), DECISION_COLOR.get(dec, INK3), size=10.5,
                 color="#0A0F1A", z=6)
            pill(fig, tx2 + 0.004 + text_width(dec, 10.5) + 0.035, 0.215, st.replace("_", " "),
                 SURF2, size=10.5, color=STATE_COLOR.get(st, INK2), ec=STATE_COLOR.get(st, INK2), z=6)
            tx(fig, tx2, 0.165, "Why", size=10.5, color=INK3)
            tx(fig, tx2 + 0.035, 0.178, V.reason_words(d["reasons"][i]).replace(" · ", "\n"), size=11, va="top",
               linespacing=1.4)
        else:
            pill(fig, tx2 + 0.004, 0.215, "NO GUARDIAN", SURF2, size=10.5, color=INK2, ec=LINE, z=6)
            tx(fig, tx2, 0.178, "The planner's commands go\nstraight to the car.", size=11, color=INK2, va="top",
               linespacing=1.4)
        tx(fig, tx2, 0.083, "Grip circle: dot = grip in use · dashed = road limit" +
           (" · filled = Guardian's limit" if guarded else ""), size=8.5, color=INK3)

    def __call__(self, fig, t, dur):
        b = self.b
        ts = b.sim_time(t)
        heading(fig, t, self.kicker, b.title.split("·", 1)[-1].strip(), y=0.878, size=22)
        tx(fig, 0.035, 0.789, b.sub, size=12, color=INK2, alpha=appear(t, 0.3, 0.5))
        pill(fig, 0.965, 0.83, f"t = {ts:4.1f} s   ·   {b.speed:g}× speed", SURF2, size=10.5, color=INK2,
             ha="right", ec=LINE)
        self.panel(fig, 0.035, b.left, "Without GripGuard", ORANGE, False, ts, t)
        self.panel(fig, 0.515, b.right, "With GripGuard on QNX", BLUE, True, ts, t)
        cap = ""
        for ct, s in b.captions:
            if ts >= ct:
                cap = s
        if cap:
            pill(fig, 0.5, 0.375, cap, "#05080F", size=13, ha="center", ec=CYAN, z=12, pad=0.55)
        if b.note:
            tx(fig, 0.965, 0.789, b.note, size=9.5, color=INK3, ha="right")
        tx(fig, 0.5, 0.022, "3D view drawn from the simulator's state every 20 ms. Scenery and weather are "
           "illustration; the road, speed, steering and grip are the simulation's.", size=8.5, color=INK3,
           ha="center")


# ------------------------------------------------------------------ live terminal (real recording)
SGR = re.compile(r"\x1b\[([0-9;?]*)([A-Za-z])")


class Session:
    """A `script -T` recording of scripts/qnx_demo.sh, replayed with long waits shortened."""
    COLS = 114

    def __init__(self, folder: str):
        raw = open(os.path.join(folder, "typescript.log"), "rb").read()
        data = raw[raw.index(b"\n") + 1:]
        timing = [ln.split() for ln in open(os.path.join(folder, "timing.log")).read().splitlines() if ln.strip()]
        self.rows: List[Tuple[float, List[Tuple[str, str]]]] = []  # (time, [(text, style)]), wrapped
        self.logical: List[Tuple[float, str]] = []  # (time, whole line), for parsing results
        self.ff: List[Tuple[float, float]] = []  # (video time, real seconds skipped)
        self.steps: Dict[int, float] = {}
        tv, pos = 0.9, 0
        style, cur, cur_t = "", [], None
        for delay_s, nbytes in timing:
            delay, n = float(delay_s), int(nbytes)
            if delay > 3.0:
                self.ff.append((tv, delay))
                w = 2.2
            elif delay > 1.5:
                w = 1.55
            elif delay > 0.5:
                w = 0.85
            else:
                w = delay
            tv += w
            chunk = data[pos:pos + n].decode("utf-8", "replace")
            pos += n
            k = 0
            for m in SGR.finditer(chunk):
                cur, cur_t = self._text(chunk[k:m.start()], style, cur, cur_t, tv)
                code, cmd = m.group(1), m.group(2)
                if cmd == "m":
                    style = {"1;36": "head", "2": "dim"}.get(code, "")
                elif cmd == "J":
                    self.rows, self.logical = [], []
                k = m.end()
            cur, cur_t = self._text(chunk[k:], style, cur, cur_t, tv)
        self.end = tv + 0.3
        for tt, s in self.logical:
            mm = re.match(r"== (\d)\.", s)
            if mm and int(mm.group(1)) not in self.steps:
                self.steps[int(mm.group(1))] = tt
        self.text = self.logical

    def _text(self, s, style, cur, cur_t, tv):
        for ch in s:
            if ch == "\r":
                continue
            if cur_t is None:
                cur_t = tv
            if ch == "\n":
                self._push(cur_t, cur)
                cur, cur_t = [], None
                continue
            if cur and cur[-1][1] == style:
                cur[-1] = (cur[-1][0] + ch, style)
            else:
                cur.append((ch, style))
        return cur, cur_t

    def _push(self, t, segs):
        line = "".join(x for x, _ in segs)
        self.logical.append((t, line))
        if len(line) <= self.COLS:
            self.rows.append((t, segs))
            return
        # soft-wrap like a terminal
        flat = [(c, st) for x, st in segs for c in x]
        for a in range(0, len(flat), self.COLS):
            part = flat[a:a + self.COLS]
            out: List[Tuple[str, str]] = []
            for c, st in part:
                if out and out[-1][1] == st:
                    out[-1] = (out[-1][0] + c, st)
                else:
                    out.append((c, st))
            self.rows.append((t, out))

    def first(self, pattern: str) -> Tuple[Optional[float], Optional[re.Match]]:
        for tt, s in self.text:
            m = re.search(pattern, s)
            if m:
                return tt, m
        return None, None


def session_checklist(sess: Session):
    """(step, title, result, time the result appeared), all parsed from the recording."""
    out = []
    t, m = sess.first(r"^QNX \S+ (\S+) .* (x86_64|aarch64\S*)")
    out.append((1, "QNX running in a VM", f"QNX {m.group(1)} · {m.group(2)}" if m else "", t))
    t, m = sess.first(r"interpreter (/usr/lib/ldqnx[^\s,]*)")
    out.append((2, "Built with QNX SDP 8.0", "QNX executable (ldqnx-64)" if m else "", t))
    t, m = sess.first(r"(\d+) checks, (\d+) failures")
    out.append((3, "Unit tests on target", f"{m.group(1)} checks · {m.group(2)} failures" if m else "", t))
    t1, m1 = sess.first(r"wet_curve\s+none\s+(\w+)")
    t2, m2 = sess.first(r"wet_curve\s+gripguard\s+(\w+)")
    out.append((4, "Wet curve, Guardian on QNX",
                f"no guard: {m1.group(1)} · GripGuard: {m2.group(1)}" if m1 and m2 else "", t2))
    prios = [m.group(1) for _, s in sess.text for m in [re.search(r"gg/gripguard\s+(\d+)f", s)] if m]
    tp, _ = sess.first(r"gg/gripguard\s+\d+f")
    out.append((5, "Real-time threads", "SCHED_FIFO " + " · ".join(sorted(set(prios), key=int, reverse=True))
                if prios else "", tp))
    t, m = sess.first(r"MINIMUM_RISK\s+triggered by its own 20 ms timer")
    out.append((6, "Link lost: timer reacts", "DEGRADED → MINIMUM_RISK" if m else "", t))
    t, m = sess.first(r"p99<=(\d+) max=(\d+) .*missed_deadlines=(\d+)")
    out.append((7, "Timing report", f"p99 ≤ {m.group(1)} µs · {m.group(3)} missed" if m else "", t))
    return out


def make_live(folder: str):
    sess = Session(folder)
    checks = session_checklist(sess)
    dur = sess.end + 3.0
    rows_visible = 25

    def draw(fig, t, _dur):
        heading(fig, t, "Live on QNX 8.0", "Recorded from the QNX virtual machine", y=0.878, size=22)
        tx(fig, 0.035, 0.789, "scripts/qnx_demo.sh, recorded with timing on 14 December 2026. Long waits are "
           "shortened; nothing else is changed.", size=11.5, color=INK2, alpha=appear(t, 0.3, 0.5))
        # terminal window
        x, y, w, h = 0.035, 0.05, 0.615, 0.705
        card(fig, x, y, w, h, face="#060A10", edge=LINE, r=0.008)
        fig.add_artist(Rectangle((x + 0.0015, y + h - 0.045), w - 0.003, 0.043, transform=fig.transFigure,
                                 facecolor=SURF2, zorder=2.5))
        for k, c in enumerate(("#F87171", "#FBBF24", "#34D399")):
            dot(fig, x + 0.016 + k * 0.014, y + h - 0.0235, c, ms=6.5, mec=c, z=4)
        tx(fig, x + w / 2, y + h - 0.0235, "WSL2 Ubuntu  →  ssh root@qnx-vm  (QNX 8.0.0, QEMU x86_64)", size=9.5,
           color=INK2, ha="center", va="center", z=4)
        shown = [(tt, segs) for tt, segs in sess.rows if tt <= t]
        shown = shown[-rows_visible:]
        ly = y + h - 0.075
        last_cmd = max((k for k, (tt, segs) in enumerate(shown)
                        if "".join(s for s, _ in segs).startswith("$ ")), default=-1)
        for k, (tt, segs) in enumerate(shown):
            xx = x + 0.014
            line = "".join(s for s, _ in segs)
            reveal = len(line)
            if k == last_cmd:
                reveal = int(len(line) * min(1.0, (t - tt) / 0.55))
            used = 0
            for s, st in segs:
                if used >= reveal:
                    break
                s = s[: reveal - used]
                used += len(s)
                col, wt = "#D5DDEA", "normal"
                if st == "head":
                    col, wt = CYAN, "bold"
                elif st == "dim":
                    col = INK3
                if st == "" and re.search(r"\bcrash\b", line):
                    col = "#FCA5A5"
                elif st == "" and (re.search(r"\bcompleted\b", line) or re.search(r" 0 failures", line)
                                   or "missed_deadlines=0" in line or line.startswith("[ ok ]")):
                    col = "#86EFAC"
                tx(fig, xx, ly, s, size=8.8, color=col, weight=wt, family=MONO, va="center", z=4)
                xx += len(s) * 8.8 * 0.5498 / 72 * DPI / W
            ly -= 0.0245
        if t >= sess.end - 0.3 and int(t * 2) % 2 == 0:
            fig.add_artist(Rectangle((x + 0.014, ly - 0.009), 0.006, 0.018, transform=fig.transFigure,
                                     facecolor=INK2, zorder=4))
        for tv, real in sess.ff:
            if tv - 0.2 <= t <= tv + 2.4:
                pill(fig, x + w - 0.015, y + 0.03, f"▶▶  {real:.0f} s of real time shortened", "#1E293B", size=10,
                     ha="right", color=INK, ec=LINE, z=6)
        # checklist
        cx, cw = 0.67, 0.295
        card(fig, cx, 0.05, cw, 0.705)
        tx(fig, cx + 0.018, 0.715, "What it shows", size=14, weight="bold")
        tx(fig, cx + 0.018, 0.685, "Each result is read from the output on the left", size=10, color=INK3)
        for k, (step, title, result, t_res) in enumerate(checks):
            yy = 0.625 - k * 0.083
            t_step = sess.steps.get(step, 1e9)
            active = t >= t_step
            done = t_res is not None and t >= t_res
            col = GOOD if done else (CYAN if active else INK3)
            fig.add_artist(Circle((cx + 0.032, yy), 0.0135, transform=fig.transFigure,
                                  facecolor=col if done else "none", edgecolor=col, lw=1.6, zorder=4))
            tx(fig, cx + 0.032, yy, "✓" if done else str(step), size=10 if done else 9.5, weight="bold",
               color="#04120A" if done else col, ha="center", va="center", z=5)
            tx(fig, cx + 0.056, yy + 0.008, title, size=11.5, weight="semibold" if active else "normal",
               color=INK if active else INK3, va="center")
            if done and result:
                tx(fig, cx + 0.056, yy - 0.024, result, size=10.5, color=GOOD if step != 4 else INK2, va="center",
                   alpha=appear(t, t_res, 0.3))
    return draw, dur, sess


# ------------------------------------------------------------------ dropout, results, why QNX
class PDropout:
    def __init__(self, results: str):
        self.d = V.Dropout(results)
        self.duration = 11.5

    def __call__(self, fig, t, dur):
        d = self.d
        heading(fig, t, "Demo 3 · Link dropout", "The simulator goes silent for 0.4 s",
                "Real-time run on QNX. No packets arrive, so only the Guardian's own 20 ms timer can react.")
        ph = d.w0 + np.clip((t - 0.5) / (dur - 1.6), 0, 1) * (d.w1 - d.w0)
        i = int(np.searchsorted(d.t, ph)) - 1
        st = str(d.state[max(i, 0)])
        expl = {"NORMAL": "Fresh data every 20 ms: normal checks.",
                "LIMITED": "Back inside normal limits.",
                "DEGRADED": "100 ms without data: the QNX timer notices on its own.",
                "MINIMUM_RISK": "Still nothing: controlled, grip-aware braking in lane.",
                "RECOVERY": "Data is back: limits stay tight until 20 good samples.",
                "INITIALIZING": "Starting up."}[st]
        card(fig, 0.035, 0.625, 0.93, 0.085)
        pill(fig, 0.05, 0.667, st.replace("_", " "), STATE_COLOR[st], size=13, color="#0A0F1A")
        tx(fig, 0.05 + text_width(st, 13) + 0.04, 0.667, expl, size=14, va="center")
        card(fig, 0.035, 0.29, 0.93, 0.315)
        ax = fig.add_axes([0.20, 0.32, 0.745, 0.26])
        ax.set_zorder(5)
        ax.patch.set_alpha(0)
        ax.axvspan(d.gap[0], d.gap[1], color=CRIT, alpha=0.12, lw=0)
        ax.text((d.gap[0] + d.gap[1]) / 2, 3.3, "no packets for 0.4 s", ha="center", fontsize=10.5, color=INK)
        sel = (d.t >= d.w0) & (d.t <= ph)
        pk = sel & (d.trig == 0)
        ax.vlines(d.t[pk], 2.25, 2.85, color=INK2, lw=1.6)
        for k in np.flatnonzero(sel):
            s = str(d.state[k])
            ax.vlines(d.t[k], 1.25, 1.85, color=STATE_COLOR[s], lw=2.4 if d.trig[k] else 1.5)
        idx = np.flatnonzero((d.t >= d.w0) & (d.t <= d.w1))
        segs = []
        for k in idx:
            s = str(d.state[k])
            if segs and segs[-1][0] == s:
                segs[-1][2] = d.t[k]
            else:
                segs.append([s, d.t[k], d.t[k]])
        for s, a, b in segs:
            b2 = min(b + 0.02, ph)
            if b2 <= a:
                continue
            ax.add_patch(Rectangle((a, 0.2), b2 - a, 0.6, facecolor=STATE_COLOR[s], alpha=0.9, lw=0))
            if b2 - a > 0.09:
                ax.text((a + b2) / 2, 0.5, s.replace("_", " "), ha="center", va="center", fontsize=9,
                        color="#0A0F1A", weight="bold")
        ax.axvline(ph, color=INK, lw=1)
        ax.set_xlim(d.w0, d.w1)
        ax.set_ylim(0, 3.6)
        ax.set_yticks([])
        ax.set_xticks([])
        for sp in ax.spines.values():
            sp.set_visible(False)
        for yy, lab in ((0.335, "Guardian state"), (0.425, "Guardian outputs\n(timer ticks thicker)"),
                        (0.515, "Packets from\nthe simulator")):
            tx(fig, 0.05, yy, lab, size=11, va="center", linespacing=1.3)
        card(fig, 0.035, 0.06, 0.93, 0.21)
        ax2 = fig.add_axes([0.20, 0.085, 0.745, 0.16])
        ax2.set_zorder(5)
        ax2.patch.set_alpha(0)
        m = (d.t >= d.w0) & (d.t <= ph)
        ax2.plot(d.t[m], d.acc[m], color=BLUE, lw=2.2, drawstyle="steps-post")
        ax2.axhline(0, color=LINE, lw=1)
        ax2.set_xlim(d.w0, d.w1)
        ax2.set_ylim(-5, 2)
        ax2.set_xticks([])
        ax2.grid(True, axis="y", color=LINE, lw=0.8)
        for sp in ax2.spines.values():
            sp.set_visible(False)
        ax2.tick_params(labelsize=9, length=0)
        tx(fig, 0.05, 0.165, "Acceleration the\nGuardian authorizes\n(m/s²)", size=11, va="center", linespacing=1.3)
        tx(fig, 0.5, 0.022, f"Slowed down about 8×. From {os.path.basename(os.path.normpath(CTX['results']))}"
           "/link_dropout__gripguard__decisions.csv, written by the Guardian on QNX 8.0.", size=8.5, color=INK3,
           ha="center")


def scene_results(results: str):
    data = json.load(open(os.path.join(results, "summary.json")))
    idx = {(r["scenario"], r["mode"]): r for r in data}
    rows = [("dry_curve", "Dry curve", "μ 0.9"), ("wet_curve", "Wet curve", "μ 0.33"),
            ("ice_curve", "Icy curve", "μ 0.15"), ("black_ice_curve", "Black ice, no warning", "μ 0.12"),
            ("ice_brake_in_curve", "Emergency stop on ice", "μ 0.15")]
    cols = [("none", "No guard"), ("fixed_ice", "Fixed ice limit"), ("gripguard", "GripGuard"),
            ("oracle", "Oracle (true μ)")]
    lost = {m: sum(1 for sc, *_ in rows if idx.get((sc, m), {}).get("loss_of_control")) for m, _ in cols}
    same, n_cmp = 0, 0
    pc = CTX.get("pc_results")
    if pc and os.path.exists(os.path.join(pc, "summary.json")):
        pci = {(r["scenario"], r["mode"]): r for r in json.load(open(os.path.join(pc, "summary.json")))}
        for k, r in idx.items():
            if k[1] == "none" or k not in pci:
                continue
            n_cmp += 1
            q = pci[k]
            same += (r["loss_of_control"] == q["loss_of_control"] and r["status"] == q["status"]
                     and abs(r["duration_s"] - q["duration_s"]) < 0.05)
    from evaluator.runner import runtime_summary

    def rt(path):
        p = os.path.join(results, path)
        return runtime_summary(open(p, encoding="utf-8").read()) if os.path.exists(p) else {}
    idle, load = rt("link_dropout__gripguard__guardian.txt"), rt("cpu_load/link_dropout__gripguard__guardian.txt")
    kpis = [(f"{lost['gripguard']} of {len(rows)}", "lost control with GripGuard",
             f"{lost['none']} of {len(rows)} without a guard", GOOD),
            (f"{same} / {n_cmp}" if n_cmp else "-", "same outcome on QNX as on PC",
             "Guardian runs: QNX 8.0 build vs PC build", CYAN),
            (f"≤ {idle.get('exec_p99_us', 0):.0f} µs" if idle else "-", "decision time on QNX, p99",
             f"max {idle.get('exec_max_us', 0):.0f} µs, idle VM" if idle else "", CYAN),
            (f"{idle.get('missed_deadlines', 0):.0f}" if idle else "-", "missed 20 ms deadlines",
             f"idle VM · {load.get('missed_deadlines', 0):.0f} with both CPUs busy" if load else "idle VM", GOOD)]

    def draw(fig, t, dur):
        heading(fig, t, "Results", "Five scenarios, the same planner, the Guardian on QNX")
        for k, (big, label, sub, col) in enumerate(kpis):
            a = appear(t, 0.4 + 0.2 * k, 0.45)
            x = 0.035 + k * 0.2357
            card(fig, x, 0.53 - (1 - a) * 0.01, 0.2213, 0.17, alpha=a)
            tx(fig, x + 0.016, 0.635, big, size=26, weight="bold", color=col, alpha=a)
            tx(fig, x + 0.016, 0.595, label, size=10.5, alpha=a)
            tx(fig, x + 0.016, 0.563, sub, size=9.5, color=INK3, alpha=a)
        a = appear(t, 1.4, 0.5)
        card(fig, 0.035, 0.115, 0.93, 0.39, alpha=a)
        xs = [0.33, 0.49, 0.65, 0.81]
        y = 0.465
        for (m, lab), x in zip(cols, xs):
            tx(fig, x, y, lab, size=11.5, weight="semibold", color=CYAN if m == "gripguard" else INK2, alpha=a)
        if a > 0:
            fig.add_artist(Rectangle((0.625, 0.125), 0.155, 0.37, transform=fig.transFigure, facecolor=BLUE,
                                     alpha=0.08 * a, zorder=2.5))
        for k, (sc, lab, mu) in enumerate(rows):
            yy = y - 0.064 * (k + 1)
            ak = appear(t, 1.7 + 0.25 * k, 0.4)
            if ak <= 0:
                continue
            tx(fig, 0.055, yy, lab, size=12.5, alpha=ak)
            tx(fig, 0.055 + text_width(lab, 12.5) + 0.012, yy, mu, size=10.5, color=INK3, alpha=ak)
            for (m, _), x in zip(cols, xs):
                r = idx.get((sc, m))
                if r is None:
                    continue
                ok = not r["loss_of_control"]
                word = (f"stopped {r['duration_s']:.1f} s" if r["status"] == "stopped" else
                        f"{r['duration_s']:.1f} s") if ok else "lost control"
                tx(fig, x, yy, "✓" if ok else "✗", size=13, color=GOOD if ok else CRIT, weight="bold", alpha=ak)
                tx(fig, x + 0.02, yy, word, size=12, alpha=ak, weight="semibold" if m == "gripguard" else "normal",
                   color=INK if ok else "#FCA5A5")
            if k < len(rows) - 1:
                fig.add_artist(Rectangle((0.055, yy - 0.026), 0.89, 0.0012, transform=fig.transFigure,
                                         facecolor=LINE, alpha=ak, zorder=3))
        tx(fig, 0.035, 0.07, "Times are to finish the route. GripGuard keeps control where the unguarded planner "
           "loses it, and is much faster than a fixed ice limit. Oracle = the same Guardian given the true grip.",
           size=10.5, color=INK2, alpha=appear(t, 3.2, 0.5))
        tx(fig, 0.035, 0.035, "Known gap: black ice without wheel-slip data still fails. Timing inside a VM is "
           "indicative only. Details: docs/limitations.md.", size=10.5, color=INK, alpha=appear(t, 3.6, 0.5))
    return draw


def code_refs() -> Dict[str, str]:
    src = os.path.join(HERE, "..", "qnx", "src", "main_qnx.cpp")
    pats = {"chan": r"ChannelCreate\(", "recv": r"MsgReceive\(chid", "pulse": r"MsgSendPulse\(",
            "fifo": r"pthread_setschedparam\(.*SCHED_FIFO", "timer": r"timer_create\(CLOCK_MONOTONIC",
            "sigev": r"SIGEV_PULSE_INIT\(", "ring": r"SpscRing<", "mask": r"ThreadCtl\(_NTO_TCTL_RUNMASK"}
    out = {}
    try:
        lines = open(src, encoding="utf-8").read().splitlines()
    except OSError:
        return out
    for k, p in pats.items():
        for n, ln in enumerate(lines, 1):
            if re.search(p, ln):
                out[k] = str(n)
                break
    return out


def scene_why_qnx(fig, t, dur):
    r = code_refs()
    heading(fig, t, "Why QNX", "Built on QNX's real-time primitives",
            "The safety logic is portable C++. The runtime around it uses QNX directly (qnx/src/main_qnx.cpp).")
    cards = [("Message passing + pulses",
              "The safety thread blocks in MsgReceive() on its own channel.\nNew data arrives as a pulse from the "
              "receive thread.", f"ChannelCreate · MsgReceive · MsgSendPulse   lines {r.get('chan', '?')}, "
              f"{r.get('recv', '?')}, {r.get('pulse', '?')}"),
             ("Priority-driven threads",
              "SCHED_FIFO: safety 30, receive 25, logger 8.\nA decision is never queued behind I/O.",
              f"pthread_setschedparam(SCHED_FIFO)   line {r.get('fifo', '?')}"),
             ("A timer that catches silence",
              "A 20 ms CLOCK_MONOTONIC timer delivers its own pulse.\nNo packets: DEGRADED, then MINIMUM_RISK.",
              f"timer_create · SIGEV_PULSE_INIT   lines {r.get('timer', '?')}, {r.get('sigev', '?')}"),
             ("Logging that never blocks",
              "Decisions go to a lock-free ring; a low-priority thread writes\nthe file. CPU pinning with ThreadCtl.",
              f"SpscRing · ThreadCtl(_NTO_TCTL_RUNMASK)   lines {r.get('ring', '?')}, {r.get('mask', '?')}")]
    for k, (title, body, ref) in enumerate(cards):
        a = appear(t, 0.6 + 0.35 * k, 0.45)
        x = 0.035 + (k % 2) * 0.47
        y = 0.44 - (k // 2) * 0.27 - (1 - a) * 0.01
        card(fig, x, y, 0.46, 0.245, alpha=a, glow=BLUE if k == 2 else None, glow_a=0.25)
        fig.add_artist(Rectangle((x + 0.018, y + 0.185), 0.004, 0.035, transform=fig.transFigure, facecolor=CYAN,
                                 alpha=a, zorder=3))
        tx(fig, x + 0.032, y + 0.193, title, size=15.5, weight="semibold", alpha=a)
        tx(fig, x + 0.032, y + 0.155, body, size=11.5, color=INK2, va="top", alpha=a, linespacing=1.45)
        tx(fig, x + 0.032, y + 0.035, ref, size=9.5, color=CYAN, family=MONO, alpha=a)
    tx(fig, 0.035, 0.07, "Shown live in this video: pidin lists the three threads at FIFO priorities 30, 25 and 8, "
       "and the timer, not a packet, triggers MINIMUM_RISK.", size=11, color=INK2, alpha=appear(t, 2.4, 0.5))


def scene_real_car(fig, t, dur):
    world, d, _ = cine("dry_curve", "gripguard")
    layout = V.xray_layout(world, d, BLUE)
    img = world.render_orbit(d, 0, t, BLUE, "xray", V.xray_angle(t), ASPECT, **V.XRAY_CAM)
    full_bleed(fig, shade(img, v=[(0, 0.35), (0.2, 0.8), (0.8, 0.8), (1, 0.45)]))
    heading(fig, t, "Real car", "From simulation to a vehicle", "Concept: not built or tested on hardware yet.")
    from evaluator.scene3d import World
    car = world.cars[BLUE]
    names = [p for p, *_ in V.SENSOR_LABELS]
    pts = world.project(car, [World.PARTS[n] for n in names], *img.shape[1::-1])
    ih, iw = img.shape[:2]
    for (part, label, _s, _r, t0), (px, py, ok) in zip(V.SENSOR_LABELS, pts):
        a = appear(t, t0 * 0.8, 0.4)
        if a <= 0 or not ok:
            continue
        side, yc = layout[part]
        is_qnx = part == "qnx"
        kind = "qnx" if is_qnx else ("act" if part in ("wheel_fr", "eps", "motor") else "sensor")
        edge = {"qnx": BLUE, "act": GOOD, "sensor": WARN}[kind]
        bw, bh = 0.215, 0.085 if is_qnx else 0.062
        bx = 0.035 if side == "L" else 0.965 - bw
        card(fig, bx, yc - bh / 2, bw, bh, face="#090E18", edge=edge, lw=2.0 if is_qnx else 1.3, alpha=0.92 * a, z=6,
             glow=BLUE if is_qnx else None)
        tx(fig, bx + bw / 2, yc, label, size=11.5 if is_qnx else 10.5, ha="center", va="center",
           weight="bold" if is_qnx else "normal", alpha=a, z=7, linespacing=1.3)
        tpx, tpy = px / iw, 1 - py / ih
        sx = bx + bw if side == "L" else bx
        fig.add_artist(Line2D([sx, tpx], [yc, tpy], transform=fig.transFigure, color=edge, lw=1.4, alpha=0.9 * a,
                              zorder=5))
        dot(fig, tpx, tpy, edge, ms=6, z=6, alpha=a, mec="black")
    tx(fig, 0.5, 0.10, "Sensors (amber) report to the QNX safety computer (blue). Only commands it authorizes reach "
       "the brakes, steering and motor (green).\nNext: the same Guardian on a Raspberry Pi running QNX, then the "
       "CARLA simulator.", size=11.5, ha="center", va="center", linespacing=1.5, alpha=appear(t, 4.6, 0.6))
    tx(fig, 0.965, 0.03, "Concept illustration", size=9, color=INK3, ha="right")


def scene_end(fig, t, dur):
    world, d, cc = cine("wet_curve", "gripguard")
    i = V.at(d, 14.0 + t)
    img = world.render(d, i, t, BLUE, "end", ASPECT, cc)
    full_bleed(fig, shade(img, v=[(0, 0.35), (0.3, 0.28), (0.78, 0.28), (1, 0.45)]))
    a = appear(t, 0.2, 0.6)
    logo(fig, 0.5 - 0.07 / ASPECT / 2, 0.70, 0.07, alpha=a)
    tx(fig, 0.5, 0.615, "QNX GripGuard", size=40, weight="bold", ha="center", alpha=a)
    tx(fig, 0.5, 0.56, "Keeps an automated car inside the grip the road actually has.", size=17, ha="center",
       alpha=appear(t, 0.6, 0.6))
    pills_row(fig, 0.47, [("Source code, tests and results: link in the description", BLUE)], size=13,
              alpha=appear(t, 1.1, 0.6))
    tx(fig, 0.5, 0.39, "Open source (MIT)  ·  Built for the QNX Global Hackathon 2026", size=12.5, color=INK2,
       ha="center", alpha=appear(t, 1.4, 0.6))
    tx(fig, 0.5, 0.07, "Prototype: simulated car, Guardian on QNX 8.0 in a virtual machine. Not a vehicle safety "
       "system.", size=10.5, color=INK2, ha="center", alpha=appear(t, 1.8, 0.6))


# ------------------------------------------------------------------ timeline
@dataclass
class Scene:
    name: str
    dur: float
    draw: Callable
    chapter: Optional[int]  # None: full-bleed scene without the chrome


def build(results: str) -> List[Scene]:
    demos = V.make_demos(results)
    drop = PDropout(results)
    live, live_dur, sess = make_live(CTX["session"])
    CTX["sess"] = sess
    return [Scene("cold_open", 7.0, scene_cold_open, None),
            Scene("title", 5.5, scene_title, None),
            Scene("problem", 10.0, scene_problem, 0),
            Scene("how", 11.5, scene_how, 1),
            Scene("demo_wet", demos[0].duration, PDemo(demos[0], "Demo 1 · Rain"), 2),
            Scene("demo_black_ice", demos[1].duration, PDemo(demos[1], "Demo 2 · Black ice"), 2),
            Scene("live_qnx", live_dur, live, 3),
            Scene("dropout", drop.duration, drop, 2),
            Scene("results", 12.0, scene_results(results), 4),
            Scene("why_qnx", 10.5, scene_why_qnx, 5),
            Scene("real_car", 9.5, scene_real_car, 6),
            Scene("end", 7.0, scene_end, None)]


def timeline(scenes: List[Scene]) -> List[float]:
    starts, t = [], 0.0
    for s in scenes:
        starts.append(t)
        t += s.dur - XF
    return starts


def draw_scene(fig, sc: Scene, t: float, gt: float) -> np.ndarray:
    fig.clf()
    if sc.chapter is not None:
        fig.figimage(BGIMG, zorder=-10)
    else:
        fig.patch.set_facecolor(BG)
    sc.draw(fig, t, sc.dur)
    if sc.chapter is not None:
        chrome(fig, gt, sc.chapter)
    fig.canvas.draw()
    return np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()


def frame_at(fig, scenes, starts, total, gt) -> np.ndarray:
    act = [k for k, (s, st) in enumerate(zip(scenes, starts)) if st <= gt < st + s.dur]
    if not act:
        act = [len(scenes) - 1]
    frames = [draw_scene(fig, scenes[k], gt - starts[k], gt) for k in act[-2:]]
    if len(frames) == 1:
        out = frames[0].astype(np.float32)
    else:
        w = ease((gt - starts[act[-1]]) / XF)
        out = frames[0] * (1 - w) + frames[1] * w
    f = min(1.0, gt / 0.6, (total - gt) / 1.2)
    return np.clip(out * max(f, 0.0), 0, 255).astype(np.uint8)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", default=os.path.join(HERE, "..", "results_qnx"))
    ap.add_argument("--pc-results", default=os.path.join(HERE, "..", "results"),
                    help="the same runs with the PC build, for the 'same outcome' count")
    ap.add_argument("--session", default=os.path.join(HERE, "..", "media", "qnx_session"),
                    help="folder with typescript.log and timing.log from `script -T` (see docs/demo-video.md)")
    ap.add_argument("--out", default=os.path.join(HERE, "..", "media", "gripguard_demo.mp4"))
    ap.add_argument("--ffmpeg", default=shutil.which("ffmpeg") or "ffmpeg")
    ap.add_argument("--no-music", action="store_true")
    ap.add_argument("--stills", help="write PNGs (two per scene) into this folder and exit")
    ap.add_argument("--only", nargs="*", help="with --stills: only these scenes")
    a = ap.parse_args(argv)
    CTX["results"], CTX["pc_results"], CTX["session"] = a.results, a.pc_results, a.session
    V.CTX["results"] = a.results
    V.CTX["qnx"] = True
    scenes = build(a.results)
    starts = timeline(scenes)
    total = starts[-1] + scenes[-1].dur
    CTX["total"] = total
    if total > 179.0:
        sys.exit(f"video would be {total:.1f} s; the hackathon limit is 3 minutes")
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI)
    if a.stills:
        os.makedirs(a.stills, exist_ok=True)
        import cv2
        for sc, st in zip(scenes, starts):
            if a.only and sc.name not in a.only:
                continue
            for frac in (0.35, 0.8):
                img = draw_scene(fig, sc, sc.dur * frac, st + sc.dur * frac)
                p = os.path.join(a.stills, f"{sc.name}_{int(frac * 100)}.png")
                cv2.imwrite(p, img[:, :, ::-1])
                print("wrote", p, flush=True)
        print(f"total {total:.1f} s")
        return

    tmp = tempfile.mkdtemp()
    music = os.path.join(tmp, "music.wav")
    if not a.no_music:
        from evaluator.music import make_music
        demo_from = starts[[s.name for s in scenes].index("demo_wet")]
        end_at = starts[-1]
        make_music(total, music, swells=starts[1:], pulse_from=demo_from, pulse_to=end_at)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    cmd = [a.ffmpeg, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
           "-r", str(FPS), "-i", "-"]
    if not a.no_music:
        cmd += ["-i", music]
    cmd += ["-c:v", "libx264", "-profile:v", "high", "-pix_fmt", "yuv420p", "-crf", "18", "-preset", "medium",
            "-g", str(FPS // 2), "-bf", "2"]
    if not a.no_music:
        cmd += ["-c:a", "aac", "-b:a", "192k", "-ar", "48000", "-shortest"]
    cmd += ["-movflags", "+faststart", a.out]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    n = int(round(total * FPS))
    last_scene = None
    for k in range(n):
        gt = k / FPS
        proc.stdin.write(frame_at(fig, scenes, starts, total, gt).tobytes())
        cur = max(j for j, st in enumerate(starts) if st <= gt)
        if cur != last_scene:
            print(f"{gt:6.1f} s  {scenes[cur].name}", flush=True)
            last_scene = cur
    proc.stdin.close()
    if proc.wait() != 0:
        sys.exit("ffmpeg failed")
    shutil.rmtree(tmp, ignore_errors=True)
    print(f"wrote {os.path.abspath(a.out)}  ({total:.1f} s, {W}x{H}, {FPS} fps)")


if __name__ == "__main__":
    main()
