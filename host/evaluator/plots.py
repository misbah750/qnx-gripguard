"""Evaluation figures (static PNG for the README and the submission).

One figure per scenario, three panels, each with a single y-axis:
  1. path driven vs the road (plan view)
  2. speed along the road
  3. the Guardian's grip estimate (mu_safe) vs the true grip under the car
Colours follow the entity (the same mode always has the same colour), assigned in the
reference palette's fixed slot order; validated for colour-vision deficiency.
"""
from __future__ import annotations

import os
from typing import Dict, List

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

INK = "#191919"
INK_2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
SURFACE = "#ffffff"

# fixed mode -> slot mapping (slots 1-6 of the reference categorical palette)
MODE_COLOR = {
    "gripguard": "#257de0",          # 1 blue
    "none": "#f47230",               # 2 orange
    "oracle": "#00b894",             # 3 aqua
    "fixed_ice": "#f2a600",          # 4 yellow
    "fixed_dry": "#ee7fac",          # 5 magenta
    "gripguard_nowheel": "#008a17",  # 6 green
}
MODE_LABEL = {
    "gripguard": "GripGuard",
    "none": "No guard",
    "oracle": "Oracle (true mu)",
    "fixed_ice": "Fixed limit (ice)",
    "fixed_dry": "Fixed limit (dry)",
    "gripguard_nowheel": "GripGuard, no wheel data",
}
MAIN_MODES = ["gripguard", "none", "oracle", "fixed_ice"]  # the four-way comparison


def _style(ax):
    ax.set_facecolor(SURFACE)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(AXIS)
        ax.spines[side].set_linewidth(1.0)
    ax.tick_params(colors=INK_2, labelsize=8.5, length=3, color=AXIS)
    ax.grid(True, color=GRID, linewidth=0.8, linestyle="-")
    ax.set_axisbelow(True)
    ax.xaxis.label.set_color(INK_2)
    ax.yaxis.label.set_color(INK_2)


def _end_label(ax, x, y, text, color, dx=4, dy=0):
    ax.plot([x], [y], "o", ms=7, color=color, mec=SURFACE, mew=2, zorder=5)
    ax.annotate(text, (x, y), xytext=(dx, dy), textcoords="offset points", fontsize=8, color=INK,
                va="center", zorder=6)


def setup_note(realtime: bool, guardian: str = "") -> str:
    """The line under a figure's title: where the Guardian ran and how the simulator paced it.

    guardian is "" for the C++ host runtime that run_all starts itself, otherwise a description
    such as "QNX runtime on 192.168.122.223".
    """
    pace = "in real time (50 Hz)" if realtime else "in lockstep"
    if not guardian:
        return f"Light simulator, C++ Guardian host runtime {pace}. Not CARLA, not the QNX target."
    return f"Light simulator on the host (not CARLA). Guardian = {guardian}, {pace}."


def scenario_figure(name: str, results: List, lib, out_dir: str, guardian: str = "") -> str:
    sc = lib[name]
    track = sc.make_track()
    rs = {r.mode: r for r in results if r.scenario == name}
    modes = [m for m in MAIN_MODES if m in rs]
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.8), gridspec_kw={"width_ratios": [1.15, 1.0, 1.0]})
    fig.patch.set_facecolor(SURFACE)

    # 1. plan view
    ax = axes[0]
    _style(ax)
    lx, ly, rx, ry = track.edges()
    ax.plot(lx, ly, color=AXIS, lw=1.0)
    ax.plot(rx, ry, color=AXIS, lw=1.0)
    for z in track.zones:
        i0, i1 = np.searchsorted(track.s, [z.s0, min(z.s1, track.length)])
        ax.fill(np.concatenate([lx[i0:i1], rx[i0:i1][::-1]]), np.concatenate([ly[i0:i1], ry[i0:i1][::-1]]),
                color="#cce3fd", lw=0, zorder=0)
        mid = (i0 + i1) // 2
        ax.annotate(z.label or f"mu {z.mu}", (lx[mid], ly[mid]), xytext=(0, 6), textcoords="offset points",
                    fontsize=8, color=INK_2, ha="center", va="bottom", zorder=1)
    groups: List[List[str]] = []  # modes whose paths end within 15 m share one label
    for m in modes:
        s = rs[m].series
        ax.plot(s["x"], s["y"], color=MODE_COLOR[m], lw=2, solid_capstyle="round", zorder=3)
        for g in groups:
            e = rs[g[0]].series
            if np.hypot(e["x"][-1] - s["x"][-1], e["y"][-1] - s["y"][-1]) < 15.0:
                g.append(m)
                break
        else:
            groups.append([m])
    for g in groups:
        e = rs[g[0]].series
        lost = all(rs[m].metrics.get("loss_of_control") for m in g)
        text = ", ".join(MODE_LABEL[m] for m in g) + (" - lost control" if lost else "")
        _end_label(ax, e["x"][-1], e["y"][-1], text, MODE_COLOR[g[0]])
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Path driven (lane edges in grey)", fontsize=10, color=INK, loc="left")

    # 2. speed along the road
    ax = axes[1]
    _style(ax)
    for m in modes:
        s = rs[m].series
        ax.plot(s["s"], s["v"], color=MODE_COLOR[m], lw=2, solid_capstyle="round")
    for z in track.zones:
        ax.axvspan(z.s0, min(z.s1, track.length), color="#cce3fd", lw=0, zorder=0)
    ax.set_xlim(0, track.length)
    ax.set_ylim(bottom=0)
    ax.set_xlabel("distance along road (m)")
    ax.set_ylabel("speed (m/s)")
    ax.set_title("Speed", fontsize=10, color=INK, loc="left")

    # 3. grip estimate vs truth
    ax = axes[2]
    _style(ax)
    g_modes = [m for m in ("gripguard", "gripguard_nowheel") if m in rs]
    same_note = False
    if g_modes:
        s0 = rs[g_modes[0]].series
        ax.plot(s0["s"], s0["mu_true"], color=INK_2, lw=1.5, ls=(0, (6, 4)), zorder=2)
        ax.annotate("true grip", (s0["s"][-1], s0["mu_true"][-1]), xytext=(-4, -11), textcoords="offset points",
                    fontsize=8, color=INK_2, ha="right")
        if len(g_modes) == 2:
            a, b = rs[g_modes[0]].series["mu_safe"], rs[g_modes[1]].series["mu_safe"]
            if len(a) == len(b) and np.allclose(np.nan_to_num(a), np.nan_to_num(b), atol=1e-4):
                g_modes = g_modes[:1]  # identical runs: one line, said in the panel title
                same_note = True
        for i, m in enumerate(g_modes):
            s = rs[m].series
            ok = ~np.isnan(s["mu_safe"])
            ax.plot(s["s"][ok], s["mu_safe"][ok], color=MODE_COLOR[m], lw=2, solid_capstyle="round", zorder=4 - i)
        ax.set_ylim(0, 1.0)
        ax.set_xlim(0, track.length)
    ax.set_xlabel("distance along road (m)")
    ax.set_ylabel("friction coefficient mu")
    ax.set_title("Guardian grip (mu_safe) vs true grip"
                 + ("\n(identical without wheel data)" if same_note else ""),
                 fontsize=10, color=INK, loc="left")

    shown = modes + [x for x in g_modes if x not in modes]
    handles = [plt.Line2D([], [], color=MODE_COLOR[m], lw=2) for m in shown]
    labels = [MODE_LABEL[m] for m in shown]
    fig.legend(handles, labels, loc="upper right", ncol=len(labels), frameon=False, fontsize=8.5,
               labelcolor=INK, bbox_to_anchor=(0.995, 0.995))
    fig.suptitle(sc.title, x=0.01, ha="left", fontsize=12, color=INK, y=0.985)
    fig.text(0.01, 0.905, setup_note(sc.realtime, guardian), fontsize=8, color=INK_2)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    path = os.path.join(out_dir, f"{name}.png")
    fig.savefig(path, dpi=130, facecolor=SURFACE)
    plt.close(fig)
    return path


def make_all(results: List, lib, out_dir: str, guardian: str = "") -> List[str]:
    names = []
    for r in results:
        if r.scenario not in names:
            names.append(r.scenario)
    return [scenario_figure(n, results, lib, out_dir, guardian) for n in names]
