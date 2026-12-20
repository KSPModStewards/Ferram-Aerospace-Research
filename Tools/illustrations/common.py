"""The model option illustrations' shared drawing: two panels, the old behavior (left, OLD orange) beside the
option's (right, NEW green), in the KSP window's colours. A panel is 10 x 8 units (x right, y up, equal aspect):
its title and a caption of up to two lines (about 40 characters each) at the top, the drawing below y = 5.4.
figure(...) -> (fig, (old_ax, new_ax)); draw; save(fig, out)."""
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Arc, Circle, FancyArrowPatch, FancyBboxPatch, Polygon, Rectangle

BG = "#1d2126"
PANEL = "#262b31"
INK = "#d8dde3"
DIM = "#7d8792"
BODY = "#4a525c"
OLD = "#e0a050"
NEW = "#9fe060"
AIR = "#6fb7ff"
W, DPI = 8.0, 100
PW, PH = 10.0, 8.0          # panel units
PANEL_W = 0.4775            # of the figure's width
H = W * PANEL_W * PH / PW / 0.94

plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "text.color": INK})


def figure(title_old, caption_old, title_new, caption_new):
    fig = plt.figure(figsize=(W, H), dpi=DPI, facecolor=BG)
    axes = []
    for i, (title, caption, colour) in enumerate(((title_old, caption_old, OLD), (title_new, caption_new, NEW))):
        ax = fig.add_axes((0.015 + i * 0.4925, 0.03, PANEL_W, 0.94))
        ax.set_facecolor(PANEL)
        ax.set_xlim(0, PW)
        ax.set_ylim(0, PH)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        for s in ax.spines.values():
            s.set_color("#3a424b")
        ax.text(0.3, PH - 0.35, title, color=colour, fontsize=11, fontweight="bold", va="top")
        ax.text(0.3, PH - 1.0, caption, color=INK, fontsize=9.5, va="top", linespacing=1.35)
        axes.append(ax)
    return fig, axes


def save(fig, out):
    fig.savefig(out, facecolor=BG)
    plt.close(fig)


def arrow(ax, p, q, colour=AIR, width=1.4, head=9, style="-|>"):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle=style, mutation_scale=head, color=colour, lw=width,
                                 shrinkA=0, shrinkB=0))


def label(ax, x, y, text, colour=INK, size=9, ha="center", bold=False):
    ax.text(x, y, text, color=colour, fontsize=size, ha=ha, va="center", linespacing=1.3,
            fontweight="bold" if bold else "normal")


def foil(ax, x0, y0, chord, thickness=0.12, colour=INK):
    t = (1 - np.cos(np.linspace(0, np.pi, 60))) / 2
    y = 5 * thickness * (0.2969 * np.sqrt(t) - 0.126 * t - 0.3516 * t ** 2 + 0.2843 * t ** 3 - 0.1036 * t ** 4)
    xs = np.concatenate([t, t[::-1]]) * chord + x0
    ys = np.concatenate([y, -y[::-1]]) * chord + y0
    ax.add_patch(Polygon(np.c_[xs, ys], closed=True, fc=colour, ec="none"))
