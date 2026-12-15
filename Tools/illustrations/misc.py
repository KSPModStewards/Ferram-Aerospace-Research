"""Illustrations of the body's sonic and transonic options and the old model's fixes."""
import numpy as np
from matplotlib.patches import Polygon, Rectangle

from common import *


def _body(ax, x0, x1, yc, radius, nose=0.35, tail=0.3, colour=BODY, lumps=None):
    """A body of revolution's side view: ogive nose and boat-tail; lumps: (x, extra radius, width) bulges."""
    xs = np.linspace(x0, x1, 200)
    t = (xs - x0) / (x1 - x0)
    r = radius * np.ones_like(t)
    front = t < nose
    r[front] = radius * np.sqrt(1 - (1 - t[front] / nose) ** 2)
    back = t > 1 - tail
    r[back] = radius * (1 - 0.6 * ((t[back] - (1 - tail)) / tail) ** 1.5)
    for (lx, extra, width) in lumps or ():
        r += extra * np.exp(-((xs - lx) / width) ** 2)
    ax.add_patch(Polygon(np.c_[np.r_[xs, xs[::-1]], np.r_[yc + r, (yc - r)[::-1]]], closed=True, fc=colour, ec="none"))


def bodySonicPressure(out):
    fig, (a, b) = figure("Off", "At Mach 1 a body's drag was mostly a\nrough guess from its slopes, weighted up.",
                         "On", "At Mach 1 a slim body's drag comes from\nhow smoothly it swells and narrows.")
    # the sonic drag's two terms' weights (VehicleAerodynamics: x = 1 / (1 + fineness / 2); on, the area term's share
    # 1 - x and the slope (hypersonic) estimate's 0.3 (1 - x) + 1.4 x; off, the sign and blend bugs left x and
    # 1.4 (1 + x) - 0.3 x)
    # drawn at their fineness (length over diameter): 8 and 2
    rows = ((4.15, "slim", 8.0, (0.6, 3.7), 0.194), (2.0, "stubby", 2.0, (1.35, 2.95), 0.4))
    scale = 2.3
    for ax, on, colour in ((a, False, OLD), (b, True, NEW)):
        for y, name, fineness, (x0, x1), rad in rows:
            _body(ax, x0, x1, y, rad, nose=0.3 if fineness > 4 else 0.45, tail=0.25 if fineness > 4 else 0.4)
            label(ax, (x0 + x1) / 2, y - rad - 0.3, name, DIM, 8)
            x = 1 / (1 + fineness / 2)
            shape = 1 - x if on else x
            guess = 0.3 * (1 - x) + 1.4 * x if on else 1.4 * (1 + x) - 0.3 * x
            for dy, w, hatch in ((0.3, shape, None), (-0.3, guess, "////")):
                ax.add_patch(Rectangle((4.2, y + dy - 0.17), w * scale, 0.34, fc=colour if hatch is None else "none",
                                       ec=colour, lw=1.2, hatch=hatch))
                label(ax, 4.2 + w * scale + 0.15, y + dy, f"x {w:.1f}", colour, 9, ha="left", bold=True)
        ax.plot([4.2, 4.2], [1.2, 4.75], color=DIM, lw=0.8)
        ax.add_patch(Rectangle((0.5, 0.48), 0.34, 0.24, fc=colour, ec=colour, lw=1.0))
        label(ax, 1.0, 0.6, "how it swells and narrows", DIM, 8, ha="left")
        ax.add_patch(Rectangle((5.6, 0.48), 0.34, 0.24, fc="none", ec=colour, lw=1.0, hatch="////"))
        label(ax, 6.1, 0.6, "rough slope guess", DIM, 8, ha="left")
    save(fig, out)


def transonicRise(out):
    fig, (a, b) = figure("Off", "The drag climbs early and gently,\nearlier still on a lumpy body.",
                         "On", "The drag stays low until close to\nMach 1, then climbs steeply.")
    m0, m1, gx0, gx1, gy0, gy1 = 0.6, 1.2, 1.0, 9.4, 1.0, 4.6
    sub, peak = 0.22, 1.0

    def X(m):
        return gx0 + (m - m0) / (m1 - m0) * (gx1 - gx0)

    def Y(d):
        return gy0 + d * (gy1 - gy0)

    def curve(crit, rise):
        m = np.linspace(m0, m1, 400)
        s = np.clip((m - crit) / (1 - crit), 0, 1)
        d = sub + (peak - sub) * rise(s)
        past = m > 1
        d[past] = peak - 0.18 * (1 - np.exp(-(m[past] - 1) / 0.08))
        return m, d

    smooth = lambda s: s * s * (3 - 2 * s)
    late = lambda s: s ** 4 * (5 - 4 * s)
    for ax, crit, rise, colour, note in ((a, 0.80, smooth, OLD, "lumpy body:\nfrom Mach 0.80"),
                                         (b, 0.90, late, NEW, "by its slimness:\nfrom Mach 0.90")):
        ax.plot([gx0, gx1], [gy0, gy0], color=DIM, lw=1.0)
        ax.plot([gx0, gx0], [gy0, gy1 + 0.3], color=DIM, lw=1.0)
        for m in (0.6, 0.8, 1.0, 1.2):
            ax.plot([X(m), X(m)], [gy0, gy0 - 0.12], color=DIM, lw=1.0)
            label(ax, X(m), gy0 - 0.35, f"{m:.1f}", DIM, 8)
        label(ax, (gx0 + gx1) / 2, 0.3, "Mach", DIM, 8.5)
        ax.text(gx0 - 0.35, (gy0 + gy1) / 2, "drag", color=DIM, fontsize=8.5, rotation=90, ha="center", va="center")
        ax.plot([X(1), X(1)], [gy0, gy1 + 0.2], color=DIM, lw=0.8, ls=":")
        ax.plot([X(crit), X(crit)], [gy0, Y(sub) + 1.1], color=colour, lw=1.0, ls="--")
        m, d = curve(crit, rise)
        ax.plot(X(m), Y(d), color=colour, lw=2.4, solid_capstyle="round")
        label(ax, X(crit) - 0.15, Y(sub) + 1.55, note, colour, 8.5, ha="right")
    lumpy = dict(lumps=((2.3, 0.18, 0.25), (3.3, 0.14, 0.2)))
    _body(a, 1.6, 4.0, 4.55, 0.22, nose=0.3, tail=0.3, **lumpy)
    _body(b, 1.6, 4.0, 4.55, 0.22, nose=0.3, tail=0.3, **lumpy)
    # (an uneven area distribution still raises the sonic drag: its wave drag)
    label(b, 8.45, 2.8, "its lumps still\nraise the peak", DIM, 8)
    save(fig, out)


def modelFixes(out):
    fig, (a, b) = figure("Off", "Old bugs: a wing wider at its tip took\nhuge drag; a scaled intake took no air.",
                         "On", "Fixed: ordinary drag for any taper, and\nthe air goes into a scaled intake.")
    for ax, on, colour in ((a, False, OLD), (b, True, NEW)):
        # a reverse-tapered panel (top view): narrow at the body, wide at its tip
        ax.add_patch(Rectangle((0.4, 2.95), 0.6, 2.35, fc=BODY, ec="none"))
        ax.add_patch(Polygon([(1.0, 4.35), (1.0, 4.65), (4.2, 5.15), (4.2, 3.55)], closed=True, fc="#3c444e",
                             ec=colour, lw=1.5))
        label(ax, 2.6, 3.25, "wider at its tip", DIM, 8)
        if on:
            arrow(ax, (5.0, 4.3), (5.8, 4.3), colour, 2.0, 11)
            label(ax, 6.0, 4.3, "drag as an\nordinary panel", colour, 9, ha="left", bold=True)
        else:
            arrow(ax, (4.8, 4.3), (8.0, 4.3), colour, 4.0, 18)
            label(ax, 6.4, 4.85, "drag x 1000s", colour, 9.5, bold=True)
            label(ax, 6.4, 3.75, "(a whole craft's\ndrag doubled)", colour, 8)
        # a scaled intake (side view): its mouth on the left, the air from the left
        ax.add_patch(Polygon([(3.4, 1.15), (3.4, 2.25), (6.6, 2.05), (6.6, 1.35)], closed=True, fc=BODY, ec="none"))
        ax.add_patch(Rectangle((3.32, 1.15), 0.16, 1.1, fc=PANEL, ec=INK, lw=1.0))
        label(ax, 5.0, 0.75, "a scaled intake", DIM, 8)
        for y in (1.4, 1.7, 2.0):
            if on:
                arrow(ax, (0.9, y), (3.25, y), AIR, 1.2, 8)
                arrow(ax, (3.6, y), (4.5, y), NEW, 1.6, 9)
            else:
                arrow(ax, (0.9, y), (3.05, y), AIR, 1.2, 8)
        if on:
            label(ax, 8.1, 1.7, "the air\ngoes in", colour, 9, bold=True)
        else:
            ax.plot([3.3, 3.3], [1.1, 2.3], color=colour, lw=3.0)
            label(ax, 8.1, 1.7, "a blunt wall:\nextra drag", colour, 9, bold=True)
        label(ax, 5.0, 0.25, "also: shock angle limit, whole-wing chords, mirror wing", DIM, 7.5)
    save(fig, out)


ALL = [bodySonicPressure, transonicRise, modelFixes]
