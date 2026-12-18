"""Prototype illustrations: whole-wing aspect ratio, body crossflow by shape, downwash at the tail."""
import numpy as np
from matplotlib.patches import Arc, Circle, FancyBboxPatch, Polygon, Rectangle

from common import *


def wingDownwash(out):
    fig, (a, b) = figure("Off", "The tail lifts as if the wing\nwere not there.",
                         "On", "The wing turns the air down: the tail\nbehind it meets it at a smaller angle.")
    alpha = 8.0
    for ax, eps in ((a, 0.0), (b, 5.0)):
        foil(ax, 1.3, 2.9, 2.8)
        foil(ax, 7.4, 2.9, 1.5, 0.10)
        xs = np.linspace(0.2, 9.8, 300)
        for y0 in (0.6, 1.5, 3.9, 4.8):
            slope = np.full_like(xs, np.tan(np.radians(alpha)))
            if eps:
                # turned down behind the wing, most near it
                turn = np.clip((xs - 2.4) / 2.2, 0, 1) * np.tan(np.radians(eps)) * (1.4 - abs(y0 - 2.9) * 0.22)
                slope = slope - turn
            ys = y0 + np.concatenate([[0], np.cumsum(slope[1:] * np.diff(xs))]) - 0.55
            ax.plot(xs, ys, color=AIR, lw=1.0, alpha=0.5)
        arrow(ax, (0.3, 0.35), (0.3 + 1.3 * np.cos(np.radians(alpha)), 0.35 + 1.3 * np.sin(np.radians(alpha))))
        label(ax, 2.4, 0.35, f"air at {alpha:.0f} deg", DIM, 8.5, ha="left")
        seen = np.radians(alpha - eps)
        colour = NEW if eps else OLD
        arrow(ax, (5.9 - 1.3 * np.cos(seen), 2.9 - 1.3 * np.sin(seen)), (7.3, 2.9 + 0.1), colour, 2.2, 12)
        label(ax, 8.1, 4.2, f"tail sees\n{alpha - eps:.0f} deg", colour, 10, bold=True)
    label(b, 7.6, 1.55, "it lifts less:\na little less\nstable in pitch", NEW, 8.5)
    save(fig, out)


def wholeWingAspectRatio(out):
    fig, (a, b) = figure("Off", "Each panel lifts as a short, stubby\nwing of its own: weakly.",
                         "On", "The panels lift together as the long\nwing they make: more lift, less drag.")
    root, tip = (1.1, 1.3), (9.2, 1.3)
    chord_root, chord_tip = 3.4, 1.1
    edges = np.linspace(root[0], tip[0], 4)

    def chord(x):
        return chord_root + (chord_tip - chord_root) * (x - root[0]) / (tip[0] - root[0])

    for ax in (a, b):
        ax.add_patch(Rectangle((0.35, 0.5), 0.75, 4.8, fc=BODY, ec="none"))
        label(ax, 0.72, 0.3, "body", DIM, 8)
    for x0, x1 in zip(edges[:-1], edges[1:]):
        a.add_patch(Polygon([(x0, 1.3), (x1, 1.3), (x1, 1.3 + chord(x1)), (x0, 1.3 + chord(x0))], closed=True,
                            fc="#3c444e", ec=OLD, lw=1.6))
        span, area = x1 - x0, (x1 - x0) * (chord(x0) + chord(x1)) / 2
        label(a, (x0 + x1) / 2, 1.9, f"AR {span * span / area:.1f}", OLD, 10, bold=True)
    outline = [(root[0], 1.3), (tip[0], 1.3), (tip[0], 1.3 + chord_tip), (root[0], 1.3 + chord_root)]
    b.add_patch(Polygon(outline, closed=True, fc="#3c444e", ec="none"))
    for x in edges[1:-1]:
        b.plot([x, x], [1.3, 1.3 + chord(x)], color="#5a636e", lw=0.8, ls="--")
    b.add_patch(Polygon(outline, closed=True, fc="none", ec=NEW, lw=1.8))
    span = tip[0] - root[0]
    area = span * (chord_root + chord_tip) / 2
    label(b, 5.15, 1.9, f"AR {2 * span * span / area:.1f}   every panel", NEW, 10, bold=True)
    arrow(b, (root[0], 0.75), (tip[0], 0.75), DIM, 1.0, 7, "<|-|>")
    label(b, 5.15, 0.4, "span (both sides: AR = span squared / area)", DIM, 8)
    save(fig, out)


def newtonianBodyCrossflow(out):
    fig, (a, b) = figure("Off", "At an angle, the sideways push counts\nthe wings and blurs the body's shape.",
                         "On", "The sideways push from the body alone:\na flat belly catches more than a round one.")
    cy = 3.2

    def stubs(ax, cx, half):
        for s in (-1, 1):
            ax.add_patch(Polygon([(cx + s * half, cy - 0.12), (cx + s * 2.05, cy - 0.04), (cx + s * 2.05, cy + 0.04),
                                  (cx + s * half, cy + 0.12)], closed=True, fc=BODY, ec="none"))

    for ax in (a, b):
        for cx, flat in ((2.55, True), (7.45, False)):
            stubs(ax, cx, 1.0 if flat else 0.6)
            if flat:
                ax.add_patch(FancyBboxPatch((cx - 1.0, cy - 0.45), 2.0, 0.9, fc=BODY, ec=INK, lw=1.3,
                                            boxstyle="round,pad=0,rounding_size=0.3"))
            else:
                ax.add_patch(Circle((cx, cy), 0.62, fc=BODY, ec=INK, lw=1.3))
            for x in np.linspace(cx - 1.6, cx + 1.6, 5):
                arrow(ax, (x, 1.35), (x, 1.95), AIR, 1.0, 7)
        label(ax, 5.0, 0.75, "air from below", DIM, 8)
    for cx in (2.55, 7.45):
        a.add_patch(FancyBboxPatch((cx - 2.2, cy - 0.65), 4.4, 1.3, fc="none", ec=OLD, lw=1.2, ls="--",
                                   boxstyle="round,pad=0,rounding_size=0.3"))
    label(a, 5.0, 4.6, "each whole section, wings and all", OLD, 9)
    b.plot([1.65, 3.45], [cy - 0.55, cy - 0.55], color=NEW, lw=3.5, solid_capstyle="round")
    b.add_patch(Arc((7.45, cy), 1.45, 1.45, theta1=215, theta2=325, color=NEW, lw=3.5))
    label(b, 2.55, 4.4, "flat: pushes\nlike a plate", NEW, 9)
    label(b, 7.45, 4.4, "round: the air\nslips around it", NEW, 9)
    save(fig, out)


ALL = [wingDownwash, wholeWingAspectRatio, newtonianBodyCrossflow]
