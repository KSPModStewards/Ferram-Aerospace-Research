"""Drag illustrations: supersonic body drag curve, base drag, rocket bells and jet plumes in the area distribution,
skin friction law and wetted area, bases held open, near-field pressure, steep faces by their own slope."""
import numpy as np
from matplotlib.patches import Arc, Circle, Ellipse, FancyBboxPatch, Polygon, Rectangle

from common import *


class Chart:
    """A mini chart inside a panel: data (x, y) mapped to the box (x0, y0, w, h) in panel units."""

    def __init__(self, ax, box, xr, yr, xlabel, ylabel, xticks=(), xticklabels=None, logx=False):
        self.ax, self.box, self.xr, self.yr, self.logx = ax, box, xr, yr, logx
        x0, y0, w, h = box
        ax.plot([x0, x0], [y0, y0 + h], color=DIM, lw=1.0)
        ax.plot([x0, x0 + w], [y0, y0], color=DIM, lw=1.0)
        label(ax, x0 + w / 2, y0 - 0.62, xlabel, DIM, 8)
        ax.text(x0 - 0.18, y0 + h / 2, ylabel, color=DIM, fontsize=8, ha="right", va="center", rotation=90)
        for i, t in enumerate(xticks):
            px, _ = self.map(t, yr[0])
            ax.plot([px, px], [y0, y0 - 0.08], color=DIM, lw=1.0)
            text = xticklabels[i] if xticklabels else f"{t:g}"
            label(ax, px, y0 - 0.25, text, DIM, 7.5)

    def map(self, x, y):
        x0, y0, w, h = self.box
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        if self.logx:
            fx = (np.log10(x) - np.log10(self.xr[0])) / (np.log10(self.xr[1]) - np.log10(self.xr[0]))
        else:
            fx = (x - self.xr[0]) / (self.xr[1] - self.xr[0])
        fy = (y - self.yr[0]) / (self.yr[1] - self.yr[0])
        return x0 + fx * w, y0 + fy * h

    def plot(self, x, y, colour, lw=2.2, ls="-"):
        px, py = self.map(x, y)
        self.ax.plot(px, py, color=colour, lw=lw, ls=ls, solid_capstyle="round")


def hermite(points, x):
    """FARFloatCurve: cubic Hermite through (x, y, dy/dx) points, flat outside them."""
    out = np.empty_like(x, dtype=float)
    for k, xv in enumerate(x):
        if xv <= points[0][0]:
            out[k] = points[0][1]
            continue
        out[k] = points[-1][1]
        for (x0, y0, d0), (x1, y1, d1) in zip(points[:-1], points[1:]):
            if x0 <= xv <= x1:
                h, t = x1 - x0, (xv - x0) / (x1 - x0)
                out[k] = ((2 * t ** 3 - 3 * t ** 2 + 1) * y0 + (t ** 3 - 2 * t ** 2 + t) * h * d0 +
                          (-2 * t ** 3 + 3 * t ** 2) * y1 + (t ** 3 - t ** 2) * h * d1)
                break
    return out


def smoothstep(t):
    t = np.clip(t, 0, 1)
    return t * t * (3 - 2 * t)


def body_drag_curve(mach, new):
    """The body's forward pressure drag curve (VehicleAerodynamics: Mach 1, 2, 5 and 10 points on
    hypersonic + (sonic - hypersonic) / sqrt(M^2 - 1)), as a positive drag; sonic 1.0, hypersonic 0.4."""
    sonic, hyper = -1.0, -0.4
    diff = sonic - hyper if new else abs(sonic) - abs(hyper)
    pts = [(0.85, -0.12, 0), (1, sonic, 0)]
    for m, f, s in ((2, 0.5773503, -0.2735292), (5, 0.2041242, -0.04252587), (10, 0.1005038, -0.0101519)):
        pts.append((m, sonic * f + (1 - f) * hyper, s * diff))
    return -hermite(pts, mach)


def supersonicDragSlopes(out):
    fig, (a, b) = figure("Off", "Past Mach 2 the body's drag swells back\nup in a hump before it falls away.",
                         "On", "The body's drag falls smoothly from\nits Mach 1 peak as the speed rises.")
    mach = np.linspace(0, 8, 400)
    for ax, new in ((a, False), (b, True)):
        c = Chart(ax, (1.2, 1.2, 8.3, 3.9), (0, 8), (0, 1.15), "Mach", "body drag", range(0, 9))
        c.plot(mach, body_drag_curve(mach, new), NEW if new else OLD)
    # the same box in both panels: c maps either
    hx, hy = c.map(2.6, body_drag_curve(np.array([2.6]), False)[0])
    arrow(a, (hx + 0.9, hy + 1.2), (hx + 0.1, hy + 0.15), OLD, 1.3, 8)
    label(a, hx + 1.5, hy + 1.45, "hump near Mach 3", OLD, 9, bold=True)
    nx, ny = c.map(3.2, body_drag_curve(np.array([3.2]), True)[0])
    label(b, nx + 1.6, ny + 1.25, "smooth fall", NEW, 9, bold=True)
    save(fig, out)


def subsonicBaseDrag(out):
    fig, (a, b) = figure("Off", "A flat back drags only once past the\nspeed of sound.",
                         "On", "A flat back drags below the speed of\nsound too, as on a gliding X-15.")
    # the body's pressure drag: none below the critical Mach, rising as s^4 (5 - 4 s) to Mach 1, then falling; on, the
    # base's subsonic suction faded out from the critical Mach to Mach 1 (FARAeroSection)
    mcrit = 0.8
    mach = np.linspace(0, 2, 400)
    s = np.clip((mach - mcrit) / (1 - mcrit), 0, 1)
    rise = np.where(mach < 1, s ** 4 * (5 - 4 * s), body_drag_curve(np.maximum(mach, 1), True))
    subsonic = 0.4 * (1 - smoothstep(s)) * (mach < 1)
    cy = 4.55
    for ax, new in ((a, False), (b, True)):
        colour = NEW if new else OLD
        # a body with a flat back, flying to the left
        ax.add_patch(Polygon([(2.2, cy), (3.4, cy + 0.42), (6.6, cy + 0.42), (6.6, cy - 0.42), (3.4, cy - 0.42)],
                             closed=True, fc=BODY, ec=INK, lw=1.1))
        for y in (cy + 0.62, cy - 0.62):
            arrow(ax, (0.5, y), (1.6, y), AIR, 1.0, 7)
        label(ax, 1.05, cy, "air", DIM, 8)
        if new:
            for y in (cy + 0.2, cy - 0.2):
                ax.add_patch(Arc((7.0, y), 0.5, 0.36, theta1=40, theta2=320, color=AIR, lw=0.9, alpha=0.6))
            arrow(ax, (6.65, cy), (8.0, cy), NEW, 2.4, 12)
            label(ax, 8.85, cy, "suction\npulls back", NEW, 8.5)
        else:
            label(ax, 7.6, cy, "no pull", OLD, 8.5)
        c = Chart(ax, (1.2, 0.95, 8.3, 2.3), (0, 2), (0, 1.15), "Mach", "drag", (0, 0.5, 1, 1.5, 2))
        c.plot(mach, rise + (subsonic if new else 0), colour)
        px, py = c.map(0.5 if new else 0.42, 0.4 if new else 0)
        label(ax, px, py + 0.32, "the flat back's pull" if new else "none from the back", colour, 8.5)
    save(fig, out)


def rocketBellPlume(out):
    fig, (a, b) = figure("Off", "A bell nozzle counts as a thin, hollow\nshell: the rocket seems to taper away.",
                         "On", "The exhaust fills the bell: the rocket\nends at the bell's full width.")
    cy, R = 4.0, 0.75
    tank_end, cone_end, throat, exit_x = 5.2, 5.9, 6.3, 8.2
    r_cone, r_throat, r_exit = 0.3, 0.16, 0.6
    xb = np.linspace(throat, exit_x, 40)
    rb = r_throat + (r_exit - r_throat) * np.sqrt((xb - throat) / (exit_x - throat))
    for ax, new in ((a, False), (b, True)):
        colour = NEW if new else OLD
        ax.add_patch(Polygon([(0.6, cy), (1.6, cy + R), (tank_end, cy + R), (cone_end, cy + r_cone),
                              (throat, cy + r_throat), (throat, cy - r_throat), (cone_end, cy - r_cone),
                              (tank_end, cy - R), (1.6, cy - R)], closed=True, fc=BODY, ec=INK, lw=1.1))
        outline = np.r_[np.c_[xb, cy + rb], np.c_[xb[::-1], cy - rb[::-1]]]
        if new:
            ax.add_patch(Polygon(outline, closed=True, fc="#c06a2a", ec=INK, lw=1.1, alpha=0.9))
            ax.add_patch(Polygon([(exit_x, cy + r_exit), (9.7, cy + 0.75), (9.7, cy - 0.75), (exit_x, cy - r_exit)],
                                 closed=True, fc="#c06a2a", ec="none", alpha=0.35))
        else:
            ax.plot(xb, cy + rb, color=INK, lw=1.6)
            ax.plot(xb, cy - rb, color=INK, lw=1.6)
        label(ax, 7.4, cy + 1.25, "exhaust fills it" if new else "hollow shell", colour, 8.5)
        # the area along the rocket, under it
        c = Chart(ax, (0.6, 0.9, 9.1, 1.85), (0.6, 9.7), (0, 1.1), "along the rocket", "area")
        x = np.linspace(0.6, 9.7, 500)
        r = np.interp(x, [0.6, 1.6, tank_end, cone_end, throat], [0, R, R, r_cone, r_throat])
        area = (r / R) ** 2
        rbell = np.interp(x, xb, rb)
        inbell = (x >= throat) & (x <= exit_x)
        area = np.where(inbell, (rbell / R) ** 2 if new else 2 * rbell * 0.05 / R ** 2, area)
        area = np.where(x > exit_x, 0, area)
        c.plot(x, area, colour)
        if new:
            label(ax, 8.95, 2.25, "ends wide", NEW, 8.5)
        else:
            label(ax, 8.75, 1.95, "closes to\nnothing", OLD, 8.5)
    save(fig, out)


def schlichtingFriction(out):
    fig, (a, b) = figure("Off", "Big, fast craft get too little skin\nfriction drag.",
                         "On", "Skin friction right up to the size and\nspeed of airliners and big rockets.")
    re = np.logspace(6, 9.5, 300)
    schlichting = 0.455 / np.log10(re) ** 2.58 * 1000
    prandtl = 0.074 / re ** 0.2 * 1000
    for ax, new in ((a, False), (b, True)):
        colour = NEW if new else OLD
        c = Chart(ax, (1.2, 1.25, 8.3, 3.85), (1e6, 10 ** 9.5), (0, 5.0), "length x speed  (bigger, faster ->)",
                  "skin friction", (1e6, 1e7, 1e8, 1e9), ("", "", "", ""), logx=True)
        for x, text in ((3e7, "light\nplane"), (2e8, "airliner"), (1.5e9, "big\nrocket")):
            px, py = c.map(x, 0)
            ax.plot([px, px], [1.25, 4.6], color="#3a424b", lw=0.9, ls="--")
            label(ax, px, 4.85, text, DIM, 7.5)
        if not new:
            c.plot(re, schlichting, DIM, 1.2, "--")
            px, py = c.map(3e6, schlichting[np.searchsorted(re, 3e6)])
            label(ax, px + 0.35, py + 0.55, "measured", DIM, 8)
        c.plot(re, schlichting if new else prandtl, colour)
        px, py = c.map(1e9, (schlichting if new else prandtl)[np.searchsorted(re, 1e9)])
        if new:
            label(ax, px - 0.9, py + 0.75, "matches\nmeasurements", NEW, 8.5, bold=True)
        else:
            label(ax, px - 0.7, py - 0.5, "a quarter\ntoo low", OLD, 8.5, bold=True)
    save(fig, out)


def supersonicBases(out):
    fig, (a, b) = figure("Off", "A flat-ended rocket counts as if its tail\ntapered away: wave drag on that taper.",
                         "On", "Wake and exhaust fill the space behind:\nthe flat end drags by its own suction.")
    cy, R, base = 2.9, 0.95, 6.2
    for ax, new in ((a, False), (b, True)):
        ax.add_patch(Polygon([(base + 0.4, cy + 0.6), (9.7, cy + 0.85), (9.7, cy - 0.85), (base + 0.4, cy - 0.6)],
                             closed=True, fc="#c06a2a", ec="none", alpha=0.4))
        ax.add_patch(Polygon([(0.5, cy), (2.0, cy + R), (base, cy + R), (base, cy - R), (2.0, cy - R)], closed=True,
                             fc=BODY, ec=INK, lw=1.1))
        for dy in (-0.5, 0, 0.5):
            ax.add_patch(Polygon([(base, cy + dy + 0.1), (base + 0.4, cy + dy + 0.17), (base + 0.4, cy + dy - 0.17),
                                  (base, cy + dy - 0.1)], closed=True, fc="#8a939e", ec="none"))
        for y in (cy + 1.45, cy - 1.45):
            arrow(ax, (0.3, y), (1.4, y), AIR, 1.0, 7)
        label(ax, 0.95, cy + 1.8, "Mach 2", DIM, 8)
        if new:
            for y in (cy + R, cy - R):
                ax.plot([base, 9.7], [y, y], color=NEW, lw=1.6, ls="--")
            for y in (cy + 0.75, cy - 0.75):
                arrow(ax, (base + 0.02, y), (base + 0.75, y), NEW, 2.2, 11)
            label(ax, 8.0, cy + 1.75, "held open:\nno taper", NEW, 9, bold=True)
            label(ax, 7.9, cy - 1.75, "the flat end's own\nsuction pulls back", NEW, 8.5)
        else:
            tip = 9.4
            ax.add_patch(Polygon([(base, cy + R), (tip, cy), (base, cy - R)], closed=True, fc=OLD, ec="none",
                                 alpha=0.18))
            for s in (1, -1):
                ax.plot([base, tip], [cy + s * R, cy], color=OLD, lw=1.6, ls="--")
            arrow(ax, (7.2, cy - 1.45), (8.7, cy - 1.45), OLD, 2.2, 11)
            label(ax, 7.9, cy + 1.75, "counted as a taper", OLD, 9, bold=True)
            label(ax, 7.95, cy - 1.85, "wave drag on it", OLD, 8.5)
    save(fig, out)


def ogive_radius(x, x0, length, R):
    rho = (length ** 2 + R ** 2) / (2 * R)
    t = np.clip(x - x0, 0, length)
    return np.sqrt(np.maximum(rho ** 2 - (length - t) ** 2, 0)) - (rho - R)


def nearFieldCp(out):
    fig, (a, b) = figure("Off", "Past Mach 1 the nose's push is worked\nout from far off: about half of it.",
                         "On", "Worked out right at the skin: the\nnose's full wave drag.")
    cy, R, x0, Ln = 2.65, 1.0, 1.1, 3.6
    xs = np.linspace(x0, x0 + Ln, 80)
    rs = ogive_radius(xs, x0, Ln, R)
    for ax, new in ((a, False), (b, True)):
        colour = NEW if new else OLD
        upper = np.c_[np.r_[xs, 9.7], np.r_[cy + rs, cy + R]]
        lower = np.c_[np.r_[9.7, xs[::-1]], np.r_[cy - R, cy - rs[::-1]]]
        ax.add_patch(Polygon(np.r_[upper, lower], closed=True, fc=BODY, ec=INK, lw=1.1))
        # Mach 1.2 waves from the tip
        mu = np.arcsin(1 / 1.2)
        for s in (1, -1):
            ax.plot([x0, x0 + 2.2 * np.cos(mu)], [cy, cy + s * 2.2 * np.sin(mu)], color=AIR, lw=1.0, alpha=0.5)
        arrow(ax, (3.4, 0.5), (4.5, 0.5))
        label(ax, 5.45, 0.5, "Mach 1.2", DIM, 8)
        # the pressure on the nose: arrows into the surface, strongest near the tip, falling along it
        scale = 1.0 if new else 0.5
        for xa in np.linspace(x0 + 0.35, x0 + Ln - 0.6, 5):
            r = ogive_radius(np.array([xa]), x0, Ln, R)[0]
            dr = (ogive_radius(np.array([xa + 0.01]), x0, Ln, R)[0] - r) / 0.01
            n = np.array([-dr, 1.0]) / np.hypot(dr, 1)
            strength = scale * (1.15 - 0.8 * (xa - x0) / Ln)
            for s in (1, -1):
                tip = np.array([xa, cy + s * r])
                nn = np.array([n[0], s * n[1]])
                arrow(ax, tuple(tip + nn * (0.12 + strength)), tuple(tip + nn * 0.05), colour, 1.8, 9)
        if new:
            label(ax, 7.2, 4.4, "pressure at the skin", NEW, 9, bold=True)
        else:
            ax.plot([x0 + 1.6, 7.0], [cy + 0.85, 4.9], color=OLD, lw=1.0, ls=":")
            ax.add_patch(Circle((7.15, 4.98), 0.13, fc=OLD, ec="none"))
            label(ax, 7.4, 4.35, "as felt far away", OLD, 9, bold=True)
    save(fig, out)


def localInclination(out):
    fig, (a, b) = figure("Off", "A steep cone or flare is smoothed into\na gentle slope: too little push on it.",
                         "On", "A steep face is pushed as hard as its\nown slope says: more drag past Mach 1.")
    cy = 2.6
    # capsule (33 deg cone), service module, a flare out to the wider stage
    prof = [(0.7, 0.32), (1.75, 1.0), (4.6, 1.0), (5.4, 1.45), (9.7, 1.45)]
    px, pr = zip(*prof)
    for ax, new in ((a, False), (b, True)):
        upper = [(x, cy + r) for x, r in prof]
        lower = [(x, cy - r) for x, r in prof[::-1]]
        ax.add_patch(Polygon([(0.7, cy)] + upper + lower, closed=True, fc=BODY, ec=INK, lw=1.1))
        arrow(ax, (0.2, 0.5), (1.3, 0.5))
        label(ax, 2.25, 0.5, "Mach 2", DIM, 8)
        if new:
            for (xa, ra), (xb, rb), n_arrows in (((0.7, 0.32), (1.75, 1.0), 3), ((4.6, 1.0), (5.4, 1.45), 2)):
                d = np.array([xb - xa, rb - ra])
                nrm = np.array([-d[1], d[0]]) / np.hypot(*d)
                for t in np.linspace(0.25, 0.75, n_arrows):
                    p = np.array([xa, cy + ra]) + t * d
                    arrow(ax, tuple(p + nrm * 0.9), tuple(p + nrm * 0.04), NEW, 2.0, 10)
            label(ax, 1.75, 4.75, "33 deg cone", NEW, 9, bold=True)
            label(ax, 6.6, 4.65, "flare", NEW, 9, bold=True)
        else:
            # the smoothed outline: the steps spread over metres
            x = np.linspace(-1.0, 11.0, 600)
            r = np.interp(x, px, pr, left=0.0)
            dx = x[1] - x[0]
            k = np.exp(-0.5 * (np.arange(-150, 151) * dx / 0.75) ** 2)
            k /= k.sum()
            rs = np.convolve(np.r_[np.zeros(150), r, np.full(150, r[-1])], k, mode="same")[150:-150]
            keep = (x >= 0.15) & (x <= 9.7)
            for s in (1, -1):
                ax.plot(x[keep], cy + s * rs[keep], color=OLD, lw=1.6, ls="--")
            slope = np.gradient(rs, dx)
            for xa in np.linspace(0.6, 6.4, 8):
                i = np.searchsorted(x, xa)
                nrm = np.array([-slope[i], 1.0]) / np.hypot(slope[i], 1)
                p = np.array([xa, cy + rs[i]])
                length = 0.12 + 0.55 * min(slope[i] / 0.6, 1)
                if slope[i] > 0.05:
                    arrow(ax, tuple(p + nrm * length), tuple(p + nrm * 0.04), OLD, 1.4, 8)
            label(ax, 3.4, 4.75, "smoothed: a gentle slope", OLD, 9, bold=True)
    save(fig, out)


def airBreathingFlow(out):
    fig, (a, b) = figure("Off", "Behind each jet the shape closes to\nnothing, as if no exhaust: extra drag.",
                         "On", "The exhaust carries on behind the\nnozzle: the tail doesn't close up.")
    cy, R = 4.15, 0.62
    x_in, x_full, x_taper, x_noz = 0.9, 2.0, 6.4, 7.6
    r_lip, r_noz = 0.45, 0.4
    for ax, new in ((a, False), (b, True)):
        colour = NEW if new else OLD
        hole = 0.34 if new else 0.2
        ax.add_patch(Polygon([(x_in, cy + r_lip), (x_full, cy + R), (x_taper, cy + R), (x_noz, cy + r_noz),
                              (x_noz, cy - r_noz), (x_taper, cy - R), (x_full, cy - R), (x_in, cy - r_lip)],
                             closed=True, fc=BODY, ec=INK, lw=1.1))
        # the intake's opening and the nozzle's
        ax.add_patch(Polygon([(x_in, cy + hole), (x_in + 0.7, cy), (x_in, cy - hole)], closed=True, fc=PANEL, ec="none"))
        ax.add_patch(Polygon([(x_noz, cy + 0.3), (x_noz - 0.5, cy), (x_noz, cy - 0.3)], closed=True, fc=PANEL, ec="none"))
        ax.plot([x_in, x_in], [cy - hole, cy + hole], color=AIR, lw=2.2)
        for y in (cy + 0.15, cy - 0.15):
            arrow(ax, (0.1, y), (0.8, y), AIR, 1.0, 7)
        if new:
            ax.add_patch(Polygon([(x_noz, cy + 0.32), (9.7, cy + 0.36), (9.7, cy - 0.36), (x_noz, cy - 0.32)],
                                 closed=True, fc="#c06a2a", ec="none", alpha=0.4))
            label(ax, 8.7, cy + 0.75, "exhaust", NEW, 8.5)
        else:
            label(ax, 8.7, cy + 0.75, "nothing", OLD, 8.5)
        label(ax, 4.2, cy + 0.95, "intake: the engine's real opening" if new else "intake: the game's size", colour, 8)
        c = Chart(ax, (0.6, 0.85, 9.1, 1.95), (0.1, 9.7), (0, 1.1), "along the plane", "area")
        x = np.linspace(0.1, 9.7, 600)
        r = np.interp(x, [x_in, x_full, x_taper, x_noz], [r_lip, R, R, r_noz], left=0, right=0)
        area = (r / R) ** 2 - np.where((x >= x_in) & (x <= x_noz), (hole / R) ** 2, 0)
        if new:
            # the plume: the nozzle's area on past its end
            area = np.where(x > x_noz, (r_noz / R) ** 2, area)
            area = np.where((x >= x_taper) & (x <= x_noz), np.maximum(area, (r_noz / R) ** 2), area)
        else:
            area = np.where(x > x_noz, 0, area)
            fall = (x >= x_taper) & (x <= x_noz)
            area = np.where(fall, area * (1 - (x - x_taper) / (x_noz - x_taper)), area)
        area = np.where(x < x_in, 0, area)
        c.plot(x, area, colour)
        if new:
            label(ax, 8.65, 2.3, "carries on", NEW, 8.5)
        else:
            label(ax, 8.65, 2.05, "closes to\nnothing", OLD, 8.5)
    save(fig, out)


def wettedFriction(out):
    fig, (a, b) = figure("Off", "Friction on the blocky voxel steps, and\nhardly any on the body below Mach 1.",
                         "On", "Friction on the real, smooth skin all\nthe way, easing off as speed rises.")
    mach = np.linspace(0, 3, 300)
    comp = (1 + 0.144 * mach ** 2) ** -0.65
    form = 1.1
    stair = 4 / np.pi
    cx, cy, rad, step = 7.5, 4.3, 1.0, 0.2
    for ax, new in ((a, False), (b, True)):
        colour = NEW if new else OLD
        # the body's round cross-section, or its voxels' staircase (4/pi of its perimeter)
        if new:
            ax.add_patch(Circle((cx, cy), rad, fc=BODY, ec=NEW, lw=2.2))
        else:
            n = int(np.ceil(rad / step)) + 1
            inside = {}
            for i in range(-n, n):
                for j in range(-n, n):
                    xc, yc = (i + 0.5) * step, (j + 0.5) * step
                    inside[i, j] = xc * xc + yc * yc <= rad * rad
                    if inside[i, j]:
                        ax.add_patch(Rectangle((cx + i * step, cy + j * step), step, step, fc=BODY, ec="none"))
            for (i, j), v in inside.items():
                if not v:
                    continue
                x0, y0 = cx + i * step, cy + j * step
                for (di, dj), seg in (((1, 0), ([x0 + step] * 2, [y0, y0 + step])),
                                      ((-1, 0), ([x0] * 2, [y0, y0 + step])),
                                      ((0, 1), ([x0, x0 + step], [y0 + step] * 2)),
                                      ((0, -1), ([x0, x0 + step], [y0] * 2))):
                    if not inside.get((i + di, j + dj), False):
                        ax.plot(*seg, color=OLD, lw=1.8, solid_capstyle="projecting")
            ax.add_patch(Circle((cx, cy), rad, fc="none", ec=DIM, lw=0.8, ls="--"))
        label(ax, 4.2, cy, "the body's real skin" if new else "voxel steps: more\narea than the skin", colour,
              8.5, bold=True)
        c = Chart(ax, (1.2, 0.95, 8.3, 2.2), (0, 3), (0, 1.5), "Mach", "body friction", (0, 1, 2, 3))
        if new:
            y = np.where(mach <= 1, form, form + (1 - form) * smoothstep(mach - 1)) * comp
        else:
            n_sections = 60
            low = form / n_sections
            y = stair * np.where(mach <= 1, low, low + (1 - low) * smoothstep(mach - 1))
        c.plot(mach, y, colour)
    save(fig, out)


ALL = [supersonicDragSlopes, subsonicBaseDrag, rocketBellPlume, schlichtingFriction, supersonicBases, nearFieldCp,
       localInclination, airBreathingFlow, wettedFriction]
