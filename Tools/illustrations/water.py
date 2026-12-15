"""Illustrations of the propeller slipstream and the water model's options."""
import numpy as np
from matplotlib.patches import Ellipse, FancyBboxPatch, Polygon, Rectangle

from common import *

WATER_FILL = "#2b4a66"


def _water(ax, y, x0=0.0, x1=PW, bottom=0.0):
    ax.add_patch(Rectangle((x0, bottom), x1 - x0, y - bottom, fc=WATER_FILL, ec="none", alpha=0.55, zorder=0))
    ax.plot([x0, x1], [y, y], color=AIR, lw=1.2, zorder=1)


def _arrow(ax, p, q, colour=AIR, width=1.4, head=9, zorder=6):
    """common.arrow drawn above the parts."""
    arrow(ax, p, q, colour, width, head)
    ax.patches[-1].set_zorder(zorder)


def _place(pts, angle_deg, at):
    """Points rotated by angle (deg, counter-clockwise) and moved to at."""
    a = np.radians(angle_deg)
    c, s = np.cos(a), np.sin(a)
    pts = np.asarray(pts, float)
    return np.c_[pts[:, 0] * c - pts[:, 1] * s + at[0], pts[:, 0] * s + pts[:, 1] * c + at[1]]


def _plane(ax, nose, colour_tail=INK):
    """A small high-wing propeller plane's side view, nose at the given point (flying left); returns the tail's
    position."""
    nx, ny = nose
    ax.add_patch(Polygon([(nx, ny + 0.35), (nx + 0.35, ny + 0.62), (nx + 2.9, ny + 0.68), (nx + 6.4, ny + 0.32),
                          (nx + 6.9, ny + 0.35), (nx + 6.9, ny + 0.12), (nx + 2.6, ny - 0.38), (nx + 0.3, ny - 0.32),
                          (nx, ny - 0.1)], closed=True, fc=BODY, ec="none"))
    ax.add_patch(Polygon([(nx + 5.9, ny + 0.4), (nx + 6.5, ny + 1.25), (nx + 6.9, ny + 1.25), (nx + 6.9, ny + 0.35)],
                         closed=True, fc=BODY, ec="none"))
    foil(ax, nx + 1.7, ny + 0.74, 1.5, 0.13, INK)
    foil(ax, nx + 5.8, ny + 0.26, 1.3, 0.14, colour_tail)
    return nx + 6.5, ny + 0.26


def propwash(out):
    fig, (a, b) = figure("Off", "The tail feels only the plane's own\nslow speed: little control when slow.",
                         "On", "The propeller blows air over the tail:\nit still steers and steadies when slow.")
    # a light plane at 10 m/s, its 1.9 m propeller pushing 2.5 kN: the slipstream's speed (Propwash.Apply)
    v0, thrust, diam, rho = 10.0, 2500.0, 1.9, 1.225
    area = np.pi * diam * diam / 4
    v_far = np.sqrt(v0 * v0 + 2 * thrust / (rho * area))
    vi = (v_far - v0) / 2
    unit = diam / 1.8          # m per panel unit: the disc 1.8 units across
    disc = (1.2, 3.0)
    R = 0.9
    for ax, on, colour in ((a, False, OLD), (b, True, NEW)):
        if on:
            xs = np.linspace(disc[0], 9.7, 200)
            d = (xs - disc[0]) * unit
            rise = vi * (1 + d / np.sqrt(d * d + (diam / 2) ** 2))
            r = R * np.sqrt((v0 + vi) / (v0 + rise))
            ax.fill_between(xs, disc[1] - r, disc[1] + r, color=AIR, alpha=0.18, lw=0)
            ax.plot(xs, disc[1] + r, color=AIR, lw=0.8, alpha=0.6)
            ax.plot(xs, disc[1] - r, color=AIR, lw=0.8, alpha=0.6)
        tail = _plane(ax, (disc[0] + 0.15, disc[1] - 0.15), colour)
        ax.add_patch(Ellipse(disc, 0.18, 2 * R, fc="none", ec=INK, lw=1.4))
        ax.plot([disc[0], disc[0]], [disc[1] - R, disc[1] + R], color=INK, lw=1.0, alpha=0.5)
        # the free stream, outside the slipstream
        for y in (0.9, 5.0):
            arrow(ax, (0.5, y), (1.5, y), AIR, 1.1, 8)
        label(ax, 1.7, 0.9, f"plane at {v0:.0f} m/s", DIM, 8, ha="left")
        if on:
            for y in (disc[1] - 0.45, disc[1] + 0.45):
                arrow(ax, (2.6, y + 0.0), (2.6 + 0.9 * v_far / v0 / 2.5, y), AIR, 1.4, 9)
            v_tail = v0 + vi * (1 + (tail[0] - disc[0]) * unit / np.hypot((tail[0] - disc[0]) * unit, diam / 2))
            label(ax, 7.4, 1.6, f"tail in {v_tail:.0f} m/s:\n{(v_tail / v0) ** 2:.0f}x the push", colour, 9.5, bold=True)
            label(ax, 7.0, 4.85, "(AJE propellers)", DIM, 8)
        else:
            label(ax, 7.4, 1.6, f"tail in {v0:.0f} m/s", colour, 9.5, bold=True)
    save(fig, out)


def _float_side(ax, x, y, trim, L=5.6, colour=BODY):
    pts = [(0.15, 1.0), (L, 1.0), (L, 0.6), (0.56 * L, 0.2), (0.56 * L, 0.0), (1.1, 0.0)]
    t = np.linspace(0, np.pi / 2, 10)[1:]
    pts += list(zip(1.1 - 1.1 * np.sin(t), 0.85 * (1 - np.cos(t))))
    poly = _place(pts, trim, (x, y))
    ax.add_patch(Polygon(poly, closed=True, fc=colour, ec="none", zorder=2))
    return poly


def hydrodynamics(out):
    fig, (a, b) = figure("Off", "The water acts as very thick air: the\nair forces, scaled up by two settings.",
                         "On", "Each part's shape meets the water:\nhulls plane, keels and rudders grip.")
    trim, L, water = -4.0, 5.6, 2.3
    # the forebody's bottom meets the water 2 units behind the bow: only its after part (to the step) is wet
    spray_x, step_x = 2.0, 0.56 * L
    at = (1.9, water + spray_x * np.sin(np.radians(-trim)))
    for ax, on, colour in ((a, False, OLD), (b, True, NEW)):
        _water(ax, water)
        _float_side(ax, at[0], at[1], trim, L)
        label(ax, 2.6, 3.75, "a seaplane's float", DIM, 8)
        # a water rudder under the stern
        st = _place([(L - 0.35, 0.6)], trim, at)[0]
        ax.add_patch(Polygon([(st[0], st[1]), (st[0] + 0.3, st[1]), (st[0] + 0.25, st[1] - 0.8),
                              (st[0], st[1] - 0.8)], closed=True, fc=BODY, ec="none", zorder=2))
        for y in (0.7, 1.4):
            arrow(ax, (0.4, y), (1.4, y), AIR, 1.1, 8)
        arrow(ax, (1.2, 4.9), (0.3, 4.9), DIM, 1.2, 8)
        label(ax, 1.4, 4.9, "moving", DIM, 8, ha="left")
        if on:
            # the planing bottom's pressure on its wet run, the spray root to the step, by the flat plate's loading
            # sqrt((1 - x) / x): strongest at the spray root, pushing along the bottom's normal (up, a little aft)
            n = _place([(0.0, 1.0)], trim, (0, 0))[0]
            for xl in np.linspace(spray_x + 0.1, step_x - 0.05, 6):
                s = (xl - spray_x) / (step_x - spray_x)
                ln = min(0.3 + 0.25 * np.sqrt((1 - s + 0.05) / s), 0.85)
                p = _place([(xl, 0.0)], trim, at)[0]
                _arrow(ax, p - n * ln, p - n * 0.03, colour, 1.6, 8)
            sp = _place([(spray_x, 0.0)], trim, at)[0]
            for dx, dy in ((-0.2, 0.3), (-0.4, 0.2), (-0.55, 0.08), (-0.1, 0.42), (-0.32, 0.4)):
                ax.add_patch(Circle((sp[0] + dx, water + dy), 0.045, fc=AIR, ec="none", zorder=3))
            label(ax, 0.4, 0.3, "the bottom pushes the water down: it rides up", colour, 8.5, ha="left")
            label(ax, 8.7, 3.7, "rudder: a wing\nin the water", colour, 8.5)
            ax.plot([st[0] + 0.25, 8.6], [st[1] - 0.5, 3.35], color=colour, lw=0.8)
        else:
            mid = _place([(0.5 * L, 0.5)], trim, at)[0]
            _arrow(ax, mid, (mid[0] + 1.6, mid[1]), colour, 2.2, 12)
            _arrow(ax, mid, (mid[0], mid[1] + 1.6), colour, 2.2, 12)
            label(ax, mid[0] + 1.0, mid[1] + 1.3, "air forces\nx multipliers", colour, 9, ha="left", bold=True)
            label(ax, 0.4, 0.3, "+ stock buoyancy", DIM, 8.5, ha="left")
    save(fig, out)


def shapeBuoyancy(out):
    fig, (a, b) = figure("Off", "Stock floats each part by its stock size:\na resized part can bob like a cork.",
                         "On", "The water presses on each part's shape:\nit floats by the water it pushes aside.")
    water = 2.6
    hull_c, hull_r = (2.6, 2.75), 1.05
    for ax, on, colour in ((a, False, OLD), (b, True, NEW)):
        _water(ax, water)
        ax.add_patch(Circle(hull_c, hull_r, fc=BODY, ec=INK, lw=1.2, zorder=2))
        label(ax, hull_c[0], hull_c[1] + hull_r + 0.3, "a hull", DIM, 8)
        # a thin wing panel, end on, dipped in
        ax.add_patch(Rectangle((6.3, water - 0.14), 2.4, 0.22, fc=BODY, ec=INK, lw=1.0, zorder=2))
        label(ax, 7.5, water - 0.45, "a resized B9 wing panel", DIM, 8)
        if on:
            # the pressure on the wet surface, along its normal, growing with depth
            for t in np.radians(np.linspace(190, 350, 9)):
                p = np.array([hull_c[0] + hull_r * np.cos(t), hull_c[1] + hull_r * np.sin(t)])
                depth = water - p[1]
                if depth <= 0.05:
                    continue
                n = np.array([np.cos(t), np.sin(t)])
                _arrow(ax, p + n * (0.15 + 0.55 * depth), p + n * 0.03, colour, 1.4, 7)
            t0 = np.arcsin((water - hull_c[1]) / hull_r)
            t = np.linspace(np.pi - t0, 2 * np.pi + t0, 40)
            ax.add_patch(Polygon(np.c_[hull_c[0] + hull_r * np.cos(t), hull_c[1] + hull_r * np.sin(t)], closed=True,
                                 fc=AIR, alpha=0.3, ec="none", zorder=3))
            _arrow(ax, (hull_c[0], hull_c[1] - 0.1), (hull_c[0], hull_c[1] + 0.75), colour, 2.4, 12)
            label(ax, hull_c[0] + 1.3, 0.55, "lifted by the weight of\nthe water it pushes aside", colour, 8.5)
            _arrow(ax, (7.5, water), (7.5, water + 0.35), colour, 2.0, 8)
            label(ax, 7.5, 1.25, "its own size:\na tiny push", colour, 9, bold=True)
        else:
            _arrow(ax, (hull_c[0], hull_c[1] - 0.1), (hull_c[0], hull_c[1] + 0.75), colour, 2.4, 12)
            label(ax, hull_c[0], 0.75, "stock's estimate\nfor the part", colour, 9, bold=True)
            _arrow(ax, (7.5, water), (7.5, 5.2), colour, 4.5, 20)
            label(ax, 7.5, 1.05, "as if 306 m3\nwere under:\n6800x its weight", colour, 9, bold=True)
    save(fig, out)


def _fuselage(ax, x0, x1, yc, r, pitch, colour=BODY):
    """An airliner's fuselage side view (nose left), pitched about its middle; returns its patch and a map from its
    own coordinates (x from the nose, y from its axis) to the panel's."""
    L = x1 - x0
    xs = np.linspace(0, L, 120)
    t = xs / L
    top = r * np.ones_like(t)
    bot = -r * np.ones_like(t)
    nose = t < 0.1
    top[nose] = r * np.sqrt(1 - (1 - t[nose] / 0.1) ** 2)
    bot[nose] = -r * np.sqrt(1 - (1 - t[nose] / 0.1) ** 2) * 0.9
    tail = t > 0.72
    k = (t[tail] - 0.72) / 0.28
    bot[tail] = -r + 1.6 * r * k ** 1.3
    top[tail] = r - 0.25 * r * k ** 2
    pts = np.c_[np.r_[xs, xs[::-1]], np.r_[top, bot[::-1]]] - (L / 2, 0)
    patch = Polygon(_place(pts, pitch, ((x0 + x1) / 2, yc)), closed=True, fc=colour, ec="none", zorder=2)
    ax.add_patch(patch)
    return patch, lambda x, y: _place([(x - L / 2, y)], pitch, ((x0 + x1) / 2, yc))[0]


def bottomHoleShare(out):
    fig, (a, b) = figure("0 %", "A bottom the water breaks stays\nclosed: no water in, it slides on.",
                         "20 %", "A fifth of the broken bottom tears open:\nwater rushes in, slows it and floods it.")
    water, pitch, r = 2.5, -3.0, 0.55
    x0, x1 = 0.7, 9.3
    # the wet bottom past its strength (fuselage coordinates, from the nose)
    fail0, fail1 = 3.6, 6.1
    for ax, share, colour in ((a, 0.0, OLD), (b, 0.2, NEW)):
        _water(ax, water)
        hull, at = _fuselage(ax, x0, x1, water + 0.42, r, pitch)
        arrow(ax, (8.9, 4.7), (7.9, 4.7), DIM, 1.2, 8)
        label(ax, 8.4, 5.05, "moving", DIM, 8)
        xs = np.linspace(fail0, fail1, 40)
        pts = np.array([at(x, -r) for x in xs])
        jag = pts + np.c_[np.zeros(len(pts)), 0.06 * np.sin(np.arange(len(pts)) * 2.2)]
        ax.plot(jag[:, 0], jag[:, 1], color=OLD, lw=2.4 if share == 0 else 1.4, zorder=3)
        if share == 0:
            label(ax, 5.0, 1.3, "broken, but sealed:\nno extra drag", colour, 9, bold=True)
            continue
        # the water let in, its level inside a little above the sea's (up to half the hull's volume), within the hull
        ax.add_patch(Polygon(hull.get_xy(), closed=True, fc="none", ec=INK, lw=0.8, zorder=4))
        flood = Rectangle((x0, 0), x1 - x0, water + 0.38, fc=AIR, alpha=0.55, ec="none", zorder=3)
        ax.add_patch(flood)
        flood.set_clip_path(hull)
        # the torn hole: the share of the broken stretch, at its middle
        mid = (fail0 + fail1) / 2
        half = share * (fail1 - fail0) / 2
        hole = np.array([at(x, -r) for x in np.linspace(mid - half, mid + half, 8)])
        ax.plot(hole[:, 0], hole[:, 1], color=BG, lw=7, zorder=4, solid_capstyle="butt")
        for dx in (-0.9, -0.45):
            p = at(mid + dx - 0.5, -r - 0.75)
            q = at(mid + dx + 0.6, -r + 0.2)
            _arrow(ax, p, q, AIR, 1.6, 9)
        c = at(mid, -r)
        arrow(ax, (c[0] + 0.3, 1.0), (c[0] + 2.4, 1.0), colour, 2.6, 13)
        label(ax, c[0] + 0.2, 1.0, "drag", colour, 9.5, ha="right", bold=True)
        label(ax, 5.0, 4.4, "water floods in: it sits lower", colour, 9, bold=True)
    save(fig, out)


def _paw(ax, x, y, rows):
    ax.add_patch(FancyBboxPatch((x, y), 4.6, 0.45 + 0.42 * len(rows), boxstyle="round,pad=0,rounding_size=0.12",
                                fc="#30363e", ec=DIM, lw=1.0))
    label(ax, x + 0.2, y + 0.25 + 0.42 * len(rows), "Mk1 fuselage (as a float)", INK, 8, ha="left", bold=True)
    for i, (text, colour, box) in enumerate(rows):
        yy = y + 0.25 + 0.42 * (len(rows) - 1 - i)
        label(ax, x + 0.25, yy, text, colour, 8, ha="left")
        if box is not None:
            ax.add_patch(Rectangle((x + 4.0, yy - 0.13), 0.26, 0.26, fc=NEW if box else "none", ec=INK, lw=1.0))


def showHullPlateToggle(out):
    fig, (a, b) = figure("Off", "Floats made of plane parts break open\nplaning fast, as a fuselage ditching does.",
                         "On", "Mark them as hull plates in the editor:\nthey hold the water like a boat's hull.")
    water = 1.55
    for ax, on, colour in ((a, False, OLD), (b, True, NEW)):
        if on:
            _paw(ax, 0.4, 3.85, [("Water: hull plate", NEW, True)])
        else:
            _paw(ax, 0.4, 3.85, [("(no water toggle)", DIM, None)])
        _water(ax, water)
        # a floatplane landing: fuselage, wing, a strut and its float
        ax.add_patch(Polygon([(5.3, 3.3), (5.6, 3.55), (8.2, 3.6), (9.6, 3.45), (9.6, 3.3), (8.0, 3.05), (5.5, 3.05)],
                             closed=True, fc=BODY, ec="none"))
        ax.add_patch(Polygon([(9.1, 3.4), (9.45, 4.1), (9.7, 4.1), (9.6, 3.4)], closed=True, fc=BODY, ec="none"))
        foil(ax, 6.0, 3.68, 1.4, 0.13, INK)
        ax.plot([6.4, 6.6], [3.1, 2.1], color=BODY, lw=2.5)
        ax.plot([7.6, 7.4], [3.1, 2.1], color=BODY, lw=2.5)
        ax.add_patch(FancyBboxPatch((5.1, 1.45), 3.8, 0.62, boxstyle="round,pad=0,rounding_size=0.28", fc=BODY,
                                    ec=colour, lw=1.4, zorder=2))
        arrow(ax, (9.2, 4.85), (8.2, 4.85), DIM, 1.2, 8)
        label(ax, 7.3, 4.85, "landing fast", DIM, 8, ha="right")
        if on:
            label(ax, 7.0, 0.85, "holds: it planes on", colour, 9, bold=True)
            label(ax, 2.6, 0.85, "(hull plates and thin panels\nare hulls already)", DIM, 7.5)
        else:
            xs = np.linspace(5.6, 8.0, 30)
            ax.plot(xs, 1.47 + 0.07 * np.sin(np.arange(30) * 2.3), color=colour, lw=2.4, zorder=3)
            label(ax, 7.0, 0.85, "its bottom breaks\nlike a fuselage's", colour, 9, bold=True)
    save(fig, out)


ALL = [propwash, shapeBuoyancy, bottomHoleShare, hydrodynamics, showHullPlateToggle]
