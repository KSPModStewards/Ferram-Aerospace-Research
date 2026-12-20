"""Body illustrations: slender-body lift, the supersonic body strip and body lift, intakes in the body's lift, the
crossflow's finite length and flat faces, the body sections' axes, the supersonic wake's downwash, the as-built voxels.
The loads drawn are the models' own, worked on the outlines drawn (VehicleAerodynamics: area change by section)."""
import numpy as np
from matplotlib.path import Path
from matplotlib.patches import Arc, Circle, FancyBboxPatch, Polygon, Rectangle

from common import *

CRAFT = "#3c444e"


def side_body(ax, xs, r, cy, colour=BODY, rb=None):
    """A body of revolution's side view: radius r (bottom rb) at xs about the line y = cy"""
    rb = r if rb is None else rb
    ax.add_patch(Polygon(np.c_[np.r_[xs, xs[::-1]], np.r_[cy + r, (cy - rb)[::-1]]], closed=True, fc=colour, ec="none"))


def loads(ax, xs, load, top, bottom, scale, colour, every=2, start=0, minlen=0.1, width=1.6, head=8):
    """Arrows of the sections' normal force: up from the top for a lift, down from the bottom for a download"""
    for i in range(start, len(xs), every):
        h = load[i] * scale
        if h > minlen:
            arrow(ax, (xs[i], top[i] + 0.05), (xs[i], top[i] + 0.05 + h), colour, width, head)
        elif h < -minlen:
            arrow(ax, (xs[i], bottom[i] - 0.05), (xs[i], bottom[i] - 0.05 + h), colour, width, head)


def area_change(area):
    """The slender-body force's area change by section: central, one-sided at the ends"""
    d = np.empty_like(area)
    d[1:-1] = 0.5 * (area[2:] - area[:-2])
    d[0] = area[1] - area[0]
    d[-1] = area[-1] - area[-2]
    return d


def rocket_profile(xs, x0, nose, x_bt, bt, radius, r_base):
    """A tangent-ogive-like nose, a cylinder, a straight boattail"""
    t = np.clip((xs - x0) / nose, 0, 1)
    r = radius * (2 * t - t * t)
    tail = np.clip((xs - x_bt) / bt, 0, 1)
    return np.where(xs > x_bt, radius + (r_base - radius) * tail, r)


def nose_up_arrow(ax, cx, cy, rad, colour):
    """A clockwise arc over (cx, cy), the nose on the left: a nose-up pitching moment"""
    ax.add_patch(Arc((cx, cy), 2 * rad, 2 * rad, theta1=35, theta2=145, color=colour, lw=2))
    end = np.radians(35)
    tip = np.array([cx + rad * np.cos(end), cy + rad * np.sin(end)])
    d = np.array([np.sin(end), -np.cos(end)])
    arrow(ax, tuple(tip - 0.05 * d), tuple(tip + 0.3 * d), colour, 2, 12)


def slenderBodyLift(out):
    fig, (a, b) = figure("Off", "The body lifts only where it widens,\nand its wings' area counts as body.",
                         "On", "The nose lifts and the narrowing tail\npushes down: the body twists nose-up.")
    n = 41
    xs = np.linspace(0.7, 9.3, n)
    cy = 2.6
    r = rocket_profile(xs, 0.7, 2.4, 7.0, 2.3, 0.55, 0.28)
    body = np.pi * r * r
    # the wing's share of the section (its thickness times its span: grows from the root's leading edge, falls to its
    # trailing edge)
    wing = np.interp(xs, [3.8, 5.6, 6.4], [0, 0.42, 0]) * (xs >= 3.8) * (xs <= 6.4)
    # FAR's: the whole section's change, each capped at a tenth of the smaller neighbour, nothing where it narrows
    whole = body + wing
    old = area_change(whole)
    cap = 0.1 * np.minimum(np.r_[whole[0], whole[:-2], whole[-2]], np.r_[whole[2:], whole[-1], whole[-1]])
    old = np.clip(np.minimum(old, cap), 0, None)
    new = area_change(body)
    dx = xs[1] - xs[0]
    scale = 1.3 / max(old.max(), new.max())
    for ax in (a, b):
        side_body(ax, xs, r, cy)
        # the wing, edge on, along the body's side
        ax.add_patch(Polygon([(3.8, cy - 0.06), (6.4, cy - 0.05), (6.4, cy + 0.01), (4.4, cy + 0.06)], closed=True,
                             fc=INK, ec="none"))
        label(ax, 5.1, cy - 0.32, "wing", DIM, 8)
        for k in range(5):
            x = 0.4 + 1.6 * k
            arrow(ax, (x, 0.35), (x + 0.7, 0.35 + 0.7 * np.tan(np.radians(8))), AIR, 1.0, 7)
    loads(a, xs, old, cy + r, cy - r, scale, OLD)
    loads(b, xs, new, cy + r, cy - r, scale, NEW)
    label(a, 1.8, 4.6, "nose's lift capped", OLD, 8.5)
    label(a, 5.1, 4.25, "wing counted\nas body", OLD, 8.5)
    label(a, 8.2, 3.6, "tail: nothing", OLD, 8.5)
    label(b, 1.8, 4.6, "nose lifts", NEW, 8.5)
    label(b, 8.2, 1.15, "tail pushes down", NEW, 8.5)
    nose_up_arrow(b, 5.0, cy + 0.2, 1.1, NEW)
    label(b, 5.0, 4.85, "twists nose-up:\nless stable in pitch", NEW, 8.5)
    save(fig, out)


def supersonic_loads(xs, area, mach):
    """VehicleAerodynamics.SupersonicBodyLoads at one Mach"""
    n = len(xs)
    dx = xs[1] - xs[0]
    radius = np.sqrt(area / np.pi)
    beta = np.sqrt(max(mach * mach - 1, 0))
    k = 1.1 * (1 - np.exp(-(mach - 1) / 0.5))
    decay = max(beta, 0.3)
    min_d = 0.1 * radius.max()
    d_a = area_change(area)
    out = np.zeros(n)
    carry = steepest = closing = 0.0
    for i in range(n):
        r_prev, r_next = radius[max(i - 1, 0)], radius[min(i + 1, n - 1)]
        slope = (r_next - r_prev) / ((1 if i in (0, n - 1) else 2) * dx)
        calibres = dx / max(2 * radius[i], min_d)
        load = d_a[i]
        if d_a[i] < 0:
            closing += calibres
            load *= 1 - np.exp(-closing / (0.4 * beta)) if beta > 0 else 1
        else:
            closing = 0
        taken = carry * (1 - np.exp(-calibres / decay))
        carry -= taken
        steepest = max(steepest, slope)
        w = np.clip(1 - slope / steepest, 0, 1) if steepest > 0 else 1
        load += taken * w ** 3
        carry += k * max(d_a[i], 0)
        out[i] = load
    return out


def supersonicBodyLift(out):
    fig, (a, b) = figure("Off", "Faster than sound only the nose lifts,\nand the tapered tail pushes down.",
                         "On", "Faster than sound the body behind the\nnose lifts too; the tail pushes down less.")
    n = 41
    xs = np.linspace(0.7, 9.3, n)
    cy = 2.6
    r = rocket_profile(xs, 0.7, 2.0, 7.2, 2.1, 0.55, 0.3)
    area = np.pi * r * r
    old = area_change(area)
    new = supersonic_loads(xs, area, 2.0)
    scale = 1.3 / max(old.max(), new.max())
    for ax in (a, b):
        side_body(ax, xs, r, cy)
        for k in range(5):
            x = 0.4 + 1.6 * k
            arrow(ax, (x, 0.35), (x + 0.7, 0.35 + 0.7 * np.tan(np.radians(8))), AIR, 1.0, 7)
        label(ax, 8.6, 4.9, "Mach 2", DIM, 9)
    loads(a, xs, old, cy + r, cy - r, scale, OLD)
    loads(b, xs, new, cy + r, cy - r, scale, NEW)
    label(a, 1.9, 4.6, "nose lifts", OLD, 8.5)
    label(a, 5.0, 3.6, "nothing here", OLD, 8.5)
    label(a, 8.25, 1.2, "tail pushes down", OLD, 8.5)
    label(b, 1.9, 4.6, "nose lifts", NEW, 8.5)
    label(b, 5.0, 4.15, "and the body\nbehind it", NEW, 8.5)
    label(b, 8.25, 1.2, "less download", NEW, 8.5)
    save(fig, out)


def intakeBodyLift(out):
    fig, (a, b) = figure("Off", "The body lifts on its skin less the\nintake's mouth: the nose lifts little.",
                         "On", "The air the intake swallows turns with\nthe body: the nose lifts more.")
    cy = 2.7
    xs = np.linspace(1.2, 9.2, 60)
    t = np.clip((xs - 1.2) / 2.0, 0, 1)
    r = 0.42 + (0.62 - 0.42) * (2 * t - t * t)
    r = np.where(xs > 7.6, 0.62 - (0.62 - 0.42) * (xs - 7.6) / 1.6, r)
    mouth = 0.31
    lip, grow = np.pi * 0.42 ** 2, np.pi * (0.62 ** 2 - 0.42 ** 2)
    scale = 1.5 / lip
    for ax in (a, b):
        side_body(ax, xs, r, cy)
        ax.add_patch(Rectangle((1.2, cy - mouth), 0.08, 2 * mouth, fc=PANEL, ec="none"))
        # the duct to the engine, and the engine
        ax.plot([1.25, 6.6], [cy + mouth, cy + 0.3], color=DIM, lw=1, ls="--")
        ax.plot([1.25, 6.6], [cy - mouth, cy - 0.3], color=DIM, lw=1, ls="--")
        ax.add_patch(Rectangle((6.6, cy - 0.32), 1.6, 0.64, fc="#5a636e", ec="none"))
        label(ax, 7.4, cy, "engine", INK, 7.5)
        label(ax, 4.0, cy, "duct", DIM, 7.5)
        # air from below at an angle, the captured part turned into the mouth
        for y0 in (-0.2, -0.07, 0.07, 0.2):
            px = np.linspace(0.15, 2.3, 40)
            # rising at 8 deg ahead of the mouth, turned along the duct in it
            py = cy + y0 - np.tan(np.radians(8)) * 0.3 * np.logaddexp(0, (1.1 - px) / 0.3)
            ax.plot(px, py, color=AIR, lw=1.0, alpha=0.8)
        for k in range(4):
            x = 2.6 + 1.6 * k
            arrow(ax, (x, 0.45), (x + 0.7, 0.45 + 0.7 * np.tan(np.radians(8))), AIR, 1.0, 7)
        # the nose's growth behind the lip lifts in both
        for x in (1.7, 2.2, 2.7):
            arrow(ax, (x, cy + np.interp(x, xs, r) + 0.05), (x, cy + np.interp(x, xs, r) + 0.45), OLD if ax is a else NEW,
                  1.6, 8)
    ring = (lip - np.pi * mouth ** 2) / lip
    arrow(a, (1.25, cy + 0.47), (1.25, cy + 0.47 + 1.5 * ring), OLD, 2.4, 12)
    arrow(b, (1.25, cy + 0.47), (1.25, cy + 0.47 + 1.5), NEW, 2.4, 12)
    label(a, 1.25, 4.5, "only the\nlip's ring", OLD, 8.5)
    label(b, 1.25, 5.0, "the whole\nmouth", NEW, 8.5)
    label(a, 4.8, 4.2, "the mouth's area left out", OLD, 8.5)
    label(b, 5.2, 4.3, "a little less\nstable in pitch", NEW, 8.5)
    save(fig, out)


def crossflowFiniteLength(out):
    fig, (a, b) = figure("Off", "A body at a steep angle is pushed as\nif it were an endless tube.",
                         "On", "The air slips round its ends: a body\n8 times as long as wide, 2/3 the push.")
    cy = 2.9
    xs = np.linspace(1.0, 9.0, 60)
    r = rocket_profile(xs, 1.0, 1.4, 9.0, 1.0, 0.5, 0.5)
    stations = np.linspace(2.3, 8.6, 8)
    for ax in (a, b):
        side_body(ax, xs, r, cy)
        for x in np.linspace(1.2, 8.8, 7):
            arrow(ax, (x - 0.35, 1.25), (x, 1.9), AIR, 1.0, 7)
        label(ax, 5.0, 0.7, "air from below at a steep angle", DIM, 8)
    for x0, x1 in ((0.15, 0.95), (9.05, 9.85)):
        a.plot([x0, x1], [cy + 0.5, cy + 0.5], color=OLD, lw=1.2, ls=":")
        a.plot([x0, x1], [cy - 0.5, cy - 0.5], color=OLD, lw=1.2, ls=":")
    for x in stations:
        arrow(a, (x, cy + 0.55), (x, cy + 0.55 + 1.35), OLD, 1.8, 9)
        arrow(b, (x, cy + 0.55), (x, cy + 0.55 + 1.35 * 0.66), NEW, 1.8, 9)
    label(a, 5.0, 5.1, "the full push all along", OLD, 9)
    label(b, 5.0, 4.75, "x 0.66", NEW, 10, bold=True)
    # the flow spilling round the ends
    for s, xe in ((-1, 1.0), (1, 9.0)):
        b.add_patch(Arc((xe, cy), 1.4, 1.6, theta1=90 if s < 0 else -90, theta2=270 if s < 0 else 90, color=AIR, lw=1.1,
                        alpha=0.8))
        arrow(b, (xe, cy + 0.8), (xe - s * 0.2, cy + 0.8), AIR, 1.1, 7)
    label(b, 5.0, 0.25, "(while the sideways flow is slower than sound)", DIM, 7.5)
    label(a, 5.0, 0.25, " ", DIM, 7.5)
    save(fig, out)


def crossflowFaceNormal(out):
    fig, (a, b) = figure("Off", "Air hitting the body pushes it along the\nair's path: sideways too when it slips.",
                         "On", "Fast and steep, a flat belly is pushed\nstraight off its face, not sideways.")
    cx, cy = 5.0, 2.9
    # a flat-bellied body seen from ahead (an orbiter's), its wings' stubs
    th = np.linspace(0, np.pi, 40)
    top = np.c_[cx + 1.3 * np.cos(th), cy + 0.1 + 0.9 * np.sin(th)]
    shape = np.r_[top, [[cx - 1.3, cy - 0.45], [cx + 1.3, cy - 0.45]]]
    slip = np.radians(28)
    d = np.array([np.sin(slip), np.cos(slip)])
    for ax in (a, b):
        for s in (-1, 1):
            ax.add_patch(Polygon([(cx + s * 1.2, cy - 0.45), (cx + s * 3.2, cy - 0.35), (cx + s * 3.2, cy - 0.28),
                                  (cx + s * 1.2, cy - 0.1)], closed=True, fc=BODY, ec="none"))
        ax.add_patch(Polygon(shape, closed=True, fc=BODY, ec=INK, lw=1.3))
        for k in range(5):
            p = np.array([cx - 2.6 + 1.0 * k, 0.55])
            arrow(ax, tuple(p), tuple(p + 0.9 * d), AIR, 1.0, 7)
        label(ax, 8.3, 0.75, "air from below\nand the side", DIM, 8)
    arrow(a, (cx, cy + 0.3), (cx + 1.8 * d[0], cy + 0.3 + 1.8 * d[1]), OLD, 2.6, 14)
    label(a, 7.9, 4.4, "pushed along\nthe air: sideways\ntoo", OLD, 8.5)
    b.plot([cx - 1.3, cx + 1.3], [cy - 0.55, cy - 0.55], color=NEW, lw=3.5, solid_capstyle="round")
    arrow(b, (cx, cy + 0.3), (cx, cy + 0.3 + 1.7), NEW, 2.6, 14)
    arrow(b, (cx + 0.9, cy + 0.9), (cx + 0.9 + 0.6 * d[0], cy + 0.9 + 0.6 * d[1]), NEW, 1.5, 9)
    label(b, 2.4, 4.4, "flat belly:\nstraight up", NEW, 8.5)
    label(b, 8.1, 4.4, "round top:\nalong the air", NEW, 8.5)
    save(fig, out)


def bodySectionAxes(out):
    fig, (a, b) = figure("Off", "The fin drags the tail sections' line\nup: they act as if tilted nose-down.",
                         "On", "Each section lines up with the body\nalone: the fin no longer tilts it.")
    cy, rad = 2.45, 0.6
    xs = np.linspace(0.3, 9.4, 50)
    r = np.where(xs < 7.6, rad, rad - (rad - 0.35) * (xs - 7.6) / 1.8)
    # the fin: its leading edge swept back from x 5.6 at the body's top, its trailing edge at 9.2
    fin_le = lambda h: 5.6 + 1.0 * h
    fin = [(5.6, cy + rad), (7.6, cy + rad + 2.0), (8.7, cy + rad + 2.0), (9.2, cy + 0.4)]
    sec = np.arange(3.0, 9.01, 0.5)
    rr = np.interp(sec, xs, r)
    body_area = np.pi * rr * rr
    fin_h = np.clip((sec - 5.6) / 1.0, 0, 2.0)
    fin_area = 0.18 * fin_h
    old_c = cy + fin_area * (rr + fin_h / 2) / (body_area + fin_area)
    for ax in (a, b):
        side_body(ax, xs, r, cy)
        ax.add_patch(Polygon(fin, closed=True, fc=BODY, ec="none"))
        label(ax, 8.2, cy + 1.6, "fin", INK, 8.5)
        for x in sec:
            ax.plot([x, x], [cy - 0.75, cy + 0.75], color="#5a636e", lw=0.7)
        label(ax, 0.3, 1.05, "each section's\nforward axis:", DIM, 8, ha="left")
    for ax, c, colour in ((a, old_c, OLD), (b, np.full_like(sec, cy), NEW)):
        ax.plot(sec, c, "o", color=colour, ms=4)
        for i in (2, 5, 8, 11):
            # the section's axis: its neighbours' centroid line, capped at 10 deg
            tilt = np.arctan2(c[i + 1] - c[i - 1], sec[i + 1] - sec[i - 1])
            tilt = np.clip(tilt, -np.radians(10), np.radians(10))
            L = 1.1
            arrow(ax, (sec[i] + 0.5 * L * np.cos(tilt), 1.05 + 0.5 * L * np.sin(tilt)),
                  (sec[i] - 0.5 * L * np.cos(tilt), 1.05 - 0.5 * L * np.sin(tilt)), colour, 1.8, 9)
    label(a, 3.7, 4.1, "centres pulled\nup by the fin", OLD, 8.5)
    label(a, 7.6, 0.35, "10 deg nose-down", OLD, 8.5)
    label(b, 3.7, 4.1, "the body's\nown centres", NEW, 8.5)
    label(b, 7.6, 0.35, "level", NEW, 8.5)
    save(fig, out)


def supersonicWakeDownwash(out):
    fig, (a, b) = figure("Off", "Faster than sound, a tail high above\nthe wing meets air the wing left alone.",
                         "On", "The wing's tip swirls turn the air down\nhigh above it too: the tail sees less.")
    alpha = 8.0
    wing_y, tail_y = 1.7, 4.3
    for ax, grad, colour in ((a, 0.02, OLD), (b, 0.25, NEW)):
        ax.add_patch(Rectangle((0.6, wing_y - 0.25), 8.4, 0.5, fc=BODY, ec="none"))
        ax.add_patch(Polygon([(7.2, wing_y + 0.25), (8.3, tail_y), (9.0, tail_y), (9.0, wing_y + 0.25)], closed=True,
                             fc=BODY, ec="none"))
        foil(ax, 2.6, wing_y, 2.6, 0.06)
        foil(ax, 7.9, tail_y + 0.05, 1.5, 0.06)
        xs = np.linspace(0.2, 9.8, 300)
        for y0 in (2.6, 3.3, 4.0):
            slope = np.full_like(xs, np.tan(np.radians(alpha)))
            # turned down behind the wing (drawn twice the size): near its plane in both, high above it only with the
            # wake's
            reach = 0.35 if grad < 0.1 else 3.0
            eps = np.radians(2 * alpha * 0.4) * np.exp(-abs(y0 - wing_y) / reach)
            slope = slope - np.clip((xs - 3.6) / 2.0, 0, 1) * np.tan(eps)
            ys = y0 + np.concatenate([[0], np.cumsum(slope[1:] * np.diff(xs))]) - 0.5
            ax.plot(xs, ys, color=AIR, lw=1.0, alpha=0.5)
        label(ax, 1.5, 4.9, "Mach 1.8", DIM, 9)
        seen = alpha * (1 - grad)
        s = np.radians(seen)
        arrow(ax, (7.7 - 1.5 * np.cos(s), tail_y + 0.05 - 1.5 * np.sin(s)), (7.75, tail_y + 0.08), colour, 2.2, 12)
        label(ax, 4.2, tail_y + 0.55, f"tail sees {seen:.1f} deg", colour, 10, bold=True)
        arrow(ax, (0.3, 0.3), (0.3 + 1.3 * np.cos(np.radians(alpha)), 0.3 + 1.3 * np.sin(np.radians(alpha))))
        label(ax, 2.4, 0.35, f"air at {alpha:.0f} deg", DIM, 8.5, ha="left")
    # the wing's trailing vortex, a coil running back from its tip
    t = np.linspace(0, 1, 400)
    vx = 5.2 + 4.4 * t + 0.12 * np.sin(2 * np.pi * 9 * t)
    vy = wing_y - 0.05 - 0.15 * t + 0.14 * np.cos(2 * np.pi * 9 * t)
    b.plot(vx, vy, color=NEW, lw=0.9, alpha=0.8)
    label(b, 6.9, wing_y - 0.6, "tip swirl", NEW, 8.5)
    save(fig, out)


def wing_outline(span_sag):
    """A front view's wing: from the body's side out to the tip, its tip span_sag lower (a sag: negative)"""
    y = np.linspace(0, 1, 30)
    return y, span_sag * y * y


def voxelize(ax, poly, cell, colour, alpha=0.35):
    """The cells of a grid whose centres are in poly: FAR's block model of it"""
    path = Path(poly)
    x0, y0 = poly.min(axis=0) - cell
    x1, y1 = poly.max(axis=0) + cell
    gx = np.arange(np.floor(x0 / cell) * cell, x1, cell)
    gy = np.arange(np.floor(y0 / cell) * cell, y1, cell)
    for x in gx:
        for y in gy:
            if path.contains_point((x + cell / 2, y + cell / 2)):
                ax.add_patch(Rectangle((x, y), cell, cell, fc=colour, ec=colour, lw=0.6, alpha=alpha))


def rigidVoxelPose(out):
    fig, (a, b) = figure("Off", "FAR's block model of the craft takes its\nshape as the joints flex at that moment.",
                         "On", "It takes each part where the craft was\nbuilt: the same model every time.")
    cx, cy = 5.0, 2.7

    def craft(sag):
        """The craft seen from ahead: a body, two wings (their tips sag lower), two canted fins"""
        parts = []
        th = np.linspace(0, 2 * np.pi, 40)
        parts.append(np.c_[cx + 0.6 * np.cos(th), cy + 0.6 * np.sin(th)])
        for s in (-1, 1):
            t = np.linspace(0, 1, 20)
            x = cx + s * (0.5 + 3.8 * t)
            yc = cy - 0.15 + sag * t * t
            parts.append(np.r_[np.c_[x, yc + 0.16 - 0.08 * t], np.c_[x[::-1], (yc - 0.16 + 0.08 * t)[::-1]]])
            # a fin on the wing, canted in: it tilts with the wing's sag
            root = np.array([cx + s * 2.2, cy - 0.15 + sag * (1.7 / 3.8) ** 2 + 0.1])
            lean = np.radians(15) * -s + s * np.arctan(2 * sag * 1.7 / 3.8 ** 2) * -1
            d = np.array([np.sin(lean), np.cos(lean)])
            nrm = np.array([d[1], -d[0]]) * 0.15
            parts.append(np.array([root - nrm, root + nrm, root + 1.3 * d + nrm * 0.5, root + 1.3 * d - nrm * 0.5]))
        return parts

    sag = -0.7
    for ax in (a, b):
        for p in craft(sag):
            ax.add_patch(Polygon(p, closed=True, fc="#7d8792", ec="none"))
        for s in (-1, 1):
            ax.plot([cx + s * 1.2, cx + s * 1.2], [cy - 0.3, 1.0], color="#7d8792", lw=2)
            ax.add_patch(Circle((cx + s * 1.2, 0.85), 0.2, fc="#7d8792", ec="none"))
        ax.plot([0.3, 9.7], [0.63, 0.63], color=DIM, lw=1)
        label(ax, 8.3, 0.33, "on the runway", DIM, 8)
    for ax, model, colour in ((a, craft(sag), OLD), (b, craft(0.0), NEW)):
        for p in model:
            voxelize(ax, p, 0.22, colour)
    label(a, 5.0, 4.9, "sagged on its gear: a little different\nfrom the model made in flight", OLD, 8.5)
    label(b, 5.0, 4.9, "as built, whatever the joints\nare doing", NEW, 8.5)
    label(a, 1.6, 0.33, "(sag exaggerated)", DIM, 7.5)
    label(b, 1.6, 0.33, "(sag exaggerated)", DIM, 7.5)
    save(fig, out)


def supersonicBodyStrip(out):
    fig, (a, b) = figure("Off", "Past Mach 1.4 the body between the\nwing roots stops lifting with the wing.",
                         "On", "The body between the wing roots lifts\nwith the wing at any speed.")
    cx = 5.0
    root_le, root_te, tip_te = 4.3, 2.6, 2.7
    for ax in (a, b):
        ax.add_patch(FancyBboxPatch((cx - 0.5, 2.3), 1.0, 2.9, fc=BODY, ec="none",
                                    boxstyle="round,pad=0,rounding_size=0.45"))
        for s in (-1, 1):
            ax.add_patch(Polygon([(cx + s * 0.5, root_le), (cx + s * 3.6, tip_te + 0.5), (cx + s * 3.6, tip_te),
                                  (cx + s * 0.5, root_te)], closed=True, fc=CRAFT, ec=INK, lw=1.0))
        label(ax, 0.3, 5.05, "seen from above", DIM, 7.5, ha="left")
        # the lift share of the strip against Mach
        x0, y0, w, h = 1.2, 0.5, 6.9, 1.15
        ax.plot([x0, x0 + w], [y0, y0], color=DIM, lw=0.8)
        ax.plot([x0, x0], [y0, y0 + h], color=DIM, lw=0.8)
        for m in (0, 1, 2, 3):
            label(ax, x0 + w * m / 3, y0 - 0.25, f"{m}", DIM, 7.5)
        label(ax, x0 + w + 0.35, y0, "Mach", DIM, 7.5, ha="left")
        label(ax, x0 - 0.1, y0 + h + 0.3, "the strip's lift", DIM, 7.5, ha="left")
    ms = np.linspace(0, 3, 200)
    f = np.clip((ms - 0.8) / 0.6, 0, 1)
    fade = 1 - f * f * (3 - 2 * f)
    x0, y0, w, h = 1.2, 0.5, 6.9, 1.15
    a.plot(x0 + w * ms / 3, y0 + h * fade, color=OLD, lw=2.2)
    b.plot(x0 + w * ms / 3, y0 + h * np.ones_like(ms), color=NEW, lw=2.2)
    strip = Rectangle((cx - 0.5, root_te), 1.0, root_le - root_te, fc="none", ec=OLD, lw=1.6, ls="--")
    a.add_patch(strip)
    b.add_patch(Rectangle((cx - 0.5, root_te), 1.0, root_le - root_te, fc=NEW, ec=NEW, lw=1.6, alpha=0.6))
    label(a, 8.1, 4.75, "Mach 2:\nno lift here", OLD, 8.5)
    label(b, 8.1, 4.75, "Mach 2: lifts\nwith the wing", NEW, 8.5)
    a.plot([7.0, cx + 0.55], [4.4, 3.7], color=OLD, lw=0.8)
    b.plot([7.0, cx + 0.55], [4.4, 3.7], color=NEW, lw=0.8)
    save(fig, out)


ALL = [slenderBodyLift, supersonicBodyStrip, supersonicBodyLift, intakeBodyLift, crossflowFiniteLength,
       crossflowFaceNormal, bodySectionAxes, supersonicWakeDownwash, rigidVoxelPose]
