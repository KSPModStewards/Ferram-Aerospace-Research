"""Wing model option illustrations: aerodynamic centre, control surfaces, supersonic lift and drag."""
from common import *
import numpy as np
from matplotlib.patches import Arc, Circle, Polygon, Rectangle

WING = "#3c444e"


def _rot(points, origin, angle):
    """Points turned about origin by angle (deg, positive clockwise: a trailing edge down with the air from the left)."""
    a = -np.radians(angle)
    c, s = np.cos(a), np.sin(a)
    p = np.asarray(points, float) - origin
    return np.c_[p[:, 0] * c - p[:, 1] * s, p[:, 0] * s + p[:, 1] * c] + origin


def _foil(ax, le, chord, angle=0.0, thickness=0.12, colour=INK):
    """A NACA 00xx section, its leading edge at le, turned by angle about it (positive: nose up)."""
    t = (1 - np.cos(np.linspace(0, np.pi, 60))) / 2
    y = 5 * thickness * (0.2969 * np.sqrt(t) - 0.126 * t - 0.3516 * t ** 2 + 0.2843 * t ** 3 - 0.1036 * t ** 4)
    pts = np.c_[np.concatenate([t, t[::-1]]) * chord + le[0], np.concatenate([y, -y[::-1]]) * chord + le[1]]
    ax.add_patch(Polygon(_rot(pts, np.asarray(le, float), angle), closed=True, fc=colour, ec="none"))


def _plate(ax, le, chord, angle, thickness=0.09, colour=INK):
    """A thin flat plate from le, its trailing edge angle degrees below (nose up)."""
    pts = [(le[0], le[1] + thickness / 2), (le[0] + chord, le[1] + thickness / 2),
           (le[0] + chord, le[1] - thickness / 2), (le[0], le[1] - thickness / 2)]
    ax.add_patch(Polygon(_rot(pts, np.asarray(le, float), angle), closed=True, fc=colour, ec="none"))


def _sweep_arc(ax, at, sweep, colour, radius=0.9, text=None, text_at=None):
    """The sweep angle at a leading-edge point: from the span direction (straight up) back to the edge (to the right)."""
    ax.add_patch(Arc(at, 2 * radius, 2 * radius, theta1=90 - sweep, theta2=90, color=colour, lw=1.2))
    ax.plot([at[0], at[0]], [at[1], at[1] + radius * 1.15], color=colour, lw=0.8, ls=":")
    if text:
        label(ax, *(text_at or (at[0] + radius * 0.55, at[1] + radius * 1.25)), text, colour, 9, bold=True)


def _air_left(ax, y, x0=0.25, length=0.8, n=1, dy=0.0):
    for i in range(n):
        arrow(ax, (x0, y + i * dy), (x0 + length, y + i * dy), AIR, 1.2, 8)


# ------------------------------------------------------------------------------------------------------------------


def datcomAerodynamicCenter(out):
    fig, (a, b) = figure("Off", "Every wing lifts at a quarter of its\nchord (40 % past Mach 1), any shape.",
                         "On", "Lift acts where the wing's shape puts it:\na delta's farther back, more stable.")
    y0, apex, cr, sweep = 0.95, 0.9, 5.7, 60.0
    semi = cr / np.tan(np.radians(sweep))
    te = apex + cr
    # the MAC of a delta: at a third of the semispan, two thirds of the root chord
    ym = y0 + semi / 3
    mac_le, mac = apex + cr / 3, 2 * cr / 3
    from_old = ((0.25, "o"), (0.40, "D"))
    # DATCOM 4.1.4.2-26 for this 60 deg delta (A 2.31, taper 0): 0.376 of the MAC below Mach 1, 0.50 (its area's
    # centroid, 2/3 of the root chord) above
    from_new = ((0.376, "o"), (0.50, "D"))
    for ax, marks, colour in ((a, from_old, OLD), (b, from_new, NEW)):
        ax.add_patch(Rectangle((0.15, y0 - 0.45), te + 0.6, 0.45, fc=BODY, ec="none"))
        label(ax, te + 0.15, y0 - 0.65, "body", DIM, 8)
        ax.add_patch(Polygon([(apex, y0), (te, y0), (te, y0 + semi)], closed=True, fc=WING, ec=INK, lw=1.0))
        ax.plot([mac_le, te], [ym, ym], color=DIM, lw=1.0, ls="--")
        label(ax, mac_le + mac * 0.68, ym - 0.4, "mean chord", DIM, 7.5)
        for frac, m in marks:
            x = mac_le + frac * mac
            ax.plot([x], [ym], marker=m, ms=8 if m == "o" else 7, color=colour, mec=PANEL, mew=1.0)
        arrow(ax, (0.2, 4.7), (1.2, 4.7))
        label(ax, 1.35, 4.7, "air", DIM, 8, ha="left")
        label(ax, apex + 2.4, y0 + semi * 0.82, f"{sweep:.0f} deg delta", DIM, 8)
        # legend at the right, clear of the wing
        lx = te + 0.35
        for i, ((frac, m), when) in enumerate(zip(marks, ("below Mach 1", "above Mach 1"))):
            yy = 4.6 - i * 1.0
            ax.plot([lx + 0.15], [yy], marker=m, ms=8 if m == "o" else 7, color=colour, mec=PANEL, mew=1.0)
            label(ax, lx + 0.45, yy + 0.14, f"{frac * 100:.0f} %", colour, 10, ha="left", bold=True)
            label(ax, lx + 0.45, yy - 0.24, when, DIM, 7.5, ha="left")
        label(ax, lx + 0.95, 2.55, "of the mean\nchord, back\nfrom its front", DIM, 7.5)
    label(b, 7.35 + 0.95, 1.6, "farther back:\nmore stable", NEW, 8.5)
    save(fig, out)


def combinedChordCenter(out):
    fig, (a, b) = figure("Off", "The wing and the control surface behind\nit each lift at their own quarter chord.",
                         "On", "Wing and control surface lift as one\nsection: all at its quarter chord.")
    y, w0, cw, gap, cf = 2.1, 1.0, 4.6, 0.12, 1.7
    f0 = w0 + cw + gap
    total = f0 + cf - w0
    unit = 2.6 / total          # the lift arrows' length per unit of chord
    for ax in (a, b):
        _foil(ax, (w0, y), cw, 0, 0.12)
        _foil(ax, (f0, y), cf, 0, 0.10, "#aeb6bf")
        arrow(ax, (0.2, 0.55), (0.2 + 1.2 * np.cos(np.radians(6)), 0.55 + 1.2 * np.sin(np.radians(6))))
        label(ax, 1.55, 0.6, "air", DIM, 8, ha="left")
        label(ax, w0 + cw / 2, y - 0.75, "wing", DIM, 8)
        label(ax, f0 + cf / 2, y - 0.75, "control\nsurface", DIM, 8)
    # off: each at its own quarter chord, its share of the lift
    for x0, c, name in ((w0, cw, "wing"), (f0, cf, "surface")):
        x = x0 + c / 4
        a.plot([x, x], [y - 0.35, y + 0.35], color=OLD, lw=0.8, ls=":")
        arrow(a, (x, y + 0.25), (x, y + 0.25 + unit * c), OLD, 2.2, 12)
    label(a, w0 + cw / 4 + 0.25, y + 0.25 + unit * cw + 0.25, "wing's lift", OLD, 8.5, ha="left")
    label(a, f0 + cf / 4, y + 0.25 + unit * cf + 0.35, "surface's lift,\nfar aft", OLD, 8.5)
    # on: both at the section's quarter chord, stacked
    x = w0 + total / 4
    b.plot([x, x], [y - 0.35, y + 0.35], color=NEW, lw=0.8, ls=":")
    arrow(b, (x, y + 0.25), (x, y + 0.25 + unit * cw), NEW, 2.2, 12)
    arrow(b, (x, y + 0.25 + unit * cw + 0.08), (x, y + 0.25 + unit * total), NEW, 2.2, 12)
    label(b, x + 0.3, y + 0.25 + unit * cw * 0.5, "wing's lift", NEW, 8.5, ha="left")
    label(b, x + 0.3, y + 0.25 + unit * (cw + cf / 2) + 0.05, "+ surface's", NEW, 8.5, ha="left")
    arrow(b, (w0, y + 0.55), (w0 + total, y + 0.55), DIM, 0.8, 6, "<|-|>")
    label(b, w0 + total * 0.72, y + 0.8, "one section's chord", DIM, 7.5)
    label(b, 6.6, 0.6, "(the lift from deflecting the\nsurface stays where it was)", DIM, 7.5)
    save(fig, out)


def _front_wings(ax, cx, cy, span_half, thick=0.12):
    for s in (-1, 1):
        ax.add_patch(Polygon([(cx, cy - thick), (cx + s * span_half, cy - thick * 0.4),
                              (cx + s * span_half, cy + thick * 0.4), (cx, cy + thick)], closed=True, fc=BODY, ec="none"))


def supersonicWingBody(out):
    fig, (a, b) = figure("Off", "Supersonic, the body beside a wing adds\nlittle or nothing to its lift.",
                         "On", "Air rising round the body lifts the wing\nroots, and the wings lift the body too.")
    cx, cy, r, half = 5.0, 2.4, 0.7, 4.4
    xs = [cx + s * d for s in (-1, 1) for d in np.linspace(r + 0.45, half - 0.35, 5)]
    for ax in (a, b):
        _front_wings(ax, cx, cy, half)
        ax.add_patch(Circle((cx, cy), r, fc=BODY, ec=INK, lw=1.3))
        for x in np.linspace(cx - 3.6, cx + 3.6, 7):
            arrow(ax, (x, 0.55), (x, 1.05), AIR, 1.0, 7)
        label(ax, cx, 0.28, "air from below (nose up), seen from ahead", DIM, 8)
    for x in xs:
        arrow(a, (x, cy + 0.2), (x, cy + 1.2), OLD, 1.8, 10)
    label(a, cx, cy + r + 0.35, "nothing", OLD, 8.5)
    label(a, cx, 4.95, "X-15, supersonic: 70 % of flight's lift", OLD, 8.5)
    # on: the body's upwash raises the lift near the roots (slender-body K_W(B)), the body carries some (K_B(W))
    for x in xs:
        d = abs(x - cx)
        boost = 1 + 0.45 * ((half - d) / (half - r)) ** 2
        arrow(b, (x, cy + 0.2), (x, cy + 0.2 + 1.0 * boost), NEW, 1.8, 10)
    for x in (cx - 0.35, cx + 0.35):
        arrow(b, (x, cy + r + 0.08), (x, cy + r + 0.08 + 0.8), NEW, 1.8, 10)
    for s in (-1, 1):
        # the crossflow speeding up round the body's sides: upwash at the roots
        b.add_patch(FancyArrowPatch((cx + s * 0.25, cy - r - 0.5), (cx + s * (r + 0.35), cy - 0.22),
                                    connectionstyle=f"arc3,rad={0.45 * s}", arrowstyle="-|>", mutation_scale=8,
                                    color=AIR, lw=1.3, shrinkA=0, shrinkB=0))
    label(b, cx - 2.75, cy - 0.75, "air rising\nround the body", AIR, 8)
    label(b, cx + 2.75, cy - 0.75, "more lift at the roots,\nand on the body", NEW, 8.5)
    label(b, cx, 4.95, "X-15, supersonic: 92 % of flight's lift", NEW, 8.5)
    save(fig, out)


def planformEdge(out):
    fig, (a, b) = figure("Off", "Supersonic, the wing lifts by the sweep\nof its own front edge.",
                         "On", "A flat chine ahead counts as wing: the\nedge from its start to the tip sets the lift.")
    y0, fus = 0.45, 0.32          # the centreline; the fuselage's half width
    root_y, tip_y = y0 + 1.3, y0 + 4.0
    root_le, tip_le = 4.6, 8.9
    tip_te, root_te = 9.5, 9.3
    nose, chine_x = 0.25, 1.0     # the nose; where the chine starts (on the centreline: the planform edge's root)
    own = np.degrees(np.arctan((tip_le - root_le) / (tip_y - root_y)))
    plan = np.degrees(np.arctan((tip_le - chine_x) / (tip_y - y0)))
    xs = np.linspace(nose, root_le, 60)
    side = y0 + fus * np.sqrt(np.clip((xs - nose) / 1.2, 0, 1))
    t = np.clip((xs - chine_x) / (root_le - chine_x), 0, 1)
    chine = np.maximum(side, y0 + fus + (root_y - y0 - fus) * t ** 0.9)
    for ax in (a, b):
        # the chine, the wing, the fuselage
        ax.add_patch(Polygon(np.r_[np.c_[xs, chine], [(tip_le, tip_y), (tip_te, tip_y), (root_te, root_y),
                                                      (root_te, y0 + fus)], np.c_[xs[::-1], side[::-1]]],
                             closed=True, fc=WING, ec="none"))
        ax.plot(np.r_[xs, [tip_le, tip_te, root_te]], np.r_[chine, [tip_y, tip_y, root_y]], color=INK, lw=1.0)
        ax.add_patch(Polygon(np.r_[np.c_[xs, side], [(9.8, y0 + fus), (9.8, y0)]], closed=True, fc=BODY, ec="none"))
        ax.plot([0.1, 9.9], [y0, y0], color=DIM, lw=0.8, ls="-.")
        label(ax, 7.0, y0 + fus / 2, "fuselage (half)", DIM, 7.5)
        label(ax, 3.6, y0 + fus + 0.33, "chine", DIM, 8)
        arrow(ax, (0.25, 4.95), (1.25, 4.95))
        label(ax, 1.4, 4.95, "air, past Mach 1", DIM, 8, ha="left")
    a.plot([root_le, tip_le], [root_y, tip_y], color=OLD, lw=3.0, solid_capstyle="round")
    _sweep_arc(a, (root_le, root_y), own, OLD, 1.1, f"{own:.0f} deg", (root_le - 0.15, root_y + 1.55))
    label(a, 8.1, 4.3, "the wing's own edge", OLD, 8.5, ha="right")
    b.plot([chine_x, tip_le], [y0, tip_y], color=NEW, lw=3.0, solid_capstyle="round")
    _sweep_arc(b, (chine_x, y0), plan, NEW, 1.5, f"{plan:.0f} deg", (chine_x + 0.25, y0 + 2.0))
    label(b, 8.0, 4.3, "chine and wing: one edge", NEW, 8.5, ha="right")
    save(fig, out)


def flatBodyWing(out):
    fig, (a, b) = figure("Off", "Supersonic, a wing on a wide, flat body\ngets the extra lift a round one gives.",
                         "On", "Wing and flat body lift together as one\nwide wing, without that extra.")
    cx, top, bw, bd, half = 5.0, 2.9, 2.6, 1.0, 4.5
    xs = [cx + s * d for s in (-1, 1) for d in np.linspace(bw / 2 + 0.4, half - 0.3, 4)]
    for ax in (a, b):
        ax.add_patch(Rectangle((cx - half, top - 0.05), 2 * half, 0.12, fc=BODY, ec="none"))
        ax.add_patch(Rectangle((cx - bw / 2, top - bd), bw, bd, fc=BODY, ec=INK, lw=1.3))
        for x in np.linspace(cx - 3.6, cx + 3.6, 7):
            arrow(ax, (x, 0.55), (x, 0.95), AIR, 1.0, 7)
        label(ax, cx, 0.25, "air from below, seen from ahead", DIM, 8)
        label(ax, cx, top - bd / 2, f"{bw / bd:.1f} x as wide\nas deep", DIM, 7.5)
    # off: the round body's factors, on a body of the box's width
    a.add_patch(Circle((cx, top - bd / 2), bw / 2, fc="none", ec=OLD, lw=1.2, ls="--"))
    for x in xs:
        d = abs(x - cx)
        boost = 1 + 0.5 * ((half - d) / (half - bw / 2)) ** 2
        arrow(a, (x, top + 0.15), (x, top + 0.15 + 0.85 * boost), OLD, 1.8, 10)
    for x in (cx - 0.7, cx, cx + 0.7):
        arrow(a, (x, top + 0.15), (x, top + 0.15 + 0.7), OLD, 1.8, 10)
    label(a, cx + 2.85, 1.55, "taken as a\nround body", OLD, 8.5)
    # on: one planform, its lift spread across
    for x in xs + [cx - 0.7, cx, cx + 0.7]:
        arrow(b, (x, top + 0.15), (x, top + 0.15 + 0.85), NEW, 1.8, 10)
    b.plot([cx - half, cx + half], [top + 1.25, top + 1.25], color=NEW, lw=0.8, ls="--")
    label(b, cx, top + 1.55, "one wide wing", NEW, 8.5)
    save(fig, out)


def newtonianDetachedWing(out):
    fig, (a, b) = figure("Off", "Very fast and steep, the wing is pushed\nas if its shock still hugged its edge.",
                         "On", "The shock stands off ahead: the air\nstrikes the underside, a smaller push.")
    alpha, chord = 40.0, 3.1
    le = np.array([3.7, 4.0])
    along = np.array([np.cos(np.radians(alpha)), -np.sin(np.radians(alpha))])
    normal = np.array([np.sin(np.radians(alpha)), np.cos(np.radians(alpha))])      # the lower face's push
    mid = le + along * chord / 2
    for ax in (a, b):
        for yy in (0.7, 1.5, 2.3, 3.1, 3.9):
            arrow(ax, (0.25, yy), (1.05, yy), AIR, 1.1, 7)
        label(ax, 0.65, 4.45, "air", DIM, 8)
        label(ax, 8.0, 4.95, f"wing at {alpha:.0f} deg", DIM, 8)
    # off: an attached oblique shock from the edge, the wedge's pressures (the orbiter's 2-D normal force 0.95 for its
    # data's 0.75 at Mach 20 and 40 deg)
    beta = np.radians(alpha + 12)
    a.plot([le[0], le[0] + 3.4 * np.cos(beta)], [le[1], le[1] - 3.4 * np.sin(beta)], color=INK, lw=1.6)
    label(a, 4.8, 1.3, "shock", DIM, 8)
    # on: a detached bow shock standing ahead of the edge, wrapped round the lower face
    th = np.linspace(-0.25, 1.3, 60)
    pts = np.c_[le[0] - 0.55 + 1.16 * th ** 2, le[1] + 0.6 - 2.6 * th]
    b.plot(pts[:, 0], pts[:, 1], color=INK, lw=1.6)
    label(b, pts[40, 0] - 0.75, pts[40, 1], "shock", DIM, 8)
    for ax, colour, push, word in ((a, OLD, 0.95 / 0.75, "1.27 x"), (b, NEW, 0.76 / 0.75, "1.01 x")):
        _plate(ax, le, chord, alpha)
        for f in np.linspace(0.12, 0.88, 5):
            p = le + along * chord * f - normal * 0.07
            arrow(ax, p - normal * 0.45 * push, p, colour, 1.3, 7)
        tail = mid + normal * 0.12
        arrow(ax, tail, tail + normal * 1.35 * push, colour, 2.4, 13)
        label(ax, 8.0, 1.25, f"push {word}\nthe Shuttle's\nmeasured", colour, 9, bold=True)
        label(ax, 8.0, 0.3, "(Mach 20)", DIM, 7.5)
    save(fig, out)


def supersonicPlateDrag(out):
    fig, (a, b) = figure("Off", "Fast, the wing still gets a forward pull\nfrom air curling round its front edge.",
                         "On", "Air meets the edge too fast to curl round\nit: the push stays square to the wing.")
    alpha, chord = 22.0, 3.6
    le = np.array([1.6, 3.3])
    along = np.array([np.cos(np.radians(alpha)), -np.sin(np.radians(alpha))])
    mid = le + along * chord * 0.5
    lift = 2.3
    # the X-15's wing at Mach 5.3 and 22 deg: linear theory's drag due to lift 0.11, the plate's (Cl tan a) 0.18
    for ax, colour, drag in ((a, OLD, 0.11 / 0.18 * np.tan(np.radians(alpha))), (b, NEW, np.tan(np.radians(alpha)))):
        for yy in (0.7, 1.4):
            arrow(ax, (0.25, yy), (1.05, yy), AIR, 1.1, 7)
        label(ax, 1.25, 1.05, "air", DIM, 8, ha="left")
        _plate(ax, le, chord, alpha)
        # the plate's normal, dotted
        n = np.array([np.sin(np.radians(alpha)), np.cos(np.radians(alpha))])
        ax.plot([mid[0], mid[0] + n[0] * lift * 1.15], [mid[1], mid[1] + n[1] * lift * 1.15], color=DIM, lw=0.8, ls=":")
        tip = mid + np.array([lift * drag, lift])
        arrow(ax, mid, tip, colour, 2.6, 14)
        # its parts: lift up, drag back
        ax.plot([mid[0], mid[0]], [mid[1], tip[1]], color=DIM, lw=0.8, ls="--")
        arrow(ax, (mid[0], 1.0), (mid[0] + lift * drag, 1.0), colour, 2.2, 11)
        label(ax, mid[0] + lift * drag + 0.15, 1.0, f"drag: {drag:.2f} of the lift", colour, 9, ha="left", bold=True)
        label(ax, 8.2, 2.5, "X-15 wing,\nMach 5.3, 22 deg", DIM, 7.5)
    arrow(a, le + along * 0.55, le - along * 0.6, OLD, 1.6, 9)
    label(a, le[0] - 0.55, le[1] + 0.55, "edge\npull", OLD, 8.5)
    label(a, mid[0] + 1.2, mid[1] + lift + 0.3, "leans forward", OLD, 8.5, ha="left")
    label(b, mid[0] + 1.6, mid[1] + lift + 0.3, "square to the wing", NEW, 8.5, ha="left")
    label(b, 1.0, le[1] + 0.6, "no pull", NEW, 8.5)
    save(fig, out)


def wingWaveDrag(out):
    fig, (a, b) = figure("Off", "Past Mach 1 every wing gets the same\nextra drag, thick or thin.",
                         "On", "The extra drag grows with thickness:\nthin wings slip through, thick ones pay.")
    chord, scale, mach = 3.0, 95.0, 2.0
    beta = np.sqrt(mach * mach - 1)
    mu = np.arcsin(1 / mach)
    rows = ((0.04, 3.75), (0.12, 1.45))
    for ax in (a, b):
        arrow(ax, (0.2, 4.95), (1.2, 4.95))
        label(ax, 1.35, 4.95, f"air at Mach {mach:.0f}", DIM, 8, ha="left")
        label(ax, 5.0 + 1.6, 4.95, "drag", DIM, 8)
        for tc, y in rows:
            _foil(ax, (0.6, y), chord, 0, tc)
            for x0 in (0.6, 0.6 + chord):
                for s in (-1, 1):
                    ln = 0.45 + 2.5 * tc
                    ax.plot([x0, x0 + ln * np.cos(mu)], [y, y + s * ln * np.sin(mu)], color=AIR, lw=0.9,
                            alpha=0.4 + 4 * tc)
            label(ax, 0.6 + chord / 2, y - 0.75, f"{tc * 100:.0f} % thick", DIM, 8)
    # off: DATCOM 4.1.5.1-C's increment, a 4.8 % thick section's, for any wing (a supersonic edge: 0.009216 / beta)
    for tc, y in rows:
        cd = 0.009216 / beta
        arrow(a, (4.7, y), (4.7 + scale * cd, y), OLD, 2.4, 12)
        label(a, 4.7 + scale * cd + 0.25, y, "the same", OLD, 9, ha="left")
    # on: linear theory's 4 (t/c)^2 / beta for the section's own thickness
    for tc, y in rows:
        cd = 4 * tc * tc / beta
        arrow(b, (4.7, y), (4.7 + scale * cd, y), NEW, 2.4, 12)
    label(b, 4.7 + scale * 4 * 0.04 ** 2 / beta + 0.25, rows[0][1], "a little", NEW, 9, ha="left")
    label(b, 4.7 + scale * 4 * 0.12 ** 2 / beta / 2, rows[1][1] + 0.4, "nine times as much", NEW, 9)
    save(fig, out)


def supersonicWingLift(out):
    fig, (a, b) = figure("Off", "Past Mach 1, each panel lifts by the\nsweep of its own middle line.",
                         "On", "Past Mach 1, every panel lifts by the\nsweep of the whole wing's front edge.")
    y0, apex, cr, sweep = 0.75, 0.7, 6.0, 60.0
    semi = cr / np.tan(np.radians(sweep))
    te = apex + cr
    cuts = np.linspace(0, semi, 4)

    def le_x(yy):
        return apex + yy * np.tan(np.radians(sweep))

    mid_sweep = np.degrees(np.arctan(np.tan(np.radians(sweep)) / 2))     # a strip of a delta: half the edge's tangent
    for ax in (a, b):
        ax.add_patch(Rectangle((0.15, y0 - 0.4), te + 0.4, 0.4, fc=BODY, ec="none"))
        label(ax, te + 0.15, y0 - 0.6, "body", DIM, 8)
        for y1, y2 in zip(cuts[:-1], cuts[1:]):
            ax.add_patch(Polygon([(le_x(y1), y0 + y1), (te, y0 + y1), (te, y0 + y2), (le_x(y2), y0 + y2)], closed=True,
                                 fc=WING, ec="#5a636e", lw=1.0))
        ax.add_patch(Polygon([(apex, y0), (te, y0), (te, y0 + semi)], closed=True, fc="none", ec=INK, lw=1.0))
        arrow(ax, (0.2, 4.8), (1.2, 4.8))
        label(ax, 1.35, 4.8, "air", DIM, 8, ha="left")
    for y1, y2 in zip(cuts[:-1], cuts[1:]):
        m1, m2 = (le_x(y1) + te) / 2, (le_x(y2) + te) / 2
        a.plot([m1, m2], [y0 + y1, y0 + y2], color=OLD, lw=2.4, ls=(0, (3, 1.5)))
    _sweep_arc(a, ((le_x(0) + te) / 2, y0), mid_sweep, OLD, 0.8)
    label(a, te + 1.45, 3.0, f"each panel's\nmiddle line:\n{mid_sweep:.0f} deg", OLD, 9, bold=True)
    b.plot([apex, te], [y0, y0 + semi], color=NEW, lw=3.0, solid_capstyle="round")
    _sweep_arc(b, (apex, y0), sweep, NEW, 1.0)
    label(b, te + 1.45, 3.0, f"the wing's\nfront edge:\n{sweep:.0f} deg", NEW, 9, bold=True)
    save(fig, out)


def linearFlapLift(out):
    fig, (a, b) = figure("Off", "A control surface's extra lift is scaled\ndown again by its angle: weak, weaker up.",
                         "On", "The extra lift grows in step with the\ndeflection, up or down alike.")
    alpha = np.radians(3.0)                     # the wing's angle of attack
    ox, oy, sx, sy = 5.2, 2.6, 0.17, 6.5        # the plot's origin and scales (per deg, per unit of lift)
    d = np.radians(np.linspace(-20, 20, 81))
    # the flap interaction's increment: off the deflection times sin of the surface's own angle again; on the
    # deflection's sine times cos of it (FARWingInteraction, FARWingAerodynamicModel.CalculateCoefficients)
    old = d * np.abs(np.sin(alpha + d))
    new = np.sin(d) * np.cos(alpha + d)
    for ax, curve, colour in ((a, old, OLD), (b, new, NEW)):
        ax.plot([ox - 20 * sx - 0.2, ox + 20 * sx + 0.2], [oy, oy], color=DIM, lw=0.9)
        ax.plot([ox, ox], [oy - 2.3, oy + 2.45], color=DIM, lw=0.9)
        label(ax, ox + 0.15, oy + 2.55, "more lift", DIM, 8, ha="left")
        label(ax, ox + 0.15, oy - 2.2, "less lift", DIM, 8, ha="left")
        ax.plot(ox + np.degrees(d) * sx, oy + curve * sy, color=colour, lw=2.6)
        for deg, word in ((-20, "surface\nup 20 deg"), (20, "surface\ndown 20 deg")):
            label(ax, ox + deg * sx, oy - 0.5 if deg > 0 else oy + 0.5, word, DIM, 7.5)
            # a small wing and surface, deflected
            lx = ox + deg * sx - 0.95
            ly = oy + (-1.45 if deg > 0 else 1.45)
            _foil(ax, (lx, ly), 1.3, 0, 0.12)
            _foil(ax, (lx + 1.36, ly), 0.6, deg, 0.10, colour)
        label(ax, 0.3, 4.95, "wing at 3 deg", DIM, 7.5, ha="left")
    label(a, ox + 2.3, oy + 1.25, "weak", OLD, 9, bold=True)
    label(a, ox - 2.0, oy - 1.05, "weaker", OLD, 9, bold=True)
    label(b, ox + 3.1, oy + 0.75, "in step", NEW, 9, bold=True)
    save(fig, out)


ALL = [datcomAerodynamicCenter, combinedChordCenter, supersonicWingBody, planformEdge, flatBodyWing,
       newtonianDetachedWing, supersonicPlateDrag, wingWaveDrag, supersonicWingLift, linearFlapLift]
