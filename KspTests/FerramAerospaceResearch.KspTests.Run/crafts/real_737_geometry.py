"""Reshape the 737-800 test crafts (real_aircraft.py's output) to Boeing's general arrangement: D6-58325-7 (737NG airport
planning) fig 2.2.5, its vector drawing measured at 0.013 m a pixel (its front view's span 34.31 m against 34.32 m).

    python real_737_geometry.py "Boeing 737-800 FAR.craft"
    python real_737_geometry.py "Boeing 737-800 HL FAR.craft"

Run once on a craft as real_aircraft.py writes it (it checks the old shape is there). The RP-1 source craft had:
- a fuselage 42.0 m long (real 38.0): the constant section ran to 31 m from the nose, where the real underside sweeps up
  from 26.5 m, and its tail cone tapered top and bottom to a point (the real top stays level to the tail, the cone ends
  in the APU exhaust about 1.1 m above the body's centre line)
- a flat (no dihedral, real ~6 deg), mid (real low: root chord ~1 m below the centre line), zero-incidence wing ~0.6 m
  aft at the root, its outer panel's sweep 2 deg short
- a fin of 11.7 m2, 4.6 m tall (real ~26 m2, 7.8 m), a flat tailplane (real ~7 deg dihedral), both ~2-4 m too far aft

Changes (s m aft of the nose, y m out from the centre line, h m above the cylinder's centre line):
- cylinder 27 -> 22.5 m (s 4 .. 26.5); tail cone s 26.5 .. 38.0, the drawing's sections as circles of the same area
  (radius sqrt(half width x half height), centred between top and bottom): its Bezier shape fitted to them
- wing: sheared forward (0.60 m at the root, 0.45 at the planform break, 0 at the tip: the drawing's edges within
  0.07 m), its root panel run inboard to y 1.35 (inside the body at the wing's height), lowered to h -0.95 at the root,
  6 deg dihedral, 1.8 deg incidence (leading edge up: the 737's unreliable-airspeed table holds CL 0.33 / 0.49 / 0.65 at
  1.0 / 2.5 / 3.5 deg pitch at M0.76 FL350, rounded to 0.5 deg; with B9's symmetric sections the craft at 0 deg needed
  3.6 deg for 0.49, at 1.2 deg 0.4 deg more than the table at each); B9 panel lengths stretched by 1/cos(dihedral)
  so the span stays 34.32 m
- engines moved with the wing (fore and aft) to y 4.83 (D6-58325-7)
- main gear 0.5 m forward with the wing
- tailplane: the drawing's planform (LE 36.8 deg, TE 17.5 deg), root h 1.25 at y 0.6, 7 deg dihedral, 10 % thick
- fin: the drawing's (LE 36 deg, TE 11 deg, root chord 5.3 m at h 1.8, tip at h 9.6), rudder along its trailing edge;
  no dorsal fin (~2.8 m2) (added in v2)
attPos0 / attRot0 of every part are recomputed from its parent's pose.

v2 (2026-12-03), after the first reshape (python real_737_geometry.py --v2 "<craft>" on a craft reshaped before v2):
- the body: the cylinder becomes a Spine from the nose tip to the tail cone (s 0 .. 26.5) with fig 2.2.5's nose sections
  (the -800 without winglets; its blue lines measured at 0.02648 m a pixel), and the separate nose cone goes (its top
  stood 0.9 m under the cylinder's: a step over the cockpit, and a blunt drooped nose)
- the dorsal fin: a triangle panel under the fin's leading edge (21 deg over the body to h 3.45, then the fin's 54 deg)
- the main gear: from the body's sides (rolled out 36 deg) to the wing roots' undersides at s 19.69, y 2.86 (fig 2.2.5:
  15.60 m behind the nose leg, 5.72 m track), upright, the wheels' bottom kept

v3 (2026-12-14), the HL craft's wing (python real_737_geometry.py --hl "Boeing 737-800 HL FAR.craft" [plain craft]):
- the wing 0.20 m aft, to the plain craft's leading edge (it stood that far ahead at every station; the plain craft's
  is the drawing's), and each flap's and aileron's trailing edge on the plain craft's (the outboard flaps had stopped
  0.1-0.17 m short of it, the ailerons 0.12 m past: a step between them)
- the spoiler strips go (B9 control surfaces chordwise between each wing panel and its flap): FAR linked each flap to
  the spoiler ahead of it, not to the wing, and so took its lift increment over the spoiler's area alone, and the inboard
  spoiler linked to nothing ahead; the 737's spoilers lie on the fixed wing's upper surface, over the flap cove
- each wing panel with a flap or an aileron on it runs aft to that surface's hinge (its slab widened, the leading edge
  kept), so the surface's nose lies in the panel's trailing edge as the outboard flap's did behind its spoiler; the tip
  panel closes the 0.17 m gap ahead of the aileron
- the outer panel and the tip panel split from it at the aileron take the one panel's taper again (each had kept its
  root 0.415 and tip 0.100 m: a fourfold step at the split), and each flap and aileron is as thick at its hinge as its
  panel there (the inboard flap had the outboard one's thickness, half its panel's); the elevators and the rudder too
- the main gear 0.30 m lower: its 2 m mount box ran from the inboard flap's hinge back through the flap's thin aft part
"""
import math
import re
import os
import sys

import numpy as np

# craftio and the planecraft helpers: the planecraft checkout, from PLANECRAFT
sys.path.insert(0, os.environ.get("PLANECRAFT", r"C:\Users\Matt\Downloads\ksp-claude\planecraft"))

NOSE_Z, CEN_Y = 25.125, 7.9          # craft z of the nose tip, craft y of the cylinder's axis

CYL, TAIL, FIN, FIN_TIP, RUDDER = ("proceduralTankLiquid_4293393876", "proceduralTankLiquid_4293462616",
                                   "B9.Aero.Wing.Procedural.TypeA_4293008232", "B9.Aero.Wing.Procedural.TypeA_4293008094",
                                   "B9.Aero.Wing.Procedural.TypeB_2857773597")
HT_MAIN = ("B9.Aero.Wing.Procedural.TypeA_4100000006", "B9.Aero.Wing.Procedural.TypeA_4100000007")
HT_TIP = ("B9.Aero.Wing.Procedural.TypeA_4100000008", "B9.Aero.Wing.Procedural.TypeA_4293451630")
ENGINES = ("FARTest.CFM56.7B26_4293067306", "FARTest.CFM56.7B26_4293066714")
MAIN_GEAR = ("KF-ALG-Medium_4293043840", "KF-ALG-Medium_4293042758")

WING_ROOT_Y, WING_ROOT_H, DIHEDRAL, INCIDENCE = 1.35, -0.95, 6.0, 1.8
HT_ROOT_Y, HT_ROOT_H, HT_DIHEDRAL = 0.6, 1.25, 7.0


# ---- quaternions (x, y, z, w), Hamilton products, as craftio
def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz])


def qinv(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def qrot(q, v):
    return qmul(qmul(q, np.array([*v, 0.0])), qinv(q))[:3]


def axis_angle(axis, deg):
    a = math.radians(deg) / 2
    ax = np.array(axis, float) / np.linalg.norm(axis)
    return np.array([*(ax * math.sin(a)), math.cos(a)])


def fmt(v):
    return ",".join("%.7g" % c for c in v)


# ---- craft text
class Part:
    def __init__(self, block):
        self.block = block
        self.id = re.search(r"(?m)^\tpart = (\S+)", block).group(1)
        self.pos = self.vec("pos")
        self.rot = self.vec("rot")

    def vec(self, key):
        return np.array([float(v) for v in re.search(r"(?m)^\t%s = (.*)$" % key, self.block).group(1).split(",")])

    def get(self, key, tabs=2):
        m = re.search(r"(?m)^%s%s = (.*)$" % ("\t" * tabs, re.escape(key)), self.block)
        return m.group(1) if m else None

    def num(self, key):
        return float(self.get(key))

    def set(self, key, value, tabs=2):
        pat = r"(?m)^%s%s = .*$" % ("\t" * tabs, re.escape(key))
        if not re.search(pat, self.block):
            raise KeyError("%s: %s" % (self.id, key))
        v = value if isinstance(value, str) else "%.7g" % value
        self.block = re.sub(pat, lambda m: "%s%s = %s" % ("\t" * tabs, key, v), self.block, count=1)

    def mod_span(self, module):
        m = re.search(r"(?m)^\tMODULE\n\t\{\n\t\tname = %s\n" % re.escape(module), self.block)
        return m.start(), self.block.index("\n\t}\n", m.start()) + 4

    def mod_num(self, module, key):
        a, b = self.mod_span(module)
        return float(re.search(r"(?m)^\t\t%s = (.*)$" % re.escape(key), self.block[a:b]).group(1))

    def mod_set(self, module, key, value):
        a, b = self.mod_span(module)
        v = value if isinstance(value, str) else "%.7g" % value
        sub, n = re.subn(r"(?m)^\t\t%s = .*$" % re.escape(key), lambda m: "\t\t%s = %s" % (key, v), self.block[a:b], count=1)
        assert n == 1, (self.id, module, key)
        self.block = self.block[:a] + sub + self.block[b:]

    def links(self):
        return re.findall(r"(?m)^\tlink = (\S+)", self.block)

    @property
    def s(self):
        return NOSE_Z - self.pos[2]

    def is_b9(self):
        return self.id.startswith("B9.Aero.Wing.Procedural.")

    def kind(self):
        return self.id.split(".")[-1].split("_")[0] if self.is_b9() else None


def rotate_about(parts, pivot, q):
    for p in parts:
        p.pos = pivot + qrot(q, p.pos - pivot)
        p.rot = qmul(q, p.rot)


# ---- fuselage
def bezier(t, p):
    t = np.asarray(t)[..., None]
    return (1 - t) ** 3 * p[0] + 3 * t * (1 - t) ** 2 * p[1] + 3 * t * t * (1 - t) * p[2] + t ** 3 * p[3]


def cone_profile(top, bot, length, off, sh, n=200):
    """ProceduralShapeBezierCone (bottom < top): axial (bottom -L/2 .. top +L/2), radius, centre offset"""
    lerp = lambda a, b, f: a + (b - a) * f
    p0, p3, o0, o3 = np.array([bot, -length / 2]), np.array([top, length / 2]), np.array([0, -length / 2]), np.array([2 * off, length / 2])
    p = [p0, np.array([lerp(p0[0], p3[0], sh[0]), lerp(p0[1], p3[1], sh[1])]),
         np.array([lerp(p0[0], p3[0], sh[2]), lerp(p0[1], p3[1], sh[3])]), p3]
    o = [o0, np.array([lerp(o0[0], o3[0], sh[0]), lerp(o0[1], o3[1], sh[1])]),
         np.array([lerp(o0[0], o3[0], sh[2]), lerp(o0[1], o3[1], sh[3])]), o3]
    t = np.linspace(0, 1, n)
    P, O = bezier(t, p), bezier(t, o)
    return P[:, 1], P[:, 0] / 2, O[:, 0] / 2


# D6-58325-7 fig 2.2.5 side and top views: per s, (top h, bottom h, half width); the APU exhaust's end at s 38.0
TAIL_DRAWING = [(26.5, 1.98, -1.90, 1.95), (28.0, 1.98, -1.75, 1.95), (30.0, 1.97, -1.50, 1.88), (31.0, 1.97, -1.32, 1.79),
                (32.0, 1.95, -1.12, 1.66), (33.0, 1.95, -0.89, 1.46), (34.0, 1.94, -0.64, 1.22), (35.0, 1.94, -0.35, 0.97),
                (36.0, 1.93, -0.03, 0.69), (37.0, 2.03, 0.32, 0.41)]
TAIL_S0, TAIL_S1, TAIL_END_R, TAIL_END_H = 26.5, 38.0, 0.33, 1.13


def fit_tail():
    """the cone's Bezier shape, end radius and end height fitted to the drawing's sections (and its exhaust end)"""
    s = np.array([r[0] for r in TAIL_DRAWING] + [TAIL_S1])
    hh = np.array([(r[1] - r[2]) / 2 for r in TAIL_DRAWING])
    rad = np.r_[np.minimum(np.sqrt(hh * np.array([r[3] for r in TAIL_DRAWING])), 1.88), TAIL_END_R]
    cen = np.r_[[(r[1] + r[2]) / 2 for r in TAIL_DRAWING], TAIL_END_H]
    cen[0] = 0.0
    length = TAIL_S1 - TAIL_S0

    def profile(x, n=400):
        sh, er, eh = np.clip(x[:4], 0.0, 1.0), max(x[4], 0.05), x[5]
        ax, r, o = cone_profile(3.76, 2 * er, length, eh, sh, n)
        ss = TAIL_S0 + length / 2 - ax       # top (wide) end forward
        k = np.argsort(ss)
        return np.interp(s, ss[k], r[k]), np.interp(s, ss[k], (eh - o)[k])

    def cost(x):
        ri, ci = profile(x)
        return np.sum((ri - rad) ** 2) + np.sum((ci - cen) ** 2)
    from scipy.optimize import minimize
    best = None
    g = np.linspace(0.0, 1.0, 6)
    for a in g:
        for b in g:
            for c in g:
                for d in g:
                    x0 = np.array([a, b, c, d, TAIL_END_R, TAIL_END_H])
                    e = cost(x0)
                    if best is None or e < best[0]:
                        best = (e, x0)
    res = minimize(cost, best[1], method="Nelder-Mead", options=dict(xatol=1e-5, fatol=1e-9, maxiter=8000))
    x = np.r_[np.clip(res.x[:4], 0.0, 1.0), res.x[4:]]
    ri, ci = profile(x)
    print("tail cone shape (%.4f, %.4f, %.4f, %.4f), end radius %.3f at h %+.3f, rms %.3f m" % (*x, math.sqrt(res.fun / (2 * len(s)))))
    for k in range(len(s)):
        print("  s %4.1f  r %.2f (drawing %.2f)  centre %+.2f (drawing %+.2f)" % (s[k], ri[k], rad[k], ci[k], cen[k]))
    return tuple(round(float(v), 4) for v in x[:4]), round(float(x[4]), 3), round(float(x[5]), 3)


def set_node(p, node, axial, off):
    p.block = re.sub(r"(?m)^(\tattN = %s,[^_]+_\d+_)([^\n]*)$" % node,
                     lambda m: m.group(1) + "0|%.7g|%.7g_0|%d|0_0|%.7g|%.7g_0|%d|0" % (
                         axial, off, 1 if axial > 0 else -1, axial, off, 1 if axial > 0 else -1), p.block)


def fuselage(P):
    cyl, tail = P[CYL], P[TAIL]
    CY, BC = "ProceduralShapeCylinder", "ProceduralShapeBezierCone"
    assert abs(cyl.mod_num(CY, "length") - 27.0) < 1e-3, "cylinder is not the old 27 m: already reshaped?"
    length = TAIL_S0 - 4.0
    cyl.mod_set(CY, "length", length)
    cyl.pos = np.array([cyl.pos[0], CEN_Y, NOSE_Z - (4.0 + length / 2)])
    set_node(cyl, "top", length / 2, 0)
    set_node(cyl, "bottom", -length / 2, 0)
    sh, end_r, end_h = fit_tail()
    tl = TAIL_S1 - TAIL_S0
    tail.mod_set(BC, "selectedShape", "Custom")
    tail.mod_set(BC, "bottomDiameter", 2 * end_r)
    tail.mod_set(BC, "length", tl)
    tail.mod_set(BC, "offset", end_h)
    tail.mod_set(BC, "shapePoints", "(%g, %g, %g, %g)" % sh)
    tail.pos = np.array([tail.pos[0], CEN_Y + end_h, NOSE_Z - (TAIL_S0 + tl / 2)])
    set_node(tail, "top", tl / 2, end_h)
    set_node(tail, "bottom", -tl / 2, 0)


# ---- wing
SHEAR = [(1.88, -0.60), (6.2, -0.45), (17.16, 0.0)]      # (y, ds): the planform moved forward by -ds


def shear(y):
    ys, ds = zip(*SHEAR)
    return float(np.interp(abs(y), ys, ds))


def shear_slope(y):
    ys, ds = zip(*SHEAR)
    i = min(max(np.searchsorted(ys, abs(y)) - 1, 0), len(ys) - 2)
    return (ds[i + 1] - ds[i]) / (ys[i + 1] - ys[i])


def descendants(P, root_ids):
    out, todo = [], list(root_ids)
    while todo:
        pid = todo.pop()
        out.append(pid)
        todo += P[pid].links()
    return out


def wing(P):
    # the wing: B9 parts ahead of the tail on the body and everything on them, engines aside
    on_body = [pid for pid in P[CYL].links() if P[pid].is_b9() and P[pid].s < 30]
    ids = [pid for pid in descendants(P, on_body) if pid not in ENGINES]
    parts = [P[i] for i in ids]
    for p in parts:
        if p.kind() == "TypeA" and abs(abs(p.pos[0]) - 1.88) < 1e-3:
            assert abs(p.pos[1] - CEN_Y) < 1e-3, "wing root %s not on the centre line: already reshaped?" % p.id
    # 1. shear (flat, in place): root-origin panels (TypeA, TypeC) move with the shear at their root and their tip
    # offset takes the difference; control surfaces (TypeB, origin mid-span on the hinge) move and turn with it
    for p in parts:
        side = 1 if p.pos[0] > 0 else -1
        y0 = abs(p.pos[0])
        if p.kind() in ("TypeA", "TypeC"):
            ya, yb = y0, y0 + p.num("sharedBaseLength")
            p.set("sharedBaseOffsetTip", p.num("sharedBaseOffsetTip") + shear(yb) - shear(ya))
            p.pos = p.pos + np.array([0, 0, -shear(ya)])
        else:
            p.pos = p.pos + np.array([0, 0, -shear(y0)])
            q = axis_angle((0, 1, 0), side * math.degrees(math.atan(shear_slope(y0))))
            p.rot = qmul(q, p.rot)
    # 2. the root panels run inboard to WING_ROOT_Y, their edges and thickness extrapolated
    for p in parts:
        if p.kind() == "TypeA" and abs(abs(p.pos[0]) - 1.88) < 1e-3:
            side = 1 if p.pos[0] > 0 else -1
            L, d = p.num("sharedBaseLength"), 1.88 - WING_ROOT_Y
            for root, tip in (("sharedBaseWidthRoot", "sharedBaseWidthTip"), ("sharedBaseThicknessRoot", "sharedBaseThicknessTip"),
                              ("sharedEdgeWidthLeadingRoot", "sharedEdgeWidthLeadingTip"),
                              ("sharedEdgeWidthTrailingRoot", "sharedEdgeWidthTrailingTip")):
                a, b = p.num(root), p.num(tip)
                p.set(root, a + (a - b) / L * d)
            off = p.num("sharedBaseOffsetTip")
            p.set("sharedBaseOffsetTip", off * (L + d) / L)
            p.set("sharedBaseLength", L + d)
            p.pos = np.array([side * WING_ROOT_Y, p.pos[1], p.pos[2] + off * d / L])
    # 3. stretched spanwise by 1/cos(dihedral), lowered, turned up about each root, set at its incidence
    c = math.cos(math.radians(DIHEDRAL))
    for p in parts:
        side = 1 if p.pos[0] > 0 else -1
        p.set("sharedBaseLength", p.num("sharedBaseLength") / c)
        p.pos = np.array([side * (WING_ROOT_Y + (abs(p.pos[0]) - WING_ROOT_Y) / c), p.pos[1] + WING_ROOT_H, p.pos[2]])
    for side in (1, -1):
        rotate_about([p for p in parts if np.sign(p.pos[0]) == side], np.array([side * WING_ROOT_Y, CEN_Y + WING_ROOT_H, 0]),
                     axis_angle((0, 0, 1), side * DIHEDRAL))
    root = [p for p in parts if p.kind() == "TypeA" and abs(abs(p.pos[0]) - WING_ROOT_Y) < 1e-3][0]
    le = NOSE_Z - (root.pos[2] + root.num("sharedBaseWidthRoot") / 2 + root.num("sharedEdgeWidthLeadingRoot"))
    te = NOSE_Z - (root.pos[2] - root.num("sharedBaseWidthRoot") / 2 - root.num("sharedEdgeWidthTrailingRoot"))
    pivot = np.array([0, CEN_Y + WING_ROOT_H, NOSE_Z - (le + 0.25 * (te - le))])
    rotate_about(parts, pivot, axis_angle((1, 0, 0), -INCIDENCE))
    # engines: with the wing fore and aft, out to y 4.83
    for e in ENGINES:
        p = P[e]
        p.pos = np.array([np.sign(p.pos[0]) * 4.83, p.pos[1], p.pos[2] - shear(p.pos[0])])
    for g in MAIN_GEAR:
        P[g].pos = P[g].pos + np.array([0, 0, 0.5])


# ---- tail surfaces
def edges_scaled(p, full_root, full_tip):
    """the panel's edge widths scaled to new full chords; returns the slab widths"""
    fr = p.num("sharedBaseWidthRoot") + p.num("sharedEdgeWidthLeadingRoot") + p.num("sharedEdgeWidthTrailingRoot")
    ft = p.num("sharedBaseWidthTip") + p.num("sharedEdgeWidthLeadingTip") + p.num("sharedEdgeWidthTrailingTip")
    wl = (p.num("sharedEdgeWidthLeadingRoot") * full_root / fr, p.num("sharedEdgeWidthLeadingTip") * full_tip / ft)
    wt = (p.num("sharedEdgeWidthTrailingRoot") * full_root / fr, p.num("sharedEdgeWidthTrailingTip") * full_tip / ft)
    p.set("sharedEdgeWidthLeadingRoot", wl[0]); p.set("sharedEdgeWidthLeadingTip", wl[1])
    p.set("sharedEdgeWidthTrailingRoot", wt[0]); p.set("sharedEdgeWidthTrailingTip", wt[1])
    return wl, wt


def panel(p, le_r, te_r, le_t, te_t, length, thick=None):
    """a root-origin B9 panel (TypeA / TypeC) between the given leading and trailing edges (s at its root and tip),
    its edge widths kept in proportion; sets its parameters and returns its root slab centre's s"""
    wl, wt = edges_scaled(p, te_r - le_r, te_t - le_t)
    ca, cb = te_r - le_r - wl[0] - wt[0], te_t - le_t - wl[1] - wt[1]
    sr, st = le_r + wl[0] + ca / 2, le_t + wl[1] + cb / 2
    p.set("sharedBaseWidthRoot", ca); p.set("sharedBaseWidthTip", max(cb, 0.02))
    p.set("sharedBaseOffsetRoot", 0.0); p.set("sharedBaseOffsetTip", st - sr)
    p.set("sharedBaseLength", length)
    if thick:
        p.set("sharedBaseThicknessRoot", thick[0]); p.set("sharedBaseThicknessTip", thick[1])
    return sr


def aft_of_hinge(p):
    """how far a trailing surface reaches behind its hinge: a TypeC panel's whole chord, a TypeB's base and trailing edge"""
    if p.kind() == "TypeB":
        return max(p.num("sharedBaseWidthRoot"), p.num("sharedBaseWidthTip")) + p.num("sharedEdgeWidthTrailingRoot")
    return p.num("sharedBaseWidthRoot") + p.num("sharedEdgeWidthLeadingRoot") + p.num("sharedEdgeWidthTrailingRoot")


def on_hinge(p, base_rot, y0, y1, hinge, stretch, side=1, x0=0.0):
    """a TypeB along the hinge hinge(y) from y0 to y1 (its span stretched by 1/stretch), flat, origin mid-span"""
    dy = (y1 - y0) / stretch
    ds = hinge(y1) - hinge(y0)
    slope = ds / dy
    theta = math.degrees(math.atan(slope))
    p.set("sharedBaseLength", math.hypot(dy, ds))
    p.set("sharedBaseOffsetRoot", slope)
    p.set("sharedBaseOffsetTip", slope)
    p.rot = qmul(base_rot, axis_angle((0, 0, 1), -theta))
    return dy, (hinge(y0) + hinge(y1)) / 2


def htail(P):
    # D6-58325-7 top view: leading edge s 34.27 at y 2.0, 38.01 at 7.0; trailing edge 37.76 / 39.34; tip y 7.18
    le = lambda y: 34.27 + (38.01 - 34.27) / 5.0 * (y - 2.0)
    te = lambda y: 37.76 + (39.34 - 37.76) / 5.0 * (y - 2.0)
    y0, y1, y2, elev = HT_ROOT_Y, 6.9, 7.18, 0.85
    c = math.cos(math.radians(HT_DIHEDRAL))
    for main_id, tip_id in zip(HT_MAIN, HT_TIP):
        main = P[main_id]
        side = 1 if main.pos[0] > 0 else -1
        assert abs(main.pos[1] - CEN_Y - 1.4) < 1e-3, "tailplane already reshaped?"
        elev_p = [P[i] for i in main.links() if "TypeC" in i or "TypeB" in i][0]
        elev = aft_of_hinge(elev_p)
        tip = P[tip_id]
        base_rot = main.rot.copy()
        sr = panel(main, le(y0), te(y0) - elev, le(y1), te(y1) - elev, (y1 - y0) / c, (0.35, 0.12))
        main.pos = np.array([side * y0, CEN_Y + HT_ROOT_H, NOSE_Z - sr])
        if elev_p.kind() == "TypeB":
            dy, sm = on_hinge(elev_p, base_rot, y0, y1, lambda y: te(y) - elev, c)
            elev_p.pos = np.array([side * (y0 + dy / 2), CEN_Y + HT_ROOT_H, NOSE_Z - sm])
        else:
            sr = panel(elev_p, te(y0) - elev, te(y0), te(y1) - elev, te(y1), (y1 - y0) / c)
            elev_p.pos = np.array([side * y0, CEN_Y + HT_ROOT_H, NOSE_Z - sr])
        sr = panel(tip, le(y1), te(y1), 38.14, te(y2), (y2 - y1) / c, (0.12, 0.10))
        tip.pos = np.array([side * (y0 + (y1 - y0) / c), CEN_Y + HT_ROOT_H, NOSE_Z - sr])
        rotate_about([main, elev_p, tip], np.array([side * y0, CEN_Y + HT_ROOT_H, 0]), axis_angle((0, 0, 1), side * HT_DIHEDRAL))


def fin(P):
    # D6-58325-7 side view: leading edge s 33.00 at h 3.65, 37.17 at 9.40; trailing edge 37.05 at 2.15, 38.49 at 9.40
    le = lambda h: 33.00 + (37.17 - 33.00) / 5.75 * (h - 3.65)
    te = lambda h: 37.05 + (38.49 - 37.05) / 7.25 * (h - 2.15)
    h0, h1, h2 = 1.8, 9.0, 9.6
    f, tip, rud = P[FIN], P[FIN_TIP], P[RUDDER]
    assert abs(f.num("sharedBaseLength") - 4.3599) < 1e-3, "fin already reshaped?"
    # the rudder's depth along the old one's: its edges (B9 control surface) as they were
    depth = aft_of_hinge(rud)
    hinge = lambda h: te(h) - depth
    q_fin = np.array([0.5, 0.5, 0.5, 0.5])      # local x up, y forward
    sr = panel(f, le(h0), hinge(h0), le(h1), hinge(h1), h1 - h0, (0.45, 0.15))
    f.pos, f.rot = np.array([0.0, CEN_Y + h0, NOSE_Z - sr]), q_fin
    sr = panel(tip, le(h1), te(h1), le(h2) + 0.05, te(h2), h2 - h1, (0.15, 0.10))
    tip.pos, tip.rot = np.array([0.0, CEN_Y + h1, NOSE_Z - sr]), q_fin
    dh, sm = on_hinge(rud, q_fin, h0, h1, hinge, 1.0)
    rud.pos = np.array([0.0, CEN_Y + h0 + dh / 2, NOSE_Z - sm])


# ---- v2: the body a Spine to the nose, the dorsal fin, the main gear on the wing
NOSE = "proceduralTankLiquid_4293037716"
ROOT = "probeCoreOcto2_4293196718"
WING_ROOTS = {1: "B9.Aero.Wing.Procedural.TypeA_4100000002", -1: "B9.Aero.Wing.Procedural.TypeA_4100000003"}
DORSAL = "B9.Aero.Wing.Procedural.TypeA_4100000020"

# D6-58325-7 fig 2.2.5 (the -800 without winglets) side and top views, its blue lines alone, 0.02648 m a pixel at 300 dpi
# (the front view's span 34.32 m): per s, the top and bottom h about the constant section's centre and the half width.
# The drawing's constant section reads 3.97 x 3.89 m (line widths): scaled to the craft's 3.76 m circle
NOSE_DRAWING = [(0.0, -0.450, -0.636, 0.040), (0.1, -0.185, -0.874, 0.199), (0.2, -0.079, -0.980, 0.331),
                (0.3, -0.026, -1.033, 0.384), (0.5, 0.106, -1.165, 0.516), (0.7, 0.212, -1.271, 0.596),
                (1.0, 0.397, -1.404, 0.755), (1.25, 0.530, -1.509, 0.887), (1.5, 0.768, -1.615, 0.967),
                (1.75, 0.927, -1.695, 1.046), (2.0, 1.086, -1.774, 1.152), (2.5, 1.324, -1.907, 1.311),
                (3.0, 1.483, -1.960, 1.443), (3.5, 1.589, -1.986, 1.549), (4.0, 1.668, -1.986, 1.655),
                (5.0, 1.774, -1.986, 1.840), (6.0, 1.880, -1.986, 1.893), (7.0, 1.933, -1.986, 1.920),
                (8.0, 1.986, -1.986, 1.946)]
NOSE_KV, NOSE_KH = 1.88 / 1.986, 1.88 / 1.946


def spine_nodes(length):
    """SPINE_NODE blocks, position 0 the aft end (s TAIL_S0) and 1 the nose tip; offsetV + is down (the part's local z
    is the craft's -y), as the Concorde's"""
    rows = [(TAIL_S0, 1.88, -1.88, 1.88)] + [(s, t * NOSE_KV, b * NOSE_KV, w * NOSE_KH) for s, t, b, w in reversed(NOSE_DRAWING)]
    out = []
    for s, t, b, w in rows:
        out.append("\t\tSPINE_NODE\n\t\t{\n\t\t\tposition = %.7g\n\t\t\tsizeH = %.7g\n\t\t\tsizeV = %.7g\n\t\t\toffsetV = %.7g\n"
                   "\t\t\toffsetH = 0\n\t\t\ttiltV = 0\n\t\t\ttiltH = 0\n\t\t\tprofile = Ellipse\n\t\t\tslopeAbove = Linear\n\t\t}\n"
                   % (1 - s / length, 2 * w, t - b, -(t + b) / 2))
    return "".join(out), -(rows[-1][1] + rows[-1][2]) / 2


def nose(P, order):
    """the body's cylinder a Spine from the nose tip to the tail cone (fig 2.2.5's nose sections), the separate nose cone
    (a Bezier cone whose top stood 0.9 m under the cylinder's: a step over the cockpit) gone"""
    cyl = P[CYL]
    assert NOSE in P and re.search(r"(?m)^\t\tshapeName = Cylinder$", cyl.block), "nose already reshaped?"
    length = TAIL_S0
    nodes, tip_off = spine_nodes(length)
    cyl.block = re.sub(r"(?m)^\t\tshapeName = Cylinder$", "\t\tshapeName = Spine", cyl.block, count=1)
    cyl.mod_set("ProceduralShapeCylinder", "isEnabled", "False")
    a, b = cyl.mod_span("ProceduralShapeSpine")
    mod = cyl.block[a:b]
    mod = re.sub(r"(?m)^\t\tisEnabled = .*$", "\t\tisEnabled = True", mod, count=1)
    mod = re.sub(r"(?m)^\t\tlength = .*$", "\t\tlength = %.7g" % length, mod, count=1)
    i0, i1 = mod.index("\t\tSPINE_NODE\n"), mod.index("\t\tUPGRADESAPPLIED")
    cyl.block = cyl.block[:a] + mod[:i0] + nodes + mod[i1:] + cyl.block[b:]
    cyl.pos = np.array([cyl.pos[0], CEN_Y, NOSE_Z - length / 2])
    set_node(cyl, "top", length / 2, tip_off)
    set_node(cyl, "bottom", -length / 2, 0)
    root = P[ROOT]
    root.block = re.sub(r"(?m)^\tlink = %s\n" % NOSE, "", root.block)
    root.block = re.sub(r"(?m)^\tattN = top,[^\n]*%s[^\n]*\n" % NOSE.split("_")[1], "", root.block)
    del P[NOSE]
    order.remove(NOSE)


def dorsal(P, order):
    """the dorsal fin (fig 2.2.5 side view: its leading edge from s 28.94 at h 2.0 to the fin's at h 3.45, s 32.86, 21 deg
    over the body against the fin's 54): a triangle panel from the fin's root (h 1.8) to there, its trailing edge on the
    fin's leading edge, a TypeA cloned from the fin's tip on the tail cone"""
    assert DORSAL not in P, "dorsal fin already there"
    fin_le = lambda h: 33.00 + (37.17 - 33.00) / 5.75 * (h - 3.65)
    h0, hk = 1.8, 3.45
    le0 = 28.94 + (h0 - 2.0) * (32.86 - 28.94) / (hk - 2.0)
    tmpl = P[FIN_TIP]
    blk = tmpl.block.replace(FIN_TIP, DORSAL)
    blk = re.sub(r"(?m)^\tpersistentId = .*$", "\tpersistentId = 4100000020", blk, count=1)
    blk = re.sub(r"(?m)^\tsrfN = .*$", "\tsrfN = srfAttach,%s,Mesh_Collider_0,0|0|0,-1|0|0,0|0|0" % TAIL, blk, count=1)
    d = Part(blk)
    sr = panel(d, le0, fin_le(h0), fin_le(hk), fin_le(hk), hk - h0, (0.30, 0.10))
    d.pos, d.rot = np.array([0.0, CEN_Y + h0, NOSE_Z - sr]), np.array([0.5, 0.5, 0.5, 0.5])
    P[DORSAL] = d
    order.insert(order.index(FIN_TIP) + 1, DORSAL)
    add_link(P[TAIL], DORSAL)


MAIN_GEAR_S, MAIN_GEAR_Y, MAIN_GEAR_EXT = 19.69, 2.86, 0.31


def gear_on_wing(P):
    """the main legs from the body's sides (rolled 36 deg out) to the wing's underside: fig 2.2.5's 15.60 m behind the nose
    leg (s 4.09) and 5.72 m track, upright, each on its root panel; the root panel's underside there is ~h -1.27 (the wing
    lowered to h -0.95 at y 1.35, 6 deg dihedral, 1.8 deg incidence about the root's quarter chord, ~0.74 m thick), so
    KF's medium leg (drop 1.63 + 0.75 x extension m, upright) takes extension 0.31 to keep the wheels' bottom where the
    rolled legs had it (craft y ~4.77)"""
    cyl = P[CYL]
    for g in MAIN_GEAR:
        p = P[g]
        assert abs(p.pos[0]) < 1.5, "main gear already on the wing?"
        side = 1 if p.pos[0] > 0 else -1
        y_under = CEN_Y + WING_ROOT_H + (MAIN_GEAR_Y - WING_ROOT_Y) * math.tan(math.radians(DIHEDRAL)) \
            - (MAIN_GEAR_S - 16.31) * math.tan(math.radians(INCIDENCE)) - 0.37
        p.pos = np.array([side * MAIN_GEAR_Y, y_under, NOSE_Z - MAIN_GEAR_S])
        p.rot = np.array([0.0, 0.0, 0.0, 1.0])
        parent = WING_ROOTS[side]
        p.block = re.sub(r"(?m)^\tsrfN = .*$", "\tsrfN = srfAttach,%s,section,0|0|0,0|1|0,0|0|0" % parent, p.block, count=1)
        p.mod_set("KSPWheelAdjustableGear", "strutExtension", MAIN_GEAR_EXT)
        p.mod_set("KSPWheelAdjustableGear", "wheelRotation", 0.0)
        p.mod_set("KSPWheelAdjustableGear", "strutRotation", 0.0)
        cyl.block = re.sub(r"(?m)^\tlink = %s\n" % re.escape(g), "", cyl.block)
        add_link(P[parent], g)


def add_link(p, child):
    """a link line after the part's last one (KSP writes them after modSize, before sym / attN / srfN)"""
    links = list(re.finditer(r"(?m)^\tlink = .*\n", p.block))
    at = links[-1].end() if links else re.search(r"(?m)^\tmodSize = .*\n", p.block).end()
    p.block = p.block[:at] + "\tlink = %s\n" % child + p.block[at:]


# ---- attachments
def reattach(P, order):
    parent = {c: pid for pid in order for c in P[pid].links()}
    for pid in order:
        p = P[pid]
        p.set("pos", fmt(p.pos), tabs=1)
        p.set("rot", fmt(p.rot / np.linalg.norm(p.rot)), tabs=1)
        if pid in parent:
            pp = P[parent[pid]]
            p.set("attPos0", fmt(qrot(qinv(pp.rot), p.pos - pp.pos)), tabs=1)
            p.set("attRot0", fmt(qmul(qinv(pp.rot), p.rot)), tabs=1)


# ---- v3: the HL craft's trailing edge
SPOILERS = ("B9.Aero.Wing.Procedural.TypeB_4173780003", "B9.Aero.Wing.Procedural.TypeB_4173780004",
            "B9.Aero.Wing.Procedural.TypeB_4173780007", "B9.Aero.Wing.Procedural.TypeB_4173780008")


def local_axes(p):
    return qrot(p.rot, (1, 0, 0)), qrot(p.rot, (0, 1, 0))


def extend_to_hinge(panel_p, surf):
    """a root-origin panel's trailing edge run aft to the hinge line of the control surface on it (origin mid-span on
    the hinge, along its local x): the slab widened at root and tip to the hinge, its trailing-edge strip folded in (B9's
    collider is the slab alone: FAR's rays from a surface behind a 1 m strip, the inboard panel's, ran out before they
    reached it), the leading edge where it was"""
    X, Y = local_axes(panel_p)
    Xs, _ = local_axes(surf)
    L = panel_p.num("sharedBaseLength")
    wr, wt = panel_p.num("sharedBaseWidthRoot"), panel_p.num("sharedBaseWidthTip")
    tr, tt = panel_p.num("sharedEdgeWidthTrailingRoot"), panel_p.num("sharedEdgeWidthTrailingTip")
    ot = panel_p.num("sharedBaseOffsetTip")

    def hinge_at(span):          # the hinge line's point at the panel's spanwise station
        u = (span - np.dot(surf.pos - panel_p.pos, X)) / np.dot(Xs, X)
        return surf.pos + Xs * u

    te_r = panel_p.pos - Y * (wr / 2 + tr)
    te_t = panel_p.pos + X * L - Y * (ot + wt / 2 + tt)
    d_r = np.dot(te_r - hinge_at(0.0), Y)
    d_t = np.dot(te_t - hinge_at(L), Y)
    assert -0.05 < d_r < 1.5 and -0.05 < d_t < 1.5, (panel_p.id, surf.id, d_r, d_t)
    gr, gt = d_r + tr, d_t + tt                 # the slab's growth: to the hinge, the strip in it
    panel_p.set("sharedBaseWidthRoot", wr + gr)
    panel_p.set("sharedBaseWidthTip", wt + gt)
    panel_p.set("sharedEdgeWidthTrailingRoot", 0.0)
    panel_p.set("sharedEdgeWidthTrailingTip", 0.0)
    panel_p.set("sharedBaseOffsetTip", ot + (gt - gr) / 2)
    panel_p.pos = panel_p.pos - Y * gr / 2
    print("  %s: trailing edge %.3f m aft at the root, %.3f at the tip (to %s's hinge); a %.3f / %.3f m strip folded in"
          % (panel_p.id, d_r, d_t, surf.id, tr, tt))


def read_parts(path):
    text = open(path, encoding="utf-8").read().replace("\r\n", "\n")
    i = text.index("\nPART\n")
    head, body = text[:i + 1], text[i + 1:]
    blocks = [b for b in re.split(r"(?m)^(?=PART\n)", body) if b.strip()]
    P, order = {}, []
    for b in blocks:
        p = Part(b)
        P[p.id] = p
        order.append(p.id)
    return head, P, order


def b9_edges(p):
    """a B9 panel's or surface's top-view edges: (x, s) at its root and tip of its leading edge and trailing edge"""
    X, Y = local_axes(p)
    L = p.num("sharedBaseLength")
    wr, wt = p.num("sharedBaseWidthRoot"), p.num("sharedBaseWidthTip")
    lr, lt = p.num("sharedEdgeWidthLeadingRoot"), p.num("sharedEdgeWidthLeadingTip")
    tr, tt = p.num("sharedEdgeWidthTrailingRoot"), p.num("sharedEdgeWidthTrailingTip")
    if p.kind() == "TypeB":                      # origin mid-span on the hinge; the slab and trailing edge behind it
        r, t = p.pos - X * L / 2, p.pos + X * L / 2
        le, te = (r + Y * lr, t + Y * lt), (r - Y * (wr + tr), t - Y * (wt + tt))
    else:                                         # root-origin, the root slab's centre; the tip offset aft
        r, t = p.pos, p.pos + X * L - Y * p.num("sharedBaseOffsetTip")
        le, te = (r + Y * (wr / 2 + lr), t + Y * (wt / 2 + lt)), (r - Y * (wr / 2 + tr), t - Y * (wt / 2 + tt))
    return [(abs(a[0]), -a[2], abs(b[0]), -b[2]) for a, b in (le, te)]


def outline(P, ids):
    """the wing's leading and trailing edge (s, m aft) along its span |x|: the most forward and most aft B9 edge"""
    xs = np.arange(1.35, 17.25, 0.01)
    le, te = np.full(xs.shape, np.inf), np.full(xs.shape, -np.inf)
    for pid in ids:
        (x0, s0, x1, s1), (u0, t0, u1, t1) = b9_edges(P[pid])
        for (a, sa, b, sb), arr, f in (((x0, s0, x1, s1), le, np.minimum), ((u0, t0, u1, t1), te, np.maximum)):
            lo, hi = min(a, b), max(a, b)
            m = (xs >= lo - 1e-6) & (xs <= hi + 1e-6)
            if hi > lo:
                arr[m] = f(arr[m], sa + (sb - sa) * (xs[m] - a) / (b - a))
    return xs, le, te


def wing_parts(P):
    on_body = [pid for pid in P[CYL].links() if P[pid].is_b9() and P[pid].s < 30]
    return [pid for pid in descendants(P, on_body) if pid not in ENGINES and pid not in MAIN_GEAR and P[pid].is_b9()]


def hl_wing(P, order, plain):
    assert all(s in P for s in SPOILERS), "no spoiler strips: already done?"
    for s in SPOILERS:
        for pid in order:
            P[pid].block = re.sub(r"(?m)^\tlink = %s\n" % re.escape(s), "", P[pid].block)
        order.remove(s)
        del P[s]
    # the outer wing split at the aileron (the plain craft's one panel, 0.415 -> 0.100 m over its span): each piece had
    # kept the whole panel's root and tip thickness, a 0.100 -> 0.415 m step at the split; the one panel's taper again
    for outer, tip in TIP_PANELS:
        a, b = P[outer], P[tip]
        t0, t1 = a.num("sharedBaseThicknessRoot"), b.num("sharedBaseThicknessTip")
        la, lb = a.num("sharedBaseLength"), b.num("sharedBaseLength")
        t_split = t0 + (t1 - t0) * la / (la + lb)
        a.set("sharedBaseThicknessTip", t_split)
        b.set("sharedBaseThicknessRoot", t_split)
        print("  %s / %s: %.3f m thick at the split (was %.3f / %.3f)" % (outer, tip, t_split, t1, t0))
    # the wing where the plain craft's is: its leading edge had stood 0.20 m ahead of the plain craft's (the drawing's
    # within 0.07 m) at every station, the fuselage, engines and gear where the plain craft has them
    ids = wing_parts(P)
    pids = wing_parts(plain)
    right = lambda Q, l: [i for i in l if Q[i].pos[0] > 0]
    xs, le0, te0 = outline(plain, right(plain, pids))
    _, le1, _ = outline(P, right(P, ids))
    ok = np.isfinite(le0) & np.isfinite(le1)
    shift = float(np.median(le0[ok] - le1[ok]))
    assert 0 < shift < 0.4, shift
    for pid in ids:
        P[pid].pos = P[pid].pos + np.array([0, 0, -shift])
    # the main gear 0.30 m lower: its mount box (2 m long, from 0.18 m ahead of the inboard flap's hinge to 1.86 m behind
    # it) stood 0.26 m above the flap's middle, through its thin aft part; now under it, where the 737's wing-body fairing
    # is, the wheels where the drawing has them in plan
    for g in MAIN_GEAR:
        P[g].pos = P[g].pos + np.array([0, -GEAR_DROP, 0])
    print("  wing %.3f m aft (leading edge %.3f..%.3f m ahead of the plain craft's)" % (shift, (le0[ok] - le1[ok]).min(), (le0[ok] - le1[ok]).max()))
    for pid in order:
        p = P[pid]
        if p.kind() != "TypeA":
            continue
        surfs = [P[c] for c in p.links() if P[c].kind() == "TypeB"]
        for c in surfs:
            if p.s < 30:
                extend_to_hinge(p, c)
                to_trailing_edge(c, xs, te0)
            match_thickness(p, c)


def to_trailing_edge(surf, xs, te):
    """a control surface's trailing edge on the plain craft's (te along |x|): its depth behind the hinge at its root and
    tip (the outboard flaps had stopped 0.1-0.17 m short of it and the ailerons 0.12 m past, a step between them)"""
    X, Y = local_axes(surf)
    L = surf.num("sharedBaseLength")
    ends = sorted((surf.pos + X * k * L / 2 for k in (-1, 1)), key=lambda e: abs(e[0]))      # root inboard
    depth = []
    for e in ends:
        target = float(np.interp(abs(e[0]), xs[np.isfinite(te)], te[np.isfinite(te)]))
        # behind the hinge along -Y the s (= -z) grows by Y.z a metre
        depth.append((target - (-e[2])) / Y[2] - surf.num("sharedBaseWidthRoot"))
    was = (surf.num("sharedEdgeWidthTrailingRoot"), surf.num("sharedEdgeWidthTrailingTip"))
    surf.set("sharedEdgeWidthTrailingRoot", depth[0])
    surf.set("sharedEdgeWidthTrailingTip", depth[1])
    print("  %s: trailing edge %.3f / %.3f m behind the hinge (was %.3f / %.3f)" % (surf.id, depth[0], depth[1], *was))


GEAR_DROP = 0.30

# (outer panel, the tip panel on it): the plain craft's outer panel split at the aileron
TIP_PANELS = (("B9.Aero.Wing.Procedural.TypeA_4100000004", "B9.Aero.Wing.Procedural.TypeA_4173780001"),
              ("B9.Aero.Wing.Procedural.TypeA_4100000005", "B9.Aero.Wing.Procedural.TypeA_4173780002"))


def match_thickness(panel_p, surf):
    """a control surface on a panel as thick at its hinge as the panel's slab where its root and tip are (they had the
    plain wing's outboard taper wherever they were: the inboard flap half the inboard panel's thickness)"""
    X, _ = local_axes(panel_p)
    Xs, _ = local_axes(surf)
    L, Ls = panel_p.num("sharedBaseLength"), surf.num("sharedBaseLength")
    tr, tt = panel_p.num("sharedBaseThicknessRoot"), panel_p.num("sharedBaseThicknessTip")
    # its root the end nearer the panel's root (a mirrored surface's local x runs inboard)
    ends = sorted(np.dot(surf.pos + Xs * s * Ls / 2 - panel_p.pos, X) for s in (-1, 1))
    t = [tr + (tt - tr) * min(max(e / L, 0.0), 1.0) for e in ends]
    was = (surf.num("sharedBaseThicknessRoot"), surf.num("sharedBaseThicknessTip"))
    surf.set("sharedBaseThicknessRoot", t[0])
    surf.set("sharedBaseThicknessTip", t[1])
    print("  %s: %.3f -> %.3f m thick (was %.3f -> %.3f)" % (surf.id, t[0], t[1], was[0], was[1]))


def main(path, v2_only=False, hl=None):
    head, P, order = read_parts(path)
    if hl:
        hl_wing(P, order, read_parts(hl)[1])
    else:
        if not v2_only:
            fuselage(P)
            wing(P)
            htail(P)
            fin(P)
        nose(P, order)
        dorsal(P, order)
        gear_on_wing(P)
    reattach(P, order)
    head = re.sub(r"(?m)^size = .*$", "size = 34.45,13.0,38.0", head, count=1)
    head = re.sub(r"(?m)^(description = .*?)( \(geometry: real_737_geometry.py\))?$",
                  lambda m: m.group(1) + " (geometry: real_737_geometry.py)", head, count=1)
    open(path, "w", encoding="utf-8", newline="\r\n").write(head + "".join(P[i].block for i in order))
    print("%s: reshaped" % path)


if __name__ == "__main__":
    if sys.argv[1] == "--v2":
        main(sys.argv[2], v2_only=True)
    elif sys.argv[1] == "--hl":
        # the plain craft beside it: the outline the HL wing takes
        main(sys.argv[2], hl=sys.argv[3] if len(sys.argv) > 3 else os.path.join(os.path.dirname(os.path.abspath(sys.argv[2])),
                                                                                "Boeing 737-800 FAR.craft"))
    else:
        main(sys.argv[1])
