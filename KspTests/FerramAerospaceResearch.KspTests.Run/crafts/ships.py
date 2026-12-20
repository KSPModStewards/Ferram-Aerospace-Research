"""Makes real ships' hulls as one CustomProceduralParts Spine each (Planing Box.craft's tank, as naca_11a.py), from
their lines, at full scale, with the hull's fuel set to the ship's displacement; and prints each one's statics from the
same loft (volume and centre of buoyancy at its draft) and the test's com= parameter (its LCG at its LCB, its KG).

A hull is stations (x m aft of the F.P., [(half-breadth, height above the base line) m from the keel up to the deck
edge]); the Spine's axis runs along the base line, bow at its top end (position 1); each station a custom section
(x = half-breadth / its widest, y = -1 at its keel, +1 at its deck), sizeV its own keel-to-deck height, offsetV its
middle's height above the base line.

    python ships.py [NAME...]     dtmb5415 (DTMB Model 5415, the DDG-51 preliminary design, from NSWC's section cuts)
Sources under D:/claude-scratch/ships/sources."""
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = r"D:\claude-scratch\ships\sources"
RHO = 1.025   # t/m3
LF_DENSITY = 0.005   # t a unit


def dtmb5415():
    """the bare hull's 3D model (SIMMAN 2008's 5415.igs: three NURBS surfaces, a half hull, model scale m from the F.P.
    and the base line; evaluated by D:/claude-scratch/ships/iges_hull.py into 5415_iges.npz), sliced (iges_sections.py)
    at 40 stations (64 points a ring: the water model's time) from the raked stem's top to the transom, dense at the ends; at 1:24.824. Checked from its slices:
    8,450 m3 at 6.15 m (published 8,424.4), LCB 0.51 %L aft of midships (0.683), CM 0.822 (0.821)"""
    sys.path.insert(0, r"D:\claude-scratch\ships")
    import iges_sections as isec
    T = isec.half_triangles(np.load(r"D:\claude-scratch\ships\5415_iges.npz"))
    lam = 24.824
    x0, x1 = -0.394, 5.700   # (the stem's top; the transom's foot: the Spine's end cap stands for it)
    u = np.linspace(0, 1, 40)
    xs = x0 + (x1 - x0) * (u - np.sin(2 * np.pi * u) / (2 * np.pi) * 0.75)   # (closer at both ends)
    # (and every 0.4 m through the stem's foot and the sonar dome's nose, -1.4 to 4.4 m from the F.P.: 2.4 m apart there
    # the loft closed them with a flat face, 27 m2 square to the flow)
    extra = np.arange(-1.4, 4.41, 0.4) / lam
    xs = np.array(sorted(set(xs.tolist()) | {e for e in extra.tolist() if np.min(np.abs(xs - e)) > 0.15 / lam}))
    st = []
    for x in xs:
        r = isec.section(T, x, n=40, min_hb=0.004)
        if r is None:
            continue
        r = r * lam
        if r[-1, 1] - r[0, 1] < 0.15:   # (the stem's top: a sliver the Spine can make)
            r[0, 1] = r[-1, 1] - 0.15
        r[:, 0] = np.where(np.arange(len(r)) == 0, 0.0, np.maximum(r[:, 0], 0.08))
        st.append((x * lam, [(float(y), float(z)) for y, z in r]))
    return dict(name="Ship DTMB 5415", stations=st, draft=6.15, mass_t=8424.4 * RHO, kg=7.5, points=48,
                desc="DTMB Model 5415 (the DDG-51 preliminary design, the bare hull) at full scale from its 3D model "
                     "(SIMMAN 2008 IGES): Lpp 142.0 m, Bwl 19.06 m, T 6.15 m, 8,635 t")


def dtmb5415_msi():
    """NSWC's 5415_msi.txt: 23 stations (model inches from the F.P. and the base line), then three profiles; at 1:24.824
    (Lpp 142.0 m). A sliver at the F.P. (station 1.39 in's shape, a seventh as wide): the dome's nose and the stem there.
    (Superseded by the IGES: no stem forward of the F.P., a flat face there)"""
    path = os.path.join(SRC, "dtmb5415", "nswc_5415_database_wayback", "5415_msi.txt")
    L = [l.strip() for l in open(path) if l.strip()]
    secs, i = [], 0
    while i < len(L):
        n = int(float(L[i]))
        secs.append([tuple(map(float, L[j].split(","))) for j in range(i + 1, i + 1 + n)])
        i += 1 + n
    s = 24.824 * 0.0254
    st = []
    for pts in secs[:23]:
        half = [(y, z) for _, y, z in pts]
        if half[0][0] > half[-1][0] or (half[0][1] > half[-1][1] and half[-1][0] == 0):
            half = half[::-1]
        if half[0][0] != 0:
            half.insert(0, (0.0, half[0][1]))
        # (the dome's neck: at least 0.02 in each side)
        half = [(max(y, 0.02), z) if 0 < k < len(half) - 1 else (y, z) for k, (y, z) in enumerate(half)]
        st.append((pts[0][0] * s, [(y * s, z * s) for y, z in half]))
    st.sort(key=lambda a: a[0])
    st.insert(0, (0.0, [(y / 7, z) for y, z in st[0][1]]))
    return dict(name="Ship DTMB 5415", stations=st, draft=9.75 * s, mass_t=8424.4 * RHO, kg=7.5,
                desc="DTMB Model 5415 (the DDG-51 preliminary design, the bare hull) at full scale from NSWC's section cuts: "
                     "Lpp 142.0 m, Bwl 19.06 m, T 6.15 m, 8,635 t")


def liberty():
    """The Liberty ship (EC2-S-C1) from HAER's lines plan of the Arthur M. Huddell (traced from MARAD's): its body plan's
    curves digitized (D:/claude-scratch/ships/liberty: libtrack.py, lib_tracks.json; ft from the centreline and the base
    line), each matched to its station by the half-breadth plan's lowest waterline; stations 20.8 ft apart (LBP 416 ft),
    10-12 the midship section; the stem to the deck at the F.P., the counter aft of the A.P. two stations of its own.
    Checked: 14,323 LT and CB 0.763 at 27.74 ft (ABS: 14,245 LT, 0.759)"""
    import json
    tr = json.load(open(r"D:\claude-scratch\ships\liberty\lib_tracks.json"))
    HB = 28.47
    st = {0: ["L4"], 1: ["L5"], 2: ["L6"], 3: ["L7"], 4: ["L8"], 5: ["L9"], 6: ["L10"], 7: ["L11"], 8: ["L12"], 9: ["L13"],
          10: ["L13"], 11: ["R14"], 12: ["R14"], 13: ["R14"], 14: ["R13"], 15: ["R12"], 16: ["R11"], 17: ["R10"], 18: ["R9"],
          19: ["R8"], 19.5: ["R7"], 19.75: ["R6", "R0", "R2", "R3"], 20: ["R1"], -0.5: ["L0"], -1.0: ["L1"]}

    def deck(k):   # the deck at side (ft): one smooth sheer, 37.3 amidships, 42.7 at the A.P., 51.3 (the forecastle's) at the F.P.
        return 37.3 + (5.4 if k < 10 else 14.0) * ((k - 10) / 10) ** 2

    out = []
    for k in sorted(st):
        pts = sorted({(round(p[1], 2), round(p[0], 2)) for key in st[k] for p in tr[key]})   # (z, hb)
        z = [p[0] for p in pts]
        h = [p[1] for p in pts]
        half = []
        if z[0] < 3:   # a bottom: the flat of it to the centreline at the base line
            half += [(0.0, 0.0), (h[0] * 0.85, 0.0)]
        else:          # the counter's or the stem's foot
            half += [(0.0, z[0])]
        top = deck(k)
        for hh, zz in zip(h, z):   # cut at the sheer (the traced curves run on up to the forecastle and poop decks)
            if zz >= top:
                if half and half[-1][1] < top:
                    (h0, z0) = half[-1]
                    half.append((h0 + (hh - h0) * (top - z0) / (zz - z0), top))
                break
            half.append((hh, zz))
        if half[-1][1] < top - 1e-6:   # short of it (merged into the side, or ended at a lower deck line): straight up
            half.append((half[-1][0], top))
        # thin each run of points (every 0.5 ft of height at most) and drop doubles
        thin = [half[0]]
        for p in half[1:]:
            if abs(p[1] - thin[-1][1]) >= 0.5 or abs(p[0] - thin[-1][0]) >= 0.5 or p is half[-1]:
                thin.append(p)
        out.append(((20 - k) * 20.8 * 0.3048, [(y * 0.3048, zz * 0.3048) for y, zz in thin]))
    out.sort(key=lambda a: a[0])
    # the bow's tip: 7 ft 9 in forward of the F.P. at the forecastle deck (51 ft 3 in)
    out.insert(0, (-7.75 * 0.3048, [(0.0, 50.5 * 0.3048), (0.15, 50.6 * 0.3048), (0.15, 51.25 * 0.3048)]))
    return dict(name="Ship Liberty", stations=out, draft=27.74 * 0.3048, mass_t=14245 * 1.01605, kg=6.4, points=48,
                desc="The Liberty ship EC2-S-C1 at full load from HAER's lines plan of the Arthur M. Huddell: LBP 416 ft, "
                     "beam 57 ft, draft 27 ft 8.9 in, 14,245 LT")



def nss_c1(load=92.25):
    """The Naples Systematic Series' parent hull C1 (De Luca and Pensa 2017, Ocean Engineering 139: a warped hard-chine
    planing hull, the tank model 2.611 m long, its Appendix B offsets: half-breadths at waterlines 100 - 460 mm above
    the base line every 200 mm from the transom, the keel line and the chine (a flat 29 mm wide, chine 1 its outer
    edge, chine 2 its inner); deck at 460 mm). At the model's own size, its test 1 load (92.25 kg, LWL 2.374 m, static
    trim 0) in fresh water"""
    X = [0, 200, 400, 600, 800, 1000, 1200, 1400, 1600, 1800, 2000, 2200, 2400, 2600]
    WL = {100: [226, 231, 235, 234, 227, 212, 192, 170, 147, 121, 87, 35],
          200: [357, 364, 371, 375, 375, 367, 351, 327, 295, 224, 166, 96, 9],
          300: [376, 384, 391, 396, 397, 392, 378, 356, 326, 288, 238, 172, 73],
          400: [396, 403, 411, 417, 419, 416, 404, 385, 357, 321, 275, 214, 126],
          460: [408, 415, 423, 429, 432, 430, 420, 402, 375, 341, 296, 238, 157, 24]}
    KX = [0, 200, 400, 600, 800, 1000, 1200, 1400, 1600, 1778, 1800, 2000, 2200, 2301, 2400, 2420, 2499, 2569, 2600, 2616]
    KZ = [42, 40, 36, 32, 27, 21, 16, 10, 4, 0, 0, 4, 47, 100, 180, 200, 300, 400, 444, 460]
    CX = [0, 200, 400, 600, 800, 1000, 1200, 1400, 1600, 1740, 1800, 2000, 2200, 2400, 2487]
    CZ = [122, 123, 125, 128, 134, 143, 156, 171, 188, 200, 205, 225, 246, 271, 283]
    C1 = [341, 349, 356, 360, 360, 353, 339, 318, 291, 268, 256, 209, 148, 56, 0]
    C2 = [312, 318, 324, 328, 329, 322, 309, 289, 263, 240, 229, 184, 122, 40, 0]

    def wl(z, x):
        v = WL[z]
        xs = X[:len(v)]
        if x > xs[-1] + 1e-9:
            # past the last station it reaches: to nothing where the keel line crosses it
            xk = float(np.interp(z, KZ[9:], KX[9:]))
            return float(np.interp(x, [xs[-1], xk], [v[-1], 0])) if x < xk else None
        return float(np.interp(x, xs, v))

    st = []
    for x in [0, 200, 400, 600, 800, 1000, 1200, 1400, 1600, 1800, 2000, 2200, 2300, 2400, 2450, 2500, 2550, 2600]:
        zk = float(np.interp(x, KX, KZ))
        half = [(0.0, zk)]
        pts = []
        if x <= CX[-1]:
            zc = float(np.interp(x, CX, CZ))
            pts += [(float(np.interp(x, CX, C2)), zc), (float(np.interp(x, CX, C1)), zc + 0.5)]
        else:
            zc = -1
        for z in sorted(WL):
            if z <= zk + 2 or abs(z - zc) < 4:
                continue
            y = wl(z, x)
            if y is not None and y > 0.5:
                pts.append((y, float(z)))
        pts.sort(key=lambda p: p[1])
        half += pts
        if half[-1][1] < 460 - 1e-6:
            half.append((half[-1][0], 460.0))
        st.append(((2616 - x) / 1000.0, [(y / 1000.0, z / 1000.0) for y, z in half]))
    st.append((0.0, [(0.0, 0.444), (0.004, 0.452), (0.004, 0.460)]))   # the stem's head
    st.sort(key=lambda a: a[0])
    # the draft for its load in fresh water
    T = loft([(xx - st[0][0], hh) for xx, hh in st])
    lo, hi = 0.0, 0.46
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if clip_below(T, mid)[0] < load / 1000.0 else (lo, mid)
    return dict(name="NSS C1", stations=st, draft=lo, mass_t=load / 1000.0, kg=0.2, points=48,
                desc="The Naples Systematic Series parent hull C1 (De Luca and Pensa 2017), its 2.611 m tank model at %.2f kg" % load)


SHIPS = {"dtmb5415": dtmb5415, "liberty": liberty, "nss_c1": nss_c1}


def resample(half, n):
    """a half-section (keel first) resampled to n points evenly along it"""
    P = np.asarray(half, float)
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    t = np.linspace(0, s[-1], n)
    return np.stack([np.interp(t, s, P[:, 0]), np.interp(t, s, P[:, 1])], 1)


def loft(stations, n=81, sub=12):
    """the hull as triangles: half-sections resampled alike and lerped between stations (sub rings between), mirrored,
    capped at each end; x forward = -x aft of the F.P."""
    rings = []
    for (x0, h0), (x1, h1) in zip(stations, stations[1:]):
        a, b = resample(h0, n), resample(h1, n)
        for k in range(sub):
            t = k / sub
            rings.append((x0 + t * (x1 - x0), a + t * (b - a)))
    rings.append((stations[-1][0], resample(stations[-1][1], n)))
    R = []
    for x, h in rings:
        full = np.concatenate([h, (h[::-1] * [-1, 1])[1:-1]])   # keel, up the starboard side, the deck, down the port
        R.append(np.column_stack([np.full(len(full), -x), full[:, 1], full[:, 0]]))   # (x fwd, z up, y across)
    T = []
    m = len(R[0])
    for A, B in zip(R, R[1:]):
        for k in range(m):
            k2 = (k + 1) % m
            T += [(A[k], B[k], B[k2]), (A[k], B[k2], A[k2])]
    for C, flip in ((R[0], False), (R[-1], True)):
        c = C.mean(0)
        for k in range(m):
            tri = (c, C[k], C[(k + 1) % m])
            T.append(tri[::-1] if flip else tri)
    T = np.array(T)
    cr = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    if np.einsum("ij,ij->", T[:, 0], cr) < 0:
        T = T[:, ::-1]
    return T


def clip_below(T, z0):
    """sum over the part of the closed mesh below z0 (the plane's cap adds no z-flux): volume, x-moment, wetted area"""
    vol = mx = S = 0.0
    for tri in T:
        zs = tri[:, 1]
        if zs.min() >= z0:
            continue
        P = []
        for i in range(3):
            a, b = tri[i], tri[(i + 1) % 3]
            if a[1] < z0:
                P.append(a)
            if (a[1] < z0) != (b[1] < z0):
                P.append(a + (z0 - a[1]) / (b[1] - a[1]) * (b - a))
        for k in range(1, len(P) - 1):
            a, b, c = P[0], P[k], P[k + 1]
            cr = 0.5 * np.cross(b - a, c - a)
            A = np.linalg.norm(cr)
            zc = (a[1] + b[1] + c[1]) / 3 - z0
            vol += zc * cr[1]
            mx += (a[0] + b[0] + c[0]) / 3 * zc * cr[1]
            S += A
    return vol, mx / vol if vol else 0.0, S


MAX_HALF = 46   # (CustomProceduralParts' MaxSectionVerts 96 for the whole outline: 2 x 46 - 1 - 1 at most)


def simplify(half, n=MAX_HALF):
    """a half-section cut to at most n points, Ramer-Douglas-Peucker (its corners kept), the tolerance raised till it fits"""
    P = np.asarray(half, float)
    if len(P) <= n:
        return [tuple(p) for p in P]

    def rdp(a, b, tol, keep):
        if b <= a + 1:
            return
        d = P[b] - P[a]
        L = np.hypot(*d)
        rel = P[a + 1:b] - P[a]
        dist = np.abs(rel[:, 0] * d[1] - rel[:, 1] * d[0]) / L if L > 0 else np.hypot(rel[:, 0], rel[:, 1])
        k = int(np.argmax(dist))
        if dist[k] > tol:
            keep.add(a + 1 + k)
            rdp(a, a + 1 + k, tol, keep)
            rdp(a + 1 + k, b, tol, keep)

    tol = 1e-3 * np.ptp(P, 0).max()
    while True:
        keep = {0, len(P) - 1}
        rdp(0, len(P) - 1, tol, keep)
        if len(keep) <= n:
            return [tuple(P[i]) for i in sorted(keep)]
        tol *= 1.3


def cpp_invalid(p):
    """CustomProceduralParts' SectionGeometry.Validate on an outline: None if the Spine will take it (else it is dropped
    for an ellipse)"""
    n = len(p)
    if n < 3:
        return "fewer than 3 vertices"
    if n > 96:
        return "%d vertices (96 at most)" % n
    for i in range(n):
        if (p[(i + 1) % n][0] - p[i][0]) ** 2 + (p[(i + 1) % n][1] - p[i][1]) ** 2 < 1e-8:
            return "vertices %d and %d on top of each other" % (i, (i + 1) % n)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    for i in range(n):
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue
            a, b, c, d = p[i], p[(i + 1) % n], p[j], p[(j + 1) % n]
            d1, d2, d3, d4 = cross(c, d, a), cross(c, d, b), cross(a, b, c), cross(a, b, d)
            if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 != 0 and d2 != 0 and d3 != 0 and d4 != 0:
                return "edges %d and %d cross" % (i, j)
    return None


def spine_text(stations, length, prefix, points=96, colliders=64):
    sections, nodes = [], []
    for i, (x, half) in enumerate(stations):
        half = simplify(half)
        zk, zt = min(z for _, z in half), max(z for _, z in half)
        wide = max(y for y, _ in half)
        # (the Spine's section +V and offsetV point down in this craft (Planing Box's tank, as KSP builds it: the mesh
        # exported by BoatTests shots=true): the section's keel at +1, its offset negated)
        right = [(y / wide, -(2 * z - zt - zk) / (zt - zk)) for y, z in half]
        top = right[1:] if right[-1][0] > 1e-4 else right[1:-1]   # (a top on the centreline: once)
        pts = right + [(-x_, y_) for x_, y_ in reversed(top)]
        bad = cpp_invalid(pts)
        if bad:
            raise ValueError("station %d (x %.2f m): the Spine would drop it for an ellipse: %s" % (i, x, bad))
        sec = "%s_%02d" % (prefix, i)
        sections.append("\t\tCROSS_SECTION\n\t\t{\n\t\t\tname = %s\n" % sec + "".join("\t\t\tv = %.5f,%.5f\n" % p for p in pts) + "\t\t}\n")
        nodes.append("\t\tSPINE_NODE\n\t\t{\n\t\t\tposition = %.6f\n\t\t\tsizeH = %.4f\n\t\t\tsizeV = %.4f\n"
                     "\t\t\toffsetV = %.4f\n\t\t\tsection = %s\n\t\t}\n"
                     % (1 - x / length, 2 * wide, zt - zk, -(zt + zk) / 2, sec))
    nodes.reverse()   # stern (position 0) first
    return ("\tMODULE\n\t{\n\t\tname = ProceduralShapeSpine\n\t\tisEnabled = True\n\t\tlength = %.4f\n\t\thScale = 1\n"
            "\t\tvScale = 1\n\t\tsectionPoints = %d\n\t\tcolliderPoints = %d\n\t\tstagingEnabled = True\n" % (length, points, colliders) +
            "".join(sections) + "".join(nodes) + "\t\tEVENTS\n\t\t{\n\t\t}\n\t\tACTIONS\n\t\t{\n\t\t}\n\t\tUPGRADESAPPLIED\n\t\t{\n\t\t}\n\t}\n")


def build(key):
    h = SHIPS[key]()
    st = h["stations"]
    length = st[-1][0] - st[0][0]
    st = [(x - st[0][0], half) for x, half in st]
    T = loft(st)
    vol, xb, S = clip_below(T, h["draft"])
    full, _, _ = clip_below(T, 1e3)
    lcb_aft = -xb
    wl = [max((y for y, z in resample(half, 400) if abs(z - h["draft"]) < 0.05), default=0) for _, half in st]
    print("%s: %d stations, %.2f m long, beam at the waterline %.2f m; at draft %.2f m %.0f m3 (%.0f t), LCB %.2f m aft of "
          "the F.P. (%.2f m forward of mid-length), wetted %.0f m2; whole hull %.0f m3"
          % (h["name"], len(st), length, 2 * max(wl), h["draft"], vol, vol * RHO, lcb_aft, length / 2 - lcb_aft, S, full))
    src = open(os.path.join(HERE, "Planing Box.craft"), encoding="utf-8-sig").read()
    src = src.replace("ship = Planing Box", "ship = " + h["name"])
    src = re.sub(r"(?m)^description = .*$", "description = " + h["desc"] + ": one ProceduralParts Spine "
                 "(CustomProceduralParts), its stations embedded as custom sections (ships.py)", src)
    src = src.replace("shapeName = Polygon", "shapeName = Spine")
    start = src.index("\tMODULE\n\t{\n\t\tname = ProceduralShapePolygon")
    end = src.index("\tMODULE\n\t{\n\t\tname = TankContentSwitcher")
    src = src[:start] + spine_text(st, length, re.sub(r"\W", "", h["name"]), points=h.get("points", 96), colliders=h.get("colliders", 64)) + src[end:]
    units = h["mass_t"] / LF_DENSITY
    k = src.rindex("}")
    src = src[:k] + ("\tRESOURCE\n\t{\n\t\tname = LiquidFuel\n\t\tamount = %.1f\n\t\tmaxAmount = %.1f\n\t\tflowState = True\n"
                     "\t\tisTweakable = True\n\t\thideFlow = False\n\t\tisVisible = True\n\t\tflowMode = Both\n\t}\n" % (units, units)) + src[k:]
    out = os.path.join(HERE, h["name"] + ".craft")
    open(out, "w", encoding="utf-8", newline="\n").write(src)
    print("  wrote %s; mass %.0f t (%.0f LiquidFuel); com=%.2f+%.2f (LCG at the LCB, KG %.1f m)"
          % (out, h["mass_t"], units, length / 2 - lcb_aft, h["kg"], h["kg"]))


if __name__ == "__main__":
    for key in sys.argv[1:] or list(SHIPS):
        build(key)
