"""DTMB 5415 with its sonar dome as a second Spine (ships.py's 5415 is one Spine, whose sections can't come apart):
from the dome's nose to where its bulb ends, the dome takes the hull below its waist (forward of where the forefoot
meets it, the cut's lower piece) and the main hull the rest, both with stations at the same places so the cut faces
meet. The main hull steps back to its whole section just aft of the dome's end (the bulb gone to a sliver there).

    python make_5415_dome.py         -> Ship DTMB 5415.craft (main hull + dome), Ship DTMB 5415 Split.craft (the main
                                        hull in three, as split_hull.py, the dome on its bow piece)
"""
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, r"D:\claude-scratch\ships")
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "..", "planecraft"))
sys.path.insert(0, r"C:\Users\Matt\Downloads\ksp-claude\planecraft")
import ships  # noqa: E402
import iges_sections as isec  # noqa: E402
import craftio as cio  # noqa: E402
import split_hull  # noqa: E402

LAM = 24.824
T = isec.half_triangles(np.load(r"D:\claude-scratch\ships\5415_iges.npz"))
N_PTS = 40           # points a half-section (ships.py's 5415: 40)
MIN_HB = 0.08        # (ships.py's: the Spine's narrowest half-breadth off the centreline)
# the dome reaches this far up into the hull past its waist, along the hull's own outline (no gap between the two
# where they meet; the dome where it is, not raised into the hull as a whole)
OVERLAP = 0.4
# the dome's tail as edited by hand in the SPH (its nodes from the stern: 0 its end at the keel, 1 the next): changes
# on the sections as made (sizeH, when given, as it was set)
TAIL_EDITS = {0: dict(sizeH=0.11, dsizeV=0.090, doffsetV=-0.0834, tiltH=15.0), 1: dict(dsizeV=0.1251, doffsetV=-0.0819)}


def pieces(x):
    """the cut at x m aft of the F.P.: its connected pieces (half-breadth, height) m, each bottom first, lowest first"""
    xm = x / LAM
    lines = isec.chain(isec.cut(T, xm), tol=1e-8 * max(1.0, abs(xm)) + 1e-10)
    out = []
    for l in lines:
        if len(l) < 2:
            continue
        l = np.array(l) * LAM
        if l[0, 1] > l[-1, 1]:
            l = l[::-1]
        out.append(l)
    out.sort(key=lambda l: l[:, 1].min())
    return out


def keel_first(P):
    """a one-piece cut from its lowest point, on the centreplane (as iges_sections.section)"""
    k = int(np.argmin(P[:, 1]))
    if 0 < k < len(P) - 1 and P[0, 1] > P[k, 1] + 1e-9:
        P = P[k:]
    if P[0, 0] > 1e-6:
        P = np.vstack([[0.0, P[0, 1]], P])
    return P


def fine(P, n=1200):
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    t = np.linspace(0, s[-1], n)
    return np.stack([np.interp(t, s, P[:, 0]), np.interp(t, s, P[:, 1])], 1)


def waist(P):
    """the dome's waist on a one-piece section (keel first): (index into fine(P), the fine points) or None. Up from
    the keel: the bulb's widest (the first half-breadth peak, below 0.5 m), then the narrowest before the hull is wider
    than the bulb again (below 3 m)"""
    F = fine(P)
    y = np.convolve(F[:, 0], np.ones(5) / 5, mode="same")
    z = F[:, 1]
    k1 = None
    for i in range(3, len(F) - 3):
        if z[i] > 0.5:
            break
        # (a peak over the next 10 samples, ~20 cm: one sample's wiggle missed it at 11.5 m)
        if y[i] > 0.05 and y[i] >= y[i - 1] and y[i] > y[i + 1:i + 11].max():
            k1 = i
            break
    if k1 is None:
        return None
    wider = np.nonzero((np.arange(len(F)) > k1) & (y > y[k1] + 0.01))[0]
    if len(wider) == 0:
        return None
    seg = np.arange(k1, wider[0])
    k2 = seg[int(np.argmin(y[seg]))]
    if y[k1] - y[k2] < 0.02 or z[k2] > 3.0:
        return None
    return k2, F


def resample_corners(Q, n, corners):
    """Q resampled to n points, the corner indices kept, each stretch its share by length"""
    Q = np.asarray(Q, float)
    cuts = [0] + sorted(corners) + [len(Q) - 1]
    lens = [np.linalg.norm(np.diff(Q[a:b + 1], axis=0), axis=1).sum() for a, b in zip(cuts, cuts[1:])]
    total = sum(lens)
    out = []
    for (a, b), L in zip(zip(cuts, cuts[1:]), lens):
        m = max(2, int(round((n - 1) * L / total)) + 1)
        R = fine(Q[a:b + 1], m) if L > 0 else Q[[a, b]]
        out.extend(R[:-1].tolist())
    out.append(Q[-1].tolist())
    return np.array(out)


def clamp(R, centre_ends):
    R = R.copy()
    for i in range(len(R)):
        if i in centre_ends:
            R[i, 0] = 0.0
        else:
            R[i, 0] = max(R[i, 0], MIN_HB)
    # (points the clamp put together dropped: a bulb's tip narrower than MIN_HB, the Spine refuses repeats)
    keep = [0]
    for i in range(1, len(R)):
        if np.hypot(*(R[i] - R[keep[-1]])) > 1e-3 or i == len(R) - 1:
            keep.append(i)
    if len(keep) > 2 and np.hypot(*(R[keep[-1]] - R[keep[-2]])) <= 1e-3:
        del keep[-2]
    return R[keep]


def split_at(x):
    """(upper, lower) half-sections at x (lower None: no dome here); upper keel (or its cut's centre) first"""
    ps = pieces(x)
    if len(ps) >= 2:
        low, up = ps[0], np.concatenate(ps[1:])
        lo = clamp(fine(low, N_PTS), {0, N_PTS - 1})
        upr = keel_first(up)
        return clamp(fine(upr, N_PTS), {0}), lo
    P = keel_first(ps[0])
    w = waist(P)
    if w is None:
        return clamp(fine(P, N_PTS), {0}), None
    k, F = w
    zw = F[k, 1]
    # the dome's top: OVERLAP above the waist, following the hull up (the cut for the main hull stays at the waist)
    above = np.nonzero((np.arange(len(F)) > k) & (F[:, 1] >= zw + OVERLAP))[0]
    kt = above[0] if len(above) else k
    low = np.vstack([F[:kt + 1], [[0.0, F[kt, 1]]]])
    up = np.vstack([[[0.0, zw]], F[k:]])
    lo = resample_corners(low, N_PTS, [len(low) - 2])
    upr = resample_corners(up, N_PTS, [1])
    return clamp(upr, {0}), clamp(lo, {0, len(lo) - 1})


def nose():
    """the dome's nose: where the cut first has two pieces"""
    a, b = 0.0, 0.05
    for _ in range(30):
        m = (a + b) / 2
        if len(pieces(m)) >= 2:
            b = m
        else:
            a = m
    return b


def main_stations_ships():
    """ships.py's 5415 stations (x, half): the main hull's outside the dome"""
    return ships.dtmb5415()


def build():
    h = ships.dtmb5415()
    st0 = h["stations"]
    xn = nose()
    # the dome's end: the last place of the run of its waist from 12 m (15.25: the bulb 0.12 m wide), not a sliver of
    # a cut further aft
    x_end = None
    for x in np.arange(12.0, 17.01, 0.25):
        if split_at(x)[1] is None:
            break
        x_end = float(x)
    xs_d = sorted(set([round(xn + 0.01, 4)] + [round(v, 3) for v in np.arange(0.05, 0.86, 0.1)] + [0.9, 1.2, 1.6, 2.0, 2.5]
                      + list(np.arange(3.0, 12.01, 1.0)) + list(np.arange(12.5, x_end + 1e-6, 0.5)) + [x_end]))
    xs_d = [x for x in xs_d if xn < x <= x_end]
    print("dome: nose %.3f m, end %.2f m aft of the F.P.; %d stations" % (xn, x_end, len(xs_d)))
    main, dome = [], []
    for x, half in st0:
        if x < xn or x > x_end + 0.05:
            main.append((x, half))
    for x in xs_d:
        up, lo = split_at(x)
        if lo is None:
            raise ValueError("no dome at %.3f" % x)
        main.append((x, [tuple(p) for p in up]))
        dome.append((x, [tuple(p) for p in lo]))
    up, lo = split_at(x_end + 0.05)
    if lo is not None:
        print("  (a dome still found at %.2f: the step cuts it)" % (x_end + 0.05))
        up, _ = clamp(fine(keel_first(pieces(x_end + 0.05)[0]), N_PTS), {0}), None
    main.append((x_end + 0.05, [tuple(p) for p in up]))
    main.sort(key=lambda s: s[0])
    return h, main, dome


def statics(stations, draft):
    st = [(x - stations[0][0], half) for x, half in stations]
    Tr = ships.loft(st)
    vol, xb, S = ships.clip_below(Tr, draft)
    return vol, xb + stations[0][0] * 0 , S


def part_text(h, main, dome):
    draft = h["draft"]
    vm, _, _ = statics(main, draft)
    vd, _, _ = statics(dome, draft)
    print("volume at %.2f m: main %.0f + dome %.0f = %.0f m3 (published 8,424.4; ships.py's one Spine 8,450)" % (draft, vm, vd, vm + vd))
    src = open(os.path.join(HERE, "Planing Box.craft"), encoding="utf-8-sig").read()
    src = src.replace("ship = Planing Box", "ship = " + h["name"])
    src = re.sub(r"(?m)^description = .*$", "description = " + h["desc"] + ": two ProceduralParts Spines "
                 "(CustomProceduralParts), the hull and its sonar dome, their stations embedded as custom sections "
                 "(make_5415_dome.py)", src)
    src = src.replace("shapeName = Polygon", "shapeName = Spine")
    start = src.index("\tMODULE\n\t{\n\t\tname = ProceduralShapePolygon")
    end = src.index("\tMODULE\n\t{\n\t\tname = TankContentSwitcher")
    Lm = main[-1][0] - main[0][0]
    Ld = dome[-1][0] - dome[0][0]
    mod_m = ships.spine_text([(x - main[0][0], hh) for x, hh in main], Lm, "Ship5415", points=h.get("points", 96))
    mod_d = tail_edits(ships.spine_text([(x - dome[0][0], hh) for x, hh in dome], Ld, "Ship5415Dome", points=h.get("points", 96)))
    src = src[:start] + mod_m + src[end:]
    share_d = vd / (vm + vd)
    units = h["mass_t"] / ships.LF_DENSITY
    k = src.rindex("}")
    res = ("\tRESOURCE\n\t{\n\t\tname = LiquidFuel\n\t\tamount = %.1f\n\t\tmaxAmount = %.1f\n\t\tflowState = True\n"
           "\t\tisTweakable = True\n\t\thideFlow = False\n\t\tisVisible = True\n\t\tflowMode = Both\n\t}\n")
    src = src[:k] + res % (units * (1 - share_d), units * (1 - share_d)) + src[k:]
    head, parts = cio.split_parts(src.replace("\r\n", "\n"))
    assert len(parts) == 1
    hull = parts[0]
    # the hull's middle and the dome's, m aft of the F.P.; the dome's place: the hull's, along its axis to the bow
    mid_m = (main[0][0] + main[-1][0]) / 2
    mid_d = (dome[0][0] + dome[-1][0]) / 2
    return head, hull, mod_d, mid_m - mid_d, units * share_d, res, Lm, mid_m, main


def tail_edits(mod):
    """TAIL_EDITS on the dome's Spine module (its SPINE_NODEs stern first)"""
    nodes = list(re.finditer(r"\t\tSPINE_NODE\n\t\t\{\n(.*?)\t\t\}\n", mod, re.S))
    out, last = [], 0
    for i, m in enumerate(nodes):
        out.append(mod[last:m.start()])
        body = m.group(0)
        e = TAIL_EDITS.get(i)
        if e:
            v = dict(re.findall(r"(?m)^\t\t\t(\w+) = (.*)$", body))
            sv = float(v["sizeV"]) + e.get("dsizeV", 0.0)
            ov = float(v["offsetV"]) + e.get("doffsetV", 0.0)
            body = re.sub(r"(?m)^(\t\t\tsizeV = ).*$", lambda mm: mm.group(1) + "%.4f" % sv, body)
            body = re.sub(r"(?m)^(\t\t\toffsetV = ).*$", lambda mm: mm.group(1) + "%.4f" % ov, body)
            if "sizeH" in e:
                body = re.sub(r"(?m)^(\t\t\tsizeH = ).*$", lambda mm: mm.group(1) + "%.4f" % e["sizeH"], body)
            if "tiltH" in e:
                body = body.replace("\t\t}\n", "\t\t\ttiltH = %.1f\n\t\t}\n" % e["tiltH"])
            print("  dome node %d (position %s): %s -> sizeH %s sizeV %.4f offsetV %.4f%s" % (
                i, v["position"], {k: v[k] for k in ("sizeH", "sizeV", "offsetV")}, e.get("sizeH", v["sizeH"]), sv, ov,
                ", tiltH %.1f" % e["tiltH"] if "tiltH" in e else ""))
        out.append(body)
        last = m.end()
    out.append(mod[last:])
    return "".join(out)


def dome_block(hull, mod_d, parent_name, parent_pos, offset_from_hull, hull_pos, rot, units, res, pid):
    i, j = cio.module_span(hull, "ProceduralShapeSpine")
    b = hull[:i] + mod_d + hull[j:]
    b = re.sub(r"(?ms)^\tRESOURCE\n\t\{\n\t\tname = LiquidFuel\n.*?^\t\}\n", "", b)
    k = b.rindex("}")
    b = b[:k] + res % (units, units) + b[k:]
    axis = cio.qrot(rot, np.array([0.0, 1.0, 0.0]))
    p = np.array(hull_pos) + axis * offset_from_hull
    name = re.sub(r"_\d+$", "_%d" % pid, cio.part_id(hull))
    b = re.sub(r"(?m)^\tpart = \S+", "\tpart = %s" % name, b, count=1)
    b = cio.drop_lines(b, "link")
    for key in ("attN", "sym", "srfN"):
        b = cio.drop_lines(b, key)
    for key, val in (("persistentId", str(pid)), ("pos", cio.fmt(p)), ("attPos", "0,0,0"), ("attRot", "0,0,0,1"),
                     ("attPos0", cio.fmt(cio.qrot(cio.qinv(rot), p - np.array(parent_pos)))), ("attRot0", "0,0,0,1"),
                     ("attm", "0"), ("autostrutMode", "Heaviest"), ("rigidAttachment", "True")):
        b = cio.setf_add(b, key, val)
    if not re.search(r"(?m)^\tEVENTS$", b):
        raise ValueError("no part-level EVENTS")
    b = b.replace("\tEVENTS\n", "\tattN = bottom,%s\n\tEVENTS\n" % parent_name, 1)
    return b, name


def main():
    h, main_st, dome_st = build()
    for name, st in (("main", main_st), ("dome", dome_st)):
        for i, (x, half) in enumerate(st):
            half = ships.simplify(half)
            zk, zt = min(z for _, z in half), max(z for _, z in half)
            wide = max(y for y, _ in half)
            right = [(y / wide, -(2 * z - zt - zk) / (zt - zk)) for y, z in half]
            top = right[1:] if right[-1][0] > 1e-4 else right[1:-1]
            bad = ships.cpp_invalid(right + [(-a, b) for a, b in reversed(top)])
            if bad:
                raise ValueError("%s station %d (x %.2f): %s" % (name, i, x, bad))
    head, hull, mod_d, off, units_d, res, Lm, mid_m, main_st = part_text(h, main_st, dome_st)
    pos = np.array([float(v) for v in re.search(r"(?m)^\tpos = (.*)$", hull).group(1).split(",")])
    rot = np.array([float(v) for v in re.search(r"(?m)^\trot = (.*)$", hull).group(1).split(",")])
    if not re.search(r"(?m)^\tEVENTS$", hull):
        # (an older craft's part: no part-level nodes, which the links and attachment go before; as split_hull.py)
        k = re.search(r"(?m)^\tMODULE$", hull).start()
        hull = hull[:k] + "\tEVENTS\n\t{\n\t}\n\tACTIONS\n\t{\n\t}\n\tPARTDATA\n\t{\n\t}\n" + hull[k:]
    hull1 = cio.setf_add(hull, "autostrutMode", "Root")
    hull1 = cio.setf_add(hull1, "rigidAttachment", "True")
    hname = cio.part_id(hull1)
    dome, dname = dome_block(hull1, mod_d, hname, pos, off, pos, rot, units_d, res, 4200000101)
    # (and the parent's side of the stack attachment: KSP joins a stack-attached part only through the parent's node
    # that names it; without it the dome loaded unjointed and fell away)
    hull1 = cio.add_links(hull1, [dname]).replace("\tEVENTS\n", "\tattN = top,%s\n\tEVENTS\n" % dname, 1)
    one = os.path.join(os.environ.get("OUT", HERE), "Ship DTMB 5415.craft")
    open(one, "w", encoding="utf-8", newline="\n").write(head + hull1 + dome)
    print("wrote %s: main hull %.2f m, dome on it %.2f m toward the bow of the hull's middle; com=-5.81+7.5 (comFrom 0)" % (one, Lm, off))

    # the split: the main hull in three at its nodes nearest 0.305 and 0.695 of its length (stern 0), the dome on the bow piece
    positions = sorted(1 - (x - main_st[0][0]) / Lm for x, _ in main_st)
    cuts = [min(positions, key=lambda p: abs(p - c)) for c in (0.305, 0.695)]
    head_s = re.sub(r"(?m)^ship = .*$", "ship = Ship DTMB 5415 Split", head)
    head_s = re.sub(r"(?m)^(description = .*)$", lambda m: m.group(1) + "; the main hull split into 3 parts at spine "
                    "positions %s (crafts/split_hull.py)" % ", ".join("%.4f" % c for c in cuts), head_s)
    pieces_ = split_hull.split_part(hull, cuts, 4200000000)
    bow_block, bow_name = pieces_[-1]
    bow_pos = np.array([float(v) for v in re.search(r"(?m)^\tpos = (.*)$", bow_block).group(1).split(",")])
    dome_s, dname_s = dome_block(hull, mod_d, bow_name, bow_pos, off, pos, rot, units_d, res, 4200000101)
    pieces_[-1] = (cio.add_links(bow_block, [dname_s]).replace("\tEVENTS\n", "\tattN = top,%s\n\tEVENTS\n" % dname_s, 1), bow_name)
    stern_mid = (cuts[0] / 2 - 0.5) * Lm   # the stern piece's middle from the hull's, toward the bow (m)
    split = os.path.join(os.environ.get("OUT", HERE), "Ship DTMB 5415 Split.craft")
    open(split, "w", encoding="utf-8", newline="\n").write(head_s + "".join(b for b, _ in pieces_) + dome_s)
    print("wrote %s: cuts %s; comFrom %.2f (the hull's middle from the stern piece's)" % (split, cuts, -stern_mid))


if __name__ == "__main__":
    main()
