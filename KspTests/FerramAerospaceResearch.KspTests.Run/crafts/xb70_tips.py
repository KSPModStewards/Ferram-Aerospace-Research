"""The XB-70A with its wing tips folded down, as NASA TP-1514 tested it at Mach 1.6 to 2.53 (65 deg) and the airplane
cruised: from XB-70A FAR.craft (xb70_geometry.py), the outer panels cut at the fold hinge and the tip turned about it.

    python xb70_tips.py "XB-70A FAR.craft" "XB-70A FAR Tips65.craft" "XB-70A FAR Tips65" 65

The hinge is streamwise, 20.4 ft (6.22 m) in from the tip (USAF three-view; TP-1514 appendix B's tip, 435.5 cm2 at
0.03 scale, 48.4 m2 full size): 9.78 m from the centerline on the craft's 15.97 m semispan. Each side:
- the inner outboard panel (5.46 to 11.68 m) and the elevon behind it end at the hinge, their chords, thickness,
  offset and edges taken where it cuts them;
- the tip panel runs from the hinge to the tip, its root the inner panel's chord there with the elevon's (TP-1514's
  segments 5 and 6, outboard of the hinge, fold with the tip at zero deflection), and is turned down about the hinge.
B9 TypeA panels' origin is the root's base mid-chord, a TypeB's the middle of its span.
"""
import math
import re
import sys

CENTER_X = 0.124082923          # the craft's centerline (x)
HINGE = 9.78                    # m from the centerline
INNER = ("B9.Aero.Wing.Procedural.TypeA_4000000013", "B9.Aero.Wing.Procedural.TypeA_4000000014")
TIP = ("B9.Aero.Wing.Procedural.TypeA_4000000015", "B9.Aero.Wing.Procedural.TypeA_4000000016")
ELEVON = ("B9.Aero.Wing.Procedural.TypeB_4000000017", "B9.Aero.Wing.Procedural.TypeB_4000000018")


def part_spans(text):
    out = []
    for m in re.finditer(r"(?m)^PART\n\{\n", text):
        depth, k = 0, m.start()
        while True:
            c = text[k]
            if c == "{":
                depth += 1
            elif c == "}":
                depth -= 1
                if depth == 0:
                    break
            k += 1
        pid = re.search(r"(?m)^\tpart = (\S+)$", text[m.start():k]).group(1)
        out.append((m.start(), k + 1, pid))
    return out


def get(block, key):
    return float(re.search(r"(?m)^\t\t%s = (\S+)$" % key, block).group(1))


def put(block, key, value):
    return re.sub(r"(?m)^(\t\t%s = )\S+$" % key, lambda m: m.group(1) + "%.7g" % value, block)


def pos(block):
    return [float(v) for v in re.search(r"(?m)^\tpos = (\S+)$", block).group(1).split(",")]


def set_pos(block, p):
    return re.sub(r"(?m)^\tpos = \S+$", "\tpos = %.9g,%.9g,%.9g" % tuple(p), block, count=1)


def rot(block):
    return [float(v) for v in re.search(r"(?m)^\trot = (\S+)$", block).group(1).split(",")]


def set_rot(block, q):
    return re.sub(r"(?m)^\trot = \S+$", "\trot = %.9g,%.9g,%.9g,%.9g" % tuple(q), block, count=1)


def qmul(a, b):
    """Hamilton product a b (x, y, z, w): b's rotation, then a's"""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz]


def lerp(a, b, f):
    return a + (b - a) * f


def main(src, dst, ship, fold_deg):
    fold = float(fold_deg)
    text = open(src, encoding="utf-8").read().replace("\r\n", "\n")
    text = re.sub(r"(?m)^ship = .*$", "ship = " + ship, text, count=1)
    spans = part_spans(text)
    blocks = {pid: text[s:e] for s, e, pid in spans}
    for inner_id, tip_id, elev_id in zip(INNER, TIP, ELEVON):
        inner, tip, elev = blocks[inner_id], blocks[tip_id], blocks[elev_id]
        pi, pt = pos(inner), pos(tip)
        side = 1 if pi[0] > CENTER_X else -1
        root_y = abs(pi[0] - CENTER_X)                       # the inner panel's root, from the centerline
        L = get(inner, "sharedBaseLength")
        f = (HINGE - root_y) / L                              # share of the inner panel inboard of the hinge
        w_cut = lerp(get(inner, "sharedBaseWidthRoot"), get(inner, "sharedBaseWidthTip"), f)
        off_cut = get(inner, "sharedBaseOffsetTip") * f
        t_cut = lerp(get(inner, "sharedBaseThicknessRoot"), get(inner, "sharedBaseThicknessTip"), f)
        le_cut = lerp(get(inner, "sharedEdgeWidthLeadingRoot"), get(inner, "sharedEdgeWidthLeadingTip"), f)
        # the inner panel ends at the hinge
        inner = put(inner, "sharedBaseLength", L * f)
        inner = put(inner, "sharedBaseWidthTip", w_cut)
        inner = put(inner, "sharedBaseOffsetTip", off_cut)
        inner = put(inner, "sharedBaseThicknessTip", t_cut)
        inner = put(inner, "sharedEdgeWidthLeadingTip", le_cut)
        # the elevon behind it too (its origin mid-span)
        pe = pos(elev)
        Le = get(elev, "sharedBaseLength")
        e_le = get(elev, "sharedEdgeWidthLeadingRoot")
        e_te = get(elev, "sharedEdgeWidthTrailingRoot")
        elev = put(elev, "sharedBaseLength", HINGE - root_y)
        elev = put(elev, "sharedBaseThicknessTip", t_cut)
        pe[0] = CENTER_X + side * (root_y + (HINGE - root_y) / 2)
        elev = set_pos(elev, pe)
        # the tip panel: from the hinge to the old tip, its root the inner panel's base with the elevon's leading
        # edge strip, its trailing edge the elevon's
        mid_cut = pi[2] - off_cut                             # the inner panel's base mid-chord at the hinge (z forward)
        base_le = mid_cut + w_cut / 2
        base_root = w_cut + e_le
        mid_root = base_le - base_root / 2
        tip_y = abs(pt[0] - CENTER_X) + get(tip, "sharedBaseLength")
        tip_mid = pt[2] - get(tip, "sharedBaseOffsetTip")
        tip = put(tip, "sharedBaseLength", tip_y - HINGE)
        tip = put(tip, "sharedBaseWidthRoot", base_root)
        tip = put(tip, "sharedBaseOffsetTip", mid_root - tip_mid)
        tip = put(tip, "sharedBaseThicknessRoot", t_cut)
        tip = put(tip, "sharedEdgeWidthLeadingRoot", le_cut)
        tip = put(tip, "sharedEdgeWidthTrailingRoot", e_te)
        new_origin = [CENTER_X + side * HINGE, pt[1], mid_root]
        tip = set_pos(tip, new_origin)
        # turned down about the hinge (the flow's axis, z): +x goes toward -y for a negative angle
        a = math.radians(-fold * side)
        qz = [0.0, 0.0, math.sin(a / 2), math.cos(a / 2)]
        tip = set_rot(tip, qmul(qz, rot(tip)))
        blocks[inner_id], blocks[tip_id], blocks[elev_id] = inner, tip, elev
        print("side %+d: inner to %.2f m (%.2f of %.2f), tip %.2f m from %.2f, root chord %.2f+%.2f, folded %.0f deg"
              % (side, HINGE, L * f, L, tip_y - HINGE, HINGE, base_root, e_te, fold))
    out, last = [], 0
    for s, e, pid in spans:
        out.append(text[last:s])
        out.append(blocks[pid])
        last = e
    out.append(text[last:])
    open(dst, "w", encoding="utf-8", newline="\r\n").write("".join(out))


if __name__ == "__main__":
    main(*sys.argv[1:5])
