"""The XB-70A's wing camber and twist on the Mach 0.6-1.4 craft, as an incidence (after xb70_tips.py, which builds the
folded-tip craft from the flat one first):

    python xb70_incidence.py "XB-70A FAR.craft" "XB-70A FAR.craft" 1.0

NASA TP-1514's 0.03-scale model was built to the airplane's cambered, twisted design shape: with the tips level its
zero lift is at +0.92, +1.09, +1.05 and +1.04 deg at Mach 0.6, 0.95, 1.2 and 1.4 (Fig 17). The craft's B9 wing is a flat
plate (zero lift at about 0), so its lift curve sat a degree to the left of the tunnel's and the comparison at each
angle mixed the missing camber into the lift slope. The main wing (its panels and elevons, not the canard) turned nose
down by the given angle about its root's mid-chord puts the camber's zero lift in the geometry, the same for every model
setting. What stands on the wing turns with it: the fins on its upper surface (left behind, the trailing edge rose
0.27 m into their roots) and the nacelle under it, its box, cowl, keel, inlets, engines and the main gear (turned alone
the wing's leading edge dropped 0.23 m into the inlets and its trailing edge left a 0.2 m slot over the box). The nose
gear stays on the fuselage. A turned part on an unturned parent gets its attPos0/attRot0 again (the SPH's reattach and
offset reset use them). Run it once, on a flat craft: it refuses a craft whose wing is turned already.

The folded-tip craft (Mach 1.6-2.53) is left flat: there the tunnel's zero lift falls to +0.3 to +0.65 deg, which the
cowl's sloped underside already gives FAR (camber's effect falls as the flow turns supersonic).
"""
import math
import re
import sys

from xb70_tips import part_spans, pos, set_pos, rot, set_rot, qmul

WING = ["B9.Aero.Wing.Procedural.TypeA_%d" % n for n in range(4000000007, 4000000017)] + \
       ["B9.Aero.Wing.Procedural.TypeB_4000000017", "B9.Aero.Wing.Procedural.TypeB_4000000018"]
FINS = ["B9.Aero.Wing.Procedural.TypeA_%d" % n for n in range(4000000023, 4000000027)]
NACELLE = ["proceduralTankLiquid_4000000002", "proceduralTankLiquid_4000000003", "proceduralTankLiquid_4000000006",
           "FARTest.XB70Intake_4000000040", "FARTest.XB70Intake_4000000041", "KF-ALG-Medium_4000000028",
           "KF-ALG-Medium_4000000029"] + \
          ["turboFanEngine_%d" % n for n in (4292873926, 4292873210, 4292871920, 4292871448, 4292872678, 4292870966)]
PIVOT_PART = "B9.Aero.Wing.Procedural.TypeA_4000000007"   # the centre panel: its origin the root's mid-chord


def set_vec(block, key, v):
    return re.sub(r"(?m)^\t%s = \S+$" % key, "\t%s = %s" % (key, ",".join("%.9g" % x for x in v)), block, count=1)


def main(src, dst, deg):
    text = open(src, encoding="utf-8").read().replace("\r\n", "\n")
    spans = part_spans(text)
    blocks = {pid: text[s:e] for s, e, pid in spans}
    turned = WING + FINS + NACELLE
    for w in turned:
        assert w in blocks, w
    # flat, the centre panel is a quarter turn about x (|x| = |w|); turned, it is not
    r0 = rot(blocks[PIVOT_PART])
    assert abs(abs(r0[0]) - abs(r0[3])) < 1e-5 and abs(r0[1]) + abs(r0[2]) < 1e-6, \
        "the wing is turned already (centre panel rot %s): start from the flat craft" % r0
    parent = {c: p for p, b in blocks.items() for c in re.findall(r"(?m)^\tlink = (\S+)$", b)}
    pv = pos(blocks[PIVOT_PART])
    # about the span (x): +deg turns the flow's forward axis (+z) down toward -y (Unity: Euler(a, 0, 0) * forward)
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    q = [math.sin(a / 2), 0.0, 0.0, math.cos(a / 2)]
    for w in turned:
        b = blocks[w]
        p = pos(b)
        dy, dz = p[1] - pv[1], p[2] - pv[2]
        p = [p[0], pv[1] + dy * c - dz * s, pv[2] + dy * s + dz * c]
        b = set_pos(b, p)
        b = set_rot(b, qmul(q, rot(b)))
        blocks[w] = b
    # attPos0/attRot0: the part's position and rotation in its parent's frame, as KSP saves them
    for w in turned:
        par = parent.get(w)
        if par is None or par in turned:
            continue
        pq = rot(blocks[par])
        inv = [-pq[0], -pq[1], -pq[2], pq[3]]
        d = [pos(blocks[w])[i] - pos(blocks[par])[i] for i in range(3)]
        b = set_vec(blocks[w], "attPos0", qmul(qmul(inv, d + [0.0]), pq)[:3])
        blocks[w] = set_vec(b, "attRot0", qmul(inv, rot(b)))
    out, last = [], 0
    for s0, e0, pid in spans:
        out.append(text[last:s0])
        out.append(blocks[pid])
        last = e0
    out.append(text[last:])
    open(dst, "w", encoding="utf-8", newline="\r\n").write("".join(out))
    print("wing, fins and nacelle: %d parts turned %.2f deg nose down about %.3f,%.3f,%.3f" % (len(turned), deg, *pv))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], float(sys.argv[3]))
