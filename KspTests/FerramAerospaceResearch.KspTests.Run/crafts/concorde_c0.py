"""Concorde's wing to its real root chord: the B9 wing panels and elevons scaled chordwise about the wing's apex.

    python concorde_c0.py "Concorde FAR.craft" "Concorde FAR.craft"

planecraft traced the wing from a Wikimedia three-view (Concorde_v1.0.png) scaled by the fuselage's 61.66 m. That
drawing's own "27m66" root-chord dimension spans 412 px, 30.3 m at the fuselage's scale: its wing is drawn about 10 %
long, and the craft's root chord came out 29.14 m from the apex to the elevons' trailing edge. The apex itself is
where the real c0 starts (19.06 m from the nose on the craft; the TCDS's c0 leading edge, 21.570 m aft of a datum
2.540 m ahead of X.A.0, is 19.03 m), so it stays, and everything aft of it is brought forward in proportion: c0 27.66 m.

Craft frame: x spanwise, y up, z forward. A B9 TypeA panel's root chord is centred at z = pos.z + sharedBaseOffsetRoot,
its tip chord at pos.z - sharedBaseOffsetTip (the mirrored side's the same numbers); a TypeB elevon's hinge is at pos.z,
its leading and trailing edge widths ahead of and behind it. Scaling about the apex z_a by k: pos.z -> z_a + k (pos.z -
z_a), the widths, offsets and edge widths times k, the thicknesses too (FAR reads the thickness ratio). The panels'
dihedral (their rotation about z) is unaffected; the elevons' hinge stays straight. The fin and rudder (vertical) and
everything attached to the wing (nacelles, engines, gear) are left where they are.
"""
import re
import sys

C0 = 27.66
ROOT_CHORD_BUILT = 29.14   # the craft's root chord, apex to the elevons' trailing edge (RealAircraftTests' planform dump)
K = C0 / ROOT_CHORD_BUILT
SCALED = ("sharedBaseWidthRoot", "sharedBaseWidthTip", "sharedBaseOffsetRoot", "sharedBaseOffsetTip",
          "sharedBaseThicknessRoot", "sharedBaseThicknessTip", "sharedEdgeWidthLeadingRoot", "sharedEdgeWidthLeadingTip",
          "sharedEdgeWidthTrailingRoot", "sharedEdgeWidthTrailingTip")


def main(src, dst):
    text = open(src, encoding="utf-8", newline="").read()
    nl = "\r\n" if "\r\n" in text else "\n"
    starts = [m.start() for m in re.finditer(r"(?m)^PART\r?$", text)]
    head, parts = text[:starts[0]], [text[a:b] for a, b in zip(starts, starts[1:] + [len(text)])]

    def num(b, k):
        return float(re.search(r"(?m)^\t\t%s = (\S+)" % k, b).group(1))

    def pos(b):
        return [float(v) for v in re.search(r"(?m)^\tpos = (.*?)\r?$", b).group(1).split(",")]

    def b9(b, types="AB"):
        return re.search(r"(?m)^\tpart = B9\.Aero\.Wing\.Procedural\.Type[%s]_" % types, b)

    def wing(b):
        # a B9 panel or elevon off the centreline (the fin and rudder are on it)
        return b9(b) and abs(pos(b)[0]) > 0.5

    wings = [b for b in parts if wing(b)]
    # the apex: the foremost root leading edge of the TypeA panels
    za = max(pos(b)[2] + num(b, "sharedBaseOffsetRoot") + num(b, "sharedBaseWidthRoot") / 2 for b in wings if b9(b, "A"))
    out = []
    for b in parts:
        if wing(b):
            x, y, z = pos(b)
            b = re.sub(r"(?m)^(\tpos = ).*?(\r?)$", lambda m: "%s%.8g,%.8g,%.8g%s" % (m.group(1), x, y, za + K * (z - za), m.group(2)), b,
                       count=1)
            for k in SCALED:
                b = re.sub(r"(?m)^(\t\t%s = )(\S+)" % k, lambda m: "%s%.8g" % (m.group(1), float(m.group(2)) * K), b, count=1)
        out.append(b)
    open(dst, "w", encoding="utf-8", newline="").write(head + "".join(out))
    print("apex z %.4f, k %.5f, %d wing parts scaled" % (za, K, len(wings)))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
