"""The XB-70A's fuselage Spine as reshaped by hand in the SPH (2026-12-06), on the generated craft (after
xb70_geometry.py, before xb70_inlets.py):

    python xb70_fuselage.py "XB-70A FAR.craft" "XB-70A FAR.craft"

The converted build's aft fuselage, hidden behind the fins in the drawing, ended in a 0.85 m stub raised 0.64 m above
the centre line; here it runs down onto the wing (the end a 1.32 m wide edge 1.31 m below the centre line) and the
waist pinch at 5.5-8.4 m ahead of centre is gone. Only the root's Spine changes (the hand edit had moved the parts on
it: they stay where the build put them). The edit shortened the Spine 0.255 m; the root moves forward half that so
the nose stays where it was (the inlets and the test's reference are placed from it). The cross sections are the
build's (the edit's save had dropped the 34 that CPP rejected: see fix_sections.py); those no node uses go.
"""
import re
import sys

from xb70_inlets import part_spans, set_attn, set_line, pos

ROOT = "proceduralTankLiquid_4000000001"
PREFIX = "XB-70A FAR 4000000001"
LENGTH = 55.625
# (position from the tail, sizeH, sizeV, offsetV (+ down), section), as saved from the SPH
NODES = [
    (0, 1.3210001, 0, 1.30800009, "00"),
    (0.0500000007, 1.62500012, 0.5, 1.20000005, "06"),
    (0.124554999, 1.85188997, 0.596587002, 0.795449018, "07"),
    (0.312278003, 2.20885992, 1.39204001, 0.397724003, "08"),
    (0.50800699, 2.58104992, 2.13776994, 0.0248578005, "09"),
    (0.593415976, 2.72824001, 2.13776994, -0.0248578005, "10"),
    (0.65200001, 2.625, 2.08800006, -0.0500000007, "15"),
    (0.699288011, 2.64126992, 2.13776994, -0.0248578005, "16"),
    (0.709074974, 2.71149993, 2.13776994, -0.0248578005, "17"),
    (0.802491009, 2.68773007, 2.18747997, 0, "18"),
    (0.848753989, 2.59264994, 2.18747997, 0, "19"),
    (0.871886015, 2.53968, 1.88918996, 0.198862001, "20"),
    (0.883451998, 2.47054005, 1.74003994, 0.27343601, "21"),
    (0.894128025, 2.39389992, 1.59089994, 0.397724003, "22"),
    (0.901246011, 2.33650994, 1.49146998, 0.447439998, "23"),
    (0.905694008, 2.23492002, 1.44175005, 0.472297996, "24"),
    (0.918148994, 2.23492002, 1.34231997, 0.571729004, "25"),
    (0.927936018, 2.06654, 1.19316995, 0.646301985, "26"),
    (0.946618974, 1.72697997, 0.944595993, 0.770591021, "27"),
    (0.950178027, 1.62539995, 0.944595993, 0.770591021, "28"),
    (0.954626024, 1.62539995, 0.845164001, 0.820307016, "29"),
    (0.956405997, 1.52381003, 0.845164001, 0.820307016, "30"),
    (0.958185017, 1.52381003, 0.845164001, 0.820307016, "31"),
    (0.962633014, 1.42221999, 0.795449018, 0.894879997, "32"),
    (0.983096004, 0.812698007, 0.646301985, 0.969452977, "33"),
    (0.992883027, 0.347241014, 0.508628011, 1.00769997, "34"),
    (1, 0.0507936999, 0.0994310975, 0.994310975, "35"),
]

NODE = ("\t\tSPINE_NODE\n\t\t{\n\t\t\tposition = %.9g\n\t\t\tsizeH = %.9g\n\t\t\tsizeV = %.9g\n\t\t\toffsetV = %.9g\n"
        "\t\t\toffsetH = 0\n\t\t\ttiltV = 0\n\t\t\ttiltH = 0\n\t\t\tsection = %s %s\n\t\t\tslopeAbove = Linear\n\t\t}\n")


def main(src, dst):
    text = open(src, encoding="utf-8").read().replace("\r\n", "\n")
    spans = part_spans(text)
    s, e = next((s, e) for s, e, pid in spans if pid == ROOT)
    block = text[s:e]

    at = block.index("\t\tname = ProceduralShapeSpine")
    end = block.index("\n\t}", at)
    mod = block[at:end + 1]
    old_len = float(re.search(r"(?m)^\t\tlength = (\S+)$", mod).group(1))
    mod = re.sub(r"(?m)^(\t\tlength = )\S+$", lambda m: m.group(1) + "%.9g" % LENGTH, mod, count=1)
    # the build's nodes out, the edited ones in where they stood
    first = mod.index("\t\tSPINE_NODE\n")
    mod = re.sub(r"\t\tSPINE_NODE\n\t\t\{\n(?:\t\t\t.*\n)*?\t\t\}\n", "", mod)
    mod = mod[:first] + "".join(NODE % (p, h, v, o, PREFIX, sec) for p, h, v, o, sec in NODES) + mod[first:]
    # the sections no node uses
    used = {"%s %s" % (PREFIX, n[4]) for n in NODES}

    def keep(m):
        name = re.search(r"name = (.*)", m.group(0)).group(1).strip()
        return m.group(0) if name in used else ""
    mod = re.sub(r"\t\tCROSS_SECTION\n\t\t\{\n(?:\t\t\t.*\n)*?\t\t\}\n", keep, mod)
    have = set(re.findall(r"(?m)^\t\t\tname = (.*)$", mod))
    assert used <= have, sorted(used - have)
    block = block[:at] + mod + block[end + 1:]

    block = set_attn(block, LENGTH / 2)
    p = pos(block)
    p[2] += (old_len - LENGTH) / 2
    block = set_line(block, "pos", "%.9g,%.9g,%.9g" % tuple(p))

    text = text[:s] + block + text[e:]
    open(dst, "w", encoding="utf-8", newline="\r\n").write(text)
    print("fuselage %.3f -> %.3f m, %d nodes, %d sections; root z %+.4f (nose kept)"
          % (old_len, LENGTH, len(NODES), len(used), (old_len - LENGTH) / 2))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
