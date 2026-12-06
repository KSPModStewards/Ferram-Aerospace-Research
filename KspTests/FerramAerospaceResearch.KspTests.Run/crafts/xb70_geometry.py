"""The XB-70A's duct box to the USAF three-view (planecraft/sources/dl_xb70/XB70A_3view.png): the converted build
(real_aircraft.py from RP1-Stock's "Drawn XB-70A colors") had its box end at the two intakes 7 m short of the drawing's
inlet face, near the wing apex, and its ventral keel 0.8 m below the box's bottom (the drawing's bump between the ducts
is a fraction of that). Overlaid on the drawing scaled by span (top) and length (side), the wing, canard, forebody, fins
and gear agree; the canard is TP-1514 appendix B's (5.0/2.5 m chords with the B9 edges, 31.7 deg outer edge).

    python xb70_geometry.py "XB-70A FAR.craft" "XB-70A FAR.craft"

- the box's rear section (a Spine) 7 m longer forward, its back end where it was;
- the box's front cap and the parts on it (the intakes) 7 m forward with it;
- the keel 0.5 m up, and the gear legs under it;
- the canard 0.63 m forward, to TP-1514's station;
- the main gear 3 m aft along the keel (43.4 m from the nose): the craft's empty CoM is 41.0 m from the nose, behind
  where the legs stood (40.4 m), and it sat back on its engines on the runway.
"""
import re
import sys

BOX_REAR = "proceduralTankLiquid_4000000002"
BOX_CAP = "proceduralTankLiquid_4000000003"
KEEL = "proceduralTankLiquid_4000000006"
EXTEND = 7.0
KEEL_UP = 0.5
GEAR = ("KF-ALG-Medium_4000000028", "KF-ALG-Medium_4000000029", "KF-ALG-Small_4000000027")
# the canard's root leading edge 9.12 m from the nose; TP-1514 Fig 2(a)'s model 25.46 cm (8.49 m full scale)
CANARD = ("B9.Aero.Wing.Procedural.TypeA_4000000019", "B9.Aero.Wing.Procedural.TypeA_4000000020",
          "B9.Aero.Wing.Procedural.TypeA_4000000021", "B9.Aero.Wing.Procedural.TypeA_4000000022")
CANARD_FWD = 0.63
MAIN_GEAR = ("KF-ALG-Medium_4000000028", "KF-ALG-Medium_4000000029")
MAIN_GEAR_AFT = 3.0


def part_spans(text):
    """(start, end, id) of each top-level PART block"""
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


def move(block, dy=0.0, dz=0.0):
    """the part's position (the craft's frame: y up, z forward) shifted"""
    def sub(m):
        x, y, z = (float(v) for v in m.group(1).split(","))
        return "\tpos = %.9g,%.9g,%.9g" % (x, y + dy, z + dz)
    return re.sub(r"(?m)^\tpos = (\S+)$", sub, block, count=1)


def main(src, dst):
    text = open(src, encoding="utf-8").read().replace("\r\n", "\n")
    spans = part_spans(text)
    blocks = {pid: text[s:e] for s, e, pid in spans}
    cap_children = re.findall(r"(?m)^\tlink = (\S+)$", blocks[BOX_CAP])

    # the Spine's own length (every shape module keeps one; the inactive ones' are left as they are)
    rear = blocks[BOX_REAR]
    at = rear.index("name = ProceduralShapeSpine")
    end = rear.index("\n\t}", at)
    spine = rear[at:end]
    m = re.search(r"(?m)^(\t\tlength = )(\S+)$", spine)
    old_len = float(m.group(2))
    new_len = old_len + EXTEND
    spine = spine[:m.start()] + m.group(1) + "%.7g" % new_len + spine[m.end():]
    rear = rear[:at] + spine + rear[end:]
    # its top and bottom nodes at the new ends (attN = top,Null_0_0|H|0_0|1|0_0|H|0_0|1|0, the bottom's -H)
    half_new = new_len / 2
    rear = re.sub(r"(?m)^(\tattN = (?:top|bottom),Null_0_0\|)(-?)[\d.]+(\|0_0\|-?1\|0_0\|)(-?)[\d.]+(\|.*)$",
                  lambda m: "%s%s%.7g%s%s%.7g%s" % (m.group(1), m.group(2), half_new, m.group(3), m.group(4), half_new, m.group(5)), rear)
    blocks[BOX_REAR] = move(rear, dz=EXTEND / 2)

    blocks[BOX_CAP] = move(blocks[BOX_CAP], dz=EXTEND)
    for c in cap_children:
        blocks[c] = move(blocks[c], dz=EXTEND)
    blocks[KEEL] = move(blocks[KEEL], dy=KEEL_UP)
    for g in GEAR:   # the gear legs stood under the keel
        blocks[g] = move(blocks[g], dy=KEEL_UP)
    for c in CANARD:
        blocks[c] = move(blocks[c], dz=CANARD_FWD)
    for g in MAIN_GEAR:
        blocks[g] = move(blocks[g], dz=-MAIN_GEAR_AFT)

    out, last = [], 0
    for s, e, pid in spans:
        out.append(text[last:s])
        out.append(blocks[pid])
        last = e
    out.append(text[last:])
    open(dst, "w", encoding="utf-8", newline="\r\n").write("".join(out))
    print("box %.2f -> %.2f m; cap and %d parts on it %+.1f m; keel %+.1f m" % (old_len, new_len, len(cap_children), EXTEND, KEEL_UP))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
