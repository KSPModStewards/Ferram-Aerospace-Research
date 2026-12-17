"""The XB-70A's inlets (after xb70_fuselage.py, before xb70_tips.py): the converted build's duct box ran full size
(9.16 x 2.30 m) to a blunt 8.9 x 2.1 m front, and its two ram-air intakes sat 7 m inside it, so FAR saw the box face
as a closed step of about 19 m2 and ducted no air. NASA TP-1514's model flowed air through two inlets of 3.61 m2
capture each, its internal drag taken out.

    python xb70_inlets.py "XB-70A FAR.craft" "XB-70A FAR.craft"

(after fix_sections.py and xb70_fuselage.py)

From the USAF three-view (planecraft/sources/dl_xb70/XB70A_3view.png): the front view's inlet face is 4.5 x 1.7 m
(the two openings either side of the splitter, against the wing's underside); the side view has the splitter ramp's
leading edge 23.0 m from the nose, the cowl lip 24.7 m and the box at full width by 28.1 m. So:
- the two ram-air intakes and their stack points go;
- two FARTest_XB70Intake (mods/FARTestAirliners/XB70.cfg) take the inlet face, each opening 2.19 x 1.68 m (the
  three-view's; AJE's capture area TP-1514's 3.61 m2), from the ramp's leading edge to the cowl lip, its top just
  inside the wing and its bottom at the cowl lip's;
- the box's front cap becomes the cowl: from the inlet face's 4.38 x 1.65 m at the cowl lip out to the box's
  9.16 x 2.30 m at 28.1 m from the nose (overlapping the box 0.2 m), its top flush with the box's;
- the box's rear section starts there (its back end where it was).
"""
import re
import sys

BOX_REAR = "proceduralTankLiquid_4000000002"
BOX_CAP = "proceduralTankLiquid_4000000003"
OLD = ("stackPoint1_4292858290", "stackPoint1_4292857444", "ramAirIntake_4292861346", "ramAirIntake_4292856964")
TEMPLATE = "Concorde FAR.craft"
TEMPLATE_PART = "FARTest.ConcordeIntake_4293186386"
NEW_IDS = ("FARTest.XB70Intake_4000000040", "FARTest.XB70Intake_4000000041")
NEW_PIDS = ("3311440040", "3311440041")

NOSE_Z = 27.9238              # the craft's nose (the root fuselage: z -0.0164, 55.88 m long)
RAMP_LE = NOSE_Z - 23.0       # the splitter ramp's leading edge (the inlets' front)
COWL = NOSE_Z - 24.7          # the cowl lip (the inlets' back, the cowl's front)
FULL = NOSE_Z - 28.1          # the box at full width
OVERLAP = 0.2
INLET_W, INLET_H = 2.19, 1.65
BOX_W, BOX_H = 9.16, 2.30
# the intake model's origin from its face's centre at its scale, measured on the SPH three-view (the first build, the
# origin put 0.68 m behind the face's centre, had the face 0.2 m further forward and the opening 0.6 m low). The model's
# opening is the lower 0.32 of its 0.408 box (a unit of scale): at XB70.cfg's 4.04 the opening, 1.29 m, left a gap under
# the wing (origin 0.61) or 0.35 m of the cowl's face below it (0.91). At 5.26 (2026-12-06) the SPH front view had the
# opening 0.09 m low at both ends with the origin 0.89; 0.96 puts it from just inside the wing to the cowl lip's bottom
FACE_TO_ORIGIN = 0.88
ORIGIN_ABOVE_FACE = 0.96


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


def pos(block):
    return [float(v) for v in re.search(r"(?m)^\tpos = (\S+)$", block).group(1).split(",")]


def set_line(block, key, value, tabs=1):
    pat = r"(?m)^%s%s = .*$" % ("\t" * tabs, key)
    assert re.search(pat, block), key
    return re.sub(pat, lambda m: "%s%s = %s" % ("\t" * tabs, key, value), block, count=1)


def set_attn(block, half):
    return re.sub(r"(?m)^(\tattN = (?:top|bottom),Null_0_0\|)(-?)[\d.]+(\|0_0\|-?1\|0_0\|)(-?)[\d.]+(\|.*)$",
                  lambda m: "%s%s%.7g%s%s%.7g%s" % (m.group(1), m.group(2), half, m.group(3), m.group(4), half, m.group(5)),
                  block)


def set_spine(block, length, nodes):
    """the Spine's length and its SPINE_NODEs' (position, sizeH, sizeV, offsetV), in order"""
    at = block.index("name = ProceduralShapeSpine")
    end = block.index("\n\t}", at)
    s = block[at:end]
    s = re.sub(r"(?m)^(\t\tlength = )\S+$", lambda m: m.group(1) + "%.7g" % length, s, count=1)
    found = list(re.finditer(r"\t\tSPINE_NODE\n\t\t\{\n(.*?)\t\t\}\n", s, re.S))
    assert len(found) == len(nodes), (len(found), len(nodes))
    out, last = [], 0
    for m, (p, h, v, off) in zip(found, nodes):
        body = m.group(1)
        for key, val in (("position", p), ("sizeH", h), ("sizeV", v), ("offsetV", off)):
            body = re.sub(r"(?m)^(\t\t\t%s = )\S+$" % key, lambda mm: mm.group(1) + "%.7g" % val, body, count=1)
        out.append(s[last:m.start(1)] + body)
        last = m.end(1)
    out.append(s[last:])
    return block[:at] + "".join(out) + block[end:]


def main(src, dst):
    text = open(src, encoding="utf-8").read().replace("\r\n", "\n")
    spans = part_spans(text)
    blocks = {pid: text[s:e] for s, e, pid in spans}
    for o in OLD:
        assert o in blocks, o

    rear, cap = blocks[BOX_REAR], blocks[BOX_CAP]
    rp = pos(rear)
    old_len = float(re.search(r"(?m)^\t\tlength = (\S+)$", rear[rear.index("name = ProceduralShapeSpine"):]).group(1))
    back = rp[2] - old_len / 2
    # the rear section from the box's full-width station back
    new_len = FULL - back
    bevel = 0.05 * old_len                                   # its base's bevel (node 1), the same length
    rear = set_spine(rear, new_len, [(0, 8.244, 1.84, 0), (bevel / new_len, BOX_W, BOX_H, 0),
                                     (1 - 0.0116 * old_len / new_len, BOX_W, BOX_H, 0), (1, BOX_W, BOX_H, 0)])
    rear = set_attn(rear, new_len / 2)
    rp[2] = back + new_len / 2
    rear = set_line(rear, "pos", "%.9g,%.9g,%.9g" % tuple(rp))
    blocks[BOX_REAR] = rear

    # the cowl: the inlet face at the cowl lip out to the box, centred on the box (offsetV: + is down), top flush
    cap_len = COWL - (FULL - OVERLAP)
    lift = BOX_H / 2 - INLET_H / 2
    cap = set_spine(cap, cap_len, [(0, BOX_W, BOX_H, 0), (OVERLAP / cap_len, BOX_W, BOX_H, 0),
                                   (1 - 0.02 / cap_len, 2 * INLET_W, INLET_H, -lift), (1, 2 * INLET_W, INLET_H, -lift)])
    cap = set_attn(cap, cap_len / 2)
    cp = [rp[0], rp[1], COWL - cap_len / 2]
    cap = set_line(cap, "pos", "%.9g,%.9g,%.9g" % tuple(cp))
    cap = re.sub(r"(?m)^\tlink = (?:%s)\n" % "|".join(re.escape(o) for o in OLD), "", cap)
    links = "".join("\tlink = %s\n" % n for n in NEW_IDS)
    i = cap.index("\tsrfN = ")
    cap = cap[:i] + links + cap[i:]
    blocks[BOX_CAP] = cap

    # the intakes, from the Concorde's
    tsrc = open(TEMPLATE, encoding="utf-8").read().replace("\r\n", "\n")
    tmpl = {pid: tsrc[s:e] for s, e, pid in part_spans(tsrc)}[TEMPLATE_PART]
    new_blocks = []
    y = rp[1] + lift + ORIGIN_ABOVE_FACE
    for k, side in enumerate((1, -1)):
        b = tmpl
        b = set_line(b, "part", NEW_IDS[k])
        b = set_line(b, "persistentId", NEW_PIDS[k])
        p = [rp[0] + side * INLET_W / 2, y, RAMP_LE - FACE_TO_ORIGIN]
        b = set_line(b, "pos", "%.9g,%.9g,%.9g" % tuple(p))
        b = set_line(b, "attPos", "0,0,0")
        d = [p[i] - cp[i] for i in range(3)]
        b = set_line(b, "attPos0", "%.7g,%.7g,%.7g" % (d[0], d[2], -d[1]))   # the cap's frame: x, z, -y
        b = set_line(b, "rot", "0,0,0,1")
        b = set_line(b, "attRot", "0.707106829,0,0,0.707106829")
        b = set_line(b, "attRot0", "-0.707106829,0,0,0.707106829")
        b = set_line(b, "sym", NEW_IDS[1 - k])
        b = set_line(b, "srfN", "srfAttach,%s,collisionMesh,0|0|0,0|0|0,0|0|0" % BOX_CAP)
        new_blocks.append(b)

    out, last = [], 0
    for s, e, pid in spans:
        out.append(text[last:s])
        if pid not in OLD:
            out.append(blocks[pid])
        last = e
    out.append(text[last:])
    result = "".join(out)
    # dropped blocks leave their separating newline; the new ones go at the end
    result = re.sub(r"\n{2,}(?=PART\n\{)", "\n", result).rstrip("\n") + "\n" + "".join(b + "\n" for b in new_blocks)
    open(dst, "w", encoding="utf-8", newline="\r\n").write(result)
    print("box rear %.2f -> %.2f m (front at %.2f); cowl %.2f m (%.2f to %.2f); intakes %.2f to %.2f, %.2f x %.2f m at y %.3f"
          % (old_len, new_len, FULL, cap_len, FULL - OVERLAP, COWL, RAMP_LE, COWL, INLET_W, INLET_H, y))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
