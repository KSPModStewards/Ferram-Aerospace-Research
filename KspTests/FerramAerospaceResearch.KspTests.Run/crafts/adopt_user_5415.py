"""The 5415 as edited by hand in the SPH (make_5415_dome.py's, the dome reshaped at its nose and set 0.4 m up into the
hull so they overlap a little): its node values within a slider step's rounding of the generated craft's put back to
those (the editor rounded every node it was clicked on to 0.001), the dome autostrutted to the heaviest part; then the
split craft from it (the main hull in three at its nodes nearest 0.305 and 0.695, the dome on the bow piece where it is).

    python adopt_user_5415.py USER.craft GENERATED.craft   -> Ship DTMB 5415.craft, Ship DTMB 5415 Split.craft (OUT or here)
"""
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, r"C:\Users\Matt\Downloads\ksp-claude\planecraft")
import craftio as cio  # noqa: E402
import split_hull  # noqa: E402

FIELDS = ("position", "sizeH", "sizeV", "offsetV", "offsetH", "tiltV", "tiltH")
ROUNDING = 0.0005 * 1.001


def spine_span(block):
    return cio.module_span(block, "ProceduralShapeSpine")


def nodes_of(module):
    return list(re.finditer(r"\t\tSPINE_NODE\n\t\t\{\n(.*?)\t\t\}\n", module, re.S))


def repair(user_block, gen_block, label):
    i, j = spine_span(user_block)
    gi, gj = spine_span(gen_block)
    um, gm = user_block[i:j], gen_block[gi:gj]
    un, gn = nodes_of(um), nodes_of(gm)
    assert len(un) == len(gn), (label, len(un), len(gn))
    out, last, fixed, kept = [], 0, 0, []
    for k, (a, b) in enumerate(zip(un, gn)):
        out.append(um[last:a.start()])
        body = a.group(0)
        gv = dict(re.findall(r"(?m)^\t\t\t(\w+) = (.*)$", b.group(1)))
        uv = dict(re.findall(r"(?m)^\t\t\t(\w+) = (.*)$", a.group(1)))
        for fld in FIELDS:
            if fld not in uv:
                continue
            g = float(gv.get(fld, 0.0))
            u = float(uv[fld])
            if u != g and abs(u - g) <= ROUNDING:
                body = re.sub(r"(?m)^(\t\t\t%s = ).*$" % fld, lambda m: m.group(1) + gv.get(fld, "0"), body, count=1)
                fixed += 1
            elif abs(u - g) > ROUNDING:
                kept.append("node %d %s %s -> %s" % (k, fld, gv.get(fld, "0"), uv[fld]))
        out.append(body)
        last = a.end()
    out.append(um[last:])
    print("%s: %d values put back from the editor's rounding; edits kept: %s" % (label, fixed, "; ".join(kept) or "none"))
    return user_block[:i] + "".join(out) + user_block[j:]


def generator_order(block):
    """the part's Spine module with its blocks in ships.py's order (its values, CROSS_SECTIONs, SPINE_NODEs, then
    EVENTS, ACTIONS, UPGRADESAPPLIED), as split_hull.py reads it; KSP saves EVENTS and ACTIONS first, nodes before sections"""
    i, j = spine_span(block)
    mod = block[i:j]
    subs = list(re.finditer(r"(?ms)^\t\t(\w+)\n\t\t\{\n.*?^\t\t\}\n", mod))
    body_start = mod.index("{\n") + 2
    values = re.sub(r"(?ms)^\t\t(\w+)\n\t\t\{\n.*?^\t\t\}\n", "", mod[body_start:mod.rindex("\t}\n")])
    order = ["CROSS_SECTION", "SPINE_NODE", "EVENTS", "ACTIONS", "UPGRADESAPPLIED"]
    known = [m for m in subs if m.group(1) in order]
    other = [m.group(0) for m in subs if m.group(1) not in order]
    blocks = "".join(m.group(0) for name in order for m in known if m.group(1) == name)
    new = mod[:body_start] + values + "".join(other) + blocks + "\t}\n"
    return block[:i] + new + block[j:]


def vec(block, key):
    return np.array([float(v) for v in re.search(r"(?m)^\t%s = (.*)$" % key, block).group(1).split(",")])


def main():
    user, gen = sys.argv[1], sys.argv[2]
    out_dir = os.environ.get("OUT", HERE)
    utext = open(user, encoding="utf-8-sig").read().replace("\r\n", "\n")
    gtext = open(gen, encoding="utf-8-sig").read().replace("\r\n", "\n")
    head, ub = cio.split_parts(utext)
    _, gb = cio.split_parts(gtext)
    assert len(ub) == 2 and len(gb) == 2
    hull = repair(ub[0], gb[0], "main hull")
    dome = repair(ub[1], gb[1], "dome")
    dome = cio.setf_add(dome, "autostrutMode", "Heaviest")
    head = re.sub(r"(?m)^(description = .*?)( \(make_5415_dome\.py\))?$",
                  lambda m: m.group(1) + " (make_5415_dome.py, then edited in the SPH: the dome's nose reshaped and the dome "
                            "set into the hull, adopt_user_5415.py)", head, count=1)
    one = os.path.join(out_dir, "Ship DTMB 5415.craft")
    open(one, "w", encoding="utf-8", newline="\n").write(head + hull + dome)
    print("wrote", one)

    # the split: the hull's own attachments dropped (split_part gives the pieces theirs), the dome on the bow piece
    h0 = generator_order(cio.drop_lines(cio.drop_lines(hull, "attN"), "link"))
    i, j = spine_span(h0)
    length = float(re.search(r"(?m)^\t\tlength = (.*)$", h0[i:j]).group(1))
    pos = sorted(float(m.group(1)) for m in re.finditer(r"(?m)^\t\t\tposition = (.*)$", h0[i:j]))
    cuts = [min(pos, key=lambda p: abs(p - c)) for c in (0.305, 0.695)]
    pieces = split_hull.split_part(h0, cuts, 4200000000)
    # (the stern piece takes the hull's pose; its editor offset, attPos, folded in: pos = attPos0 + attPos for the root)
    pieces[0] = (cio.setf(pieces[0][0], "attPos", "0,0,0"), pieces[0][1])
    bow_block, bow_name = pieces[-1]
    bow_pos, bow_rot = vec(bow_block, "pos"), vec(bow_block, "rot")
    d = cio.drop_lines(cio.drop_lines(dome, "attN"), "link")
    dpos = vec(d, "pos")
    d = cio.setf(d, "attPos0", cio.fmt(cio.qrot(cio.qinv(bow_rot), dpos - bow_pos)))
    d = cio.setf(d, "attPos", "0,0,0")
    d = d.replace("\tEVENTS\n", "\tattN = bottom,%s\n\tEVENTS\n" % bow_name, 1)
    bow_block = cio.add_links(bow_block, [cio.part_id(d)]).replace("\tEVENTS\n", "\tattN = top,%s\n\tEVENTS\n" % cio.part_id(d), 1)
    pieces[-1] = (bow_block, bow_name)
    head_s = re.sub(r"(?m)^ship = .*$", "ship = Ship DTMB 5415 Split", head)
    head_s = re.sub(r"(?m)^(description = .*)$", lambda m: m.group(1) + "; the main hull split into 3 parts at spine positions "
                    "%s (crafts/split_hull.py)" % ", ".join("%.4f" % c for c in cuts), head_s, count=1)
    split = os.path.join(out_dir, "Ship DTMB 5415 Split.craft")
    open(split, "w", encoding="utf-8", newline="\n").write(head_s + "".join(b for b, _ in pieces) + d)
    print("wrote %s: cuts %.4f, %.4f; comFrom %.2f" % (split, cuts[0], cuts[1], -(cuts[0] / 2 - 0.5) * length))


if __name__ == "__main__":
    main()
