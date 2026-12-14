"""The Orbiter's fuselage Spine to the HAER drawings of Discovery (HAER TX-116-A, sheets 4, 5 and 7: Starboard Elevation,
Fwd and Aft Elevations, Top Plan; Library of Congress, public domain, 3/16 in = 1 ft): the forward fuselage's upper line
and the OMS pods.

    python orbiter_shape.py "Space Shuttle Orbiter FAR.craft" "Space Shuttle Orbiter FAR.craft"

(after real_aircraft.py root=proceduralStructural lf_t=20.5; then shuttle_stack.py builds the stack from it). Running it
again changes nothing: it sets the shapes, it doesn't add to them.

Spine frame: position 1 at the nose, length 32.37 m; a node's V is down (offsetV > 0 lower), its section the unit box.

- The upper line from the nose cap (0.3 m) to the payload bay (7 m): planecraft's sections from FlightGear's model sat
  0.12-0.26 m low between 0.3 and 1.9 m and 0.2 m low at 5.3 m, against the node at 2.3 m on the line: a step up in front
  of the windows. Each of those nodes now takes the drawing's height above the bay's top line (UPPER, measured off the
  starboard elevation at 65.6 px/m), its belly where it was: sizeV and offsetV, the section's shape kept. The nose
  cap's sections (0.05-1 m) peaked at the top centre, a ridge down the nose seen head-on: their tops are an arc.
- The OMS pods: the sections aft of 28 m had them as low lobes no wider than the 5.5 m body; the drawings' pods are 7.65 m
  across their outer edges (top plan, aft elevation), widest 1.7 m under their tops, meeting the side walls 3.05 m under
  them; they start at 27.5 m and reach their full width 2.6 m on (the plan's rounded front). The sections' upper parts
  are now the aft elevation's outline (POD, from the centre line out), their lobe tops at their old heights (as drawn,
  6.5 m over the base's bottom); a node at 30.1 m added where the pods reach full width.
"""
import math
import re
import sys

# the drawing's upper line, (m from the nose, m above the payload bay's top line)
UPPER = [(0.03, -3.78), (0.53, -3.29), (0.93, -3.06), (1.33, -2.85), (2.03, -2.52), (2.53, -2.29), (3.03, -2.07),
         (3.53, -1.88), (4.03, -1.69), (4.33, -1.57), (4.63, -1.43), (5.03, -1.20), (5.63, -0.61), (6.03, -0.26),
         (6.53, -0.05), (7.03, 0.0)]
NOSE_RANGE = (0.25, 7.0)
RIDGE_RANGE = (0.05, 1.0)
# the pods' outline, right half from the centre line: (m out, m under the lobes' top)
POD = [(0.0, 0.38), (0.84, 0.43), (1.30, 0.15), (1.91, 0.0), (2.52, 0.08), (3.13, 0.46), (3.66, 1.07), (3.89, 1.68),
       (3.73, 2.36), (3.20, 3.05)]
POD_JOIN = 3.40          # m under the lobes' top where the outline meets the side wall
POD_START, POD_FULL = 27.5, 30.1


def interp(table, x):
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if x0 <= x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return table[0][1] if x < table[0][0] else table[-1][1]


def parse(module):
    length = float(re.search(r"\n\t\tlength = ([-\d.e]+)", module).group(1))
    nodes = []
    for m in re.finditer(r"\t\tSPINE_NODE\n\t\t\{\n(.*?)\n\t\t\}\n", module, re.S):
        d = dict(re.findall(r"\t\t\t(\w+) = (.*)", m.group(1)))
        nodes.append((m, d))
    secs = {}
    for m in re.finditer(r"\t\tCROSS_SECTION\n\t\t\{\n(.*?)\n\t\t\}\n", module, re.S):
        name = re.search(r"name = (.*)", m.group(1)).group(1)
        secs[name] = (m, [tuple(float(x) for x in v.split(",")) for v in re.findall(r"v = (.*)", m.group(1))])
    return length, nodes, secs


def node_text(d):
    keys = ("position", "sizeH", "sizeV", "offsetV", "offsetH", "tiltV", "tiltH", "section", "slopeAbove")
    return "\t\tSPINE_NODE\n\t\t{\n" + "".join("\t\t\t%s = %s\n" % (k, d[k]) for k in keys if k in d) + "\t\t}\n"


def section_text(name, pts):
    return "\t\tCROSS_SECTION\n\t\t{\n\t\t\tname = %s\n" % name + "".join("\t\t\tv = %.5g,%.5g\n" % p for p in pts) + "\t\t}\n"


def metric(d, pts):
    sh, sv, ov, oh = (float(d[k]) for k in ("sizeH", "sizeV", "offsetV", "offsetH"))
    return [(x * sh / 2 + oh, y * sv / 2 + ov) for x, y in pts]


def unit(ring):
    """a metric ring (x, V) to sizeH, sizeV, offsetV and the unit-box points"""
    xs, vs = [p[0] for p in ring], [p[1] for p in ring]
    half = max(abs(x) for x in xs)
    v0, v1 = min(vs), max(vs)
    ov, sv = (v0 + v1) / 2, v1 - v0
    return 2 * half, sv, ov, [(x / half, (v - ov) / (sv / 2)) for x, v in ring]


def pod_ring(ring, f):
    """a section's ring with its upper part the pods' outline, their lateral bulge times f (0 to 1); starts at the right
    side wall's middle and runs down, as planecraft's sections"""
    top = min(v for _, v in ring)
    bottom = max(v for _, v in ring)
    join = top + POD_JOIN
    # the lower part: straight side walls (the body's half-widths under the pods) and the bottom with its corners, in
    # ring order right -> left (the steps some aft sections had in their walls go)
    k = next(i for i, p in enumerate(ring) if p[1] > bottom - 0.35)
    order = ring[k:] + ring[:k]
    floor = []
    for p in order:
        if p[1] <= bottom - 0.35:
            break
        floor.append(p)
    walls = [p for p in ring if join < p[1] < bottom - 0.35]
    half_r = max([x for x, _ in walls if x > 0] + [floor[0][0]])
    half_l = -min([x for x, _ in walls if x < 0] + [floor[-1][0]])

    def bulge(x, half):
        return x if x <= half else half + f * (x - half)
    right = [(bulge(x, half_r), top + dv) for x, dv in POD]        # centre -> right wall, top down
    left = [(-bulge(x, half_l), top + dv) for x, dv in POD]
    sv = join + 0.05                                                # every pod ring starts just under the joint
    return [(half_r, sv), (half_r, floor[0][1] - 0.02)] + floor + [(-half_l, floor[-1][1] - 0.02), (-half_l, join)] + \
        left[::-1] + right[1:] + [(half_r, join)]


def main(src, dst):
    text = open(src, encoding="utf-8", newline="").read()
    crlf = "\r\n" in text
    text = text.replace("\r\n", "\n")
    i = text.index("\t\tname = ProceduralShapeSpine\n")
    j = text.index("\n\t}\n", i) + 1
    module = text[i:j]
    length, nodes, secs = parse(module)

    def dist(d):
        return (1 - float(d["position"])) * length

    def ring(d):
        return metric(d, secs[d["section"]][1])
    bay = min(v for _, v in ring(next(d for _, d in nodes if 12 < dist(d) < 20)))      # the bay's top line (V)

    new_nodes, new_secs = [], {}
    for m, d in nodes:
        x = dist(d)
        d = dict(d)
        if RIDGE_RANGE[0] < x < RIDGE_RANGE[1]:
            # the nose cap's sections peaked at the top centre (a ridge down the nose head-on): their tops an arc
            # through the outermost top point instead (the unit box's top, v = -1, kept at the centre)
            m0, pts = secs[d["section"]]
            top = [p for p in pts if p[1] < -0.8]
            xa, va = max((abs(p[0]), p[1]) for p in top)
            c = (1 + va) / (xa * xa)
            secs[d["section"]] = (m0, [(px, -(1 - c * px * px)) if (py < -0.8 and abs(px) < xa) else (px, py) for px, py in pts])
        if NOSE_RANGE[0] < x < NOSE_RANGE[1]:
            pts = secs[d["section"]][1]
            vmin, vmax = min(p[1] for p in pts), max(p[1] for p in pts)
            sv, ov = float(d["sizeV"]), float(d["offsetV"])
            belly = ov + sv / 2 * vmax
            upper = bay - interp(UPPER, x)
            sv2 = (belly - upper) / ((vmax - vmin) / 2)
            d["sizeV"], d["offsetV"] = "%.6g" % sv2, "%.6g" % (belly - sv2 / 2 * vmax)
            print("nose %5.2f m: upper %.3f -> %.3f above the bay" % (x, bay - (ov + sv / 2 * vmin), bay - upper))
        new_nodes.append(d)

    # the pods: the old sections aft of the pods' start, and a node where they reach full width
    out_nodes = []
    for k, d in enumerate(new_nodes):
        x = dist(d)
        if x > POD_START and not d["section"].startswith("Orbiter OMS"):
            prev = new_nodes[k - 1]
            if dist(prev) < POD_FULL < x and not any(abs(dist(n) - POD_FULL) < 0.05 for n in new_nodes):
                # the full-width node, between its neighbours (their rings interpolated where both have points)
                a, b = ring(prev), ring(d)
                t = (POD_FULL - dist(prev)) / (x - dist(prev))
                base = b if len(a) != len(b) else [(pa[0] + t * (pb[0] - pa[0]), pa[1] + t * (pb[1] - pa[1])) for pa, pb in zip(a, b)]
                sh, sv, ov, pts = unit(pod_ring(base, 1.0))
                name = "Orbiter OMS %.1f" % POD_FULL
                new_secs[name] = pts
                out_nodes.append({"position": "%.6g" % (1 - POD_FULL / length), "sizeH": "%.6g" % sh, "sizeV": "%.6g" % sv,
                                  "offsetV": "%.6g" % ov, "offsetH": "0", "tiltV": "0", "tiltH": "0", "section": name,
                                  "slopeAbove": d.get("slopeAbove", "Linear")})
                print("pods %5.2f m: added, %.2f m across" % (POD_FULL, sh))
            t = min(1.0, (x - POD_START) / (POD_FULL - POD_START))
            f = math.sqrt(1 - (1 - t) ** 2)          # the plan's rounded front
            sh, sv, ov, pts = unit(pod_ring(ring(d), f))
            name = "Orbiter OMS %.2f" % x
            new_secs[name] = pts
            d = dict(d, sizeH="%.6g" % sh, sizeV="%.6g" % sv, offsetV="%.6g" % ov, offsetH="0", section=name)
            print("pods %5.2f m: bulge %.2f, %.2f m across, %.2f m tall" % (x, f, sh, sv))
        out_nodes.append(d)

    body = re.sub(r"\t\t(SPINE_NODE|CROSS_SECTION)\n\t\t\{\n.*?\n\t\t\}\n", "", module, flags=re.S)
    used = {d["section"] for d in out_nodes}
    keep = [section_text(n, p) for n, (m, p) in secs.items() if n in used and n not in new_secs]
    body = body.rstrip("\t") + "".join(node_text(d) for d in out_nodes) + "".join(keep) + \
        "".join(section_text(n, p) for n, p in new_secs.items())
    text = text[:i] + body + text[j:]
    if crlf:
        text = text.replace("\n", "\r\n")
    open(dst, "w", encoding="utf-8", newline="").write(text)
    print("%d nodes -> %s" % (len(out_nodes), dst))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
