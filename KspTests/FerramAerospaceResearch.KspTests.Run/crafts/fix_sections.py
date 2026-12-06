"""Drops coincident neighbouring vertices (the loop's last and first included) from every embedded CROSS_SECTION of
the given crafts, in place. CustomProceduralParts' SectionGeometry.Validate rejects a section with two neighbours closer
than 1e-4 and the Spine node falls back to the built-in Ellipse (KSP.log: "ignoring invalid embedded cross-section").
real_aircraft.py's rounded rectangles with a full bottom fillet closed back on their first point (1,0 ... 1,-0), so
the XB-70A, YF-12A, Concorde and Wright Flyer fuselages had flown as ellipses.

    python fix_sections.py "XB-70A FAR.craft" "YF-12A FAR.craft" ...
"""
import re
import sys


def dedupe(pts):
    out = []
    for p in pts:
        if not out or (p[0] - out[-1][0]) ** 2 + (p[1] - out[-1][1]) ** 2 >= 1e-8:
            out.append(p)
    while len(out) > 1 and (out[-1][0] - out[0][0]) ** 2 + (out[-1][1] - out[0][1]) ** 2 < 1e-8:
        out.pop()
    return out


def main(paths):
    for path in paths:
        raw = open(path, encoding="utf-8").read()
        crlf = "\r\n" in raw
        text = raw.replace("\r\n", "\n")
        fixed = [0]

        def section(m):
            head, body, tail = m.group(1), m.group(2), m.group(3)
            lines = body.split("\n")
            vs = [(i, l) for i, l in enumerate(lines) if re.match(r"\s*v = ", l)]
            pts = [tuple(float(x) for x in l.split("=", 1)[1].strip().split(",")) for _, l in vs]
            keep = dedupe(pts)
            if len(keep) == len(pts):
                return m.group(0)
            fixed[0] += 1
            indent = re.match(r"(\s*)", vs[0][1]).group(1)
            raw_vals = [l.split("=", 1)[1].strip() for _, l in vs]
            # keep the original text of each kept point (they are kept in order)
            kept, k = [], 0
            for p, rv in zip(pts, raw_vals):
                if k < len(keep) and p == keep[k]:
                    kept.append(rv)
                    k += 1
            first_v = vs[0][0]
            rest = [l for i, l in enumerate(lines) if not re.match(r"\s*v = ", l)]
            new = rest[:first_v] + ["%sv = %s" % (indent, v) for v in kept] + rest[first_v:]
            return head + "\n".join(new) + tail

        text = re.sub(r"(CROSS_SECTION\n\t*\{\n)(.*?)(\n\t*\})", section, text, flags=re.S)
        open(path, "w", encoding="utf-8", newline="\r\n" if crlf else "\n").write(text)
        print("%s: %d sections fixed" % (path, fixed[0]))


if __name__ == "__main__":
    main(sys.argv[1:])
