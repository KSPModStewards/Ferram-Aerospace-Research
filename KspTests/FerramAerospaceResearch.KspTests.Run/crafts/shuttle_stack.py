"""The Space Shuttle launch stack for FAR's real-rocket test (RealAircraftTests.RealShuttle_Ascent): the Orbiter FAR craft as
it is, with the External Tank and two Solid Rocket Boosters as Spine bodies of revolution under it (the X-15 FAR craft's
root as their donor), three SSMEs on the orbiter's base and the boosters' nozzles (mods/FARTestAirliners/Shuttle.cfg),
a tank inside the ET for them to burn and the orbiter's probe core.

    python shuttle_stack.py "Space Shuttle Orbiter FAR.craft" "X-15 FAR.craft" "Space Shuttle FAR.craft"

Dimensions: Lockheed LMSC-HEC TR D951415 (NASA CR-179077, NTRS 19870012425), Figs 2-1, 2-3 and 2-4:
- the stack: the orbiter's nose (Xo 236) 654.5 in aft of the ET's tip (XT 322.5), so XT = Xo + 741; the boosters' tips
  (XB 200) 420.5 in aft of it, XT = XB + 543 (SRB_XT), 250.5 in either side of the ET's axis and on its plane (ZB 0 = ZT 400),
  which is 336.5 in under the orbiter's Zo 400;
- the ET: 331.0 in across, its forward ogive from the nose cap (XT 371.8) to the barrel (XT 852.8), the barrel to the
  aft dome's tangent (XT 2048.9), the dome to XT 2173.0. The ogive here is tangent to the barrel through the cap's end:
  913 in in radius, 31.8 deg at the cap, as the drawing's 31 deg 31 min there (its 612 in radius fits no arc through
  both ends without bulging past the barrel);
- the boosters: 146 in across, the nose cone from the tip (XB 200) to the forward skirt (XB 392, one straight cone in the
  drawing, 20.8 deg), the aft skirt from XB 1830.6 to its base at XB 1930.6, the nozzle's exit (148.5 in) at XB 1989.6.
Measured off the drawings (not dimensioned): the orbiter's belly 219 in above the ET's axis (the side view, Fig 2-1; it
puts Zo 400 at the orbiter body's axis within 0.13 m), the aft skirt's base 192 in across (Fig 2-4), the ET's nose cap a
30 deg cone. The SSMEs: Zo 443 (centre) and Zo 342.5 at Yo +-53 (lower), their mounts on the orbiter body's base; the
orbiter parallel to the ET.
The orbiter-ET attachments as Spine struts (the forward bipod at Xo 378 / XT 1129.9, the aft struts, crossbeam and a
diagonal at Xo 1317 / XT 2058, Yo +-96.5), and the orbiter's gear up. The orbiter craft is orbiter_shape.py's.
"""
import math
import re
import os
import sys

# craftio and the planecraft helpers: the planecraft checkout, from PLANECRAFT
sys.path.insert(0, os.environ.get("PLANECRAFT", r"C:\Users\Matt\Downloads\ksp-claude\planecraft"))
import craftio as cio  # noqa: E402

IN = 0.0254
ORB_NOSE_Z = 32.3744 / 2           # the orbiter Spine's nose (position 1) ahead of its root, m
ORB_BELLY_Y = 2.882                # the orbiter body's lowest point (its Spine's mid-body nodes), m
ORB_TAIL_Z = -32.3744 / 2          # the orbiter body's base
ET_AXIS_Y = ORB_BELLY_Y - 219 * IN
ZO400_Y = ET_AXIS_Y + 336.5 * IN
SRB_Y_OFF = 250.5 * IN
SRB_XT = 322.5 + 420.5 - 200       # XT of XB 0: the boosters' tips (XB 200) 420.5 in aft of the ET's tip (XT 322.5)
RAISE_Y = 17.7                     # the stack raised in the SPH (the orbiter craft's own frame built on, then moved)

ET_R = 331.0 / 2
ET_OGIVE = (371.8, 852.8)          # the ogive's ends (XT), in
ET_CAP_DEG = 30.0                  # the nose cap's half-angle (measured)
ET_DOME = (2048.9, 2173.02)        # the aft dome's tangent and end
SRB_R = 146.0 / 2
SRB_SKIRT = (1830.6, 1930.6, 192.0 / 2)
SRB_NOZZLE_EXIT_XB = 1989.6

# the engines: the stock Vector (SSME) model, its top node at its origin, its exit 1.6 m below at scale 1, the exit
# about VECTOR_EXIT m across (FAR's last cross-section, as the test's base rockets line reports it)
VECTOR_LEN = 1.6
VECTOR_EXIT = 1.45
SSME_EXIT = 2.30                   # m
SRB_EXIT = 148.5 * IN
SSMES = [(0.0, 443.0), (53.0, 342.5), (-53.0, 342.5)]   # (Yo, Zo) in


def z_xt(xt):
    return ORB_NOSE_Z - (xt - (236.0 + 741.0)) * IN


def ogive_r(x):
    """the ET's forward ogive: the arc tangent to the barrel at its start through the cap's end"""
    x0, x1 = ET_OGIVE
    r0 = (x0 - 322.5) * math.tan(math.radians(ET_CAP_DEG))
    h = ET_R - r0
    rho = ((x1 - x0) ** 2 + h * h) / (2 * h)
    return ET_R - rho + math.sqrt(rho * rho - (x1 - x) ** 2)


def et_profile():
    """(XT in, diameter m) front to back"""
    x0, x1 = ET_OGIVE
    pts = [(322.5, 0.1)]
    pts.append((x0, 2 * (x0 - 322.5) * math.tan(math.radians(ET_CAP_DEG)) * IN))
    for k in range(1, 12):
        x = x0 + (x1 - x0) * k / 12
        pts.append((x, 2 * ogive_r(x) * IN))
    pts.append((x1, 2 * ET_R * IN))
    t0, t1 = ET_DOME
    pts.append((t0, 2 * ET_R * IN))
    for k in range(1, 8):
        a = math.pi / 2 * k / 8
        pts.append((t0 + (t1 - t0) * math.sin(a), 2 * ET_R * math.cos(a) * IN))
    pts.append((t1, 0.1))
    return pts


def srb_profile():
    """(XB in, diameter m) front to back, the aft skirt's base blunt"""
    s0, s1, rs = SRB_SKIRT
    return [(200.0, 0.1), (392.0, 2 * SRB_R * IN), (s0, 2 * SRB_R * IN), (s1, 2 * rs * IN)]


def spine_nodes(profile, s0, s1):
    out = []
    for s, d in profile:
        out.append("\t\tSPINE_NODE\n\t\t{\n\t\t\tposition = %.6g\n\t\t\tsizeH = %.6g\n\t\t\tsizeV = %.6g\n\t\t\toffsetV = 0\n"
                   "\t\t\toffsetH = 0\n\t\t\ttiltV = 0\n\t\t\ttiltH = 0\n\t\t\tsection = Ellipse\n\t\t\tslopeAbove = Linear\n"
                   "\t\t}\n" % ((s1 - s) / (s1 - s0), d, d))
    return "".join(out)


def set_spine(block, profile, length):
    """the Spine's nodes, position 1 at the profile's first (front) station"""
    s0, s1 = profile[0][0], profile[-1][0]
    i, j = cio.module_span(block, "ProceduralShapeSpine")
    mod = block[i:j]
    mod = re.sub(r"\t\t(SPINE_NODE|CROSS_SECTION)\n\t\t\{\n.*?\n\t\t\}\n", "", mod, flags=re.S)
    mod = cio.setf(mod, "length", "%.6g" % length, tabs=2)
    mod = mod.rstrip("\n").rstrip("}").rstrip("\t") + spine_nodes(profile, s0, s1) + "\t}\n"
    return block[:i] + mod + block[j:]


def strip_modules(block):
    return re.sub(r"\t(MODULE|RESOURCE)\n\t\{\n.*?\n\t\}\n", "", block, flags=re.S)


def main(orbiter, x15, dst):
    text = open(orbiter, encoding="utf-8", newline="").read().replace("\r\n", "\n")
    head, blocks = cio.split_parts(text)
    root = blocks[0]
    root_name = re.search(r"(?m)^\tpart = (\S+)", root).group(1)
    root_pos = tuple(float(v) for v in re.search(r"(?m)^\tpos = (.+)$", root).group(1).split(","))
    q_fwd = cio.axis_angle((1, 0, 0), 90)          # part +y along craft +z (forward), as the orbiter's root
    parent = (root_name, root_pos, q_fwd)
    assert abs(root_pos[2]) < 1e-6 and abs(root_pos[1] - 6) < 1e-6, root_pos

    xtext = open(x15, encoding="utf-8", newline="").read().replace("\r\n", "\n")
    _, xblocks = cio.split_parts(xtext)
    donor = {cio.part_id(b): b for b in xblocks}
    body_d = donor["proceduralStructural_4000000001"]
    tank_d = donor["proceduralTankLiquid_4000000016"]
    probe_d = donor["probeCoreOcto2_4000000015"]

    pid = [4200000000]

    def nid():
        pid[0] += 1
        return pid[0]

    parts, children = [], []

    def body(profile_xt, x, y):
        name = "proceduralStructural_%d" % nid()
        f, b = profile_xt[0][0], profile_xt[-1][0]
        zc = (z_xt(f) + z_xt(b)) / 2
        blk = cio.place(body_d, name, nid(), (x, y, zc), q_fwd, parent)
        blk = set_spine(blk, profile_xt, (b - f) * IN)
        parts.append(blk)
        children.append(name)
        print("%s: XT %.1f to %.1f, %.2f m, axis at x %.2f y %.2f" % (name, f, b, (b - f) * IN, x, y))

    body(et_profile(), 0.0, ET_AXIS_Y)
    srb = [(xb + SRB_XT, d) for xb, d in srb_profile()]
    for side in (1, -1):
        body(srb, side * SRB_Y_OFF, ET_AXIS_Y)

    # the orbiter-ET attachments (CR-179077 Fig 2-1; HAER TX-116 sheet 3): the forward bipod's two legs from the orbiter's
    # belly at Xo 378 down to one fitting on the ET's top at XT 1129.9, and aft at Xo 1317 / XT 2058 a strut either side
    # (Yo +-96.5) from the orbiter down to the ET's flanks, their feet joined by the crossbeam over the ET and one diagonal
    et_top = ET_AXIS_Y + ET_R * IN

    def strut(a, b, d):
        a, b = map(lambda p: cio.np.array(p, float), (a, b))
        v = b - a
        length = float(cio.np.linalg.norm(v))
        u = v / length
        axis = cio.np.cross((0.0, 1.0, 0.0), u)
        q = cio.axis_angle(axis, math.degrees(math.acos(max(-1.0, min(1.0, u[1]))))) if cio.np.linalg.norm(axis) > 1e-9 \
            else cio.axis_angle((1, 0, 0), 0 if u[1] > 0 else 180)
        name = "proceduralStructural_%d" % nid()
        blk = cio.place(body_d, name, nid(), tuple((a + b) / 2), q, parent)
        blk = set_spine(blk, [(0.0, d), (length / IN, d)], length)
        parts.append(blk)
        children.append(name)

    yo_bipod, yo_aft = 30.0 * IN, 96.5 * IN
    z_bipod_orb, z_bipod_et = z_xt(378.0 + 741.0), z_xt(1129.9)
    for side in (1, -1):
        strut((side * yo_bipod, ORB_BELLY_Y, z_bipod_orb), (0.0, et_top, z_bipod_et), 0.25)
    z_aft = z_xt(2058.0)
    foot = math.sqrt(max(0.0, (ET_R * IN) ** 2 - yo_aft ** 2))
    for side in (1, -1):
        strut((side * yo_aft, ORB_BELLY_Y, z_aft), (side * yo_aft, ET_AXIS_Y + foot, z_aft), 0.35)
    strut((-yo_aft, ET_AXIS_Y + foot, z_aft), (yo_aft, ET_AXIS_Y + foot, z_aft), 0.3)        # the crossbeam
    strut((-yo_aft, ET_AXIS_Y + foot, z_aft), (yo_aft, ORB_BELLY_Y, z_aft + 0.4), 0.3)        # the diagonal
    print("struts: bipod Xo 378 -> XT 1129.9, aft at XT 2058 (+-%.2f m, feet %.2f m over the ET's axis)" % (yo_aft, foot))

    # the engines' fuel: a tank inside the ET's barrel
    name = "proceduralTankLiquid_%d" % nid()
    b = cio.place(tank_d, name, nid(), (0, ET_AXIS_Y, z_xt(1450)), q_fwd, parent)
    b = cio.set_mod(b, "ProceduralShapeCylinder", "diameter", "8")
    b = cio.set_mod(b, "ProceduralShapeCylinder", "length", "25")
    parts.append(b)
    children.append(name)

    engine = strip_modules(probe_d)
    # the SSMEs: their mounts on the orbiter body's base
    s = SSME_EXIT / VECTOR_EXIT
    for yo, zo in SSMES:
        name = "FARTest.SSME_%d" % nid()
        parts.append(cio.place(engine, name, nid(), (yo * IN, ZO400_Y + (zo - 400) * IN, ORB_TAIL_Z), q_fwd, parent))
        children.append(name)
    print("SSMEs: scale %.3f, exits %.2f m behind the orbiter's base" % (s, VECTOR_LEN * s))
    # the boosters' nozzles: their exits at XB 1989.6, the rest inside the booster
    s = SRB_EXIT / VECTOR_EXIT
    z_top = z_xt(SRB_NOZZLE_EXIT_XB + SRB_XT) + VECTOR_LEN * s
    for side in (1, -1):
        name = "FARTest.SRBNozzle_%d" % nid()
        parts.append(cio.place(engine, name, nid(), (side * SRB_Y_OFF, ET_AXIS_Y, z_top), q_fwd, parent))
        children.append(name)
    print("SRB nozzles: scale %.3f, mount %.2f m across, top at XB %.1f" % (s, 1.25 * s, SRB_NOZZLE_EXIT_XB - VECTOR_LEN * s / IN))

    # their surface attachments' normal across the part, as the orbiter's own parts have it: FAR's main axis takes each
    # attached part's vote from it (VehicleAerodynamics.CalculateVehicleMainAxis), and the default 0|1|0 voted the ET
    # and boosters (5,400 m3 of bounds to the orbiter body's 1,150) across the stack: a body fineness of 0.78
    parts = [b.replace(",collisionMesh,0|0|0,0|1|0,0|0|0", ",collisionMesh,0|0|0,0|0|-1,0|0|0") for b in parts]
    # the orbiter's landing gear up for the launch (Kerbal Foundries: the wheel's state, the adjustable gear's animation)
    blocks = [re.sub(r"(?m)^(\t\tpersistentState = )DEPLOYED$", r"\1RETRACTED", b) for b in blocks]
    blocks = [re.sub(r"(\t\tname = KSPWheelAdjustableGear\n(?:\t\t[^\n]*\n)*?\t\tanimationTime = )1\n", r"\g<1>0\n", b)
              for b in blocks]
    root = blocks[0]
    root = cio.add_links(root, children)
    head = re.sub(r"(?m)^ship = .*$", "ship = Space Shuttle FAR", head, count=1)
    head = re.sub(r"(?m)^description = .*$", "description = Space Shuttle launch stack for FAR's real-rocket test (shuttle_stack.py)",
                  head, count=1)
    out = head + root + "".join(blocks[1:]) + "".join(parts)
    # the whole stack raised (every part's pos, the root's attPos0; the others' are relative): the ET's bottom stood
    # 6.9 m under the SPH's floor, hidden in the editor; the boosters' nozzles, at the back, 8.2 m lower still
    out = re.sub(r"(?m)^(\tpos = )([-\d.e]+),([-\d.e]+),([-\d.e]+)$",
                 lambda m: "%s%s,%.6g,%s" % (m.group(1), m.group(2), float(m.group(3)) + RAISE_Y, m.group(4)), out)
    out = out.replace("\tattPos0 = %s\n" % cio.fmt(root_pos),
                      "\tattPos0 = %s\n" % cio.fmt((root_pos[0], root_pos[1] + RAISE_Y, root_pos[2])), 1)
    open(dst, "w", encoding="utf-8", newline="\r\n").write(out)
    print("%d parts -> %s" % (len(blocks) + len(parts), dst))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], sys.argv[3])
