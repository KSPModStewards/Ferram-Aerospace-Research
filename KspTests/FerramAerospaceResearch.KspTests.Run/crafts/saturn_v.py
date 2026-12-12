"""The Saturn V (AS-503, Apollo 8) for FAR's real-rocket test (RealAircraftTests.RealSaturnV_Ascent), built from the X-15
FAR craft's parts as donors: one Spine body of revolution for the whole stack, four conical engine fairings, four B9
fins, five F-1s (mods/FARTestAirliners/SaturnV.cfg), a tank inside the S-IC for them to burn and a probe core.

    python saturn_v.py "X-15 FAR.craft" "Saturn V FAR.craft"

Dimensions: MSFC-MAN-503 (the SA-503 flight manual, NTRS 19750063889): Fig 1-3 stage diameters and lengths (S-IC 138 ft
long, 33 ft across, 63 ft across the fins; S-II 33 ft, 81.5 ft; S-IVB 21.7 ft, 59.3 ft with its 19 ft aft interstage cone
from 33 ft; IU 3 ft; 363 ft in all), Fig 5-1 (S-II from vehicle station 1541 to 2519 in), Fig 6-1 (S-IVB). The F-1
gimbal plane at station 100 (the S-IC's base), its nozzle exits 3.76 m across, the vehicle's bottom at station -115.
The spacecraft (the 81.2 ft left above the IU): SLA 28 ft, a cone from 21.7 ft to 12.83 ft; the service module's 9.6 ft
above it; the command module's 10.6 ft, its cone (with the boost protective cover) 33 deg to a 0.84 m top under the
tower (Boeing D5-15796-1, NTRS 20160013592, Fig 2-2: 33 deg 00 min; a straight line over the 10.6 ft made it 25 deg),
the 34 in below it the heat shield's edge at 12.83 ft; the launch escape system's tower (a 0.45 m rod standing in for the
truss), motor (0.66 m) and nose to the top.
The engine fairings: straight half-cones on the stage in D5-15796-1 Fig 6-6 (S-IC engine fairing and fin
instrumentation), their outer line 15 deg to the axis; not dimensioned there. Here on the outboard engines' axes 4.62 m
out: 5.4 m across from station 48 up to station 110 (over the engines' mounts), then a 15 deg cone to 0.5 m (10.7 m in
all; 24 deg over 7.0 m before, which took a local-slope estimate of their wave drag from CA 0.105 to 0.24). Estimated
across: 5.4 m. 48.0 ft across the fairings
against the 46.84 ft of MSFC's S-IC wind-tunnel model, NTRS 19710025625: 5.04 m across left the Rhinos' 5.25 m mounts
standing out of them at the base, a 15.5 m2 step facing the flow that the real shrouds hide) and the fins (on the
fairings, roots 7.17 m out, 2.43 m span) (root chord 3.6 m on the fairing, tip chord 1.8 m, tips 9.6 m out, the
trailing edge straight at station 48; the planform from the flight manual's drawing).
"""
import math
import re
import os
import sys

# craftio and the planecraft helpers: the planecraft checkout, from PLANECRAFT
sys.path.insert(0, os.environ.get("PLANECRAFT", r"C:\Users\Matt\Downloads\ksp-claude\planecraft"))
import craftio as cio  # noqa: E402

IN = 0.0254
S_BOT, S_TOP = 100.0, 4241.0             # the Spine's ends (station, in): the S-IC base, the LES nose
S_MID = (S_BOT + S_TOP) / 2
Y0 = 12.0                                # the axis's height in the SPH
PROFILE = [                              # (station in, diameter m)
    (100, 10.06), (2519, 10.06),         # S-IC, S-IC/S-II interstage, S-II
    (2747, 6.614), (3267, 6.614),        # S-IVB aft interstage cone, S-IVB, IU
    (3603, 3.91), (3752, 3.91),          # SLA, service module, the command module's heat shield edge
    (3845, 0.84),                        # command module (and boost protective cover): 33 deg
    (3850, 0.45), (3967, 0.45),          # LES tower
    (3972, 0.66), (4150, 0.66),          # LES motor
    (4241, 0.12),                        # LES nose cone and Q-ball
]
R_OUTBOARD = 4.62                        # outboard F-1 / fairing / fin axis radius (m)
FAIRING = (48.0, 10.72, 5.4, 0.5, 110.0)  # bottom station, length (m), bottom and top diameter (m), cylinder's top station
#                                           (the cone 15 deg: 2.45 m in radius over 9.14 m)
FIN = dict(te=48.0, root=3.6, tip=1.8, r_tip=9.6, le_edge=0.3, t_root=0.25, t_tip=0.12)
F1_SCALE = 1.4                           # the Rhino's model at 1.4: 5.65 m long (the F-1 5.79 m)
RHINO_TOP = 1.487975                     # its top node above its origin at scale 1
ANGLES = (45.0, 135.0, 225.0, 315.0)     # the outboard engines', fairings' and fins' positions about the axis


def z(station):
    return (station - S_MID) * IN


def spine_nodes(profile, s0, s1):
    out = []
    for s, d in profile:
        out.append("\t\tSPINE_NODE\n\t\t{\n\t\t\tposition = %.6g\n\t\t\tsizeH = %.6g\n\t\t\tsizeV = %.6g\n\t\t\toffsetV = 0\n"
                   "\t\t\toffsetH = 0\n\t\t\ttiltV = 0\n\t\t\ttiltH = 0\n\t\t\tsection = Ellipse\n\t\t\tslopeAbove = Linear\n"
                   "\t\t}\n" % ((s - s0) / (s1 - s0), d, d))
    return "".join(out)


def set_spine(block, profile, s0, s1, length):
    i, j = cio.module_span(block, "ProceduralShapeSpine")
    mod = block[i:j]
    mod = re.sub(r"\t\t(SPINE_NODE|CROSS_SECTION)\n\t\t\{\n.*?\n\t\t\}\n", "", mod, flags=re.S)
    mod = cio.setf(mod, "length", "%.6g" % length, tabs=2)
    mod = mod.rstrip("\n").rstrip("}").rstrip("\t") + spine_nodes(profile, s0, s1) + "\t}\n"
    return block[:i] + mod + block[j:]


def strip_modules(block):
    """a part block without its MODULE and RESOURCE nodes: KSP gives the part's own modules their defaults"""
    return re.sub(r"\t(MODULE|RESOURCE)\n\t\{\n.*?\n\t\}\n", "", block, flags=re.S)


def main(src, dst):
    text = open(src, encoding="utf-8").read()
    head, blocks = cio.split_parts(text)
    donor = {cio.part_id(b): b for b in blocks}
    root_d = donor["proceduralStructural_4000000001"]
    tank_d = donor["proceduralTankLiquid_4000000016"]
    probe_d = donor["probeCoreOcto2_4000000015"]
    wing_d = donor["B9.Aero.Wing.Procedural.TypeA_4000000002"]
    q_fwd = cio.axis_angle((1, 0, 0), 90)          # part +y along craft +z (forward), as the X-15's root
    q_wing = (-0.707107, 0, 0, -0.707107)           # the X-15's right wing: its span along craft +x
    pid = [4100000000]

    def nid():
        pid[0] += 1
        return pid[0]

    parts, children = [], []
    root_name = "proceduralStructural_%d" % nid()
    root_pos = (0, Y0, 0)
    root = cio.place(root_d, root_name, 3000000001, root_pos, q_fwd)
    root = set_spine(root, PROFILE, S_BOT, S_TOP, (S_TOP - S_BOT) * IN)
    parent = (root_name, root_pos, q_fwd)

    # the tank inside the S-IC and S-II: the F-1s' fuel (the test loads it to the test weight)
    name = "proceduralTankLiquid_%d" % nid()
    b = cio.place(tank_d, name, nid(), (0, Y0, z(900)), q_fwd, parent)
    b = cio.set_mod(b, "ProceduralShapeCylinder", "diameter", "9")
    b = cio.set_mod(b, "ProceduralShapeCylinder", "length", "40")
    parts.append(b)
    children.append(name)

    name = "probeCoreOcto2_%d" % nid()
    parts.append(cio.place(probe_d, name, nid(), (0, Y0, z(3000)), q_fwd, parent))
    children.append(name)

    s0, length, d_bot, d_top, s_cyl = FAIRING
    f_cyl = (s_cyl - s0) * IN / length

    def fair_d(station):   # the fairing's diameter at a station: the cylinder, then the cone
        f = (station - s0) * IN / length
        return d_bot if f <= f_cyl else d_bot + (d_top - d_bot) * (f - f_cyl) / (1 - f_cyl)

    for a in ANGLES:
        x, y = R_OUTBOARD * math.cos(math.radians(a)), R_OUTBOARD * math.sin(math.radians(a))
        name = "proceduralStructural_%d" % nid()
        b = cio.place(root_d, name, nid(), (x, Y0 + y, z(s0) + length / 2), q_fwd, parent)
        b = set_spine(b, [(0, d_bot), (f_cyl, d_bot), (1, d_top)], 0, 1, length)
        parts.append(b)
        children.append(name)

        # the fin: root on the fairing's surface at the root chord's middle, the trailing edge straight at FIN te
        f = FIN
        s_root_mid = f["te"] + f["root"] / 2 / IN
        fair_r = fair_d(s_root_mid) / 2
        r_root = R_OUTBOARD + fair_r - 0.05
        span = f["r_tip"] - r_root
        offset = (f["root"] - f["tip"]) / 2          # root chord's middle less the tip chord's, forward
        q = cio.qmul(cio.axis_angle((0, 0, 1), a), q_wing)
        ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
        name = "B9.Aero.Wing.Procedural.TypeA_%d" % nid()
        b = cio.place(wing_d, name, nid(), (r_root * ca, Y0 + r_root * sa, z(s_root_mid)), q, parent)
        for key, val in (("sharedBaseLength", span), ("sharedBaseWidthRoot", f["root"] - f["le_edge"]),
                         ("sharedBaseWidthTip", f["tip"] - f["le_edge"] / 2), ("sharedBaseOffsetTip", offset),
                         ("sharedBaseThicknessRoot", f["t_root"]), ("sharedBaseThicknessTip", f["t_tip"]),
                         ("sharedEdgeWidthLeadingRoot", f["le_edge"]), ("sharedEdgeWidthLeadingTip", f["le_edge"] / 2)):
            b = cio.set_mod(b, "WingProcedural", key, "%.6g" % val)
        parts.append(b)
        children.append(name)
        print("fin at %3.0f deg: root %.2f m out, span %.2f m, root chord %.2f, tip %.2f" % (a, r_root, span, f["root"], f["tip"]))

    # the F-1s: their gimbal (the model's top node) at the S-IC's base, station 100
    engine = strip_modules(probe_d)
    z_eng = z(S_BOT) - RHINO_TOP * F1_SCALE
    for x, y in [(0, 0)] + [(R_OUTBOARD * math.cos(math.radians(a)), R_OUTBOARD * math.sin(math.radians(a))) for a in ANGLES]:
        name = "FARTest.F1_%d" % nid()
        parts.append(cio.place(engine, name, nid(), (x, Y0 + y, z_eng), q_fwd, parent))
        children.append(name)

    root = cio.add_links(root, children)
    head = re.sub(r"(?m)^ship = .*$", "ship = Saturn V FAR", head, count=1)
    head = re.sub(r"(?m)^description = .*$", "description = Saturn V AS-503 for FAR's real-rocket test (saturn_v.py)", head, count=1)
    head = re.sub(r"(?m)^size = .*$", "size = 19.2,19.2,110.6", head, count=1)
    out = head + root + "".join(parts)
    open(dst, "w", encoding="utf-8", newline="\r\n").write(out)
    print("%d parts -> %s" % (1 + len(parts), dst))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
