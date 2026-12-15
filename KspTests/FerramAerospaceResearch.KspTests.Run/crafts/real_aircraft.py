"""The Boeing 737-800 and Concorde for FAR's real-aircraft tests (RealAircraftTests), from the RP-1 builds of planecraft
(the three-view / published-planform craft generator): their RO parts swapped for what the test instance has, the shapes,
places, rotations, symmetry and attachments kept.

    python real_aircraft.py "Real Boeing 737-800.craft" "Boeing 737-800 FAR.craft" "Boeing 737-800 FAR"
    python real_aircraft.py "Real Concorde.craft" "Concorde FAR.craft" "Concorde FAR"
    python concorde_c0.py "Concorde FAR.craft" "Concorde FAR.craft"   (its wing to the real root chord: see there)
    python real_aircraft.py "Real F-104G.craft" "F-104G FAR.craft" "F-104G FAR" \
        turboFanSize2=FARTest.J79.GE.11 IntakeRadialLong=FARTest.F104Intake

Extra arguments old=new swap a part for this craft only: planecraft's RP-1 build of the F-104G (planecraft/specs/f104.json,
from the FlightGear model) stands the Goliath in for its J79 and the Concorde's radial intake in for its side inlets;
mods/FARTestAirliners/F104.cfg has both. root=PART swaps the root part alone (the orbiter's fuselage, a structural
ProceduralParts part of the test mod's FARTestStructure type, its tank inside the only one that holds fuel); lf_t=T loads the tanks' liquid fuel to T tonnes in
all (shared by their capacities), so the craft weighs what the real one does in the editor:

    python real_aircraft.py "Real Space Shuttle Orbiter.craft" "Space Shuttle Orbiter FAR.craft" "Space Shuttle Orbiter FAR" \
        root=proceduralStructural lf_t=20.5

The sources are RP1-Stock's saves/easy/Ships/SPH crafts (RealismOverhaul, RealFuels, AJE through RO's engine configs).
Swaps:
- RO-RFTank-Integral (a ProceduralParts tank with RealFuels' tanks) -> proceduralTankLiquid of the test mod's
  FARTestAirframe tank type (mods/FARTestAirliners: a light airframe holding liquid fuel), its kerosene as LiquidFuel
  of the same mass (0.82 kg/L over LiquidFuel's 5 kg/unit; the tests set the fuel themselves); the shape modules
  (Spine, from CustomProceduralParts) as they are.
- RO-B9ProcWing-Supersonic / RO-B9ProcCS-Supersonic -> B9's TypeA / TypeB (RO's are renamed clones). The B9 panels'
  RealFuels wet-wing tanks are dropped: the tests set the weight they fly at themselves.
- turboFanSize2 on RO's CF6-6 config -> FARTest.CFM56.7B26, RO-Olympus593 -> FARTest.Olympus593.610 (mods/FARTestAirliners:
  the same stock models (the Goliath at 0.76 for the CFM56), AJE parameters for the real engines).
- RO-Mk1CockpitInline / proceduralAvionics (inside the fuselage) -> probeCoreOcto2 in its place.
- IntakeRadialLong (Concorde's intakes, scaled by ROLib's ModuleROIntakeScale) -> FARTest.ConcordeIntake: scaled to
  fill the nacelles' fronts, the real capture area.
- Kerbal Foundries gear stays.
Modules not in the instance (Kerbalism, kOS, texture switchers, RO's) are dropped; KSP gives the parts' own modules their
defaults.

The fuselages were built with the Spine as it was in ProceduralParts (b6db148), whose Rectangle profile took top and
bottom fillets (a radius of the fraction times the node's smaller half-extent). CustomProceduralParts' Rectangle is
sharp and reads no fillets, so a filleted node becomes a custom CROSS_SECTION of the same rounded rectangle in the
unit box (each node its own: the corners depend on its aspect), and the Spine samples 48 points a ring.

Every part is attached rigidly and autostrutted to its grandparent: Concorde's wing is a chain of chordwise B9 strips
that FAR's loads bent like a bird's wing, where the real one is stiff.
"""
import math
import re
import sys

KEEP_MODULES = ("ProceduralPart", "ProceduralShape", "GeometryPartModule", "FARAeroPartModule", "FARPartModule",
                "FARWingAerodynamicModel", "FARControllableSurface", "WingProcedural", "KSPWheel", "ModuleEnginesAJEJet",
                "ModuleAJEJet", "AJEInlet", "ModuleAlternator", "ModuleSurfaceFX", "ModuleAnimateGeneric",
                "FXModuleAnimateThrottle", "ModuleJettison", "ModuleLiftingSurface")
KEEP_RESOURCES = ("IntakeAir",)
KEROSENE_KG_PER_L, LF_KG_PER_UNIT = 0.82, 5.0

# part (cfg name with dots, as crafts write it) -> its replacement; None keeps it
SWAP = {
    "RO-RFTank-Integral": "proceduralTankLiquid",
    "RO-B9ProcWing-Supersonic": "B9.Aero.Wing.Procedural.TypeA",
    "RO-B9ProcCS-Supersonic": "B9.Aero.Wing.Procedural.TypeB",
    "turboFanSize2": "FARTest.CFM56.7B26",
    "RO-Olympus593": "FARTest.Olympus593.610",
    "RO-Mk1CockpitInline": "probeCoreOcto2",
    "proceduralAvionics": "probeCoreOcto2",
    "IntakeRadialLong": "FARTest.ConcordeIntake",
}
BARE = {"probeCoreOcto2"}   # swapped for a different part: no module or resource of the old one kept
TANKS = {"proceduralTankLiquid"}


def blocks(text, key, depth_tabs):
    """(start, end, name) of each `key { ... }` block at the given indent, end past its closing brace's newline."""
    ind = "\t" * depth_tabs
    out = []
    for m in re.finditer(r"(?m)^%s%s\n%s\{\n" % (ind, key, ind), text):
        close = text.index("\n%s}\n" % ind, m.end() - 1)
        body = text[m.start():close + len(ind) + 3]
        nm = re.search(r"(?m)^%s\tname = (\S+)" % ind, body)
        out.append((m.start(), close + len(ind) + 3, nm.group(1) if nm else None))
    return out


def tank_switcher(tank_type="FARTestAirframe"):
    return ("\tMODULE\n\t{\n\t\tname = TankContentSwitcher\n\t\tisEnabled = True\n\t\ttankType = " + tank_type + "\n"
            "\t\tstagingEnabled = True\n\t\tEVENTS\n\t\t{\n\t\t}\n\t\tACTIONS\n\t\t{\n\t\t}\n"
            "\t\tUPGRADESAPPLIED\n\t\t{\n\t\t}\n\t}\n")


def convert_part(block, old, new):
    kerosene_l = 0.0
    for s, e, name in reversed(blocks(block, "RESOURCE", 1)):
        amt = float(re.search(r"amount = (\S+)", block[s:e]).group(1))
        if name == "Kerosene":
            kerosene_l += amt
        if name not in KEEP_RESOURCES or new in BARE:
            block = block[:s] + block[e:]
    for s, e, name in reversed(blocks(block, "MODULE", 1)):
        if new in BARE or not name.startswith(KEEP_MODULES):
            block = block[:s] + block[e:]
    if new in TANKS:
        lf = kerosene_l * KEROSENE_KG_PER_L / LF_KG_PER_UNIT
        mods = blocks(block, "MODULE", 1)
        at = mods[-1][1] if mods else block.rindex("}")
        res = ("\tRESOURCE\n\t{\n\t\tname = LiquidFuel\n\t\tamount = %.4f\n\t\tmaxAmount = %.4f\n\t\tflowState = True\n"
               "\t\tisTweakable = True\n\t\thideFlow = False\n\t\tisVisible = True\n\t\tflowMode = Both\n\t}\n" % (lf, lf)
               if lf > 0 else "")
        block = block[:at] + tank_switcher() + res + block[at:]
    return block


def rounded_rect_unit(rh, rv, ft, fb, steps=6):
    """The old Spine's rounded rectangle (half-extents rh, rv; fillet fractions ft, fb of the smaller one) in the unit
    box, CCW from the middle of the right side."""
    m = min(rh, rv)
    tr, br = max(0.0, min(1.0, ft)) * m, max(0.0, min(1.0, fb)) * m
    pts = [(rh, 0.0)]
    for (cx, cy, r, a0, sharp) in ((rh - tr, rv - tr, tr, 0, (rh, rv)), (-(rh - tr), rv - tr, tr, 90, (-rh, rv)),
                                   (-(rh - br), -(rv - br), br, 180, (-rh, -rv)), (rh - br, -(rv - br), br, 270, (rh, -rv))):
        if r < 1e-4:
            pts.append(sharp)
            continue
        for i in range(steps + 1):
            a = math.radians(a0 + 90.0 * i / steps)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    out = []
    for x, y in pts:
        u = (x / rh, y / rv)
        if not out or abs(u[0] - out[-1][0]) > 1e-6 or abs(u[1] - out[-1][1]) > 1e-6:
            out.append(u)
    # a full bottom fillet's last arc ends back at the start: CPP rejects a section whose neighbours (the loop's
    # last and first included) coincide, and falls back to an ellipse
    if len(out) > 1 and abs(out[-1][0] - out[0][0]) <= 1e-6 and abs(out[-1][1] - out[0][1]) <= 1e-6:
        out.pop()
    return out


def spine_sections(block, prefix):
    """A part's Spine with its filleted Rectangle nodes as custom sections (see the module docstring)."""
    m = re.search(r"\tMODULE\n\t\{\n\t\tname = ProceduralShapeSpine\n", block)
    if not m:
        return block
    end = block.index("\n\t}\n", m.start()) + 4
    mod = block[m.start():end]
    sections, k = [], 0

    def node(nm):
        nonlocal k
        body = nm.group(0)

        def val(key, d=0.0):
            v = re.search(r"\t%s = (\S+)" % key, body)
            return float(v.group(1)) if v else d

        ft, fb = val("filletTop"), val("filletBottom")
        body = re.sub(r"\t\t\t(filletTop|filletBottom|stretch) = .*\n", "", body)
        if "profile = Rectangle" not in body or (ft <= 0 and fb <= 0):
            return body
        rh, rv = val("sizeH") / 2, val("sizeV") / 2
        if rh < 1e-3 or rv < 1e-3:
            return body
        name = "%s %02d" % (prefix, k)
        k += 1
        sections.append("\t\tCROSS_SECTION\n\t\t{\n\t\t\tname = %s\n" % name +
                        "".join("\t\t\tv = %.5f,%.5f\n" % u for u in rounded_rect_unit(rh, rv, ft, fb)) + "\t\t}\n")
        return body.replace("profile = Rectangle", "section = " + name)

    mod = re.sub(r"\t\tSPINE_NODE\n\t\t\{\n(?:\t\t\t.*\n)*?\t\t\}\n", node, mod)
    mod = re.sub(r"\t\tsectionPoints = .*\n", "", mod)
    key = "\t\tname = ProceduralShapeSpine\n"
    head = mod.index(key) + len(key)
    mod = mod[:head] + "\t\tsectionPoints = 48\n" + mod[head:]
    first = mod.find("\t\tSPINE_NODE\n")
    if first >= 0:
        mod = mod[:first] + "".join(sections) + mod[first:]
    return block[:m.start()] + mod + block[end:]


def stiffen(block):
    block = re.sub(r"(?m)^	autostrutMode = .*$", "	autostrutMode = Grandparent", block)
    return re.sub(r"(?m)^	rigidAttachment = .*$", "	rigidAttachment = True", block)


def solid(block):
    """a Spine solid, not a shell: FAR's voxel fill sweeps along the body, so a shell open at one end (the F-104's
    nozzle exit) stays hollow from there to the next part inside it, a dip in the area distribution"""
    return re.sub(r"(?m)^\t\tshellMode = True$", "\t\tshellMode = False", block)


def main(src, dst, ship, *swaps):
    root_new, lf_t = None, None
    for sw in swaps:
        old, new = sw.split("=", 1)
        if old == "root":
            root_new = new
        elif old == "lf_t":
            lf_t = float(new)
        else:
            SWAP[old] = new
    text = open(src, encoding="utf-8").read().replace("\r\n", "\n")
    text = re.sub(r"(?m)^ship = .*$", "ship = " + ship, text, count=1)
    text = re.sub(r"(?m)^description = .*$", lambda m: m.group(0) + " (FAR test build: real_aircraft.py)", text, count=1)
    parts = blocks(text, "PART", 0)
    rename = {}
    for k, (s, e, _) in enumerate(parts):
        pid = re.search(r"(?m)^\tpart = (\S+)$", text[s:e]).group(1)
        name, num = pid.rsplit("_", 1)
        if k == 0 and root_new:
            rename[pid] = root_new + "_" + num
        elif name in SWAP:
            rename[pid] = SWAP[name] + "_" + num
    out, last = [], 0
    for k, (s, e, _) in enumerate(parts):
        out.append(text[last:s])
        block = text[s:e]
        pid = re.search(r"(?m)^\tpart = (\S+)$", block).group(1)
        name = pid.rsplit("_", 1)[0]
        new = root_new if k == 0 and root_new else SWAP.get(name, name)
        block = convert_part(block, name, new)
        if k == 0 and new == "proceduralStructural":
            mods = blocks(block, "MODULE", 1)
            at = mods[-1][1] if mods else block.rindex("}")
            block = block[:at] + tank_switcher("FARTestStructure") + block[at:]
        block = spine_sections(block, "%s %s" % (ship, pid.rsplit("_", 1)[1]))
        block = solid(stiffen(block))
        out.append(block)
        last = e
    out.append(text[last:])
    text = "".join(out)
    if lf_t is not None:
        # the tanks' liquid fuel to lf_t tonnes, shared by their capacities
        caps = [float(m.group(1)) for m in re.finditer(r"\t\tname = LiquidFuel\n\t\tamount = \S+\n\t\tmaxAmount = (\S+)", text)]
        want = lf_t * 1000 / LF_KG_PER_UNIT
        share = min(1.0, want / sum(caps)) if caps else 0.0
        text = re.sub(r"(\t\tname = LiquidFuel\n\t\tamount = )\S+(\n\t\tmaxAmount = (\S+))",
                      lambda m: "%s%.4f%s" % (m.group(1), float(m.group(3)) * share, m.group(2)), text)
        print("liquid fuel %.2f t of %.2f t" % (share * sum(caps) * LF_KG_PER_UNIT / 1000, sum(caps) * LF_KG_PER_UNIT / 1000))
    # every reference to a renamed part (part, link, attN, srfN, sym), whole tokens only
    if rename:
        pat = re.compile(r"(?<![\w.-])(%s)(?![\w.-])" % "|".join(re.escape(k) for k in sorted(rename, key=len, reverse=True)))
        text = pat.sub(lambda m: rename[m.group(1)], text)
    left = sorted({n.rsplit("_", 1)[0] for n in re.findall(r"(?m)^\tpart = (\S+)$", text)})
    open(dst, "w", encoding="utf-8", newline="\r\n").write(text)
    print("%s: %d parts (%s)" % (dst, len(parts), ", ".join(left)))


if __name__ == "__main__":
    main(*sys.argv[1:])
