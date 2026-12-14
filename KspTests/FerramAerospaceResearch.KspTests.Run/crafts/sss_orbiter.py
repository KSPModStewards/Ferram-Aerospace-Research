"""The Space Shuttle System mod's Orbiter (giuliodondi/Space-Shuttle-System-realistic-aerodynamics) for
RealOrbiterSss_Entry: its parts fetched into mods/SPACE_SHUTTLE_SYSTEM (not in git: the repository has no licence, so
nothing of it is committed) and the craft assembled from them (crafts/Space Shuttle Orbiter SSS FAR.craft).

    python crafts/sss_orbiter.py

Fetched at COMMIT: the one-part Orbiter (ShuttleOrbiterBasicCabin: cabin, cargo bay, engine mount and both wings, its
aero the mod's FARSpaceShuttleAerodynamicModel), the fin and rudder, the elevons, the body flap and the OMS pods, the
models (.mu), the textures they name (.dds beside each model; FAR needs only the meshes, the screenshots the rest),
the part configs, its aero module's source (src/: the test plugin's SssShuttleModel.cs reads the tables from it; .txt,
or the Run project would compile it), and the mod's RO configs for them, their
:FOR[RealismOverhaul] made :FOR[SSSOrbiterTest] (FOR declares the mod: RO's NEEDS would hold for everything else).
sss_test.cfg strips what the instance has no mod for (RealFuels' tanks, RPM, RCS on its propellants, the IVA).
The mod's own FARShuttleAerodynamicModel.dll is not fetched: the test plugin has a module of that name (SssShuttleModel.cs)
doing what it does on this FAR. Left off: the SSMEs and OMS engines (engine parts), the main gear (stowed in the body).

The elevons, body flap and OMS pods sit as the editor's node snapping puts them (each child's node on its parent's,
no turn: their nodes face each other). The fin's and rudder's nodes (the RO config turns the fin's model 90 deg about
its y and moves the nodes with it) don't sit on their meshes, so those two are placed from their vertices
(RealOrbiterSss_Views' sssverts.csv): the fin's model upright again (its own x down, y forward: a -90 deg turn about the
Orbiter's y), its 8 m span on the fuselage's top line (2.7 m up), its root leading edge where the payload bay ends
(11.5 m behind the Orbiter's origin, as the real fin's root starts at the bay's aft end, Xo 1307); the rudder's hinge
(its own x, its wide root end at -x) along the fin's trailing edge, swept 36.7 deg, its chord aft.
"""
import math
import os
import re
import sys
import urllib.error
import urllib.request

COMMIT = "80fd13d5e142ea4a66cd3928b4f6b300611f030c"
RAW = "https://raw.githubusercontent.com/giuliodondi/Space-Shuttle-System-realistic-aerodynamics/%s/" % COMMIT
HERE = os.path.dirname(os.path.abspath(__file__))
MOD = os.path.join(HERE, "..", "mods", "SPACE_SHUTTLE_SYSTEM")
CRAFT = os.path.join(HERE, "Space Shuttle Orbiter SSS FAR.craft")

SH = "GameData/SPACE_SHUTTLE_SYSTEM/Parts/Shuttle/"
EN = "GameData/SPACE_SHUTTLE_SYSTEM/Parts/ShuttleEngines/"
RO = "GameData/RealismOverhaul/RO_SuggestedMods/SpaceShuttleSystem/"
FILES = [SH + f for f in (
    "ShuttleOrbiterBasicCabin.cfg", "ShuttleCargo.mu", "ShuttleEngMount.mu", "ShuttleCabin.mu", "SC-GEN-LG-B.mu",
    "ShuttleWingL.mu", "ShuttleWingR.mu", "ShuttleTail.cfg", "ShuttleTail.mu", "ShuttleTailControl.cfg",
    "ShuttleTailControl.mu", "ShuttleElevonL.cfg", "ShuttleElevonL.mu", "ShuttleElevonR.cfg", "ShuttleElevonR.mu",
    "ShuttleBodyFlap.cfg", "ShuttleBodyFlap.mu")] + [EN + f for f in (
    "ShuttleOMSPodL.cfg", "ShuttleOMSPodL.mu", "ShuttleOMSPodR.cfg", "ShuttleOMSPodR.mu")] + [RO + f for f in (
    "Fuselage.cfg", "WingSurfaces.cfg", "OMSPod.cfg")] + [
    "FARShuttleAerodynamicModel/FARSpaceShuttleAerodynamicModel.cs"]

# what the test instance has no mod for, off the parts used (RO's patches add some of it)
TEST_CFG = """// RealOrbiterSss_Entry (crafts/sss_orbiter.py): the SSS Orbiter's parts without what this instance has no mod for
@PART[ShuttleOrbiterBasicCabin|ShuttleOMSPodL|ShuttleOMSPodR|ShuttleTail|ShuttleTailControl|ShuttleElevonL|ShuttleElevonR|ShuttleBodyFlap]:FINAL
{
	!INTERNAL {}
	!MODULE[RasterPropMonitorComputer],* {}
	!MODULE[JSIExternalCameraSelector],* {}
	!MODULE[ModuleFuelTanks],* {}
	!MODULE[ModuleRCS*],* {}
	!MODULE[ModuleResourceConverter],* {}
	!MODULE[TankPriorityModule],* {}
	!MODULE[ModuleScience*],* {}
	!MODULE[TRReflection],* {}
	!MODULE[ModuleConnectedLivingSpace],* {}
	!MODULE[ModuleThermalMirror],* {}
	!MODULE[RealChuteModule],* {}
	!RESOURCE,* {}
	@MODULE[ModuleCommand] { %minimumCrew = 0 }
}
// the Enterprise's nose boom (the approach and landing tests' air-data probe): the mod's texture switch
// (ShuttleTextureSwitch.cfg, not fetched) shows it on its Enterprise variant only; without that switch it is always drawn.
// This one starts on the flight Orbiters' none
@PART[ShuttleOrbiterBasicCabin]:FINAL
{
	MODULE
	{
		name = ModuleB9PartSwitch
		moduleID = sssTestNoseBoom
		switcherDescription = Nose boom
		SUBTYPE
		{
			name = none
		}
		SUBTYPE
		{
			name = enterprise
			transform = NoseGuage
		}
	}
}
"""


def fetch():
    for f in FILES:
        rel = f[len("GameData/SPACE_SHUTTLE_SYSTEM/"):] if f.startswith("GameData/SPACE_SHUTTLE_SYSTEM/") \
            else "src/" + os.path.basename(f) + ".txt" if f.endswith(".cs") else "RO/" + os.path.basename(f)
        dst = os.path.join(MOD, rel)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        if not os.path.exists(dst):
            with urllib.request.urlopen(RAW + f.replace(" ", "%20")) as r:
                data = r.read()
            if rel.startswith("RO/"):
                data = data.replace(b":FOR[RealismOverhaul]", b":FOR[SSSOrbiterTest]")
            open(dst, "wb").write(data)
            print("fetched", rel, len(data))
    # the textures the models name (their .png names; the mod ships .dds of them beside each model), for screenshots
    for mu in sorted(set(os.path.join(MOD, f[len("GameData/SPACE_SHUTTLE_SYSTEM/"):]) for f in FILES if f.endswith(".mu"))):
        d = os.path.dirname(mu)
        sub = os.path.relpath(d, MOD).replace(os.sep, "/")
        for stem in sorted(set(m.decode() for m in re.findall(rb"([\x20-\x7e]{2,})\.(?:png|dds|tga)", open(mu, "rb").read()))):
            dst = os.path.join(d, stem + ".dds")
            if os.path.exists(dst) or os.path.exists(dst + ".missing"):
                continue
            try:
                with urllib.request.urlopen(RAW + "GameData/SPACE_SHUTTLE_SYSTEM/%s/%s.dds" % (sub, stem.replace(" ", "%20"))) as r:
                    data = r.read()
                open(dst, "wb").write(data)
                print("fetched", sub + "/" + stem + ".dds", len(data))
            except urllib.error.HTTPError:
                open(dst + ".missing", "w").close()   # not shipped beside this model: asked once
    open(os.path.join(MOD, "sss_test.cfg"), "w").write(TEST_CFG)


# ---------------------------------------------------------------------------------------------------- the nodes

def nodes(path, part_rx):
    """a part's stack nodes {name: (pos, dir)} from its cfg, with the RO patch's changes (@/% node_stack_X)"""
    out = {}
    for ln in open(path, encoding="utf-8", errors="replace"):
        m = re.match(r"\s*node_stack_(\w+)\s*=\s*([-0-9., ]+)", ln)
        if m:
            v = [float(x) for x in m.group(2).split(",")[:6]]
            out[m.group(1)] = (v[:3], v[3:6])
    # the RO patch's block for this part
    ro = open(os.path.join(MOD, "RO", "WingSurfaces.cfg"), encoding="utf-8", errors="replace").read() + \
        open(os.path.join(MOD, "RO", "Fuselage.cfg"), encoding="utf-8", errors="replace").read()
    for m in re.finditer(r"@PART\[([^\]]*)\][^{]*\{", ro):
        if not re.search(part_rx, m.group(1)):
            continue
        depth, i = 1, m.end()
        while depth and i < len(ro):
            depth += {"{": 1, "}": -1}.get(ro[i], 0)
            i += 1
        block = ro[m.end():i]
        # only the part's own lines (not a MODEL's)
        for n in re.finditer(r"^\s*[@%]node_stack_(\w+)\s*=\s*([-0-9., ]+)", block, re.M):
            v = [float(x) for x in n.group(2).split(",")[:6]]
            out[n.group(1)] = (v[:3], v[3:6])
    return out


# ---------------------------------------------------------------------------------------------------- quaternions (x, y, z, w)

def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def qinv(q):
    return (-q[0], -q[1], -q[2], q[3])


def qrot(q, v):
    x, y, z, _ = qmul(qmul(q, (v[0], v[1], v[2], 0)), qinv(q))
    return (x, y, z)


def norm(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def from_to(a, b):
    """Unity's FromToRotation: the shortest arc from a to b"""
    a, b = norm(a), norm(b)
    d = sum(x * y for x, y in zip(a, b))
    if d > 1 - 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    if d < -1 + 1e-9:
        # opposite: half a turn about an axis normal to a (Unity's choice: x unless a is along it)
        ax = (0.0, 1.0, 0.0) if abs(a[0]) > 0.9 else (1.0, 0.0, 0.0)
        ax = norm((ax[1] * a[2] - ax[2] * a[1], ax[2] * a[0] - ax[0] * a[2], ax[0] * a[1] - ax[1] * a[0]))
        return (ax[0], ax[1], ax[2], 0.0)
    c = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
    w = 1 + d
    n = math.sqrt(sum(x * x for x in c) + w * w)
    return (c[0] / n, c[1] / n, c[2] / n, w / n)


def mat_quat(cx, cy, cz):
    """the rotation taking x, y, z to the columns cx, cy, cz"""
    m = [[cx[0], cy[0], cz[0]], [cx[1], cy[1], cz[1]], [cx[2], cy[2], cz[2]]]
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        k = math.sqrt(tr + 1) * 2
        return ((m[2][1] - m[1][2]) / k, (m[0][2] - m[2][0]) / k, (m[1][0] - m[0][1]) / k, k / 4)
    i = max(range(3), key=lambda j: m[j][j])
    j, kk = (i + 1) % 3, (i + 2) % 3
    k = math.sqrt(1 + m[i][i] - m[j][j] - m[kk][kk]) * 2
    q = [0.0, 0.0, 0.0, (m[kk][j] - m[j][kk]) / k]
    q[i] = k / 4
    q[j] = (m[j][i] + m[i][j]) / k
    q[kk] = (m[kk][i] + m[i][kk]) / k
    return tuple(q)


def fmt(v):
    return ",".join("%.6g" % (0 if abs(c) < 1e-9 else c) for c in v)


# ---------------------------------------------------------------------------------------------------- the craft

def build():
    s = 1.5625  # RO's rescaleFactor on every part used: the models full size (their 0.64 x 1.5625), the nodes x 1.5625
    p_orb = os.path.join(MOD, "Parts", "Shuttle", "ShuttleOrbiterBasicCabin.cfg")
    orb = nodes(p_orb, r"ShuttleOrbiter")
    top = {"top": ((0, 0, 0), (0, -1, 0))}

    root_rot = (0.707107, 0.0, 0.0, 0.707107)   # the SPH's: the Orbiter's y (nose) forward, its -z (back) up
    root_pos = (0.0, 6.0, 0.0)
    parts = [dict(name="ShuttleOrbiterBasicCabin", id=4000000001, pos=root_pos, rot=root_rot, parent=None)]

    def attach(name, pid, parent, pnode, cnode, cnodes, rel=None):
        pp = parent["nodes"][pnode]
        cp = cnodes[cnode]
        # the child's turn from its parent: its node direction opposite the parent's
        if rel is None:
            rel = from_to(cp[1], tuple(-c for c in pp[1]))
        rot = qmul(parent["rot"], rel)
        at = qrot(parent["rot"], tuple(c * s for c in pp[0]))
        off = qrot(rot, tuple(c * s for c in cp[0]))
        pos = tuple(parent["pos"][i] + at[i] - off[i] for i in range(3))
        d = dict(name=name, id=pid, pos=pos, rot=rot, rel=rel, parent=parent, pnode=pnode, cnode=cnode, nodes=cnodes)
        parts.append(d)
        return d

    parts[0]["nodes"] = orb
    root = parts[0]
    # the elevons, body flap and OMS pods: "top" at their origin (the RO patches leave them)
    elevon_top = {"top": ((0, 0, 0), (0, -1, 0))}
    attach("ShuttleElevonL", 4000000002, root, "elevonL", "top", elevon_top)
    attach("ShuttleElevonR", 4000000003, root, "elevonR", "top", elevon_top)
    attach("ShuttleBodyFlap", 4000000004, root, "bodyflap", "top", {"top": ((0, 0, 0), (0, 1, 0))})
    attach("ShuttleOMSPodL", 4000000005, root, "OMSPodL", "top", {"top": ((0, 0, 0), (0, 1, 0))})
    attach("ShuttleOMSPodR", 4000000006, root, "OMSPodR", "top", {"top": ((0, 0, 0), (0, 1, 0))})
    # the fin and rudder placed in the Orbiter's own frame (x right, y forward, z down) from their vertices
    def place(name, pid, parent, own_pos, own_rot, cnode):
        rot = qmul(root_rot, own_rot)
        pos = tuple(root_pos[i] + qrot(root_rot, own_pos)[i] for i in range(3))
        d = dict(name=name, id=pid, pos=pos, rot=rot, rel=qmul(qinv(parent["rot"]), rot), parent=parent, pnode="Tail",
                 cnode=cnode, nodes={})
        parts.append(d)
        return d

    fin_rot = (0.0, -math.sqrt(0.5), 0.0, math.sqrt(0.5))   # -90 deg about y: own x -> down, y -> forward, z -> left
    # the fin's root (own x 2.6) 0.1 m into the fuselage's top (2.72 m up, z -2.72); its root leading edge (own y 3.9)
    # at the bay's aft end, y -11.5
    fin_pos = (0.0, -11.5 - 3.9, -2.62 - 2.62)
    t = place("ShuttleTail", 4000000007, root, fin_pos, fin_rot, "side")
    # the rudder: own x up its hinge from the root (its wide end at -x), y forward across the chord (aft = -y), z right;
    # the hinge along the fin's trailing edge (the recessed band from fin own (0.6, -0.9) at the root to (-4.5, -4.7) at
    # the tip: swept 36.7 deg from the vertical)
    sw = math.atan2(-0.9 + 4.7, 0.6 + 4.5)
    xr = (0.0, -math.sin(sw), -math.cos(sw))
    yr = (0.0, math.cos(sw), -math.sin(sw))
    zr = (1.0, 0.0, 0.0)
    rud_rot = mat_quat(xr, yr, zr)
    # its hinge's root end (own -3.05, 0.1) on the band's root end
    fin_te = tuple(fin_pos[i] + qrot(fin_rot, (0.6, -0.9, 0.0))[i] for i in range(3))
    hinge = qrot(rud_rot, (-3.05, 0.1, 0.0))
    place("ShuttleTailControl", 4000000008, t, tuple(fin_te[i] - hinge[i] for i in range(3)), rud_rot, "side")

    for p in parts:
        print("%-20s pos %-32s rot %-36s %s" % (p["name"], fmt(p["pos"]), fmt(p["rot"]),
                                              "rel " + fmt(p["rel"]) if p.get("rel") else ""))

    lines = ["ship = Space Shuttle Orbiter SSS FAR", "version = 1.12.5",
             "description = The Space Shuttle System mod's Orbiter (giuliodondi, %s): crafts/sss_orbiter.py" % COMMIT[:10],
             "type = SPH", "size = 24,8,37", "steamPublishedFileId = 0", "persistentId = 1977726980", "rot = 0,0,0,0",
             "missionFlag = Squad/Flags/default", "vesselType = Plane", "OverrideDefault = False,False,False,False",
             "OverrideActionControl = 0,0,0,0", "OverrideAxisControl = 0,0,0,0", "OverrideGroupNames = ,,,"]
    for p in parts:
        par = p["parent"]
        if par is None:
            att_pos0, att_rot0 = p["pos"], p["rot"]
        else:
            att_pos0 = qrot(qinv(par["rot"]), tuple(p["pos"][i] - par["pos"][i] for i in range(3)))
            att_rot0 = p["rel"]
        pid = "%s_%d" % (p["name"], p["id"])
        lines += ["PART", "{", "\tpart = " + pid, "\tpartName = Part", "\tpersistentId = %d" % (p["id"] - 2000000000),
                  "\tpos = " + fmt(p["pos"]), "\tattPos = 0,0,0", "\tattPos0 = " + fmt(att_pos0),
                  "\trot = " + fmt(p["rot"]), "\tattRot = 0,0,0,1", "\tattRot0 = " + fmt(att_rot0),
                  "\tmir = 1,1,1", "\tsymMethod = Mirror", "\tautostrutMode = Off", "\trigidAttachment = True",
                  "\tistg = -1", "\tresPri = 0", "\tdstg = 0", "\tsidx = -1", "\tsqor = -1", "\tsepI = -1",
                  "\tattm = 0", "\tsameVesselCollision = False", "\tmodCost = 0", "\tmodMass = 0", "\tmodSize = 0,0,0"]
        for c in parts:
            if c["parent"] is p:
                lines.append("\tlink = %s_%d" % (c["name"], c["id"]))
        for c in parts:
            if c["parent"] is p:
                lines.append("\tattN = %s,%s_%d" % (c["pnode"], c["name"], c["id"]))
        if par is not None:
            lines.append("\tattN = %s,%s_%d" % (p["cnode"], par["name"], par["id"]))
        lines += ["\tEVENTS", "\t{", "\t}", "\tACTIONS", "\t{", "\t}", "\tPARTDATA", "\t{", "\t}", "}"]
    open(CRAFT, "w", newline="\r\n").write("\n".join(lines) + "\n")
    print("->", CRAFT)


if __name__ == "__main__":
    fetch()
    build()
