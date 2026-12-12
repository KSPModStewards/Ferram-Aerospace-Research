"""The Space Shuttle's External Tank and two Solid Rocket Boosters without the orbiter, as MSFC tested them in IA33 (TWT 594,
NASA CR-144599-144601, NTRS 19760006092-94: configuration T1P1S1P2, the balance in the ET), for FAR's test of a core with
side boosters symmetric in both lateral planes (RealAircraftTests.RealEtSrb_Static, in an RP-1 install). Bodies of
revolution: CustomProceduralParts Spine shapes on ProceduralParts structural parts (the RP-1 install's own, the donor
block from crafts/Saturn V RO FAR.craft, with the Spine module of crafts/X-15 FAR.craft). Two crafts:

    python et_srb.py "Saturn V RO FAR.craft" "X-15 FAR.craft" "Shuttle ET SRB RO.craft" "Shuttle ET RO.craft"

Dimensions (full scale, inches, the ET's XT stations, XT increasing aft):
- the ET and the boosters' profiles as shuttle_stack.py has them (Lockheed LMSC-HEC TR D951415, NASA CR-179077): the ET
  331 in across, its ogive from the nose cap to XT 852.8, the aft dome to XT 2173.0; the boosters 146 in across, the nose
  cone from the tip (XT 743) to XT 935, the aft skirt flaring to 192 in at its base;
- IA33 (Vol 1 Table III): the boosters' tips at XT 743, YT +-250.5, on the ET's axis plane (ZT 400); the booster nozzles,
  in the model, their exits 148.5 in across 59 in behind the skirt's base (here a solid frustum from 96 in across at the
  skirt's base: IA33 gives no nozzle drawing).
Not built: IA33's protuberances (P1 on the ET's orbiter side: feedlines, pressurization lines, the orbiter attach struts;
P2 on the boosters: attach rings, the electrical tunnel, tie-down lugs). They break the stack's top-bottom symmetry in the
data (CN about -0.06 at zero AoA, transonic); the ET-alone runs (T1P1) carry P1 too, so the boosters' increment over the
ET alone compares without them.
"""
import re
import os
import sys

# craftio and the planecraft helpers: the planecraft checkout, from PLANECRAFT
sys.path.insert(0, os.environ.get("PLANECRAFT", r"C:\Users\Matt\Downloads\ksp-claude\planecraft"))
import craftio as cio  # noqa: E402
import shuttle_stack as ss  # noqa: E402

IN = ss.IN
Y0 = 10.0                      # the stack's axis above the SPH's floor, m
XT_MID = (ss.et_profile()[0][0] + ss.et_profile()[-1][0]) / 2   # the ET part's origin (its Spine's middle)
NOZZLE_START_D = 96.0          # in, at the skirt's base
NOZZLE_EXIT = (1989.6, 148.5)  # XB, diameter in


def z_xt(xt):
    """the craft's z (forward) of an XT station: the ET part's origin at z 0"""
    return (XT_MID - xt) * IN


def srb_profile_xt():
    """(XT in, diameter m): shuttle_stack's booster with its nozzle as a solid frustum behind the skirt's base"""
    prof = [(xb + ss.SRB_XT, d) for xb, d in ss.srb_profile()]
    base = prof[-1][0]
    prof.append((base + 0.2, NOZZLE_START_D * IN))
    prof.append((NOZZLE_EXIT[0] + ss.SRB_XT, NOZZLE_EXIT[1] * IN))
    return prof


def spine_part(donor_ro, spine_mod):
    """the RO install's ProceduralParts structural part with the Spine shape: its shape set to Spine and the Spine module
    added (the RO craft was saved without CustomProceduralParts)"""
    b = cio.set_mod(donor_ro, "ProceduralPart", "shapeName", "Spine")
    b = cio.drop_module(b, "ProceduralShapeSpine")
    i, j = cio.module_span(b, "ProceduralPart")
    return b[:j] + spine_mod + b[j:]


def main(ro_craft, x15, dst_stack, dst_et):
    rtext = open(ro_craft, encoding="utf-8", newline="").read().replace("\r\n", "\n")
    head, rblocks = cio.split_parts(rtext)
    donor_ro = next(b for b in rblocks if cio.part_id(b).startswith("proceduralStructural_"))
    xtext = open(x15, encoding="utf-8", newline="").read().replace("\r\n", "\n")
    _, xblocks = cio.split_parts(xtext)
    xd = next(b for b in xblocks if cio.part_id(b) == "proceduralStructural_4000000001")
    i, j = cio.module_span(xd, "ProceduralShapeSpine")
    spine_mod = xd[i:j]
    base = spine_part(donor_ro, spine_mod)
    q_fwd = cio.axis_angle((1, 0, 0), 90)          # part +y along craft +z (forward)

    def body(name, pid, profile, x, parent):
        f, b = profile[0][0], profile[-1][0]
        pos = (x, Y0, (z_xt(f) + z_xt(b)) / 2)
        blk = cio.place(base, name, pid, pos, q_fwd, parent)
        blk = ss.set_spine(blk, profile, (b - f) * IN)
        print("%s: XT %.1f to %.1f, %.2f m, centre z %.3f" % (name, f, b, (b - f) * IN, pos[2]))
        return blk, pos

    # part ids and persistent ids under 2^32 (KSP parses both as uint)
    et_name = "proceduralStructural_4200000101"
    et, et_pos = body(et_name, 4200000101, ss.et_profile(), 0.0, None)
    assert abs(et_pos[2]) < 1e-9, et_pos
    parent = (et_name, et_pos, q_fwd)
    srbs, names = [], []
    for k, side in enumerate((1, -1)):
        name = "proceduralStructural_%d" % (4200000102 + k)
        blk, _ = body(name, 4200000102 + k, srb_profile_xt(), side * ss.SRB_Y_OFF, parent)
        # the surface attachment's normal across the part (shuttle_stack.py's note): FAR's main axis takes each attached
        # part's vote from it, and the default 0|1|0 votes the booster across the stack
        blk = re.sub(r"(?m)^(\tsrfN = srfAttach,[^,]*,collisionMesh,0\|0\|0,)0\|1\|0", r"\g<1>0|0|-1", blk)
        srbs.append(blk)
        names.append(name)

    def write(dst, ship, desc, root, others):
        h = re.sub(r"(?m)^ship = .*$", "ship = " + ship, head, count=1)
        h = re.sub(r"(?m)^description = .*$", "description = " + desc, h, count=1)
        h = re.sub(r"(?m)^type = .*$", "type = SPH", h, count=1)
        out = h + root + "".join(others)
        open(dst, "w", encoding="utf-8", newline="\r\n").write(out)
        print("%d parts -> %s" % (1 + len(others), dst))

    write(dst_stack, "Shuttle ET SRB RO",
          "The Shuttle's ET and two SRBs without the orbiter at full size (IA33's T1P1S1P2 without the protuberances), "
          "Spine bodies on ProceduralParts structural parts (FAR test build: crafts/et_srb.py)",
          cio.add_links(et, names), srbs)
    write(dst_et, "Shuttle ET RO",
          "The Shuttle's ET alone at full size (IA33's T1P1 without the protuberances), a Spine body on a ProceduralParts "
          "structural part (FAR test build: crafts/et_srb.py)", et, [])


if __name__ == "__main__":
    main(*sys.argv[1:5])
