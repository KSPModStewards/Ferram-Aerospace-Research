"""The ships (ships.py, make_5415_dome.py) with KSP propeller parts in place of the harness's push: Kerbal Powers Naval
propellers, a gas turbine generator each (KPN Electrics, burning the hull's LiquidFuel), an air scoop, a probe core
and a battery, all inside the hull above the waterline but the propellers.

A KPN propeller's thrust is flat with speed (its velCurve) to its limit: each one's thrust limiter is set to the
ship's thrust at its trial speed, eta x power / V (the harness's power= at that speed).

    python make_props.py      writes "Ship Liberty Props.craft" and "Ship DTMB 5415 Props.craft"
"""
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
BASE_Y = 3.0   # the root's craft height: the hull's base line (ships.py)

# KPN's thrusts (kN, flat to their velCurve's knee: Herring ~20 m/s, Sturgeon ~15 m/s)
MAX_THRUST = {"herringPropeller": 800.0, "sturgeonPropeller": 2400.0}

SHIPS = [
    # Liberty: one screw (18 ft 6 in), between the sternpost (6.3 m from the stern end) and the counter (keel 6.7 m up);
    # 0.7 x 1678 kW at 11 kn (5.66 m/s) = 207.5 kN
    dict(src="Ship Liberty", out="Ship Liberty Props", length=135.4988, deck=11.0, turbines=1, scoops=1,
         props=[("herringPropeller", 0.0, 3.4, 4.5)], thrust=0.7 * 1678 / 5.66,
         desc="The Liberty ship on one Kerbal Powers Naval Herring propeller (thrust limited to 0.7 x 1,678 kW at 11 kn), "
              "a KPN gas turbine generator burning the hull's fuel"),
    # DTMB 5415 (DDG-51): 0.45 x 74,570 kW at 30 kn (15.43 m/s) = 2175 kN. Its two shafts' worth on four Herrings, two
    # a side (~12 and ~20 m forward of the transom, 4.5 m off the centreline, hubs 1.8 m above the base line, their
    # tips below it as a DDG-51's): a Sturgeon's thrust falls past Mach 0.0437, 14.5 m/s (two held the ship there,
    # 2175 kN set), a Herring's past 0.0583, 19.3 m/s; two Herrings give 1600 kN at most
    dict(src="Ship DTMB 5415", out="Ship DTMB 5415 Props", length=151.2775, deck=9.0, turbines=2, scoops=4,
         props=[("herringPropeller", 4.5, 1.8, 12.0), ("herringPropeller", -4.5, 1.8, 12.0),
                ("herringPropeller", 4.5, 2.2, 20.0), ("herringPropeller", -4.5, 2.2, 20.0)], thrust=0.45 * 74570 / 15.43,
         desc="DTMB 5415 (the DDG-51 preliminary design) with its sonar dome on four Kerbal Powers Naval Herring propellers "
              "(thrust limited to 0.45 x 74.6 MW at 30 kn), two KPN gas turbine generators burning the hull's fuel"),
]

PART = """PART
{{
	part = {name}_{uid}
	partName = Part
	persistentId = {uid}
	pos = {x:.4f},{y:.4f},{z:.4f}
	attPos = 0,0,0
	attPos0 = {x:.4f},{y:.4f},{z:.4f}
	rot = {rot}
	attRot = 0,0,0,1
	attRot0 = {rot}
	mir = 1,1,1
	symMethod = Mirror
	autostrutMode = Off
	rigidAttachment = False
	istg = 0
	resPri = 0
	dstg = 0
	sidx = 0
	sqor = 0
	sepI = -1
	attm = 1
	sameVesselCollision = False
	modCost = 0
	modMass = 0
	modSize = 0,0,0
	srfN = srfAttach,{root},collisionMesh,0|0|0,0|1|0,0|0|0
	EVENTS
	{{
	}}
	ACTIONS
	{{
	}}
	PARTDATA
	{{
	}}
{modules}}}
"""

# (Bonnie.craft's: the propeller's +y forward, the turbine's along the hull)
ROT_FWD = "0.7071068,0,0,0.7071068"
ROT_TURBINE = "0.5000000,-0.5000000,0.5000000,-0.5000000"


def make(ship):
    src = open(os.path.join(HERE, ship["src"] + ".craft"), encoding="utf-8-sig").read()
    root = re.search(r"(?m)^\tpart = (\S+)$", src).group(1)
    stern = -ship["length"] / 2
    zmid = stern + 0.35 * ship["length"]   # (the turbines and the rest: aft of mid-length, inside, above the waterline)
    y_in = BASE_Y + ship["deck"]
    parts, uid = [], 4282000000

    def add(name, x, y, z, rot, modules=""):
        nonlocal uid
        uid += 1
        parts.append(PART.format(name=name, uid=uid, x=x, y=y, z=z, rot=rot, root=root, modules=modules))
        return "%s_%d" % (name, uid)

    links = [add("probeCoreHex", 0, y_in, zmid + 6, ROT_FWD), add("batteryBankMini", 0, y_in, zmid + 4.8, ROT_FWD)]
    for i in range(ship["turbines"]):
        links.append(add("kpdTurbine", (i - (ship["turbines"] - 1) / 2) * 4.4, y_in, zmid, ROT_TURBINE))
    for i in range(ship["scoops"]):   # (a scoop gives ~10 IntakeAir/s at 15 m/s: a turbine takes 30 at its full 250 EC/s)
        links.append(add("airScoop", 0, y_in + 0.5, zmid + 8 + 2.5 * i, ROT_FWD))
    each = ship["thrust"] / len(ship["props"])
    for name, x, h, fwd in ship["props"]:
        pct = 100 * each / MAX_THRUST[name]
        mod = ("\tMODULE\n\t{\n\t\tname = ModuleSplashedThrust\n\t\tisEnabled = True\n\t\tthrustPercentage = %.1f\n"
               "\t\tEVENTS\n\t\t{\n\t\t}\n\t\tACTIONS\n\t\t{\n\t\t}\n\t}\n" % pct)
        links.append(add(name, x, BASE_Y + h, stern + fwd, ROT_FWD, mod))
        print("  %s at %.1f m off the centreline, %.1f m up, %.1f m from the stern: %.0f kN of %.0f (%.1f%%)"
              % (name, x, h, fwd, each, MAX_THRUST[name], pct))

    # the root's links (after its modSize: the craft format's order)
    a = src.index("PART\n{\n\tpart = " + root + "\n")
    k = src.index("\tmodSize = ", a)
    k = src.index("\n", k) + 1
    while src.startswith("\tlink = ", k):   # (after its own children)
        k = src.index("\n", k) + 1
    src = src[:k] + "".join("\tlink = %s\n" % l for l in links) + src[k:]
    src = src.replace("ship = " + ship["src"], "ship = " + ship["out"], 1)
    src = re.sub(r"(?m)^description = .*$", "description = " + ship["desc"] + " (make_props.py)", src, count=1)
    src = src.rstrip("\n") + "\n" + "".join(parts)
    out = os.path.join(HERE, ship["out"] + ".craft")
    open(out, "w", encoding="utf-8", newline="\n").write(src)
    print("wrote %s: %d parts added" % (out, len(parts)))


if __name__ == "__main__":
    for s in SHIPS:
        make(s)
