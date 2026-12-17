"""Marks the test boats' hulls as boat hulls (FARAeroPartModule.hullPlate, the editor's "Water: hull plate"): each
ProceduralParts part with a FARAeroPartModule that is not a FAR wing or control surface. A hull or float built of other
parts than hull plates is graded a fuselage unless marked, and its bottom breaks planing. Run after making any of
these crafts again; already marked parts are left as they are.
    python hull_marks.py"""
import os
import re

CRAFTS = [
    "Bonnie", "NSS C1", "Square Body", "Submerged Body", "Test Boat",
    "NACA 11-A", "NACA 11-A Model", "NACA 11-A Model Split", "NACA 11-A Shell", "NACA 11-A Split", "NACA 57-B-5",
    "Planing Box", "Planing Box Split", "Planing Hull", "Planing Hull Split", "Planing V Hull", "Planing V Hull Split",
    "Ship DTMB 5415", "Ship DTMB 5415 Edit", "Ship DTMB 5415 Props", "Ship DTMB 5415 Split", "Ship Liberty",
    "Ship Liberty Props",
    "SUBOFF Bare Hull", "SUBOFF Fully Appended", "SUBOFF Hull Fins", "SUBOFF Hull Sail",
    "Test Submarine", "Test Submarine Big", "Test Submarine Prop",
]

FLAG = "\t\tname = FARAeroPartModule\n"
WINGS = ("\t\tname = FARWingAerodynamicModel\n", "\t\tname = FARControllableSurface\n")


def mark(text):
    """text with its hull parts marked, and how many it marked"""
    blocks = re.split(r"(?m)^(?=PART\n)", text)
    n = 0
    for i, b in enumerate(blocks):
        if (b.startswith("PART\n") and "\t\tname = ProceduralPart\n" in b and b.count(FLAG) == 1
                and not any(w in b for w in WINGS) and "\t\thullPlate = " not in b):
            blocks[i] = b.replace(FLAG, FLAG + "\t\thullPlate = True\n")
            n += 1
    return "".join(blocks), n


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    for name in CRAFTS:
        path = os.path.join(here, name + ".craft")
        raw = open(path, encoding="utf-8", newline="").read()
        crlf = "\r\n" in raw
        text, n = mark(raw.replace("\r\n", "\n"))
        if n:
            open(path, "w", encoding="utf-8", newline="").write(text.replace("\n", "\r\n") if crlf else text)
        print(f"{name}: {n} marked")


if __name__ == "__main__":
    main()
