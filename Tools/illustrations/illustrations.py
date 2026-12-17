"""Model option illustrations: one PNG per option, named by its member (FARDebugValues.wingDownwash ->
wingDownwash.png), in GameData/FerramAerospaceResearch/PluginData/Illustrations (KSP's GameDatabase skips PluginData,
so they are read only when shown, at full quality). Each module in MODULES lists its drawings in ALL: functions
named by their option's member, each taking the PNG's path.
    python illustrations.py [OUTDIR] [NAME...]"""
import importlib
import os
import sys

MODULES = ["prototypes", "wings", "body", "drag", "misc", "water"]

if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, here)
    outdir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "..", "..", "GameData", "FerramAerospaceResearch",
                                                                "PluginData", "Illustrations")
    os.makedirs(outdir, exist_ok=True)
    names = set(sys.argv[2:])
    seen = set()
    for m in MODULES:
        if not os.path.exists(os.path.join(here, m + ".py")):
            continue
        for f in importlib.import_module(m).ALL:
            if f.__name__ in seen:
                sys.exit(f"{f.__name__} drawn twice")
            seen.add(f.__name__)
            if not names or f.__name__ in names:
                f(os.path.join(outdir, f.__name__ + ".png"))
                print("drew", f.__name__)
