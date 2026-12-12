import csv, math, sys
D = sys.argv[1]
sets = [("EtAlpha", "AIC001", "ET alone (T1P1), alpha sweep at zero sideslip"),
        ("EtBeta", "AIC002", "ET alone (T1P1), sideslip sweep at zero alpha"),
        ("StackBeta", "AIC003", "ET + SRBs (T1P1S1P2), sideslip sweep at zero alpha"),
        ("StackAlpha", "AIC004", "ET + SRBs (T1P1S1P2), alpha sweep at zero sideslip")]
out = ["// Generated from the IA33 SADSAC listings (NASA CR-144601, NTRS 19760006094, Vol 3 pdf p102-115) by gen_ia33.py;",
       "// values as printed. Body axes: CN up (the ET's orbiter side), CA aft, CY right, Cm nose up, Cn nose right, Cl right",
       "// wing down; Sref 2690 ft2, Lref = bref 1290.3 in, moments about XT 976 on the ET's axis. CAF forebody, CABS the",
       "// boosters' base, CABE the ET's base (total CA = CAF + CABS + CABE). CN and Cm not base-corrected.",
       "namespace FerramAerospaceResearch.KspTests",
       "{",
       "    internal static class IA33Data",
       "    {"]
for name, ds, desc in sets:
    rows = list(csv.DictReader(open("%s/ia33_%s.csv" % (D, ds), encoding="utf-8")))
    out.append("        /// <summary>%s: data set %s, runs %s.</summary>" % (desc, ds, ", ".join(sorted({r["run"] for r in rows}, key=int))))
    out.append("        public static readonly (double mach, double alpha, double beta, double CN, double Cm, double CAF, double CABS, double CABE, double CY, double Cn, double Cl)[] %s =" % name)
    out.append("        {")
    for r in rows:
        f = lambda k: float(r[k]) if r[k].strip() else float("nan")
        c = lambda v: "double.NaN" if math.isnan(v) else repr(v)
        out.append("            (%s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s)," % tuple(
            c(f(k)) for k in ("mach", "alpha", "beta", "CN", "CLMF", "CAF", "CABS", "CABE", "CY", "CYN", "CBL")))
    out.append("        };")
    out.append("")
out[-1:] = ["    }", "}", ""]
open("IA33Data.cs", "w", encoding="utf-8", newline="\n").write("\n".join(out))
print("rows", sum(1 for l in out if l.startswith("            (")))
