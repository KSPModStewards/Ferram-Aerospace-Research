using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using ferram4;
using HarmonyLib;
using UnityEngine;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// The Space Shuttle System mod's Orbiter aerodynamics (giuliodondi/Space-Shuttle-System-realistic-aerodynamics,
    /// FARSpaceShuttleAerodynamicModel) on this FAR, for RealOrbiterSss_Entry: a wing model on the one-part Orbiter whose
    /// lift and drag coefficients come from tables (the 1985 Operational Aerodynamic Data Book plus the mod's delta tables,
    /// linear in Mach then angle of attack) wherever the angle of attack is -10 to 50 deg and the Mach 0.25 to 30, FAR's
    /// own outside. The mod overrides the wing model's coefficients on its FAR fork (its members protected there); this
    /// FAR keeps them private, so the module is this subclass of the same name (the part config's MODULE finds it) and
    /// Harmony puts the mod's steps where its override has them: after FAR's own coefficients, the table's in their
    /// place, then the stall (Cl less 0.769 stall, Cd 3 stall more), Cd at least 0.01 and Cl by the wing interaction's
    /// factor, as the mod's CalculateCoefficients ends; its aerodynamic centre the panel's centroid (no Mach shift).
    /// The tables are read from the mod's source as fetched (crafts/sss_orbiter.py: GameData/SPACE_SHUTTLE_SYSTEM/src),
    /// not kept here: the repository has no licence.
    /// </summary>
    public class FARSpaceShuttleAerodynamicModel : FARWingAerodynamicModel
    {
        private static double[] aoaDeg, mach;
        private static double[,] cl, cd, dcl, dcd;
        private static Harmony harmony;

        /// <summary>The tables loaded and the patches in; false (and why) when the mod's source is not in GameData.</summary>
        public static bool Install(out string why)
        {
            why = null;
            if (cl == null && !Load(out why))
                return false;
            if (harmony != null)
                return true;
            harmony = new Harmony("KspTest.SssShuttleModel");
            harmony.Patch(AccessTools.Method(typeof(FARWingAerodynamicModel), "CalculateCoefficients"),
                          postfix: new HarmonyMethod(typeof(FARSpaceShuttleAerodynamicModel), nameof(CoefficientsPostfix)));
            harmony.Patch(AccessTools.Method(typeof(FARWingAerodynamicModel), "CalculateAerodynamicCenter"),
                          prefix: new HarmonyMethod(typeof(FARSpaceShuttleAerodynamicModel), nameof(CenterPrefix)));
            return true;
        }

        public static void Uninstall()
        {
            harmony?.UnpatchAll("KspTest.SssShuttleModel");
            harmony = null;
        }

        public static string SourcePath =>
            Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "SPACE_SHUTTLE_SYSTEM", "src", "FARSpaceShuttleAerodynamicModel.cs.txt");

        private static bool Load(out string why)
        {
            why = null;
            if (!File.Exists(SourcePath))
            {
                why = $"no {SourcePath} (crafts/sss_orbiter.py fetches it)";
                return false;
            }
            string text = File.ReadAllText(SourcePath);
            double[] Arr1(string name) =>
                Regex.Match(text, name + @"\s*=\s*\{([^}]*)\}").Groups[1].Value.Split(',')
                     .Select(s => double.Parse(s.Trim(), CultureInfo.InvariantCulture)).ToArray();
            double[,] Arr2(string name)
            {
                string body = Regex.Match(text, name + @"\s*=\s*\{(.*?)\};", RegexOptions.Singleline).Groups[1].Value;
                List<double[]> rows = Regex.Matches(body, @"\{([^{}]*)\}").Cast<Match>()
                                           .Select(m => m.Groups[1].Value.Split(',').Where(s => s.Trim().Length > 0)
                                                         .Select(s => double.Parse(s.Trim(), CultureInfo.InvariantCulture)).ToArray())
                                           .ToList();
                var t = new double[rows.Count, rows[0].Length];
                for (int i = 0; i < rows.Count; ++i)
                    for (int j = 0; j < rows[i].Length; ++j)
                        t[i, j] = rows[i][j];
                return t;
            }
            aoaDeg = Arr1("shuttleAoAArr");
            mach = Arr1("shuttleMachArr");
            cl = Arr2("shuttleClTable");
            cd = Arr2("shuttleCdTable");
            dcl = Arr2("shuttleDeltaClTable");
            dcd = Arr2("shuttleDeltaCdTable");
            foreach (double[,] t in new[] { cl, cd, dcl, dcd })
                if (t.GetLength(0) != mach.Length || t.GetLength(1) != aoaDeg.Length)
                {
                    why = $"tables {t.GetLength(0)} x {t.GetLength(1)} for {mach.Length} Mach x {aoaDeg.Length} angles";
                    cl = null;
                    return false;
                }
            return true;
        }

        /// <summary>The mod's getSpaceShuttleCoeffs: Cl and Cd (base + delta), linear in Mach, then angle of attack</summary>
        public static (double cl, double cd) Table(double machNumber, double aoaRad)
        {
            double a = aoaRad * 180 / Math.PI;
            int mi = Index(mach, machNumber), ai = Index(aoaDeg, a);
            double Interp(double[,] t)
            {
                double dm = (machNumber - mach[mi]) / (mach[mi + 1] - mach[mi]);
                double c1 = t[mi, ai] + (t[mi + 1, ai] - t[mi, ai]) * dm;
                double c2 = t[mi, ai + 1] + (t[mi + 1, ai + 1] - t[mi, ai + 1]) * dm;
                return c1 + (c2 - c1) * (a - aoaDeg[ai]) / (aoaDeg[ai + 1] - aoaDeg[ai]);
            }
            return (Interp(cl) + Interp(dcl), Interp(cd) + Interp(dcd));
        }

        private static int Index(double[] arr, double v)
        {
            for (int i = 1; i < arr.Length; ++i)
                if (arr[i] >= v)
                    return i - 1;
            return 0;   // the mod's fall-through
        }

        // the mod's: maxOverridableAoA, minOverridableAoA, maxOverridableMach, minOverridableMach
        private static bool InRange(double machNumber, double aoaRad) =>
            aoaRad >= -10 * Math.PI / 180 && aoaRad <= 50 * Math.PI / 180 && machNumber >= 0.25 && machNumber <= 30;

        // FAR's CalculateCoefficients has run to its end (stall clamped, Cl by the interference factor): the mod's ending
        // with the table's coefficients in place of FAR's
        private static void CoefficientsPostfix(FARWingAerodynamicModel __instance, double MachNumber, double AoA)
        {
            if (!(__instance is FARSpaceShuttleAerodynamicModel) || !InRange(MachNumber, AoA))
                return;
            var sc = __instance._scratch;
            (double c, double d) = Table(MachNumber, AoA);
            c -= c * sc.stall * 0.769;
            d += d * sc.stall * 3;
            d = Math.Max(d, 0.01);
            c *= __instance.WingInteraction?.ClInterferenceFactor ?? 1;
            sc.Cl = c;
            sc.Cd = d;
        }

        // the mod's CalculateAerodynamicCenter: "very brutal", the panel's centroid
        private static bool CenterPrefix(FARWingAerodynamicModel __instance, Vector3d WC, ref Vector3d __result)
        {
            if (!(__instance is FARSpaceShuttleAerodynamicModel))
                return true;
            __result = WC;
            return false;
        }
    }
}
