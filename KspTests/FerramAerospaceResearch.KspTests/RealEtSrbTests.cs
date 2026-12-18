using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using ferram4;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using KspTest;
using UnityEngine;

namespace FerramAerospaceResearch.KspTests
{
    public static partial class RealAircraftTests
    {
        /// <summary>The RP-1 install (RoMods) with CustomProceduralParts for the Spine bodies of revolution.</summary>
        private const string RoSpineMods = RoMods + ";CustomProceduralParts";

        public const string EtSrb = "Shuttle ET SRB RO", EtAlone = "Shuttle ET RO";

        // IA33's references (NASA CR-144599 p31): Sref 2690 ft2, Lref = bref 1290.3 in, moments about XT 976 on the ET's axis
        private const double EtSrbSref = 2690 * 0.09290304, EtSrbLref = 1290.3 * 0.0254, EtSrbMrpXt = 976.0;

        // the ET part's origin (its Spine's middle) at XT 1247.76: crafts/et_srb.py (shuttle_stack.py's ET from XT 322.5 to
        // 2173.02), its +y forward
        private const double EtOriginXt = (322.5 + 2173.02) / 2;

        /// <summary>
        /// The Shuttle's External Tank and two Solid Rocket Boosters without the orbiter (crafts/Shuttle ET SRB RO.craft, at
        /// full size: a core with side boosters, symmetric in both lateral planes as SLS is), then the ET alone (crafts/
        /// Shuttle ET RO.craft), in an RP-1 install, against MSFC's IA33 wind tunnel test of the same configurations (TWT 594,
        /// 1974, NASA CR-144599-144601: the 0.004 model, the balance in the ET; IA33Data). At each tabulated point (Mach 0.6
        /// to 4.96, alpha -10 to +10 at no sideslip, sideslip -10 to +10 at no alpha) the editor's static analysis, in IA33's
        /// body axes, references and moment centre: CN, Cm, CA (against the data's total and forebody), CY, Cn, Cl. Written
        /// to "ET SRB-static.csv" and "ET-static.csv"; the slopes over +-5 deg (FAR's and the data's), and the boosters'
        /// increments over the ET alone, recorded. Not built: IA33's protuberances (the ET's lines and orbiter attach
        /// struts on its top, the boosters' rings and tunnel): the data's CN at zero alpha (about -0.06 transonic) is
        /// theirs, which the increments leave out.
        /// Checked: FAR's side force, yawing and rolling moments equal and opposite at each of the data's sideslips and
        /// its mirror (the stack is symmetric across both planes), and its normal force and pitching moment at zero alpha
        /// and sideslip near zero.
        /// </summary>
        [UITest(Kind = "Measure", Requires = "RP-1", Mods = RoSpineMods, StartsAt = StartState.Sph, Craft = EtSrb, CraftDir = "SPH",
                TimeoutSec = 1800)]
        public static IEnumerator RealEtSrb_Static(TestContext ctx)
        {
            SaveSettings();
            var stack = new Dictionary<string, (double far, double data)>();
            var et = new Dictionary<string, (double far, double data)>();
            try
            {
                ApplyModelParams(ctx);
                ctx.Record("model", ModelLine());
                yield return EtSrbSweeps(ctx, "ET SRB", IA33Data.StackAlpha, IA33Data.StackBeta, stack, 2);
                yield return Nav.LoadCraft(ctx, ctx.CraftPath(EtAlone, "SPH"));
                yield return EtSrbSweeps(ctx, "ET", IA33Data.EtAlpha, IA33Data.EtBeta, et, 0);
            }
            finally
            {
                RestoreModelSettings();
            }

            // the boosters' increments over the ET alone: the protuberances, on both, drop out
            foreach (string k in stack.Keys.Where(et.ContainsKey).OrderBy(k => k, StringComparer.Ordinal))
                ctx.Record("increment " + k, string.Format(CultureInfo.InvariantCulture, "FAR {0:F4}, IA33 {1:F4}",
                                                             stack[k].far - et[k].far, stack[k].data - et[k].data));
        }

        /// <summary>
        /// One craft's sweeps at the data's points, written to "{name}-static.csv"; its +-5 deg slopes into slopes (keyed by
        /// coefficient and Mach) and recorded. boosters: the craft's attached boosters expected (a check on the craft).
        /// </summary>
        private static IEnumerator EtSrbSweeps(TestContext ctx, string name,
                                               (double mach, double alpha, double beta, double CN, double Cm, double CAF, double CABS, double CABE, double CY, double Cn, double Cl)[] alphaSweep,
                                               (double mach, double alpha, double beta, double CN, double Cm, double CAF, double CABS, double CABE, double CY, double Cn, double Cl)[] betaSweep,
                                               Dictionary<string, (double far, double data)> slopes, int boosters)
        {
            yield return Far.WaitForEditorVoxels();
            yield return Far.Settled(name);
            yield return Far.Revoxelize(name);
            List<Part> parts = EditorLogic.fetch.ship.parts;
            Assert.Equal(1 + boosters, parts.Count, $"the {name} craft's parts");
            Assert.False(parts.Any(p => p.Modules.OfType<FARWingAerodynamicModel>().Any()), $"no wings on the {name} craft");
            FARAeroComponents.VehicleAerodynamics va = Far.EditorVehicle;
            // the static analysis's references for a craft without wings (InstantConditionSim): its largest cross-section,
            // its length, a unit span
            double area = va.MaxCrossSectionArea, length = va.Length;
            FARAeroUtil.EditorMassAndCoM(EditorLogic.SortedShipList, out Vector3d com);
            Transform root = EditorLogic.RootPart.transform;
            Vector3d mrp = root.position + root.up * (float)((EtOriginXt - EtSrbMrpXt) * 0.0254);
            ctx.Record(name + " reference", string.Format(CultureInfo.InvariantCulture,
                                                          "the analysis's area {0:F2} m2 (the ET's 331 in: {1:F2}), length {2:F2} m; the CoM {3:F2} m aft of XT 976",
                                                          area, Math.PI * Math.Pow(331 * 0.0254 / 2, 2), length,
                                                          Vector3d.Dot(mrp - com, Vector3.forward)));

            var csv = new StringBuilder("sweep,mach,alpha,beta,CN,refCN,Cm,refCm,CA,refCA,refCAF,CY,refCY,Cn,refCn,Cl,refCl\n");
            var rows = new List<(bool beta, double mach, double ang, double[] far, double[] data)>();
            foreach (bool isBeta in new[] { false, true })
                foreach (var d in isBeta ? betaSweep : alphaSweep)
                {
                    InstantConditionSimOutput o = Far.Instant(d.alpha, d.mach, d.beta);
                    double[] f = BodyCoefficients(o, d.alpha, d.beta, area, length, com, mrp);
                    double[] data = { d.CN, d.Cm, d.CAF + d.CABS + d.CABE, d.CY, d.Cn, d.Cl };
                    rows.Add((isBeta, d.mach, isBeta ? d.beta : d.alpha, f, data));
                    csv.Append(string.Join(",", new object[]
                    {
                        isBeta ? "beta" : "alpha", d.mach, d.alpha, d.beta, f[0], d.CN, f[1], d.Cm, f[2], data[2], d.CAF, f[3], d.CY,
                        f[4], d.Cn, f[5], d.Cl
                    }.Select(v => v is double x ? x.ToString("G6", CultureInfo.InvariantCulture) : v.ToString()))).Append('\n');
                }
            File.WriteAllText(Path.Combine(ctx.ResultsDir, name + "-static.csv"), csv.ToString());

            string[] coeff = { "CN", "Cm", "CA", "CY", "Cn", "Cl" };
            foreach (var g in rows.GroupBy(r => (r.beta, Math.Round(r.mach, 1))).OrderBy(g => g.Key.beta).ThenBy(g => g.Key.Item2))
            {
                var pts = g.Where(r => Math.Abs(r.ang) <= 5.5).ToList();
                var sb = new StringBuilder();
                // per deg over +-5 deg: alpha's for CN, Cm (and CA's level at zero), sideslip's for CY, Cn, Cl
                int[] which = g.Key.beta ? new[] { 3, 4, 5 } : new[] { 0, 1 };
                foreach (int c in which)
                {
                    double sf = Slope(pts.Select(r => (r.ang, r.far[c]))), sd = Slope(pts.Select(r => (r.ang, r.data[c])));
                    slopes[$"{coeff[c]}{(g.Key.beta ? "b" : "a")} M{g.Key.Item2:0.0}"] = (sf, sd);
                    sb.AppendFormat(CultureInfo.InvariantCulture, "{0}{1} FAR {2:F5} IA33 {3:F5} (x{4:F2}); ", coeff[c],
                                    g.Key.beta ? "b" : "a", sf, sd, sf / sd);
                }
                var zero = g.OrderBy(r => Math.Abs(r.ang)).First();
                sb.AppendFormat(CultureInfo.InvariantCulture, "at {0:F1} deg CA FAR {1:F4} IA33 {2:F4}, CN FAR {3:F4} IA33 {4:F4}",
                                zero.ang, zero.far[2], zero.data[2], zero.far[0], zero.data[0]);
                slopes[$"CA0 M{g.Key.Item2:0.0}{(g.Key.beta ? "b" : "a")}"] = (zero.far[2], zero.data[2]);
                ctx.Record($"{name} {(g.Key.beta ? "beta" : "alpha")} M{g.Key.Item2:0.0}", sb.ToString());
            }

            // symmetric across both planes: at each sideslip of the data's and its mirror (FAR's own at -beta: the data's
            // sideslips are not mirrored), the lateral force and moments equal and opposite; nothing in pitch at zero alpha
            Vector3d mrp0 = mrp, com0 = com;
            foreach (var g in betaSweep.GroupBy(d => Math.Round(d.mach, 1)))
            {
                double max = 0;
                var pairs = new List<(double beta, double[] plus, double[] minus)>();
                foreach (var d in g.Where(d => Math.Abs(d.beta) >= 1))
                {
                    double[] plus = BodyCoefficients(Far.Instant(d.alpha, d.mach, d.beta), d.alpha, d.beta, area, length, com0, mrp0);
                    double[] minus = BodyCoefficients(Far.Instant(d.alpha, d.mach, -d.beta), d.alpha, -d.beta, area, length, com0, mrp0);
                    pairs.Add((d.beta, plus, minus));
                    max = Math.Max(max, Math.Abs(plus[3]));
                }
                foreach (var (beta, plus, minus) in pairs)
                    for (int c = 3; c < 6; c++)
                        Assert.True(Math.Abs(plus[c] + minus[c]) < 0.03 * (c == 3 ? max : pairs.Max(q => Math.Abs(q.plus[c]))) + 2e-4,
                                    $"{name} M{g.Key:0.0}: {coeff[c]} equal and opposite at +-{Math.Abs(beta):F2} deg ({plus[c]:G4} / {minus[c]:G4})");
                var z = g.OrderBy(d => Math.Abs(d.beta)).First();
                double[] at0 = BodyCoefficients(Far.Instant(0, z.mach, 0), 0, 0, area, length, com0, mrp0);
                Assert.True(Math.Abs(at0[0]) < 0.01 && Math.Abs(at0[1]) < 0.01,
                            $"{name} M{g.Key:0.0}: no normal force or pitching moment at zero alpha and sideslip (CN {at0[0]:G3}, Cm {at0[1]:G3})");
            }
        }

        /// <summary>
        /// The static analysis's coefficients (wind axes, its references, moments about the CoM) in IA33's body axes, on its
        /// references, moments about its moment centre: CN, Cm, CA, CY, Cn, Cl. The analysis's force along its velocity,
        /// lift-down and sideways directions (InstantConditionSim.GetClCdCmSteady: Cd, Cl and Cy, the moment's components
        /// Croll, Cn and Cm on those), back to vectors in the SPH's frame (forward +z, up +y, right +x) and onto the body's.
        /// </summary>
        private static double[] BodyCoefficients(InstantConditionSimOutput o, double alphaDeg, double betaDeg, double area,
                                                 double length, Vector3d com, Vector3d mrp)
        {
            Vector3d forward = Vector3.forward, up = Vector3.up, right = Vector3.right;
            double sa = Math.Sin(alphaDeg * Mathf.Deg2Rad), ca = Math.Cos(alphaDeg * Mathf.Deg2Rad);
            double sb = Math.Sin(betaDeg * Mathf.Deg2Rad), cb = Math.Cos(betaDeg * Mathf.Deg2Rad);
            Vector3d velocity = (forward * ca * cb + right * sb - up * sa * cb).normalized;
            Vector3d liftDown = (-forward * sa - up * ca).normalized;
            Vector3d sideways = Vector3d.Cross(velocity, liftDown).normalized;
            // the force per unit dynamic pressure (m2) and the moment about the CoM (m3), as the analysis's own
            Vector3d force = (-o.Cd * velocity - o.Cl * liftDown + o.Cy * sideways) * area;
            Vector3d moment = o.Cm * area * length * sideways + o.Cn * area * liftDown + o.C_roll * area * velocity;
            // about the moment centre: the analysis's moment is -TorqueAt(CoM), TorqueAt(p) = TorqueAt(CoM) + (CoM - p) x F
            moment -= Vector3d.Cross(com - mrp, force);
            return new[]
            {
                Vector3d.Dot(force, up) / EtSrbSref, Vector3d.Dot(moment, right) / (EtSrbSref * EtSrbLref),
                -Vector3d.Dot(force, forward) / EtSrbSref, Vector3d.Dot(force, right) / EtSrbSref,
                -Vector3d.Dot(moment, up) / (EtSrbSref * EtSrbLref), Vector3d.Dot(moment, forward) / (EtSrbSref * EtSrbLref)
            };
        }

        /// <summary>The least-squares slope of y on x.</summary>
        private static double Slope(IEnumerable<(double x, double y)> pts)
        {
            var p = pts.ToList();
            double mx = p.Average(q => q.x), my = p.Average(q => q.y);
            double sxx = p.Sum(q => (q.x - mx) * (q.x - mx));
            return sxx > 0 ? p.Sum(q => (q.x - mx) * (q.y - my)) / sxx : double.NaN;
        }
    }
}
