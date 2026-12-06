using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using ferram4;
using FerramAerospaceResearch.FARAeroComponents;
using KspTest;
using UnityEngine;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// Where the stock plane's drag comes from, at Behaviour_SupersonicDragRiseAndLiftSlope's points (Mach 0.5 at 3 km,
    /// Mach 2 at 12 km, 0 deg). Every FAR member is read by reflection, so the same test runs on another FAR build (an
    /// older one without the newer members reads them as n/a).
    /// </summary>
    public static class DragBreakdownTests
    {
        private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        private const BindingFlags All = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic;

        private static object Get(object o, string member) =>
            o == null ? null : o.GetType().GetField(member, All)?.GetValue(o) ?? o.GetType().GetProperty(member, All)?.GetValue(o, null);

        private static double Num(object o, string member)
        {
            object v = Get(o, member);
            return v == null ? double.NaN : Convert.ToDouble(v, Inv);
        }

        private static string F(double v, string fmt = "G6") => double.IsNaN(v) || double.IsInfinity(v) ? "n/a" : v.ToString(fmt, Inv);

        private sealed class Table
        {
            public readonly StringBuilder Text = new StringBuilder();
            public Table(string head) => Text.Append(head).Append('\n');
            public void Row(params object[] cells) =>
                Text.Append(string.Join(",", cells.Select(c => c is double d ? F(d) : Convert.ToString(c, Inv)))).Append('\n');
        }

        /// <summary>
        /// The stock plane's drag at Mach 0.5 (3 km) and Mach 2 (12 km), 0 deg, split by FAR's models: the body model's
        /// skin friction (its sections' friction curves times Cf) and pressure (their zero-angle curves: wave, base and
        /// the subsonic form drag), each panel's wing-model terms (friction, its zero-lift or wave increment, induced),
        /// and the force each model put on each part as flown. Also the body curves summed over Mach 0.3-3 and the
        /// cross-section areas (the wave drag's input). The jets run at 0.6 throttle (FAR's intake ram drag off), as
        /// Behaviour_SupersonicDragRiseAndLiftSlope flies them; param jets=off leaves them shut down. Explicit: an investigation.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, StartsAt = StartState.Flight, Craft = Far.Plane, CraftDir = "SPH", LaunchSite = "Runway",
                TimeoutSec = 900)]
        public static IEnumerator Breakdown_StockPlaneDrag(TestContext ctx)
        {
            yield return Wait.Seconds(5);
            yield return FlightTests.Airborne(Far.At(0.5, 3000, 0));
            bool jets = ctx.ParamBool("jets", true);
            if (jets)
            {
                foreach (ModuleEngines e in FlightGlobals.ActiveVessel.FindPartModulesImplementing<ModuleEngines>()
                                                    .Where(e => e.propellants.Any(p => p.name == "IntakeAir")))
                    e.Activate();
                Ctrl.Set(throttle: 0.6f);   // held: a throttle set once is let go of, and the jets spool down
            }
            var panels = new Table("point,part,sideM,S,MAC,b_2,taper,midChordSweepDeg,cosSweep,tc,wettedFraction,shielded,controlSurface," +
                                   "Cl,Cd,CdProfile,zeroLiftCdIncrement,CdInduced,dragOverQ");
            var parts = new Table("point,part,bodyDragOverQ,wingDragOverQ");
            var summary = new StringBuilder();
            foreach ((string name, double mach, double alt) in new[] { ("M0.5", 0.5, 3000.0), ("M2", 2.0, 12000.0) })
            {
                ctx.Step($"drag split at {name}");
                FarFlightProbe.Condition c = Far.At(mach, alt, 0);
                yield return FarFlightProbe.Place(c);
                if (jets)
                {
                    Ctrl.Set(throttle: 0.6f);
                    FarFlightProbe.SetEngineThrottle(FlightGlobals.ActiveVessel, 0.6);
                }
                var samples = new List<FarFlightProbe.Sample>();
                var body = new Dictionary<Part, double>();
                var wing = new Dictionary<FARWingAerodynamicModel, double>();
                int n = 0;
                for (int i = 0; i < 50; ++i)
                {
                    int before = samples.Count;
                    yield return FarFlightProbe.Hold(c, i == 0 ? 25 : 0, 1, samples, predict: false);
                    if (samples.Count == before) continue;
                    double q = samples[samples.Count - 1].QkPa;
                    Vessel v = FlightGlobals.ActiveVessel;
                    Vector3 velN = ((Vector3)v.srf_velocity).normalized;
                    foreach (Part p in v.parts)
                    {
                        double d = 0;
                        foreach (FARAeroPartModule m in p.Modules.OfType<FARAeroPartModule>())
                            d -= Vector3.Dot(m.worldSpaceAeroForce, velN);
                        body[p] = (body.TryGetValue(p, out double b0) ? b0 : 0) + d / q;
                        foreach (FARWingAerodynamicModel w in p.Modules.OfType<FARWingAerodynamicModel>())
                            wing[w] = (wing.TryGetValue(w, out double w0) ? w0 : 0) + (w.isShielded ? 0 : -Vector3.Dot(w.worldSpaceForce, velN) / q);
                    }
                    ++n;
                }
                Assert.True(n > 20, $"{name}: frames measured ({n})");
                double total = samples.Average(s => s.Flight[0] / s.QkPa);

                Vessel ves = FlightGlobals.ActiveVessel;
                FARVesselAero va = ves.GetComponent<FARVesselAero>();
                var sections = (IList<FARAeroSection>)Get(va, "_currentAeroSections");
                double re = Num(va, "ReynoldsNumber"), cf = FARAeroUtil.SkinFrictionDrag(re, mach);
                float fm = (float)mach;
                double frictionArea = sections.Sum(s => (double)s.xForceSkinFriction.Evaluate(fm));
                double bodyFriction = frictionArea * cf, bodyPressure = sections.Sum(s => (double)s.xForcePressureAoA0.Evaluate(fm));

                double wingFriction = 0, wingInc = 0, wingInduced = 0, wingArea = 0;
                foreach (FARWingAerodynamicModel w in ves.parts.SelectMany(p => p.Modules.OfType<FARWingAerodynamicModel>()))
                {
                    object sc = Get(w, "_scratch");
                    double s = Num(w, "S"), inc = Num(sc, "zeroLiftCdIncrement"), prof = Num(sc, "CdProfile");
                    double wetted = Num(w, "WettedFraction");
                    // the older model's CdProfile holds the increment with the friction; the newer one's the friction alone
                    double fr = double.IsNaN(wetted) ? prof - inc : prof;
                    double side = Vector3.Dot(w.part.transform.position - ves.CoM, ves.ReferenceTransform.right);
                    panels.Row(name, w.part.partInfo.name, side, s, Num(w, "MAC_actual"), Num(w, "b_2_actual"), Num(w, "TaperRatio"),
                               Num(w, "MidChordSweep"), Num(sc, "cosSweepAngle"), Num(w, "ThicknessRatio"), wetted, w.isShielded ? 1 : 0,
                               w is FARControllableSurface ? 1 : 0, Num(sc, "Cl"), Num(sc, "Cd"), prof, inc, Num(sc, "CdInduced"),
                               wing.TryGetValue(w, out double wd) ? wd / n : double.NaN);
                    if (w.isShielded) continue;
                    wingArea += s;
                    wingFriction += s * fr;
                    wingInc += s * inc;
                    wingInduced += s * Num(sc, "CdInduced");
                }
                foreach (Part p in ves.parts)
                    parts.Row(name, p.partInfo.name, body.TryGetValue(p, out double bd) ? bd / n : 0,
                              p.Modules.OfType<FARWingAerodynamicModel>().Sum(w => wing.TryGetValue(w, out double x) ? x / n : 0));
                double bodyFlown = body.Values.Sum() / n, wingFlown = wing.Values.Sum() / n;
                string line = $"D/q {total:F4} m2 flown (body model {bodyFlown:F4}, wing model {wingFlown:F4}); body friction {bodyFriction:F4} " +
                              $"({frictionArea:F1} m2 x Cf {cf:F5}, Re {re:E3}), body pressure {bodyPressure:F4}; wings ({wingArea:F2} m2 unshielded): " +
                              $"friction {wingFriction:F4}, zero-lift/wave increment {wingInc:F4}, induced {wingInduced:F4}; " +
                              $"body critical Mach {F(Num(Get(va, "VehicleAero"), "CriticalMach"), "F3")}; jets' throttle " +
                              F(FarFlightProbe.EngineThrottleOf(ves), "F2");
                ctx.Record(name, line);
                summary.Append(name).Append(": ").Append(line).Append('\n');
            }

            // the body model's curves summed over Mach (D/q: pressure, and friction area times Cf at this Reynolds number)
            {
                Vessel ves = FlightGlobals.ActiveVessel;
                FARVesselAero va = ves.GetComponent<FARVesselAero>();
                var sections = (IList<FARAeroSection>)Get(va, "_currentAeroSections");
                double re = Num(va, "ReynoldsNumber");
                var curve = new Table("mach,pressureAoA0,frictionArea,cf,friction");
                foreach (double m in new[] { 0.3, 0.5, 0.7, 0.8, 0.85, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.5, 2.0, 2.5, 3.0 })
                {
                    float fm = (float)m;
                    double fa = sections.Sum(s => (double)s.xForceSkinFriction.Evaluate(fm)), cf = FARAeroUtil.SkinFrictionDrag(re, m);
                    curve.Row(m, sections.Sum(s => (double)s.xForcePressureAoA0.Evaluate(fm)), fa, cf, fa * cf);
                }
                File.WriteAllText(Path.Combine(ctx.ResultsDir, "aeris-bodycurve.csv"), curve.Text.ToString());

                object vehicle = Get(va, "VehicleAero");
                double[] areas = vehicle?.GetType().GetMethod("GetCrossSectionAreas", Type.EmptyTypes)?.Invoke(vehicle, null) as double[];
                double dx = Num(vehicle, "SectionThickness");
                if (areas != null && areas.Length > 0)
                {
                    var at = new Table("fromFrontM,areaM2");
                    for (int i = 0; i < areas.Length; ++i)
                        at.Row(i * dx, areas[i]);
                    File.WriteAllText(Path.Combine(ctx.ResultsDir, "aeris-areas.csv"), at.Text.ToString());
                    double amax = areas.Max(), len = areas.Length * dx;
                    string a = $"{areas.Length} sections of {dx:F3} m: length {len:F2} m, largest {amax:F3} m2; Sears-Haack D/q " +
                               $"{4.5 * Math.PI * amax * amax / (len * len):F4} m2";
                    ctx.Record("areas", a);
                    summary.Append("areas: ").Append(a).Append('\n');
                }
            }
            Ctrl.Detach();
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "aeris-summary.txt"), summary.ToString());
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "aeris-panels.csv"), panels.Text.ToString());
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "aeris-parts.csv"), parts.Text.ToString());
        }
    }
}
