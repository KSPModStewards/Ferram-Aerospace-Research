using System;
using System.Collections;
using System.Collections.Generic;
using System.Reflection;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using KspTest;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// Investigation: which model options move the stock Aeris 4A's static pitch stability in the editor. The editor's
    /// lift and moment slopes at Mach 0.35 with the run's settings, then with each option that is on turned off alone,
    /// then with all of them off together.
    /// </summary>
    public static class EditorOptionsDiag
    {
        [UITest(Kind = "Measure", Explicit = true, StartsAt = StartState.Sph, Craft = Far.Plane, TimeoutSec = 1500)]
        public static IEnumerator Diag_PlaneStabilityByOption(TestContext ctx) => ByOption(ctx);

        /// <summary>The same on the real-aircraft 737-800, the plane the editor's stability tests now use.</summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Sph,
                Craft = RealAircraftTests.B737, CraftDir = "SPH", TimeoutSec = 1500)]
        public static IEnumerator Diag_737StabilityByOption(TestContext ctx)
        {
            ShipConstruct ship = EditorLogic.fetch.ship;
            ctx.Record("mass", RealAircraftTests.SetMass(ship.parts, ship.GetTotalMass(), RealAircraftData.B737.TestMassKg));
            GameEvents.onEditorShipModified.Fire(ship);
            yield return ByOption(ctx);
        }

        private static IEnumerator ByOption(TestContext ctx)
        {
            yield return Far.WaitForEditorVoxels();
            yield return Far.Settled("the plane");

            var on = new List<FieldInfo>();
            foreach (FieldInfo f in typeof(FARDebugValues).GetFields(BindingFlags.Public | BindingFlags.Static))
                if (f.FieldType == typeof(bool) && (bool)f.GetValue(null) && Model(f.Name))
                    on.Add(f);
            ctx.Record("on", string.Join(" ", on.ConvertAll(f => f.Name)));

            Record(ctx, "as run");
            try
            {
                foreach (FieldInfo f in on)
                {
                    f.SetValue(null, false);
                    FARDebugValues.OnModelChanged();
                    yield return Far.Revoxelize(f.Name + " off");
                    Record(ctx, "no " + f.Name);
                    f.SetValue(null, true);
                }

                foreach (FieldInfo f in on)
                    f.SetValue(null, false);
                FARDebugValues.OnModelChanged();
                yield return Far.Revoxelize("all off");
                Record(ctx, "all off");
            }
            finally
            {
                foreach (FieldInfo f in on)
                    f.SetValue(null, true);
                FARDebugValues.OnModelChanged();
            }
        }

        private static bool Model(string name) =>
            name != "allowStructuralFailures" && name != "showMomentArrows" && name != "useBlizzyToolbar" &&
            name != "aeroFailureExplosions";

        private static void Record(TestContext ctx, string what)
        {
            const double mach = 0.35;
            InstantConditionSimOutput a = Far.Instant(0, mach), b = Far.Instant(4, mach);
            double clA = (b.Cl - a.Cl) / 4, cmA = (b.Cm - a.Cm) / 4;
            ctx.Record(what,
                       $"CLa {clA:F5}/deg Cma {cmA:F6}/deg static margin {-cmA / clA:F4} MAC wing CLa {(b.WingCl - a.WingCl) / 4:F5} body CLa {(b.BodyCl - a.BodyCl) / 4:F5} Cm0 {a.Cm:F5}");
        }
    }
}
