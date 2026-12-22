using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using KspTest;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// Every on/off model option the same way, all off (the old model, whole-wing aspect ratio aside) and then all on
    /// (the Experimental ones too): the editor's model of the craft made again each time and its forces read from
    /// subsonic to hypersonic, nose down to past the stall and side-slipping. Each way gives finite forces and a drag
    /// above zero everywhere, the drag and lift a little different from the other way. The water's options (they act
    /// on a craft in the water) are left as they are. The options are put back after.
    /// </summary>
    public static class ModelOptionSweepTests
    {
        private static readonly double[] Machs = { 0.3, 0.8, 0.95, 1.05, 1.5, 3, 6 };
        private static readonly double[] Alphas = { -5, 0, 5, 15, 40 };

        // the water's: they act in the water only
        private static readonly HashSet<string> Water = new HashSet<string>
        {
            nameof(FARDebugValues.hydrodynamics), nameof(FARDebugValues.shapeBuoyancy), nameof(FARDebugValues.showHullPlateToggle),
        };

        [UITest(Kind = "Check", StartsAt = StartState.Sph, Craft = Far.Plane, TimeoutSec = 900)]
        public static IEnumerator Options_PlaneEveryOptionOffThenOn(TestContext ctx) => OffThenOn(ctx, "the Aeris 4A");

        [UITest(Kind = "Check", StartsAt = StartState.Vab, Craft = "Kerbal 1", TimeoutSec = 900)]
        public static IEnumerator Options_RocketEveryOptionOffThenOn(TestContext ctx) => OffThenOn(ctx, "the Kerbal 1");

        private static IEnumerator OffThenOn(TestContext ctx, string craft)
        {
            ConfigNode saved = Far.ModelOptionsNow();
            var cd = new Dictionary<bool, double[]>();
            var cl = new Dictionary<bool, double[]>();
            try
            {
                yield return Far.WaitForEditorVoxels();
                foreach (bool on in new[] { false, true })
                {
                    ctx.Step(on ? "Every option on" : "Every option off");
                    var switched = new List<string>();
                    foreach (ModelOption o in ModelOptions.All)
                    {
                        if (o.IsNumber || Water.Contains(o.Name))
                            continue;
                        o.GroupState?.Switch(true);
                        // whole-wing aspect ratio as 0.17 had it (on) the old way
                        bool want = on || o.Name == nameof(FARDebugValues.wholeWingAspectRatio);
                        o.Switch(want);
                        Assert.Equal(want, o.Value, o.Name);
                        switched.Add(o.Name);
                    }

                    ctx.Record(on ? "on" : "off", switched.Count + " options: " + string.Join(" ", switched));
                    yield return Far.Revoxelize(craft + (on ? ", every option on" : ", every option off"));

                    var cds = new List<double>();
                    var cls = new List<double>();
                    var sb = new StringBuilder();
                    foreach (double mach in Machs)
                    {
                        sb.Append(string.Format(CultureInfo.InvariantCulture, "M{0}:", mach));
                        foreach (double alpha in Alphas)
                        {
                            InstantConditionSimOutput o = Far.Instant(alpha, mach);
                            Check(o, $"{(on ? "on" : "off")}, Mach {mach} at {alpha} deg");
                            cds.Add(o.Cd);
                            cls.Add(o.Cl);
                            sb.Append(string.Format(CultureInfo.InvariantCulture, " {0:F4}/{1:F4}", o.Cl, o.Cd));
                        }

                        InstantConditionSimOutput side = Far.Instant(5, mach, 10);
                        Check(side, $"{(on ? "on" : "off")}, Mach {mach} at 5 deg, 10 deg sideslip");
                        Assert.True(Math.Abs(side.Cy) > 0, $"a side force sideslipping at Mach {mach}");
                        sb.Append(" | ");
                    }

                    ctx.Record("Cl/Cd " + (on ? "on" : "off"), sb.ToString());
                    cd[on] = cds.ToArray();
                    cl[on] = cls.ToArray();
                }

                double dCd = cd[true].Zip(cd[false], (a, b) => Math.Abs(a - b) / Math.Max(1e-9, Math.Abs(b))).Max();
                ctx.Record("most drag moved", dCd.ToString("P1", CultureInfo.InvariantCulture));
                Assert.True(dCd > 1e-4, $"the options move the drag ({dCd:P2} at most)");
            }
            finally
            {
                ModelOptions.Restore(saved);
                FARDebugValues.OnModelChanged();
            }

            yield return Far.Revoxelize(craft + ", its options back");
        }

        private static void Check(InstantConditionSimOutput o, string what)
        {
            Assert.True(Finite(o.Cl) && Finite(o.Cd) && Finite(o.Cm) && Finite(o.Cy) && Finite(o.Cn) && Finite(o.C_roll),
                        $"finite forces ({what}): Cl {o.Cl} Cd {o.Cd} Cm {o.Cm} Cy {o.Cy} Cn {o.Cn} C_roll {o.C_roll}");
            Assert.True(o.Cd > 0, $"a drag above zero ({what}): {o.Cd}");
        }

        private static bool Finite(double x) => !double.IsNaN(x) && !double.IsInfinity(x);
    }
}
