using System;
using System.Collections;
using System.Collections.Generic;
using System.Reflection;
using FerramAerospaceResearch.FARGUI.FAREditorGUI;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using System.IO;
using FerramAerospaceResearch.FARGUI;
using KspTest;
using UnityEngine;
using static FerramAerospaceResearch.KspTests.EditorWindow;
using static FerramAerospaceResearch.KspTests.Refl;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// The Heatmaps tab's "Validate in flight" as a player uses it: a map swept, the button pressed, the craft flown
    /// at the map's cells (HeatmapValidationRunner) and the results file written beside the map's cache, then "Back to
    /// the editor". Kind Measure: each test's results folder has the validation file; bands come once they are known.
    /// One craft per Mach regime: the 737 (subsonic), Concorde and the F-104G (supersonic).
    /// </summary>
    public static class HeatmapValidationTests
    {
        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Sph,
                Craft = RealAircraftTests.B737, CraftDir = "SPH", TimeoutSec = 1800)]
        public static IEnumerator Validate_737(TestContext ctx) =>
            Validate(ctx, new[] { "0.3", "0.85", "0", "12", "6", "5" });

        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Sph,
                Craft = RealAircraftTests.Concorde, CraftDir = "SPH", TimeoutSec = 1800)]
        public static IEnumerator Validate_Concorde(TestContext ctx) =>
            Validate(ctx, new[] { "0.4", "2.1", "0", "18", "7", "5" });

        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Sph,
                Craft = RealAircraftTests.F104, CraftDir = "SPH", TimeoutSec = 1800)]
        public static IEnumerator Validate_F104(TestContext ctx) =>
            Validate(ctx, new[] { "0.4", "2.0", "0", "16", "7", "5" });

        /// <summary>Issue 203's craft (param craft dir: Making History and Breaking Ground parts, AJE engines).</summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = "AdvancedJetEngine", StartsAt = StartState.Sph,
                Craft = "YMRV-19A Halcyon", CraftDir = "SPH", TimeoutSec = 1800)]
        public static IEnumerator Validate_WingHullOriginal(TestContext ctx) =>
            Validate(ctx, new[] { "0.4", "2.0", "0", "20", "7", "5" });

        private static IEnumerator Validate(TestContext ctx, string[] grid)
        {
            string cache = null, results = null;
            try
            {
                ctx.Step("Heatmap: Mach " + grid[0] + "-" + grid[1] + " x " + grid[2] + "-" + grid[3] + " km, " + grid[4] + " x " + grid[5]);
                yield return OpenWindow("FAREditorModeHeatmaps");
                var sw = new SweepOut();
                yield return Sweep(grid, false, true, sw);
                cache = sw.CachePath;
                Assert.False(sw.StabilityOnly, "an envelope map (the engines give thrust): " + sw.Status);
                int parts = EditorLogic.fetch.ship.parts.Count;

                // the mass sample with the most cells to fly (a craft can be untrimmable full, say), the slider put there
                var hm = Heatmaps;
                HeatmapResult r = sw.Results[sw.Results.Count - 1];
                MethodInfo apply = typeof(HeatmapsGUI).GetMethod("ApplyFuelSample", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public);
                int best = 0, bestN = -1;
                var counts = new List<string>();
                for (int k = 0; k < (r.SampleMassesKg?.Length ?? 1); k++)
                {
                    Set(hm, "_fuelPos", (float)k);
                    apply.Invoke(hm, null);
                    int n = HeatmapValidationPlan.PickPoints(r).Count;
                    counts.Add($"{r.MassKg:F0} kg: {n}");
                    if (n > bestN)
                    {
                        bestN = n;
                        best = k;
                    }
                }

                ctx.Record("points per mass", string.Join(", ", counts));
                Set(hm, "_fuelPos", (float)best);
                apply.Invoke(hm, null);
                yield return Wait.Frames(3);

                ctx.Step("Validate in flight");
                yield return Imgui.Click("Validate in flight", Window);
                // the button launches at once, or says on the tab why not
                yield return Wait.Frames(5);
                if (HighLogic.LoadedScene == GameScenes.EDITOR && HeatmapValidationPlan.Pending == null)
                    throw new UITestFailure("Validate did not launch: " + Get<string>(hm, "_statusMessage"));
                yield return Wait.Until(() => HighLogic.LoadedScene == GameScenes.FLIGHT, 180, "the flight scene", shot: false);
                HeatmapValidationRunner runner = null;
                yield return Wait.Until(() => (runner = UnityEngine.Object.FindObjectOfType<HeatmapValidationRunner>()) != null, 60,
                                        "the validation runner", shot: false);
                yield return Wait.Until(() => runner == null || Get<bool>(runner, "done"), 1500, "the validation flights", shot: false);
                Assert.NotNull(runner, "the validation runner stayed up");
                object plan = Get(runner, "plan");
                results = (string)Get(plan, "ResultsPath");
                Assert.True(File.Exists(results), "the results file " + results);
                string text = File.ReadAllText(results);
                File.Copy(results, Path.Combine(ctx.ResultsDir, Path.GetFileName(results)), true);
                ctx.Record("validation", text);
                ctx.Record("status", Get<string>(runner, "status"));

                ctx.Step("Back to the editor");
                yield return Imgui.Click("Back to the editor", "FAR heatmap validation");
                yield return Wait.Until(() => HighLogic.LoadedScene == GameScenes.EDITOR && EditorLogic.fetch != null &&
                                              EditorLogic.fetch.ship != null && EditorLogic.fetch.ship.parts.Count > 0,
                                        180, "the editor", shot: false);
                Assert.Equal(parts, EditorLogic.fetch.ship.parts.Count, "the craft is back in the editor whole");
            }
            finally
            {
                DeleteCache(cache);
                if (results != null)
                    try { File.Delete(results); }
                    catch (Exception) { /* left */ }
            }
        }
    }
}
