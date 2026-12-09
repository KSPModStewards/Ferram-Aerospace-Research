using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using FerramAerospaceResearch.FARGUI.FAREditorGUI;
using HarmonyLib;
using KspTest;
using UnityEngine;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// What FAR's model options cost: the real crafts flown and analysed with the run's params (the same params as the
    /// real-aircraft tests), each cost timed. Run it with each set of params to compare them; explicit (timings, no
    /// pass or fail beyond the craft flying).
    /// </summary>
    public static class RealAircraftPerf
    {
        // FAR's own work in a physics frame: the vessel's section forces and every wing's (Harmony prefix and postfix
        // around them; a control surface's FixedUpdate may call its wing's, so only the outermost call is timed)
        private static class FrameTimer
        {
            public static long Ticks, Calls;
            [ThreadStatic] private static int depth;

            public static void Prefix(out long __state)
            {
                __state = depth++ == 0 ? Stopwatch.GetTimestamp() : 0;
            }

            public static void Postfix(long __state)
            {
                if (--depth == 0 && __state != 0)
                {
                    Ticks += Stopwatch.GetTimestamp() - __state;
                    ++Calls;
                }
            }
        }

        // the vessel's own FixedUpdate alone (the body model's sections), within FrameTimer's total
        private static class VesselTimer
        {
            public static long Ticks;
            public static void Prefix(out long __state) => __state = Stopwatch.GetTimestamp();
            public static void Postfix(long __state) => Ticks += Stopwatch.GetTimestamp() - __state;
        }

        private const string HarmonyId = "KspTest.FarPerf";

        private static double Ms(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;

        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Flight,
                Craft = RealAircraftTests.Concorde, CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1800)]
        public static IEnumerator Perf_Concorde_Flight(TestContext ctx) =>
            Flight(ctx, RealAircraftData.Concorde, new[] { (0.9, 9000.0, 4.0), (2.0, 16000.0, 4.0) });

        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Flight,
                Craft = RealAircraftTests.XB70, CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1800)]
        public static IEnumerator Perf_XB70_Flight(TestContext ctx) =>
            Flight(ctx, RealAircraftData.XB70, new[] { (0.9, 10000.0, 4.0) });

        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Flight,
                Craft = RealAircraftTests.B737, CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1800)]
        public static IEnumerator Perf_737_Flight(TestContext ctx) =>
            Flight(ctx, RealAircraftData.B737, new[] { (0.78, 10700.0, 2.0) });

        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Sph,
                Craft = RealAircraftTests.Concorde, CraftDir = "SPH", TimeoutSec = 1200)]
        public static IEnumerator Perf_Concorde_Editor(TestContext ctx) => Editor(ctx, RealAircraftData.Concorde);

        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Sph,
                Craft = RealAircraftTests.XB70, CraftDir = "SPH", TimeoutSec = 1200)]
        public static IEnumerator Perf_XB70_Editor(TestContext ctx) => Editor(ctx, RealAircraftData.XB70);

        /// <summary>
        /// In flight: the voxelization, every wing's neighbours found again, FAR's own work in a held physics frame and the
        /// prediction API, each at each condition.
        /// </summary>
        private static IEnumerator Flight(TestContext ctx, Aircraft a, (double mach, double altM, double aoa)[] conditions)
        {
            var harmony = new Harmony(HarmonyId);
            var r = new RealAircraftTests.PerfReport(ctx, a);
            IEnumerator start = RealAircraftTests.PerfStart(ctx, a, conditions[0].mach, conditions[0].altM, r);
            try
            {
                var prefix = new HarmonyMethod(typeof(FrameTimer), nameof(FrameTimer.Prefix));
                var postfix = new HarmonyMethod(typeof(FrameTimer), nameof(FrameTimer.Postfix));
                harmony.Patch(AccessTools.Method(typeof(FARAeroComponents.FARVesselAero), "FixedUpdate"), prefix, postfix);
                harmony.Patch(AccessTools.Method(typeof(FARAeroComponents.FARVesselAero), "FixedUpdate"),
                              new HarmonyMethod(typeof(VesselTimer), nameof(VesselTimer.Prefix)),
                              new HarmonyMethod(typeof(VesselTimer), nameof(VesselTimer.Postfix)));
                harmony.Patch(AccessTools.Method(typeof(ferram4.FARWingAerodynamicModel), "FixedUpdate"), prefix, postfix);
                harmony.Patch(AccessTools.Method(typeof(ferram4.FARControllableSurface), "FixedUpdate"), prefix, postfix);
            }
            catch (Exception e)
            {
                harmony.UnpatchAll(HarmonyId);
                throw new UITestFailure("patching FAR's FixedUpdates for timing: " + e.Message);
            }
            try
            {
                yield return start;
                Vessel v = FlightGlobals.ActiveVessel;
                FARAeroComponents.FARVesselAero fva = v.GetComponent<FARAeroComponents.FARVesselAero>();
                int wings = v.parts.Sum(p => p.Modules.OfType<ferram4.FARWingAerodynamicModel>().Count());
                int surfaces = v.parts.Sum(p => p.Modules.OfType<ferram4.FARControllableSurface>().Count());
                r.Line("craft", $"{v.parts.Count} parts, {wings} wings ({surfaces} control surfaces)");

                // the voxelization, three times (wall clock: FAR voxelizes on worker threads)
                var vox = new List<double>();
                for (int i = 0; i < 3; ++i)
                {
                    var sw = Stopwatch.StartNew();
                    fva.VesselUpdateEvent(v);
                    yield return Wait.Frames(2);
                    yield return Wait.Until(() => !Refl.Get<bool>(fva, "_updateQueued") && !fva.VehicleAero.Voxelizing, 60,
                                            "FAR's voxelization", shot: false);
                    vox.Add(sw.Elapsed.TotalMilliseconds);
                }
                r.Line("voxelize", $"{Stats(vox)} ms (wall clock, 3 times)");

                // every wing's neighbours found again (the rays), 20 times
                long t0 = Stopwatch.GetTimestamp();
                for (int i = 0; i < 20; ++i)
                    FARDebugValues.UpdateWingInteractions();
                r.Line("wing interactions", $"{Ms(Stopwatch.GetTimestamp() - t0) / 20:F3} ms for the vessel's {wings} wings");

                foreach ((double mach, double altM, double aoa) in conditions)
                {
                    FarFlightProbe.Condition c = Far.At(mach, RealAircraftTests.GameAltitude(altM), aoa, $"M{mach}");
                    ctx.Step($"{a.Name} at Mach {mach}, {altM / 1000:0.#} km, {aoa} deg");
                    yield return FarFlightProbe.Place(c);
                    var discard = new List<FarFlightProbe.Sample>();
                    yield return FarFlightProbe.Hold(c, 100, 0, discard, predict: false);
                    // FAR's own work per physics frame, over 5 blocks of 100 held frames
                    var perFrame = new List<double>();
                    var vesselPart = new List<double>();
                    var wall = new List<double>();
                    for (int b = 0; b < 5; ++b)
                    {
                        FrameTimer.Ticks = FrameTimer.Calls = VesselTimer.Ticks = 0;
                        float w0 = Time.realtimeSinceStartup;
                        yield return FarFlightProbe.Hold(c, 0, 100, discard, predict: false);
                        perFrame.Add(Ms(FrameTimer.Ticks) / 100);
                        vesselPart.Add(Ms(VesselTimer.Ticks) / 100);
                        wall.Add((Time.realtimeSinceStartup - w0) * 1000.0 / 100);
                    }
                    r.Line($"M{mach} frame", $"FAR {Stats(perFrame)} ms a physics frame ({FrameTimer.Calls / 100} FixedUpdates timed a frame); " +
                                             $"of it the vessel's own (body sections) {Stats(vesselPart)} ms; whole frame {Stats(wall)} ms (wall clock, the hold's own work in it)");

                    // the prediction API on the live vessel, 200 calls about the condition (each a different velocity:
                    // a repeated one may be cached)
                    v = FlightGlobals.ActiveVessel;
                    Vector3 vel = (Vector3)v.srf_velocity;
                    double alt = v.altitude;
                    var pred = new List<double>();
                    for (int b = 0; b < 4; ++b)
                    {
                        long p0 = Stopwatch.GetTimestamp();
                        for (int i = 0; i < 50; ++i)
                        {
                            Vector3 vi = vel * (1 + 0.001f * (b * 50 + i + 1));
                            FARAPI.CalculateVesselAeroForces(v, out Vector3 f, out Vector3 t, vi, alt);
                        }
                        pred.Add(Ms(Stopwatch.GetTimestamp() - p0) / 50);
                    }
                    r.Line($"M{mach} prediction", $"{Stats(pred)} ms a call (CalculateVesselAeroForces, 4 x 50)");
                }
            }
            finally
            {
                harmony.UnpatchAll(HarmonyId);
                RealAircraftTests.PerfFinish(r, a);
            }
        }

        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Flight,
                Craft = RealAircraftTests.Concorde, CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator Perf_Concorde_Options(TestContext ctx) =>
            Options(ctx, RealAircraftData.Concorde, new[] { (0.9, 9000.0, 4.0), (2.0, 16000.0, 4.0) });

        // the options Recommended turns on and upstream leaves off (FARDebugValues fields)
        private static readonly string[] OptionFields =
        {
            "datcomAerodynamicCenter", "wingDownwash", "supersonicWingBody", "supersonicBodyLift", "planformEdge", "flatBodyWing",
            "newtonianDetachedWing", "supersonicPlateDrag", "wettedFriction", "wingWaveDrag", "supersonicWingLift", "modelFixes",
            "linearFlapLift", "newtonianBodyCrossflow", "slenderBodyLift", "subsonicBaseDrag", "crossflowFiniteLength",
            "crossflowFaceNormal", "rocketBellPlume", "airBreathingFlow", "bodySonicPressure", "transonicRise",
        };

        /// <summary>
        /// Each option's cost: at each condition, each option on (as the run's params have it) then off, the craft voxelized
        /// and the wings' neighbours found again each time, FAR's work in a held frame and a prediction call timed in both.
        /// One session, so each pair is timed minutes apart at most.
        /// </summary>
        private static IEnumerator Options(TestContext ctx, Aircraft a, (double mach, double altM, double aoa)[] conditions)
        {
            var harmony = new Harmony(HarmonyId);
            var r = new RealAircraftTests.PerfReport(ctx, a, "perf-options");
            IEnumerator start = RealAircraftTests.PerfStart(ctx, a, conditions[0].mach, conditions[0].altM, r);
            try
            {
                var prefix = new HarmonyMethod(typeof(FrameTimer), nameof(FrameTimer.Prefix));
                var postfix = new HarmonyMethod(typeof(FrameTimer), nameof(FrameTimer.Postfix));
                harmony.Patch(AccessTools.Method(typeof(FARAeroComponents.FARVesselAero), "FixedUpdate"), prefix, postfix);
                harmony.Patch(AccessTools.Method(typeof(FARAeroComponents.FARVesselAero), "FixedUpdate"),
                              new HarmonyMethod(typeof(VesselTimer), nameof(VesselTimer.Prefix)),
                              new HarmonyMethod(typeof(VesselTimer), nameof(VesselTimer.Postfix)));
                harmony.Patch(AccessTools.Method(typeof(ferram4.FARWingAerodynamicModel), "FixedUpdate"), prefix, postfix);
                harmony.Patch(AccessTools.Method(typeof(ferram4.FARControllableSurface), "FixedUpdate"), prefix, postfix);
            }
            catch (Exception e)
            {
                harmony.UnpatchAll(HarmonyId);
                throw new UITestFailure("patching FAR's FixedUpdates for timing: " + e.Message);
            }
            try
            {
                yield return start;
                foreach ((double mach, double altM, double aoa) in conditions)
                {
                    FarFlightProbe.Condition c = Far.At(mach, RealAircraftTests.GameAltitude(altM), aoa, $"M{mach}");
                    ctx.Step($"{a.Name} at Mach {mach}, {altM / 1000:0.#} km, {aoa} deg");
                    yield return FarFlightProbe.Place(c);
                    var discard = new List<FarFlightProbe.Sample>();
                    yield return FarFlightProbe.Hold(c, 100, 0, discard, predict: false);
                    var timing = new double[3];
                    foreach (string name in OptionFields)
                    {
                        System.Reflection.FieldInfo f = typeof(FARDebugValues).GetField(name);
                        if (f == null || f.FieldType != typeof(bool))
                        {
                            r.Line($"M{mach} {name}", "no such option");
                            continue;
                        }
                        bool saved = (bool)f.GetValue(null);
                        var res = new double[2, 3];
                        for (int k = 0; k < 2; ++k)
                        {
                            f.SetValue(null, k == 0 ? saved : !saved);
                            yield return Measure(c, discard, timing);
                            for (int j = 0; j < 3; ++j)
                                res[k, j] = timing[j];
                        }
                        f.SetValue(null, saved);
                        r.Line($"M{mach} {name}", $"{(saved ? "on" : "off")} vs {(saved ? "off" : "on")}: FAR frame {res[0, 0]:F3} vs {res[1, 0]:F3} ms " +
                                                   $"(diff {res[0, 0] - res[1, 0]:+0.000;-0.000}), of it the vessel's {res[0, 1]:F3} vs {res[1, 1]:F3}; " +
                                                   $"prediction {res[0, 2]:F3} vs {res[1, 2]:F3} ms (diff {res[0, 2] - res[1, 2]:+0.000;-0.000})");
                    }
                    yield return Measure(c, discard, timing);
                    r.Line($"M{mach} all restored", $"FAR frame {timing[0]:F3} ms, of it the vessel's {timing[1]:F3}; prediction {timing[2]:F3} ms");
                }
            }
            finally
            {
                harmony.UnpatchAll(HarmonyId);
                RealAircraftTests.PerfFinish(r, a);
            }
        }

        // the craft voxelized again and the wings' neighbours found again with the options as they are now, then FAR's work
        // in a held physics frame (median of 3 blocks of 100) and a prediction call (median of 3 blocks of 30) timed
        private static IEnumerator Measure(FarFlightProbe.Condition c, List<FarFlightProbe.Sample> discard, double[] result)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            FARAeroComponents.FARVesselAero fva = v.GetComponent<FARAeroComponents.FARVesselAero>();
            FARDebugValues.UpdateWingInteractions();
            fva.VesselUpdateEvent(v);
            yield return Wait.Frames(2);
            yield return Wait.Until(() => !Refl.Get<bool>(fva, "_updateQueued") && !fva.VehicleAero.Voxelizing, 60,
                                    "FAR's voxelization", shot: false);
            yield return FarFlightProbe.Hold(c, 0, 50, discard, predict: false);
            var frame = new List<double>();
            var vessel = new List<double>();
            for (int b = 0; b < 3; ++b)
            {
                FrameTimer.Ticks = FrameTimer.Calls = VesselTimer.Ticks = 0;
                yield return FarFlightProbe.Hold(c, 0, 100, discard, predict: false);
                frame.Add(Ms(FrameTimer.Ticks) / 100);
                vessel.Add(Ms(VesselTimer.Ticks) / 100);
            }
            discard.Clear();
            v = FlightGlobals.ActiveVessel;
            Vector3 vel = (Vector3)v.srf_velocity;
            double alt = v.altitude;
            var pred = new List<double>();
            for (int b = 0; b < 3; ++b)
            {
                long p0 = Stopwatch.GetTimestamp();
                for (int i = 0; i < 30; ++i)
                {
                    Vector3 vi = vel * (1 + 0.001f * (b * 30 + i + 1));
                    FARAPI.CalculateVesselAeroForces(v, out Vector3 f, out Vector3 t, vi, alt);
                }
                pred.Add(Ms(Stopwatch.GetTimestamp() - p0) / 30);
            }
            result[0] = Median(frame);
            result[1] = Median(vessel);
            result[2] = Median(pred);
        }

        private static double Median(List<double> x)
        {
            List<double> s = x.OrderBy(d => d).ToList();
            return s[s.Count / 2];
        }

        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Flight,
                Craft = RealAircraftTests.Concorde, CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1800)]
        public static IEnumerator Perf_Concorde_Methods(TestContext ctx) =>
            Methods(ctx, RealAircraftData.Concorde, new[] { (0.9, 9000.0, 4.0), (2.0, 16000.0, 4.0) });

        // single methods timed (each call's own time, calls within it included): name -> ticks, calls
        private static class MethodTimer
        {
            public static readonly Dictionary<System.Reflection.MethodBase, long[]> Totals =
                new Dictionary<System.Reflection.MethodBase, long[]>();

            public static void Prefix(out long __state) => __state = Stopwatch.GetTimestamp();

            public static void Postfix(long __state, System.Reflection.MethodBase __originalMethod)
            {
                if (!Totals.TryGetValue(__originalMethod, out long[] t))
                    Totals[__originalMethod] = t = new long[2];
                t[0] += Stopwatch.GetTimestamp() - __state;
                ++t[1];
            }
        }

        // (type, method) the wing-side Recommended options run through
        private static readonly (Type, string)[] TimedMethods =
        {
            (typeof(ferram4.FARWingAerodynamicModel), "WingBodyLift"),
            (typeof(ferram4.FARWingAerodynamicModel), "CalculateAerodynamicCenter"),
            (typeof(ferram4.FARWingAerodynamicModel), "DatcomCenterFraction"),
            (typeof(ferram4.FARWingAerodynamicModel), "CalculateForces"),
            (typeof(ferram4.FARWingAerodynamicModel), "CalculateSupersonicLEFactor"),
            (typeof(ferram4.FARWingInteraction), "WingOnBody"),
            (typeof(ferram4.FARWingInteraction), "PlanformEdgeTan"),
            (typeof(ferram4.FARWingInteraction), "RootBodyFlatness"),
            (typeof(ferram4.FARWingInteraction), "StripFrom"),
            (typeof(ferram4.FARWingInteraction), "GroupPlanform"),
            (typeof(ferram4.FARWingInteraction), "GroupForAR"),
            (typeof(ferram4.FARWingInteraction), "DownwashAngle"),
            (typeof(FARAeroComponents.VehicleAerodynamics), "FlatPlanformAhead"),
            (typeof(FARAeroComponents.VehicleAerodynamics), "BodyFlatnessAlong"),
        };

        /// <summary>
        /// The methods the wing-side options run through, each timed alone: per held physics frame and per prediction call,
        /// at each condition, with the run's params.
        /// </summary>
        private static IEnumerator Methods(TestContext ctx, Aircraft a, (double mach, double altM, double aoa)[] conditions)
        {
            var harmony = new Harmony(HarmonyId);
            var r = new RealAircraftTests.PerfReport(ctx, a, "perf-methods");
            IEnumerator start = RealAircraftTests.PerfStart(ctx, a, conditions[0].mach, conditions[0].altM, r);
            var prefix = new HarmonyMethod(typeof(MethodTimer), nameof(MethodTimer.Prefix));
            var postfix = new HarmonyMethod(typeof(MethodTimer), nameof(MethodTimer.Postfix));
            var patched = new List<string>();
            foreach ((Type t, string name) in TimedMethods)
                foreach (System.Reflection.MethodInfo m in AccessTools.GetDeclaredMethods(t).Where(m => m.Name == name))
                {
                    try
                    {
                        harmony.Patch(m, prefix, postfix);
                        patched.Add($"{t.Name}.{name}({m.GetParameters().Length})");
                    }
                    catch (Exception e)
                    {
                        r.Line($"unpatched {t.Name}.{name}", e.Message);
                    }
                }
            foreach (Type nt in typeof(ferram4.FARWingInteraction).GetNestedTypes(AccessTools.all))
                foreach (System.Reflection.MethodInfo m in AccessTools.GetDeclaredMethods(nt)
                                                                      .Where(m => m.Name == "PlanformEdgeTan" || m.Name == "RootBodyFlatness" || m.Name == "Build"))
                {
                    try
                    {
                        harmony.Patch(m, prefix, postfix);
                        patched.Add($"{nt.Name}.{m.Name}({m.GetParameters().Length})");
                    }
                    catch (Exception e)
                    {
                        r.Line($"unpatched {nt.Name}.{m.Name}", e.Message);
                    }
                }
            r.Line("timed", string.Join(", ", patched));
            try
            {
                yield return start;
                foreach ((double mach, double altM, double aoa) in conditions)
                {
                    FarFlightProbe.Condition c = Far.At(mach, RealAircraftTests.GameAltitude(altM), aoa, $"M{mach}");
                    ctx.Step($"{a.Name} at Mach {mach}, {altM / 1000:0.#} km, {aoa} deg");
                    yield return FarFlightProbe.Place(c);
                    var discard = new List<FarFlightProbe.Sample>();
                    yield return FarFlightProbe.Hold(c, 100, 0, discard, predict: false);
                    MethodTimer.Totals.Clear();
                    yield return FarFlightProbe.Hold(c, 0, 200, discard, predict: false);
                    foreach (var kv in MethodTimer.Totals.OrderByDescending(kv => kv.Value[0]))
                        r.Line($"M{mach} frame {kv.Key.DeclaringType?.Name}.{kv.Key.Name}({kv.Key.GetParameters().Length})",
                               $"{Ms(kv.Value[0]) / 200:F4} ms a frame, {kv.Value[1] / 200.0:F1} calls a frame");

                    Vessel v = FlightGlobals.ActiveVessel;
                    Vector3 vel = (Vector3)v.srf_velocity;
                    double alt = v.altitude;
                    MethodTimer.Totals.Clear();
                    long p0 = Stopwatch.GetTimestamp();
                    for (int i = 0; i < 100; ++i)
                        FARAPI.CalculateVesselAeroForces(v, out Vector3 f, out Vector3 tq, vel * (1 + 0.001f * (i + 1)), alt);
                    r.Line($"M{mach} prediction", $"{Ms(Stopwatch.GetTimestamp() - p0) / 100:F3} ms a call (timers in)");
                    foreach (var kv in MethodTimer.Totals.OrderByDescending(kv => kv.Value[0]))
                        r.Line($"M{mach} prediction {kv.Key.DeclaringType?.Name}.{kv.Key.Name}({kv.Key.GetParameters().Length})",
                               $"{Ms(kv.Value[0]) / 100:F4} ms a call, {kv.Value[1] / 100.0:F1} calls a call");
                }
            }
            finally
            {
                harmony.UnpatchAll(HarmonyId);
                RealAircraftTests.PerfFinish(r, a);
            }
        }

        /// <summary>In the editor: the voxelization and the static analysis (the stability tab's single condition).</summary>
        private static IEnumerator Editor(TestContext ctx, Aircraft a)
        {
            var r = new RealAircraftTests.PerfReport(ctx, a, "perf-editor");
            RealAircraftTests.PerfEditorStart(ctx, r);
            try
            {
                yield return Far.WaitForEditorVoxels();
                yield return Far.Settled(a.Name);
                var vox = new List<double>();
                for (int i = 0; i < 3; ++i)
                {
                    var sw = Stopwatch.StartNew();
                    yield return Far.Revoxelize(a.Name);
                    vox.Add(sw.Elapsed.TotalMilliseconds);
                }
                r.Line("voxelize", $"{Stats(vox)} ms (wall clock to settled, 3 times)");

                long t0 = Stopwatch.GetTimestamp();
                for (int i = 0; i < 20; ++i)
                    FARDebugValues.UpdateWingInteractions();
                r.Line("wing interactions", $"{Ms(Stopwatch.GetTimestamp() - t0) / 20:F3} ms");

                // the static analysis at an angle-of-attack and sideslip sweep's conditions, 5 blocks of 60
                var sim = new List<double>();
                for (int b = 0; b < 5; ++b)
                {
                    long p0 = Stopwatch.GetTimestamp();
                    for (int i = 0; i < 60; ++i)
                        Far.Instant(-5 + i * 0.5, 0.3 + 0.03 * b, i % 3 == 0 ? 2 : 0);
                    sim.Add(Ms(Stopwatch.GetTimestamp() - p0) / 60);
                    yield return null;
                }
                r.Line("static analysis", $"{Stats(sim)} ms a condition (InstantConditionSim, 5 x 60)");
            }
            finally
            {
                RealAircraftTests.PerfEditorFinish(r);
            }
        }

        private static string Stats(List<double> x)
        {
            List<double> s = x.OrderBy(d => d).ToList();
            return $"median {s[s.Count / 2]:F3} (min {s[0]:F3}, max {s[s.Count - 1]:F3})";
        }
    }
}
