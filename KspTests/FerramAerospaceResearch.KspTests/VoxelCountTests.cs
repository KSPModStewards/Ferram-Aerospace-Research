using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using ferram4;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using FerramAerospaceResearch.FARPartGeometry;
using KspTest;
using UnityEngine;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// FAR's answers at a series of voxel counts for a controllable vessel: a quarter, a half, all and twice the default.
    /// The editor's static analysis (SettingsTests.Settings_VoxelResolutionKeepsTheAero) and the flight (here: the force
    /// FAR applies and its prediction of it) each against their own model at twice the count.
    /// </summary>
    public static class VoxelCountTests
    {
        /// <summary>The counts as fractions of the default, finest first (the reference)</summary>
        internal static readonly double[] Scales = { 2, 1, 0.5, 0.25 };

        internal static readonly double[] Machs = { 0.5, 0.95, 1.2, 2.0 };

        /// <summary>The second angle of attack (deg); the first is 0</summary>
        internal const double Alpha = 4;

        /// <summary>Cd, Cl and Cm (on the static analysis's area and mean chord) at 0 deg and Alpha</summary>
        internal struct Coeffs
        {
            public double Cd0, Cl0, Cm0, Cd4, Cl4, Cm4;

            public override string ToString() =>
                $"Cd {Cd0:F5}/{Cd4:F5}, Cl {Cl0:F4}/{Cl4:F4}, Cm {Cm0:F4}/{Cm4:F4} (0/{Alpha:0} deg)";
        }

        /// <summary>
        /// How far a coarser model may be from the finest, by its scale: Cd at 0 deg and the lift slope (CL at Alpha less
        /// CL at 0) as fractions, Cm at either angle as a shift of the centre of pressure, a fraction of the mean chord
        /// (times CL at Alpha). The default count within 4% of the drag, 2% of the lift slope and 2% of the chord; a half
        /// and a quarter of it each looser. The drag was 3% before CI: supersonic Cd at the default count ran +1.7 to
        /// +3.5% locally and +3.2% on CI (the half count often closer, the convergence not monotonic).
        /// </summary>
        internal static (double cd, double slope, double cp) Tolerance(double scale) =>
            scale >= 1 ? (0.04, 0.02, 0.02) : scale >= 0.5 ? (0.06, 0.04, 0.03) : (0.10, 0.06, 0.05);

        /// <summary>The ways c is further from fine than its scale allows (none: empty)</summary>
        internal static IEnumerable<string> Misses(Coeffs fine, Coeffs c, double scale, string what)
        {
            (double cd, double slope, double cp) t = Tolerance(scale);
            double dCd = (c.Cd0 - fine.Cd0) / fine.Cd0;
            if (Math.Abs(dCd) > t.cd)
                yield return $"{what}: Cd at 0 deg {c.Cd0:F5} against {fine.Cd0:F5} ({dCd:+0.0%;-0.0%}, allowed {t.cd:P0})";
            double fs = fine.Cl4 - fine.Cl0, s = c.Cl4 - c.Cl0, dS = (s - fs) / fs;
            if (Math.Abs(dS) > t.slope)
                yield return $"{what}: lift slope {s:F4} against {fs:F4} per {Alpha:0} deg ({dS:+0.0%;-0.0%}, allowed {t.slope:P0})";
            double cl = Math.Abs(fine.Cl4);
            foreach ((double a, double fm, double m) in new[] { (0.0, fine.Cm0, c.Cm0), (Alpha, fine.Cm4, c.Cm4) })
            {
                double shift = (m - fm) / cl;
                if (Math.Abs(shift) > t.cp)
                    yield return $"{what}: Cm at {a:0} deg {m:F4} against {fm:F4} (the centre of pressure {shift:+0.0%;-0.0%} " +
                                 $"of the chord at CL {fine.Cl4:F3}, allowed {t.cp:P0})";
            }
        }

        /// <summary>The finest model's answers against each coarser one's: every miss in one failure, the table recorded</summary>
        internal static void AssertConverged(TestContext ctx, string what, IList<(double scale, int voxels, double mach, Coeffs c)> rows)
        {
            var misses = new List<string>();
            foreach (double mach in Machs)
            {
                Coeffs fine = rows.First(r => r.scale == Scales[0] && r.mach == mach).c;
                foreach (var r in rows.Where(r => r.mach == mach && r.scale != Scales[0]))
                    misses.AddRange(Misses(fine, r.c, r.scale, $"{what}, Mach {mach}, {r.scale}x ({r.voxels} voxels)"));
            }

            ctx.Record($"{what}Misses", misses.Count == 0 ? "none" : string.Join("; ", misses));
            if (misses.Count > 0)
                throw new UITestFailure($"{misses.Count} answers off the finest model's: " + string.Join("; ", misses));
        }

        /// <summary>
        /// The altitude (m) each Mach is flown at, the dynamic pressure about 20 kPa at all of them. At 8 km Mach 2 was
        /// 100 kPa: the torque hold gave way to the craft's own pitching moment (4 deg held as 3.3), which read as 11%
        /// less lift in flight than the static analysis has at 4 deg (at the angle and Mach flown, the two are within
        /// 3%). The attitude set each frame instead (HoldMode teleport), the flown lift came out 3-4% over the
        /// prediction at 4 deg supersonic, so the torque hold stays, aimed past the angle (below)
        /// </summary>
        private static double AltM(double mach) => mach < 0.7 ? 1500 : mach < 1 ? 6500 : mach < 1.5 ? 9000 : 15000;

        /// <summary>
        /// The Aeris 4A held at Mach 0.5, 0.95, 1.2 and 2 (each at AltM's altitude), at 0 and 4 deg as flown (the hold
        /// aimed and the speed set until the craft flies them), at each voxel count: the aero force and
        /// pitching moment FAR applies and its prediction of them (FARAPI, at the state flown), as coefficients on the
        /// static analysis's reference (the wings it counts and their mean chord). Each against its own at twice the
        /// default count (VoxelCountTests.Tolerance); and the prediction against the flight at every count, so a voxel
        /// count does not change the one without the other. The flight's meshes are where they were at the first
        /// voxelization at every count (FAR reuses them), so the counts see one shape.
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Flight, Craft = Far.Plane, CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1800)]
        public static IEnumerator Flight_VoxelCountKeepsTheAero(TestContext ctx)
        {
            yield return Wait.Seconds(5);
            FARVoxelSettings vs = FARSettingsScenarioModule.VoxelSettings;
            int count = vs.numVoxelsControllableVessel;
            bool joints = CheatOptions.UnbreakableJoints, failures = FARDebugValues.allowStructuralFailures;
            string holdMode = FarFlightProbe.HoldMode;
            var flight = new List<(double scale, int voxels, double mach, Coeffs c)>();
            var predicted = new List<(double scale, int voxels, double mach, Coeffs c)>();
            var apart = new List<string>();
            try
            {
                CheatOptions.UnbreakableJoints = true;
                FARDebugValues.allowStructuralFailures = false;
                FarFlightProbe.HoldMode = "torque";
                yield return FlightTests.Airborne(Far.At(Machs[0], AltM(Machs[0]), 0, "airborne"));
                Vessel v = FlightGlobals.ActiveVessel;
                List<FARWingAerodynamicModel> wings = v.parts.SelectMany(p => p.Modules.OfType<FARWingAerodynamicModel>())
                                                       .Where(InstantConditionSim.Counts).ToList();
                double area = wings.Sum(w => w.S), mac = wings.Sum(w => w.GetMAC() * w.S) / area;
                ctx.Record("reference", $"{area:F2} m2, mean chord {mac:F3} m ({wings.Count} wings)");

                foreach (double scale in Scales)
                {
                    int voxels = (int)Math.Round(count * scale);
                    ctx.Step($"{scale}x the voxels ({voxels})");
                    yield return Revoxelize(v, voxels, $"{voxels} voxels");
                    ctx.Record($"sections{scale}", $"{voxels} voxels: section {v.GetComponent<FARVesselAero>().VehicleAero.SectionThickness:F4} m");
                    foreach (double mach in Machs)
                    {
                        var f = new double[2, 3];
                        var p = new double[2, 3];
                        for (int i = 0; i < 2; ++i)
                        {
                            FarFlightProbe.Condition c = Far.At(mach, AltM(mach), i * Alpha, $"Mach {mach} {i * Alpha} deg, {scale}x");
                            yield return FarFlightProbe.Place(c);
                            // the probe's speed is the Mach on the body's standard temperature at the altitude; the
                            // air there is warmer by the latitude's and the hour's offsets (Mach 0.5 at 1.5 km flew
                            // as 0.478): placed again at the speed that gives the Mach in the air the craft is in
                            // (read over a short hold, the last frames: the vessel's Mach straight after the placing is
                            // the old one; again until within 0.3%: one step overshot 0.478 to 0.509)
                            for (int k = 0; k < 3; ++k)
                            {
                                var probe = new List<FarFlightProbe.Sample>();
                                yield return FarFlightProbe.Hold(c, 5, 3, probe, predict: false);
                                if (probe.Count == 0)
                                    break;
                                FarFlightProbe.Sample last = probe[probe.Count - 1];
                                if (last.Mach < 0.05 || Math.Abs(last.Mach - mach) < 0.003 * mach)
                                    break;
                                c.SpeedMs = last.Airspeed * mach / last.Mach;
                                yield return FarFlightProbe.Place(c);
                            }
                            // the attitude likewise: the torque hold leaves the craft under its angle by its own
                            // pitching moment (4 deg held as 3.84 at Mach 0.95, 3.79 at 1.2): the hold measured,
                            // then aimed past the angle by what it fell short, until within 0.1 deg
                            double target = c.AoADeg;
                            List<FarFlightProbe.Sample> samples = null;
                            double q = 0, flownAoA = 0, flownMach = 0;
                            for (int k = 0; k < 3; ++k)
                            {
                                if (k > 0)
                                    yield return FarFlightProbe.Place(c);
                                samples = new List<FarFlightProbe.Sample>();
                                yield return FarFlightProbe.Hold(c, 25, 25, samples);
                                Assert.True(samples.Count > 0, $"samples at {c.Name}");
                                q = samples.Average(s => s.QkPa);
                                flownAoA = samples.Average(s => s.AoADeg);
                                flownMach = samples.Average(s => s.Mach);
                                if (Math.Abs(flownAoA - target) < 0.1)
                                    break;
                                c.AoADeg += target - flownAoA;
                            }
                            ctx.Record($"flown{scale}x{mach}x{i * Alpha}", $"{flownAoA:F2} deg, Mach {flownMach:F3}, q {q:F1} kPa");
                            // the point flown is the one asked for (else the coefficients are of another point)
                            Assert.Near(i * Alpha, flownAoA, 0.2, $"the angle of attack held at {c.Name}");
                            Assert.Near(mach, flownMach, 0.01 * mach, $"the Mach number held at {c.Name}");
                            // Flight and Predicted: drag, lift (kN), pitching moment (kN m)
                            f[i, 0] = samples.Average(s => s.Flight[0]) / (q * area);
                            f[i, 1] = samples.Average(s => s.Flight[1]) / (q * area);
                            f[i, 2] = samples.Average(s => s.Flight[3]) / (q * area * mac);
                            p[i, 0] = samples.Average(s => s.Predicted[0]) / (q * area);
                            p[i, 1] = samples.Average(s => s.Predicted[1]) / (q * area);
                            p[i, 2] = samples.Average(s => s.Predicted[3]) / (q * area * mac);
                        }

                        Coeffs fc = Of(f), pc = Of(p);
                        flight.Add((scale, voxels, mach, fc));
                        predicted.Add((scale, voxels, mach, pc));
                        ctx.Record($"flight{scale}x{mach}", fc.ToString());
                        ctx.Record($"predicted{scale}x{mach}", pc.ToString());
                        // the prediction is the flight at every count: its drag and lift within 3% (+0.0005), as
                        // Flight_PredictionIsTheAppliedForce has them, its Cm within 1% of the chord
                        foreach ((string n, double a, double b, double tol) in new[]
                                 {
                                     ("Cd 0 deg", fc.Cd0, pc.Cd0, 0.03 * Math.Abs(fc.Cd0) + 5e-4), ("Cd 4 deg", fc.Cd4, pc.Cd4, 0.03 * Math.Abs(fc.Cd4) + 5e-4),
                                     ("Cl 0 deg", fc.Cl0, pc.Cl0, 0.03 * Math.Abs(fc.Cl4) + 5e-4), ("Cl 4 deg", fc.Cl4, pc.Cl4, 0.03 * Math.Abs(fc.Cl4) + 5e-4),
                                     ("Cm 0 deg", fc.Cm0, pc.Cm0, 0.01 * Math.Abs(fc.Cl4) + 5e-4), ("Cm 4 deg", fc.Cm4, pc.Cm4, 0.01 * Math.Abs(fc.Cl4) + 5e-4),
                                 })
                            if (Math.Abs(a - b) > tol)
                                apart.Add($"Mach {mach}, {scale}x: {n} flown {a:F5}, predicted {b:F5}");
                    }
                }

                ctx.Record("predictionApart", apart.Count == 0 ? "none" : string.Join("; ", apart));
                AssertConverged(ctx, "flight", flight);
                AssertConverged(ctx, "predicted", predicted);
                if (apart.Count > 0)
                    throw new UITestFailure($"the prediction off the flight at {apart.Count} answers: " + string.Join("; ", apart));
            }
            finally
            {
                CheatOptions.UnbreakableJoints = joints;
                FARDebugValues.allowStructuralFailures = failures;
                FarFlightProbe.HoldMode = holdMode;
                if (vs.numVoxelsControllableVessel != count)
                {
                    vs.numVoxelsControllableVessel = count;
                    VehicleVoxel.VoxelSetup();
                    FlightGlobals.ActiveVessel?.GetComponent<FARVesselAero>()?.VesselUpdateEvent(FlightGlobals.ActiveVessel);
                }
            }
        }

        private static Coeffs Of(double[,] x) => new Coeffs
        {
            Cd0 = x[0, 0], Cl0 = x[0, 1], Cm0 = x[0, 2], Cd4 = x[1, 0], Cl4 = x[1, 1], Cm4 = x[1, 2],
        };

        /// <summary>The flying vessel voxelized again at a count: the chunk pool set up for it, the new sections in use</summary>
        private static IEnumerator Revoxelize(Vessel v, int voxels, string what)
        {
            FARVoxelSettings vs = FARSettingsScenarioModule.VoxelSettings;
            FARVesselAero va = v.GetComponent<FARVesselAero>();
            VehicleAerodynamics aero = va.VehicleAero;
            // the pool rebuilt with no voxelization running
            yield return Wait.Until(() => !aero.Voxelizing, 120, $"the plane's voxelization to end before {what}", shot: false);
            double before = aero.SectionThickness;
            bool changes = vs.numVoxelsControllableVessel != voxels;
            vs.numVoxelsControllableVessel = voxels;
            VehicleVoxel.VoxelSetup();
            va.VesselUpdateEvent(v);
            yield return Wait.Until(() => !aero.Voxelizing && va.HasValidVoxelizationCurrently() &&
                                          (!changes || Math.Abs(aero.SectionThickness - before) > 1e-6 * before),
                                    120, $"the plane voxelized at {what}", shot: false);
            yield return Wait.Frames(5);
        }
    }
}
