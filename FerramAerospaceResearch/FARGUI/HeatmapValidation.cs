/*
Ferram Aerospace Research
=========================
Heatmap validation: the editor's level-flight map checked against the craft held in flight.

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.
 */

using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using ferram4;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using KSP.UI;
using KSP.UI.Screens;
using UnityEngine;

namespace FerramAerospaceResearch.FARGUI
{
    /// <summary>
    ///     A heatmap's validation: some of its flyable cells, from low to high and slow to fast, flown. The editor
    ///     launches the craft (HeatmapValidation.Start); in flight <see cref="HeatmapValidationRunner" /> puts it at each
    ///     cell's Mach and altitude, level, at the cell's angle of attack and pitch trim, holds the attitude (a torque that
    ///     adds no net force) and measures: the force from its own acceleration, less gravity and the engines' thrust -
    ///     everything the air does to it, whatever applies it - against FAR's force and the stock lifting surfaces',
    ///     and the engines' thrust at the cell's throttle and at full. The results go to a text file beside the map's
    ///     cache, and the game returns to the editor as it was.
    /// </summary>
    internal sealed class HeatmapValidationPlan
    {
        internal sealed class Point
        {
            public double Mach, SpeedMPerS, AltM, AlphaDeg, Pitch, ThrottleReq;
            public double DragN, ThrustAvailN, ThermalRatio;

            // the map's cruise drag and lift by source (N)
            public double WingDragN, BodyDragN, WingLiftN, BodyLiftN;

            // the air the map's engines were sampled in (Pa, K)
            public double AmbientP, AmbientT;
        }

        public static HeatmapValidationPlan Pending;

        public string CraftName, MapLabel, BodyName, ResultsPath;

        // the map swept with the landing gear up: retracted in flight too
        public bool GearUp;
        public int PartCount;
        public double MassKg;
        public EditorFacility Facility;
        public readonly List<uint> EngineParts = new List<uint>();
        public readonly List<string> EngineNames = new List<string>();
        public readonly List<Point> Points = new List<Point>();

        /// <summary>
        ///     The cells to fly from a map at its displayed mass: up to three altitudes (low, middle, high among those with
        ///     a flyable cell, 500 m up at least) and at each the slowest, a middle and the fastest flyable speed. A cell
        ///     is flyable when it trimmed, sustains level flight on a throttle between 0 and full, and is a real one.
        /// </summary>
        public static List<Point> PickPoints(HeatmapResult r, int perAxis = 3)
        {
            var points = new List<Point>();
            if (r?.Envelope == null)
                return points;
            int nM = r.MachAxis.Length, nA = r.AltAxis.Length;
            var rows = new List<int>();
            for (int j = 0; j < nA; j++)
                if (r.AltAxis[j] >= 500 && Enumerable.Range(0, nM).Any(i => Flyable(r.Envelope[i, j])))
                    rows.Add(j);
            if (rows.Count == 0)
                return points;
            foreach (int j in Spread(rows, perAxis))
            {
                List<int> cols = Enumerable.Range(0, nM).Where(i => Flyable(r.Envelope[i, j])).ToList();
                foreach (int i in Spread(cols, perAxis))
                {
                    PerformanceEnvelopeCalculator.CellResult c = r.Envelope[i, j];
                    points.Add(new Point
                    {
                        Mach = c.Mach, SpeedMPerS = c.SpeedMPerS, AltM = r.AltAxis[j], AlphaDeg = c.Alpha,
                        Pitch = c.CruisePitch, ThrottleReq = c.ThrottleRequired, DragN = c.DragN,
                        ThrustAvailN = c.ThrustAvailableN, ThermalRatio = c.ThermalRatio,
                        AmbientP = c.AmbientP, AmbientT = c.AmbientT,
                        WingDragN = c.WingDragN, BodyDragN = c.BodyDragN, WingLiftN = c.WingLiftN, BodyLiftN = c.BodyLiftN,
                    });
                }
            }

            return points;
        }

        // how many of the map's cells pass each test of Flyable (for a map with none)
        private static string CellCounts(HeatmapResult r)
        {
            if (r?.Envelope == null)
                return "no cells";
            int all = 0, trimmed = 0, feasible = 0, cruise = 0, throttle = 0, real = 0;
            foreach (PerformanceEnvelopeCalculator.CellResult c in r.Envelope)
            {
                all++;
                if (c.Trimmed) trimmed++;
                if (c.Feasible) feasible++;
                if (c.Cruise == PerformanceEnvelopeCalculator.CruiseState.Ok) cruise++;
                if (c.ThrottleRequired > 0 && c.ThrottleRequired <= 1) throttle++;
                if (!c.Extrapolated && !c.Suppressed) real++;
            }

            return $"{all} cells: {trimmed} trimmed, {feasible} sustainable, {cruise} cruise ok, {throttle} with a throttle in 0-100 %, {real} not extrapolated or suppressed";
        }

        private static bool Flyable(PerformanceEnvelopeCalculator.CellResult c) =>
            c.Trimmed && c.Feasible && !c.Extrapolated && !c.Suppressed &&
            c.Cruise == PerformanceEnvelopeCalculator.CruiseState.Ok &&
            c.ThrottleRequired > 0 && c.ThrottleRequired <= 1 && c.SpeedMPerS > 0;

        // n of the list spread from its first to its last (fewer when it is shorter)
        private static IEnumerable<int> Spread(List<int> list, int n)
        {
            if (list.Count <= n)
                return list;
            var picked = new SortedSet<int>();
            for (int k = 0; k < n; k++)
                picked.Add(list[(int)Math.Round(k * (list.Count - 1) / (double)(n - 1))]);
            return picked;
        }

        /// <summary>
        ///     Launches the editor's craft to fly the points (main thread, editor). Its craft file is left alone: the
        ///     launch goes from a scratch copy, and the flight ends with a revert to this editor.
        /// </summary>
        public static string Start(HeatmapResult r, EditorEngineDeck.EngineGroup group, IEnumerable<PartModule> allEngines, bool gearUp)
        {
            ShipConstruct ship = EditorLogic.fetch != null ? EditorLogic.fetch.ship : null;
            if (ship == null || ship.parts.Count == 0)
                return "No craft in the editor.";
            // as the stock Launch button's preflight check: not onto a vessel on the launch site
            string site = EditorLogic.fetch.launchSiteName;
            if (HighLogic.CurrentGame?.flightState != null &&
                ShipConstruction.FindVesselsLandedAt(HighLogic.CurrentGame.flightState, site).Count > 0)
                return "A vessel is on the launch site: recover it to validate.";
            List<Point> points = PickPoints(r);
            if (points.Count == 0)
            {
                string why = "The map has no flyable cell 500 m up or higher to validate (" + CellCounts(r) + ").";
                FARLogger.Info("Heatmap validation: " + why);
                return why;
            }

            var plan = new HeatmapValidationPlan
            {
                CraftName = r.CraftName,
                PartCount = r.PartCount,
                MapLabel = string.IsNullOrEmpty(r.EngineTypeLabel) ? "envelope" : r.EngineTypeLabel,
                BodyName = r.BodyName,
                MassKg = r.MassKg,
                Facility = EditorDriver.editorFacility,
                ResultsPath = HeatmapPersistence.ValidationPath(r.CraftName, r.PartCount),
                GearUp = gearUp,
            };
            plan.Points.AddRange(points);
            foreach (PartModule e in group != null ? group.Engines : allEngines)
                if (e != null && e.part != null)
                {
                    plan.EngineParts.Add(e.part.persistentId);
                    plan.EngineNames.Add(e.part.partInfo.name);
                }

            ConfigNode node = ship.SaveShip();
            string path = HeatmapPersistence.ScratchCraftPath();
            node.Save(path);
            ShipConstruction.ShipConfig = node;
            VesselCrewManifest manifest = CrewAssignmentDialog.Instance != null
                                              ? CrewAssignmentDialog.Instance.GetManifest()
                                              : VesselCrewManifest.FromConfigNode(node);
            ShipConstruction.ShipManifest = manifest;
            Pending = plan;
            FARLogger.Info($"Heatmap validation: {points.Count} points of the {plan.MapLabel} map at {plan.MassKg:F0} kg, launching {path}");
            // as the stock Launch button does it: a frame later (not inside the GUI event that asked), the editor's
            // action group interface closed - launched from inside OnGUI, the flight scene's stage display came up broken
            EditorLogic.fetch.StartCoroutine(Launch(ship, path, manifest));
            return null;
        }

        private static IEnumerator Launch(ShipConstruct ship, string path, VesselCrewManifest manifest)
        {
            yield return null;
            if (EditorActionGroups.Instance != null)
                EditorActionGroups.Instance.DeactivateInterface(ship);
            FlightDriver.StartWithNewLaunch(path, EditorLogic.FlagURL, EditorLogic.fetch.launchSiteName, manifest);
        }
    }

    /// <summary>Flies a pending <see cref="HeatmapValidationPlan" /> in the flight scene and writes its results.</summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    internal sealed class HeatmapValidationRunner : MonoBehaviour
    {
        // physics frames per hold: settled, then sampled
        private const int SettleFrames = 30, SampleFrames = 50;

        private sealed class Measured
        {
            public double AoA, Mach, QkPa, AltM, Speed;
            public double LiftAll, DragAll, LiftFar, DragFar, LiftStock, DragStock, LiftWing, DragWing;
            public double LiftNeeded, ThrustAlong, MassT, TempK, PressPa;
            public bool FlameOut;
        }

        private sealed class Result
        {
            public HeatmapValidationPlan.Point P;
            public Measured A0, A1, Full;
            public string Skipped;

            // the engines' thrust before the holds: steady within SpoolTolerance, or how far from it
            public bool Spooled;
            public bool Relit;
        }

        private HeatmapValidationPlan plan;
        private readonly List<Result> results = new List<Result>();
        private readonly List<ModuleEngines> engines = new List<ModuleEngines>();
        private List<ModuleLiftingSurface> stock = new List<ModuleLiftingSurface>();
        private string status = "";
        private bool done, stop;
        private double throttle, pitch;
        private Vessel vessel;
        private Rect window = new Rect(Screen.width / 2f - 330, 80, 660, 200);
        private bool joints, crash, heat, propellant, failures, cheatsSet;
        private float flightMassKg;
        private readonly List<string> exhaustHits = new List<string>();

        private void Start()
        {
            plan = HeatmapValidationPlan.Pending;
            HeatmapValidationPlan.Pending = null;
            if (plan == null)
            {
                Destroy(this);
                return;
            }

            StartCoroutine(Run());
        }

        private IEnumerator Run()
        {
            status = "Waiting for the craft...";
            float t0 = Time.realtimeSinceStartup;
            while ((FlightGlobals.ActiveVessel == null || FlightGlobals.ActiveVessel.packed || !FlightGlobals.ready) &&
                   Time.realtimeSinceStartup - t0 < 60)
                yield return null;
            vessel = FlightGlobals.ActiveVessel;
            if (vessel == null)
            {
                Finish("No vessel came up.");
                yield break;
            }

            if (plan.BodyName != null && vessel.mainBody.bodyName != plan.BodyName)
            {
                Finish($"The map is for {plan.BodyName}; the craft is at {vessel.mainBody.bodyName}.");
                yield break;
            }

            joints = CheatOptions.UnbreakableJoints;
            crash = CheatOptions.NoCrashDamage;
            heat = CheatOptions.IgnoreMaxTemperature;
            propellant = CheatOptions.InfinitePropellant;
            // FAR's own structural failures too (unbreakable joints do not stop them): the holds' placements load a
            // craft harder than flying there would (an F-104's tailplanes came off at Mach 1.1)
            failures = FARDebugValues.allowStructuralFailures;
            FARDebugValues.allowStructuralFailures = false;
            // the switch is read where the limits are set: a wing's at its start (lifted here for this flight, which
            // the revert to the editor ends), a part's at each voxelization (made again now)
            foreach (Part p in FlightGlobals.ActiveVessel.parts)
                foreach (FARWingAerodynamicModel w in p.Modules.OfType<FARWingAerodynamicModel>())
                {
                    wingLimits[w] = new KeyValuePair<double, double>(w.YmaxForce, w.XZmaxForce);
                    w.YmaxForce = w.XZmaxForce = double.MaxValue;
                }
            FARDebugValues.RequestRevoxelize();
            CheatOptions.UnbreakableJoints = CheatOptions.NoCrashDamage = true;
            CheatOptions.IgnoreMaxTemperature = CheatOptions.InfinitePropellant = true;
            cheatsSet = true;
            foreach (Part p in vessel.parts)
                if (!p.packed)
                    p.ResetJoints();
            TimeWarp.SetRate(0, true);
            vessel.ActionGroups.SetGroup(KSPActionGroup.SAS, false);
            vessel.ActionGroups.SetGroup(KSPActionGroup.Brakes, false);

            SetMass();
            FindEngines();
            stock = StockLiftingSurfaces.Find(vessel.parts);
            vessel.OnFlyByWire += FlyByWire;

            double lat = vessel.latitude, lon = vessel.longitude + 1.5;
            bool placed = false;
            for (int k = 0; k < plan.Points.Count && !stop; k++)
            {
                HeatmapValidationPlan.Point p = plan.Points[k];
                var res = new Result { P = p };
                results.Add(res);
                status = string.Format(CultureInfo.InvariantCulture, "Point {0}/{1}: Mach {2:F2} at {3:F1} km", k + 1,
                                       plan.Points.Count, p.Mach, p.AltM / 1000);
                double terrain = Math.Max(0, vessel.mainBody.TerrainAltitude(lat, lon));
                if (p.AltM - terrain < 400)
                {
                    res.Skipped = $"{p.AltM - terrain:F0} m above the terrain";
                    continue;
                }

                // placed once: then the engines spooled at the cruise throttle there and the three holds flown back to
                // back - a placement (on rails especially) resets the engines, and a relit one starts from nothing
                throttle = p.ThrottleReq;
                pitch = p.Pitch;
                // the first point flown (one under the terrain skipped): the gear retracted and the exhaust looked at
                bool first = !placed;
                if (!placed)
                {
                    yield return PlaceByOrbit(lat, lon, p.AltM, p.SpeedMPerS, p.AlphaDeg);
                    placed = true;
                }
                else
                {
                    yield return MoveTo(lat, lon, p.AltM, p.SpeedMPerS, p.AlphaDeg);
                }

                vessel = FlightGlobals.ActiveVessel;
                if (first)
                {
                    FindExhaustHits();
                    if (plan.GearUp)
                    {
                        // the map's gear up: retracted here, in the air, held at the point while it folds away
                        status = "Retracting the landing gear...";
                        vessel.ActionGroups.SetGroup(KSPActionGroup.Gear, false);
                        var spoolGear = new bool[1];
                        for (int g = 0; g < 3 && !stop; g++)
                            yield return SpoolAt(lat, lon, p, spoolGear);
                        yield return MoveTo(lat, lon, p.AltM, p.SpeedMPerS, p.AlphaDeg);
                        status = string.Format(CultureInfo.InvariantCulture, "Point {0}/{1}: Mach {2:F2} at {3:F1} km", k + 1,
                                               plan.Points.Count, p.Mach, p.AltM / 1000);
                    }
                }
                res.Relit = Relight();
                var spool = new bool[1];
                yield return SpoolAt(lat, lon, p, spool);
                res.Spooled = spool[0];
                for (int h = 0; h < 3 && !stop; h++)
                {
                    double aoa = p.AlphaDeg + (h == 1 ? 1 : 0);
                    throttle = h == 2 ? 1 : p.ThrottleReq;
                    var m = new Measured();
                    yield return Hold(aoa, m);
                    if (h == 0) res.A0 = m;
                    else if (h == 1) res.A1 = m;
                    else res.Full = m;
                }
            }

            Finish(null);
        }

        private void Finish(string error)
        {
            if (vessel != null)
                vessel.OnFlyByWire -= FlyByWire;
            RestoreCheats();
            string text = Report(error);
            try
            {
                File.WriteAllText(plan.ResultsPath, text);
                status = (error ?? "Done.") + "\nResults: " + plan.ResultsPath;
            }
            catch (Exception e)
            {
                FARLogger.Exception(e, "while writing the heatmap validation results");
                status = (error ?? "Done.") + "\nCould not write the results: " + e.Message;
            }

            FARLogger.Info("Heatmap validation\n" + text);
            done = true;
        }

        // tests: each wing panel's force, deflection and shielding at the end of every hold, in the results file
        internal static bool DumpPanels;
        private readonly StringBuilder panelDump = new StringBuilder();

        // tests: the map's pitch trim flown negated (a sign check between the editor's and flight's control frames)
        internal static double PitchSign = 1;

        private void FlyByWire(FlightCtrlState s)
        {
            s.mainThrottle = (float)throttle;
            s.pitch = (float)(pitch * PitchSign);
            s.yaw = s.roll = 0;
            s.pitchTrim = s.yawTrim = s.rollTrim = 0;
        }

        // the map's engines ignited, the others left off
        private void FindEngines()
        {
            engines.Clear();
            foreach (Part p in vessel.parts)
            foreach (PartModule m in p.Modules)
            {
                if (!(m is ModuleEngines e))
                    continue;
                bool mine = plan.EngineParts.Contains(p.persistentId) ||
                            !plan.EngineParts.Any(id => vessel.parts.Any(q => q.persistentId == id)) &&
                            plan.EngineNames.Contains(p.partInfo.name);
                if (!mine)
                    continue;
                engines.Add(e);
                if (!e.EngineIgnited)
                    e.Activate();
            }
        }

        // the vessel's propellant taken down in proportion until it weighs what the map was drawn for
        private void SetMass()
        {
            double excess = MassOf(vessel) - plan.MassKg / 1000;
            double resMass = 0;
            foreach (Part p in vessel.parts)
            foreach (PartResource r in p.Resources)
                if (r.info.density > 0)
                    resMass += r.amount * r.info.density;
            if (excess > 0 && resMass > 0)
            {
                double f = Math.Max(0, 1 - excess / resMass);
                foreach (Part p in vessel.parts)
                foreach (PartResource r in p.Resources)
                    if (r.info.density > 0)
                        r.amount *= f;
            }
        }

        // the parts' masses and their resources' (t), as they are now
        private static double MassOf(Vessel v)
        {
            double m = 0;
            foreach (Part p in v.parts)
            {
                m += p.mass;
                foreach (PartResource r in p.Resources)
                    m += r.amount * r.info.density;
            }

            return m;
        }

        // Each engine's exhaust that hits a part of the craft: the engine module pushes that part with the engine's whole
        // thrust along the exhaust (stock and SolverEngines alike: their exhaust damage), so the craft flies on none of
        // it - a nozzle buried in the body or a tail behind it. A ray from each thrust transform along its exhaust, as
        // the engines cast it.
        private void FindExhaustHits()
        {
            exhaustHits.Clear();
            int mask = LayerUtil.DefaultEquivalent | 1 << LayerMask.NameToLayer("Parts");
            foreach (ModuleEngines e in engines)
            {
                if (e == null || !e.exhaustDamage)
                    continue;
                foreach (Transform t in e.thrustTransforms)
                {
                    if (t == null || !Physics.Raycast(t.position, t.forward, out RaycastHit hit, e.exhaustDamageMaxRange, mask))
                        continue;
                    Part hitPart = FlightGlobals.GetPartUpwardsCached(hit.collider.gameObject);
                    if (hitPart != null && hitPart != e.part && hitPart.vessel == vessel)
                        exhaustHits.Add(string.Format(CultureInfo.InvariantCulture, "{0}'s exhaust hits {1} {2:F1} m behind its nozzle",
                                                      e.part.partInfo.title, hitPart.partInfo.title, hit.distance));
                }
            }
        }

        // the map's engines that flamed out at the last point lit again (true if any was)
        private bool Relight()
        {
            bool any = false;
            foreach (ModuleEngines e in engines)
            {
                if (e == null)
                    continue;
                if (!e.EngineIgnited)
                    e.Activate();
                if (e.flameout)
                {
                    e.UnFlameout(false);
                    any = true;
                }
            }

            return any;
        }

        private const double SpoolTolerance = 0.005;

        // The attitude held at the point's angle of attack, the engines at its throttle and the controls at its trim, until
        // the engines' thrust (within SpoolTolerance) and every control surface's deflection (0.01 deg: FAR swings them to
        // the inputs over a fraction of a second) have been steady for 10 frames, 10 s at most; put back at the point when the vessel drifts
        // off it (2 % of the speed, 150 m) - without going on rails, which would reset the engines again
        private IEnumerator SpoolAt(double lat, double lon, HeatmapValidationPlan.Point p, bool[] spooled)
        {
            var fixedWait = new WaitForFixedUpdate();
            double last = double.NaN, lastDeflection = double.NaN;
            int steady = 0;
            for (int i = 0; i < 500 && !stop; i++)
            {
                HoldStep(p.AlphaDeg);
                yield return fixedWait;
                Vessel v = FlightGlobals.ActiveVessel;
                double thrust = 0;
                foreach (ModuleEngines e in engines)
                    if (e != null)
                        thrust += e.finalThrust;
                double deflection = 0;
                foreach (Part part in v.parts)
                    if (part.FindModuleImplementing<FARControllableSurface>() is FARControllableSurface cs)
                        deflection += Math.Abs(cs.ControlDeflection);
                steady = !double.IsNaN(last) && Math.Abs(thrust - last) <= SpoolTolerance * Math.Max(thrust, 1) &&
                         Math.Abs(deflection - lastDeflection) < 0.01
                             ? steady + 1
                             : 0;
                last = thrust;
                lastDeflection = deflection;
                if (steady >= 10)
                {
                    spooled[0] = true;
                    break;
                }

                if (Math.Abs(v.srfSpeed - p.SpeedMPerS) > 0.02 * p.SpeedMPerS || Math.Abs(v.altitude - p.AltM) > 150)
                    yield return MoveTo(lat, lon, p.AltM, p.SpeedMPerS, p.AlphaDeg);
            }
        }

        // ---------------------------------------------------------------------------------------------- placement

        private static double CoastSec = 2.2;

        // The vessel put on an orbit through the point, its apex - level - there, as HyperEdit's orbit editor would;
        // it coasts on rails until it unpacks, so the orbit starts below, rising.
        private IEnumerator PlaceByOrbit(double lat, double lon, double altM, double speed, double aoa)
        {
            CelestialBody body = vessel.mainBody;
            double ut = Planetarium.GetUniversalTime();
            double h = Math.PI / 2;
            double r0 = body.Radius + altM;
            double spin = body.rotationPeriod != 0 ? 2 * Math.PI / body.rotationPeriod : 0, cosLat = Math.Cos(lat * Math.PI / 180);
            double up = -body.gravParameter / (r0 * r0) + speed * speed / r0 + spin * spin * r0 * cosLat * cosLat +
                        2 * spin * speed * Math.Sin(h) * cosLat;
            double climb = -up * CoastSec, below = -0.5 * up * CoastSec * CoastSec;
            double startAlt = altM - below;
            Frame(body, lat, lon, startAlt, out Vector3d pos, out Vector3d north, out Vector3d east, out Vector3d upDir);
            Vector3d level = north * Math.Cos(h) + east * Math.Sin(h);
            Vector3d surfaceVel = level * speed + upDir * climb;
            Vector3d inertialVel = surfaceVel + body.getRFrmVel(pos);
            var o = new Orbit();
            o.UpdateFromStateVectors((pos - body.position).xzy, inertialVel.xzy, body, ut);
            FlightGlobals.fetch.SetShipOrbit(body.flightGlobalsIndex, o.eccentricity, o.semiMajorAxis, o.inclination, o.LAN,
                                             o.meanAnomaly, o.argumentOfPeriapsis, o.ObT);
            PointAt(aoa, level, upDir);
            float t0 = Time.realtimeSinceStartup;
            while ((FlightGlobals.ActiveVessel == null || FlightGlobals.ActiveVessel.packed) && Time.realtimeSinceStartup - t0 < 30)
                yield return null;
            vessel = FlightGlobals.ActiveVessel;
            CoastSec = Math.Max(0, Math.Min(10, Planetarium.GetUniversalTime() - ut));
            for (int i = 0; i < 5; ++i)
            {
                PointAt(aoa, level, upDir);
                yield return new WaitForFixedUpdate();
            }
        }

        // A flying vessel moved to the point and given the speed, level, without rails: every rigidbody shifted, every
        // part's velocity changed alike (no joint loaded)
        private IEnumerator MoveTo(double lat, double lon, double altM, double speed, double aoa)
        {
            Vessel v = vessel;
            CelestialBody body = v.mainBody;
            Frame(body, lat, lon, altM, out Vector3d pos, out Vector3d north, out Vector3d east, out Vector3d upDir);
            Vector3d level = east;
            double r0 = body.Radius + altM;
            double spin = body.rotationPeriod != 0 ? 2 * Math.PI / body.rotationPeriod : 0, cosLat = Math.Cos(lat * Math.PI / 180);
            double upAcc = -body.gravParameter / (r0 * r0) + speed * speed / r0 + spin * spin * r0 * cosLat * cosLat +
                           2 * spin * speed * cosLat;
            double climb = -upAcc * 5 * TimeWarp.fixedDeltaTime;
            Vector3d dv = level * speed + upDir * climb - v.srf_velocity;
            Vector3 shift = pos - v.CoMD;
            var moved = new HashSet<Transform>();
            foreach (Part part in v.parts)
                if (part.Rigidbody != null)
                    moved.Add(part.transform);
            foreach (Part part in v.parts)
            {
                if (part.Rigidbody == null)
                    continue;
                bool underMoved = false;
                for (Transform t = part.transform.parent; t != null && !underMoved; t = t.parent)
                    underMoved = moved.Contains(t);
                if (!underMoved)
                    part.transform.position += shift;
            }

            foreach (Part part in v.parts)
                if (part.Rigidbody != null)
                    part.Rigidbody.position = part.transform.position;
            v.ChangeWorldVelocity(dv);
            v.IgnoreGForces(10);
            for (int i = 0; i < 5; ++i)
            {
                PointAt(aoa, level, upDir);
                yield return new WaitForFixedUpdate();
            }
        }

        private static void Frame(CelestialBody body, double lat, double lon, double alt, out Vector3d pos, out Vector3d north,
                                  out Vector3d east, out Vector3d up)
        {
            pos = body.GetWorldSurfacePosition(lat, lon, alt);
            north = (body.GetWorldSurfacePosition(lat + 1e-4, lon, alt) - pos).normalized;
            east = (body.GetWorldSurfacePosition(lat, lon + 1e-4, alt) - pos).normalized;
            up = (pos - body.position).normalized;
        }

        // ---------------------------------------------------------------------------------------------- the hold

        private void PointAt(double aoaDeg, Vector3d vel, Vector3d up)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            v.SetRotation(AoARotation(v, aoaDeg, vel, up));
            foreach (Part part in v.parts)
                if (part.Rigidbody != null)
                    part.Rigidbody.angularVelocity = Vector3.zero;
        }

        private static Quaternion AoARotation(Vessel v, double aoaDeg, Vector3d vel, Vector3d up)
        {
            vel = vel.normalized;
            Vector3d liftUp = Vector3d.Exclude(vel, up).normalized;
            double a = aoaDeg * Math.PI / 180;
            var nose = (Vector3)(vel * Math.Cos(a) + liftUp * Math.Sin(a));
            var belly = (Vector3)(-(liftUp * Math.Cos(a) - vel * Math.Sin(a)));
            Quaternion refRot = Quaternion.LookRotation(belly, nose);
            Quaternion localRef = Quaternion.Inverse(v.transform.rotation) * v.ReferenceTransform.rotation;
            return refRot * Quaternion.Inverse(localRef);
        }

        private static Vector3d LocalUp(Vessel v) => (v.CoMD - v.mainBody.position).normalized;

        // The vessel held at the angle of attack, wings level, against its own velocity: a damped angular acceleration
        // given to every rigidbody as the force m (alpha x r) about their mass center and the same angular acceleration
        // on its own rotation - no net force, no joint loaded. The engines held at the throttle (no spool).
        private void HoldStep(double aoaDeg)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            foreach (ModuleEngines e in engines)
                if (e != null && e.EngineIgnited)
                    e.currentThrottle = (float)(throttle * e.thrustPercentage / 100);
            Vector3d vel = v.srf_velocity.sqrMagnitude > 1 ? v.srf_velocity.normalized : v.obt_velocity.normalized;
            Quaternion target = AoARotation(v, aoaDeg, vel, LocalUp(v));
            if (Quaternion.Angle(target, v.transform.rotation) > 1)
            {
                v.SetRotation(target);
                foreach (Part part in v.parts)
                    if (part.Rigidbody != null)
                        part.Rigidbody.angularVelocity = Vector3.zero;
                return;
            }

            (target * Quaternion.Inverse(v.transform.rotation)).ToAngleAxis(out float angle, out Vector3 axis);
            if (angle > 180f)
                angle -= 360f;
            if (float.IsNaN(axis.x) || Mathf.Abs(angle) < 1e-6f)
                axis = Vector3.zero;
            Vector3 theta = axis * (angle * Mathf.Deg2Rad);
            var rbs = new List<Rigidbody>();
            var seen = new HashSet<Rigidbody>();
            foreach (Part p in v.parts)
                if (p.Rigidbody != null && seen.Add(p.Rigidbody))
                    rbs.Add(p.Rigidbody);
            Vector3 com = Vector3.zero, omega = Vector3.zero;
            float mass = 0;
            foreach (Rigidbody rb in rbs)
            {
                com += rb.worldCenterOfMass * rb.mass;
                omega += rb.angularVelocity * rb.mass;
                mass += rb.mass;
            }

            if (mass <= 0)
                return;
            com /= mass;
            omega /= mass;
            // damped against the rate the target itself turns at (the velocity's, as the path curves), not against
            // turning at all: that left the hold 2 x rate / wn behind its target (0.14 deg nose-high on an F-104 at
            // Mach 1.2, 16 % of its lift at 0.85 deg)
            Vector3 targetRate = Vector3.zero;
            double ut = Planetarium.GetUniversalTime(), dt = ut - lastHoldUT;
            if (dt > 0 && dt < 0.1)
            {
                (target * Quaternion.Inverse(lastHoldTarget)).ToAngleAxis(out float turn, out Vector3 turnAxis);
                if (turn > 180f)
                    turn -= 360f;
                if (!float.IsNaN(turnAxis.x) && Mathf.Abs(turn) > 1e-6f && Mathf.Abs(turn) < 0.5f)
                    targetRate = turnAxis * (turn * Mathf.Deg2Rad / (float)dt);
            }

            lastHoldTarget = target;
            lastHoldUT = ut;
            const float wn = 15;
            Vector3 alpha = wn * wn * theta - 2 * wn * (omega - targetRate);
            foreach (Rigidbody rb in rbs)
            {
                rb.AddForce(Vector3.Cross(alpha, rb.worldCenterOfMass - com) * rb.mass, ForceMode.Force);
                rb.AddTorque(alpha, ForceMode.Acceleration);
            }
        }

        private Quaternion lastHoldTarget = Quaternion.identity;
        private double lastHoldUT = double.NaN;

        private IEnumerator Hold(double aoaDeg, Measured into)
        {
            var fixedWait = new WaitForFixedUpdate();
            Vector3d prevVel = Vector3d.zero;
            double prevUT = double.NaN;
            int n = 0;
            for (int i = 0; i < SettleFrames + SampleFrames && !stop; i++)
            {
                HoldStep(aoaDeg);
                yield return fixedWait;
                Vessel v = FlightGlobals.ActiveVessel;
                CelestialBody body = v.mainBody;
                bool rotating = body.inverseRotation;
                Vector3d vel = rotating ? v.srf_velocity : v.obt_velocity;
                double ut = Planetarium.GetUniversalTime();
                bool sample = i >= SettleFrames && !double.IsNaN(prevUT) && ut > prevUT;
                Vector3d a = sample ? (vel - prevVel) / (ut - prevUT) : Vector3d.zero;
                prevVel = vel;
                prevUT = ut;
                if (!sample)
                    continue;

                Vector3d com = v.CoMD;
                Vector3d g = FlightGlobals.getGeeForceAtPosition(com);
                Vector3d fictitious = Vector3d.zero;
                if (rotating && body.rotationPeriod != 0)
                {
                    Vector3d r = com - body.position;
                    Vector3d w = body.RotationAxis.normalized * (2 * Math.PI / body.rotationPeriod);
                    Vector3d east = body.GetWorldSurfacePosition(v.latitude, v.longitude + 1e-4, v.altitude) -
                                    body.GetWorldSurfacePosition(v.latitude, v.longitude, v.altitude);
                    if (Vector3d.Dot(Vector3d.Cross(w, r), east) < 0)
                        w = -w;
                    fictitious = -2 * Vector3d.Cross(w, vel) - Vector3d.Cross(w, Vector3d.Cross(w, r));
                }

                double mass = v.GetTotalMass();
                flightMassKg = (float)(mass * 1000);
                Add(ref into.MassT, mass, n + 1);
                Vector3d thrust = Vector3d.zero;
                bool flameOut = false;
                foreach (ModuleEngines e in engines)
                {
                    if (e == null || !e.EngineIgnited)
                        continue;
                    flameOut |= e.flameout;
                    thrust += EngineThrust(e);
                }

                // everything the air does: mass x (acceleration - gravity - the rotating frame's terms) less thrust
                Vector3d all = mass * (a - g - fictitious) - thrust;
                Vector3d far = Vector3d.zero;
                foreach (Part p in v.parts)
                {
                    FARAeroPartModule m = p.FindModuleImplementing<FARAeroPartModule>();
                    if (m != null)
                        far += m.totalWorldSpaceAeroForce;
                }

                // FAR's wing panels' part of it (the rest is the body's)
                Vector3d wing = Vector3d.zero;
                foreach (Part p in v.parts)
                {
                    FARWingAerodynamicModel w = p.FindModuleImplementing<FARWingAerodynamicModel>();
                    if (w != null)
                        wing += (Vector3d)w.worldSpaceForce;
                }

                Vector3d stockForce = Vector3d.zero;
                foreach (ModuleLiftingSurface s in stock)
                    if (s != null && !(s is ModuleAeroSurface) && !s.part.ShieldedFromAirstream)
                        stockForce += (Vector3d)(s.liftForce + s.dragForce);

                Vector3d vhat = v.srf_velocity.normalized;
                Vector3d roof = -v.ReferenceTransform.forward;
                Vector3d liftDir = Vector3d.Exclude(vhat, roof).normalized;
                n++;
                Add(ref into.LiftAll, Vector3d.Dot(all, liftDir), n);
                Add(ref into.DragAll, -Vector3d.Dot(all, vhat), n);
                Add(ref into.LiftFar, Vector3d.Dot(far, liftDir), n);
                Add(ref into.DragFar, -Vector3d.Dot(far, vhat), n);
                Add(ref into.LiftStock, Vector3d.Dot(stockForce, liftDir), n);
                Add(ref into.LiftWing, Vector3d.Dot(wing, liftDir), n);
                Add(ref into.DragWing, -Vector3d.Dot(wing, vhat), n);
                Add(ref into.DragStock, -Vector3d.Dot(stockForce, vhat), n);
                // the lift that would hold it level: the weight and the rotating frame's terms across the path, less
                // the thrust's share
                Add(ref into.LiftNeeded, -Vector3d.Dot(mass * (g + fictitious) + thrust, liftDir), n);
                Add(ref into.ThrustAlong, Vector3d.Dot(thrust, vhat), n);
                Add(ref into.AoA, Vector3d.Angle(v.ReferenceTransform.up, vhat) * (Vector3d.Dot(vhat, roof) < 0 ? 1 : -1), n);
                Add(ref into.Mach, v.mach, n);
                Add(ref into.QkPa, v.dynamicPressurekPa, n);
                Add(ref into.AltM, v.altitude, n);
                Add(ref into.Speed, v.srfSpeed, n);
                Add(ref into.TempK, v.atmosphericTemperature, n);
                Add(ref into.PressPa, v.staticPressurekPa * 1000, n);
                into.FlameOut |= flameOut;
            }

            if (DumpPanels)
            {
                Vessel v = FlightGlobals.ActiveVessel;
                Vector3d vhat = v.srf_velocity.normalized;
                Vector3d liftDir = Vector3d.Exclude(vhat, -v.ReferenceTransform.forward).normalized;
                panelDump.AppendLine(string.Format(CultureInfo.InvariantCulture,
                                                   "hold at {0:F2} deg (flown {1:F2}), Mach {2:F3}, throttle {3:F2}, pitch {4:F3}, gear {5}, angular velocity {6:F3} rad/s",
                                                   aoaDeg, into.AoA, into.Mach, throttle, pitch * PitchSign,
                                                   v.ActionGroups[KSPActionGroup.Gear], v.angularVelocity.magnitude));
                foreach (Part p in v.parts)
                {
                    FARWingAerodynamicModel w = p.FindModuleImplementing<FARWingAerodynamicModel>();
                    if (w == null)
                        continue;
                    Vector3 at = v.rootPart.transform.InverseTransformPoint(p.transform.position);
                    panelDump.AppendLine(string.Format(CultureInfo.InvariantCulture,
                                                       "  ({0:F2},{1:F2},{2:F2}) {3}: lift {4:F2} drag {5:F2} deflection {6:F2} shielded {7} stall {8:F2} | Cd induced {9:F4} profile {10:F4} AR own {11:F2} effective {12:F2} AoAmax {13:F2}",
                                                       at.x, at.y, at.z, p.partInfo.name, Vector3d.Dot((Vector3d)w.worldSpaceForce, liftDir),
                                                       -Vector3d.Dot((Vector3d)w.worldSpaceForce, vhat),
                                                       w is FARControllableSurface cs ? cs.ControlDeflection : 0, w.GetShielded(), w.GetStall(),
                                                       w.GetCdInduced(), w.GetCdProfile(), w.OwnAR, w.EffectiveAR, w.GetRawAoAmax() * 180 / Math.PI));
                    Rigidbody rb = p.Rigidbody;
                    Vector3 local = rb != null ? rb.GetPointVelocity(p.transform.position) + (Vector3)Krakensbane.GetFrameVelocity() - (Vector3)v.srf_velocity : Vector3.zero;
                    panelDump.AppendLine(string.Format(CultureInfo.InvariantCulture,
                                                       "      |F| {0:F2} kN, Cl {1:F4} Cd {2:F4}, its velocity less the vessel's ({3:F2},{4:F2},{5:F2}) m/s, own rigidbody {6}",
                                                       w.worldSpaceForce.magnitude, w.Cl, w.Cd, local.x, local.y, local.z,
                                                       p.parent != null && rb != null && rb != p.parent.Rigidbody));
                    const System.Reflection.BindingFlags any = System.Reflection.BindingFlags.Instance |
                                                               System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public;
                    object R(string n) => typeof(FARWingAerodynamicModel).GetField(n, any)?.GetValue(w) ??
                                          typeof(FARWingAerodynamicModel).GetProperty(n, any)?.GetValue(w);
                    panelDump.AppendLine(string.Format(CultureInfo.InvariantCulture,
                                                       "      wave t/c {0}, chord with downstream {1}, buried {2}, wings upstream {3}, upstream influence {4:F3}",
                                                       R("waveThicknessRatio"), R("chordWithDownstream"), R("Buried"),
                                                       w.WingInteraction?.HasWingsUpstream, w.WingInteraction?.EffectiveUpstreamInfluence ?? double.NaN));
                    FARWingInteraction.DownwashSource src = w.WingInteraction?.DownwashFrom();
                    if (src != null)
                    {
                        Vector3 velLocal = p.transform.InverseTransformDirection((Vector3)v.srf_velocity);
                        var sources = new List<string>();
                        for (int i = 0; i < src.Wings.Length; i++)
                        {
                            FARWingAerodynamicModel sw = src.Wings[i];
                            if (sw == null)
                                continue;
                            Vector3 sat = v.rootPart.transform.InverseTransformPoint(sw.part.transform.position);
                            sources.Add(string.Format(CultureInfo.InvariantCulture, "({0:F2},{1:F2},{2:F2}) sign {3} AoA {4:F2} max {5:F2} shielded {6}",
                                                      sat.x, sat.y, sat.z, src.Signs[i], sw.CalculateAoA(sw.GetVelocity()) * 180 / Math.PI,
                                                      sw.GetRawAoAmax() * 180 / Math.PI, sw.GetShielded()));
                        }

                        panelDump.AppendLine(string.Format(CultureInfo.InvariantCulture, "      downwash {0:F2} deg from {1}",
                                                           w.WingInteraction.DownwashAngle(velLocal, into.Mach) * 180 / Math.PI,
                                                           string.Join("; ", sources)));
                    }
                }
            }
        }

        // a running mean
        private static void Add(ref double mean, double x, int n) => mean += (x - mean) / n;

        private static readonly System.Reflection.BindingFlags Instance =
            System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic;

        // An engine's thrust (kN, world) as it applies it: a SolverEngines engine along its thrust transforms' -Z or -Y
        // (useZaxis) turned by its thrustRot, a stock engine along their -Z
        private static Vector3d EngineThrust(ModuleEngines e)
        {
            System.Reflection.FieldInfo zField = e.GetType().GetField("useZaxis", Instance);
            System.Reflection.FieldInfo rotField = e.GetType().GetField("thrustRot", Instance);
            bool useZ = zField == null || (bool)zField.GetValue(e);
            Quaternion rot = rotField != null ? (Quaternion)rotField.GetValue(e) : Quaternion.identity;
            Vector3d sum = Vector3d.zero;
            int nt = e.thrustTransforms.Count;
            for (int t = 0; t < nt; ++t)
            {
                float share = e.thrustTransformMultipliers != null && e.thrustTransformMultipliers.Count == nt
                                  ? e.thrustTransformMultipliers[t]
                                  : 1f / nt;
                Transform tr = e.thrustTransforms[t];
                Vector3 axis = useZ ? -tr.forward : -tr.up;
                sum += (Vector3d)(rot * (axis * share * e.finalThrust));
            }

            return sum;
        }

        // ---------------------------------------------------------------------------------------------- report

        private string Report(string error)
        {
            var inv = CultureInfo.InvariantCulture;
            var sb = new StringBuilder();
            sb.AppendLine(string.Format(inv, "FAR heatmap validation {0:yyyy-MM-dd HH:mm}  FAR {1}  KSP {2}", DateTime.Now,
                                        typeof(FARAeroPartModule).Assembly.GetName().Version, Versioning.GetVersionString()));
            sb.AppendLine(string.Format(inv, "craft \"{0}\" ({1} parts)  map \"{2}\"  {3}  mass: map {4:F0} kg, flown {5:F0} kg",
                                        plan.CraftName, plan.PartCount, plan.MapLabel, plan.BodyName, plan.MassKg, flightMassKg));
            sb.AppendLine("landing gear: " + (plan.GearUp ? "up (the map's; retracted in flight)" : "as built"));
            sb.AppendLine("engines: " + string.Join(", ", engines.Where(e => e != null).Select(e => e.part.partInfo.name)
                                                                   .GroupBy(s => s).Select(g => g.Count() + " " + g.Key)));
            sb.AppendLine("mods: " + string.Join(", ", AssemblyLoader.loadedAssemblies
                                                       .Where(a => a.name == "AJE" || a.name == "SolverEngines" ||
                                                                   a.name == "FerramAerospaceResearch" || a.name == "ModularFlightIntegrator")
                                                       .Select(a => a.name + " " + a.assembly.GetName().Version)));
            sb.AppendLine("options: " + string.Join(" ", ModelOptions.All.Select(o => o.Name + "=" + (o.IsNumber ? o.Number.ToString("G4", inv) : o.Value ? "1" : "0"))));
            if (error != null)
                sb.AppendLine("stopped: " + error);
            foreach (string hit in exhaustHits)
                sb.AppendLine("WARNING: " + hit + ": the engine pushes the craft back with its own thrust there (the map cannot know).");
            sb.AppendLine("kN and deg. AoA: the map's, and the one that holds the craft level in flight. Drag at that AoA:");
            sb.AppendLine("the map's; FAR's and the stock lifting surfaces' in flight; all the air's (from the craft's own acceleration);");
            sb.AppendLine("other = all less FAR's and stock's. Thrust: full throttle (map, flight); at the map's cruise throttle, what it");
            sb.AppendLine("leaves over the drag in flight (0 if the map is right) and the climb rate that would give.");
            sb.AppendLine("applied: of the thrust added from cruise to full throttle, the share the craft's acceleration shows (100 % if it pushes as the engines say).");
            sb.AppendLine("air: the flight's temperature less the map's (K), and the flight's dynamic pressure over the map's (the map's air at the cell's speed).");
            sb.AppendLine("  Mach  alt km  mass t |    dT  q f/m |  AoA map flight |  drag map    FAR  stock    all  other | full map  flight applied | thr%  excess climb | check");
            var dragRatios = new List<double>();
            var thrustRatios = new List<double>();
            var aoaErrors = new List<double>();
            foreach (Result r in results)
            {
                HeatmapValidationPlan.Point p = r.P;
                if (r.Skipped != null || r.A0 == null || r.A1 == null)
                {
                    sb.AppendLine(string.Format(inv, "{0,6:F2} {1,7:F2} | skipped: {2}", p.Mach, p.AltM / 1000, r.Skipped ?? "stopped"));
                    continue;
                }

                // the AoA that holds it level, from the two holds a degree apart, and the forces there
                double slope = r.A1.LiftAll - r.A0.LiftAll;
                double f = Math.Abs(slope) > 1e-6 ? (r.A0.LiftNeeded - r.A0.LiftAll) / slope : 0;
                f = Math.Max(-5, Math.Min(5, f));
                double aoa = r.A0.AoA + f * (r.A1.AoA - r.A0.AoA);
                double At(double a0, double a1) => a0 + f * (a1 - a0);
                double dragAll = At(r.A0.DragAll, r.A1.DragAll);
                double dragFar = At(r.A0.DragFar, r.A1.DragFar);
                double dragStock = At(r.A0.DragStock, r.A1.DragStock);
                double other = dragAll - dragFar - dragStock;
                double excess = r.A0.ThrustAlong - dragAll;
                double weight = Math.Max(1e-6, r.A0.LiftNeeded);
                double climb = excess / weight * r.A0.Speed;
                double fullMeas = r.Full != null ? r.Full.ThrustAlong : double.NaN;
                // the thrust added from cruise to full throttle against what the craft's acceleration saw of it: at the
                // same angle of attack the air's force is the same, so "all" moves by the thrust the engines did not give
                double added = r.Full != null ? r.Full.ThrustAlong - r.A0.ThrustAlong : double.NaN;
                double applied = r.Full != null && Math.Abs(added) > 0.5
                                     ? 1 - (r.Full.DragAll - r.A0.DragAll) / added
                                     : double.NaN;
                double dragMap = p.DragN / 1000, fullMap = p.ThrustAvailN / 1000;
                // the map's air at the cell's speed against the flight's
                double dT = p.AmbientT > 0 ? r.A0.TempK - p.AmbientT : double.NaN;
                double qMap = p.AmbientP > 0 && p.AmbientT > 0 && vessel != null
                                  ? 0.5 * vessel.mainBody.GetDensity(p.AmbientP / 1000, p.AmbientT) * p.SpeedMPerS * p.SpeedMPerS / 1000
                                  : double.NaN;
                double qRatio = r.A0.QkPa / qMap;

                var flags = new List<string>();
                double dRatio = dragAll / Math.Max(1e-6, dragMap);
                dragRatios.Add(dRatio);
                if (Math.Abs(dRatio - 1) > 0.1)
                    flags.Add(string.Format(inv, "drag {0:+0;-0}%", (dRatio - 1) * 100));
                if (!double.IsNaN(fullMeas) && fullMap > 0)
                {
                    double tRatio = fullMeas / fullMap;
                    thrustRatios.Add(tRatio);
                    if (Math.Abs(tRatio - 1) > 0.1)
                        flags.Add(string.Format(inv, "thrust {0:+0;-0}%", (tRatio - 1) * 100));
                }

                aoaErrors.Add(aoa - p.AlphaDeg);
                if (Math.Abs(aoa - p.AlphaDeg) > 1)
                    flags.Add(string.Format(inv, "AoA {0:+0.0;-0.0}", aoa - p.AlphaDeg));
                if (Math.Abs(other) > 0.05 * Math.Max(dragAll, 1e-6))
                    flags.Add(string.Format(inv, "other {0:F1} kN", other));
                if (r.A0.FlameOut || r.Full != null && r.Full.FlameOut)
                    flags.Add("flameout");
                if (p.ThermalRatio > 1)
                    flags.Add("map thermal cap");
                if (!double.IsNaN(applied) && Math.Abs(applied - 1) > 0.1)
                    flags.Add(string.Format(inv, "thrust applied {0:F0}%", applied * 100));
                if (!r.Spooled)
                    flags.Add("engines not steady");
                if (r.Relit)
                    flags.Add("relit");

                sb.AppendLine(string.Format(inv,
                                            "{0,6:F2} {1,7:F2} {2,7:F1} | {17,5:+0.0;-0.0} {18,6:F3} | {3,8:F1} {4,6:F1} | {5,9:F1} {6,6:F1} {7,6:F1} {8,6:F1} {9,6:F1} | {10,8:F1} {11,7:F1} {12,6:F0}% | {13,4:F0} {14,7:F1} {15,5:F0} | {16}",
                                            r.A0.Mach, r.A0.AltM / 1000, r.A0.MassT, p.AlphaDeg, aoa, dragMap, dragFar, dragStock, dragAll,
                                            other, fullMap, fullMeas, applied * 100, p.ThrottleReq * 100, excess, climb,
                                            flags.Count == 0 ? "ok" : string.Join(", ", flags), dT, qRatio));
            }

            sb.AppendLine("by source at the map's AoA (kN, flight interpolated there from its two holds, flown at the AoA shown): FAR's wing panels and the rest (the body)");
            sb.AppendLine("  Mach  alt km | AoA map flown |  drag wing map flight  body map flight |  lift wing map flight  body map flight | lift FAR  all needed");
            foreach (Result r in results)
            {
                if (r.Skipped != null || r.A0 == null)
                    continue;
                HeatmapValidationPlan.Point p = r.P;
                Measured a0 = r.A0, a1 = r.A1 ?? r.A0;
                double g = Math.Abs(a1.AoA - a0.AoA) > 1e-3 ? (p.AlphaDeg - a0.AoA) / (a1.AoA - a0.AoA) : 0;
                double I(Func<Measured, double> f) => f(a0) + g * (f(a1) - f(a0));
                sb.AppendLine(string.Format(inv, "{0,6:F2} {1,7:F2} | {13,7:F2} {14,5:F2} | {2,13:F1} {3,6:F1} {4,9:F1} {5,6:F1} | {6,13:F1} {7,6:F1} {8,9:F1} {9,6:F1} | {10,8:F1} {11,5:F1} {12,6:F1}",
                                            a0.Mach, a0.AltM / 1000, p.WingDragN / 1000, I(m => m.DragWing), p.BodyDragN / 1000,
                                            I(m => m.DragFar - m.DragWing), p.WingLiftN / 1000, I(m => m.LiftWing), p.BodyLiftN / 1000,
                                            I(m => m.LiftFar - m.LiftWing), I(m => m.LiftFar), I(m => m.LiftAll), I(m => m.LiftNeeded),
                                            p.AlphaDeg, a0.AoA));
            }

            if (panelDump.Length > 0)
                sb.AppendLine("panels at each hold:").Append(panelDump);
            if (dragRatios.Count > 0)
                sb.AppendLine(string.Format(inv, "summary: drag flight/map x{0:F2} (x{1:F2} to x{2:F2}); full thrust flight/map x{3:F2}; AoA flight-map {4:+0.0;-0.0} deg mean",
                                            dragRatios.Average(), dragRatios.Min(), dragRatios.Max(),
                                            thrustRatios.Count > 0 ? thrustRatios.Average() : double.NaN, aoaErrors.Average()));
            return sb.ToString();
        }

        // ---------------------------------------------------------------------------------------------- window

        private void OnGUI()
        {
            if (plan == null)
                return;
            window = GUILayout.Window(GetInstanceID(), window, DrawWindow, "FAR heatmap validation", GUILayout.Width(660));
        }

        private void DrawWindow(int id)
        {
            GUILayout.Label(status);
            if (!done)
            {
                if (GUILayout.Button("Stop"))
                    stop = true;
            }
            else
            {
                GUILayout.BeginHorizontal();
                if (FlightDriver.CanRevertToPrelaunch && GUILayout.Button("Back to the editor"))
                    FlightDriver.RevertToPrelaunch(plan.Facility);
                if (GUILayout.Button("Close"))
                    plan = null;
                GUILayout.EndHorizontal();
            }

            GUI.DragWindow();
        }

        private void OnDestroy()
        {
            if (vessel != null)
                vessel.OnFlyByWire -= FlyByWire;
            RestoreCheats();
        }

        private void RestoreCheats()
        {
            if (!cheatsSet)
                return;
            cheatsSet = false;
            CheatOptions.UnbreakableJoints = joints;
            CheatOptions.NoCrashDamage = crash;
            CheatOptions.IgnoreMaxTemperature = heat;
            CheatOptions.InfinitePropellant = propellant;
            FARDebugValues.allowStructuralFailures = failures;
            // the wings' limits back, and the parts' (set at a voxelization) made again: flown on after Close
            foreach (KeyValuePair<FARWingAerodynamicModel, KeyValuePair<double, double>> l in wingLimits)
                if (l.Key != null)
                {
                    l.Key.YmaxForce = l.Value.Key;
                    l.Key.XZmaxForce = l.Value.Value;
                }

            wingLimits.Clear();
            FARDebugValues.RequestRevoxelize();
        }

        private readonly Dictionary<FARWingAerodynamicModel, KeyValuePair<double, double>> wingLimits =
            new Dictionary<FARWingAerodynamicModel, KeyValuePair<double, double>>();
    }
}
