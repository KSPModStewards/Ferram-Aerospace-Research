/*
Ferram Aerospace Research v0.17.0.0 "Maxwell"
=========================
Aerodynamics model for Kerbal Space Program

Copyright 2022, Michael Ferrara, aka Ferram4

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   Ferram Aerospace Research is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with Ferram Aerospace Research.  If not, see <http://www.gnu.org/licenses/>.

   Serious thanks:		a.g., for tons of bugfixes and code-refactorings
				stupid_chris, for the RealChuteLite implementation
            			Taverius, for correcting a ton of incorrect values
				Tetryds, for finding lots of bugs and issues and not letting me get away with them, and work on example crafts
            			sarbian, for refactoring code for working with MechJeb, and the Module Manager updates
            			ialdabaoth (who is awesome), who originally created Module Manager
                        	Regex, for adding RPM support
				DaMichel, for some ferramGraph updates and some control surface-related features
            			Duxwing, for copy editing the readme

   CompatibilityChecker by Majiir, BSD 2-clause http://opensource.org/licenses/BSD-2-Clause

   Part.cfg changes powered by sarbian & ialdabaoth's ModuleManager plugin; used with permission
	http://forum.kerbalspaceprogram.com/threads/55219

   ModularFLightIntegrator by Sarbian, Starwaster and Ferram4, MIT: http://opensource.org/licenses/MIT
	http://forum.kerbalspaceprogram.com/threads/118088

   Toolbar integration powered by blizzy78's Toolbar plugin; used with permission
	http://forum.kerbalspaceprogram.com/threads/60863
 */

using System;
using System.Collections.Generic;
using System.Threading;
using ferram4;
using FerramAerospaceResearch.FARGUI.FARFlightGUI;
using FerramAerospaceResearch.FARPartGeometry;
using FerramAerospaceResearch.FARThreading;
using FerramAerospaceResearch.Threading;
using KSPCommunityFixes;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    internal readonly struct CachedSimResults
    {
        public readonly Vector3 VelocityVector;
        public readonly Vector3d Position;
        public readonly double UT;
        public readonly Vector3 Force;
        public readonly Vector3 Torque;
        // the vessel's aerodynamic model, the atmosphere functions and the parts' force modifiers the result was
        // computed with
        public readonly long ModelVersion;
        public readonly int AtmosphereVersion;
        public readonly int ForceModifierVersion;

        public CachedSimResults(Vector3 velocityVector, Vector3d position, double ut, Vector3 force, Vector3 torque,
                                long modelVersion, int atmosphereVersion, int forceModifierVersion)
        {
            VelocityVector = velocityVector;
            Position = position;
            UT = ut;
            ModelVersion = modelVersion;
            AtmosphereVersion = atmosphereVersion;
            ForceModifierVersion = forceModifierVersion;
            Force = force;
            Torque = torque;
        }
    }

    public class FARVesselAero : VesselModule
    {
        private FlightGUI _flightGUI;
        private int _voxelCount;

        private List<GeometryPartModule> _currentGeoModules;
        private int geoModulesReady;

        private List<FARAeroPartModule> _currentAeroModules;
        private List<FARAeroPartModule> _unusedAeroModules;
        private List<FARAeroSection> _currentAeroSections;
        private List<FARWingAerodynamicModel> _legacyWingModels;

        private int _updateRateLimiter = 20;
        private bool _updateQueued = true;
        private bool _recalcGeoModules;
        private bool setup;

        // Breaking Ground rotors and servos (FARDebugValues.buriedStockSurfaces); a voxelization asked for with the
        // meshes taken where they are now (a servo moved parts away from the voxel model's)
        private readonly StockRotors _stockRotors = new StockRotors();
        private bool _refreshPoses;

        private VehicleAerodynamics _vehicleAero;
        private VesselIntakeRamDrag _vesselIntakeRamDrag;
        private readonly VesselHydrodynamics _hydrodynamics = new VesselHydrodynamics();
        internal VesselHydrodynamics Hydrodynamics => _hydrodynamics;
        private CachedSimResults lastSimResults;
        // Predictions can come from more than one thread; the memo is read and written whole under this lock.
        private readonly object lastSimResultsLock = new object();

        // At most this many passes over the wings in a prediction to bring them to a consistent state.
        private const int MaxPredictionPasses = 8;

        // Changes whenever the aerodynamic model a snapshot holds changes: bumped before and after the aero data is
        // swapped for a new voxelization (the sections swapped out are then refilled by the voxel thread), when the
        // vessel is modified, and when it is unloaded or destroyed.
        private long snapshotVersion;

        internal long SnapshotVersion => Interlocked.Read(ref snapshotVersion);

        private void BumpSnapshotVersion()
        {
            Interlocked.Increment(ref snapshotVersion);
        }
        public VehicleExposure Exposure { get; private set; }

        internal VehicleAerodynamics VehicleAero
        {
            get { return _vehicleAero; }
        }

        public double Length
        {
            get { return _vehicleAero.Length; }
        }

        public bool isValid
        {
            get { return enabled && _vehicleAero != null; }
        }

        public double MaxCrossSectionArea
        {
            get { return _vehicleAero.MaxCrossSectionArea; }
        }

        public double MachNumber { get; private set; }

        public double ReynoldsNumber { get; private set; }

        protected override void OnStart()
        {
            FARLogger.Info("FARVesselAero on " + vessel.name + " reporting startup");

            _currentGeoModules = new List<GeometryPartModule>();

            Exposure = gameObject.AddComponent<VehicleExposure>();
            Exposure.transform.SetParent(transform, false);
            Exposure.Vessel = vessel;

            foreach (Part p in vessel.parts)
            {
                p.maximum_drag = 0;
                p.minimum_drag = 0;
                p.angularDrag = 0;

                GeometryPartModule g = p.GetComponent<GeometryPartModule>();
                if (!(g is null))
                {
                    _currentGeoModules.Add(g);
                    if (g.Ready)
                        geoModulesReady++;
                }

                if (!p.HasModuleImplementingFast<KerbalEVA>() && !p.HasModuleImplementingFast<FlagSite>())
                    continue;
                FARLogger.Info("Handling Stuff for KerbalEVA / Flag");
                g = (GeometryPartModule)p.AddModule("GeometryPartModule");
                g.OnStart(StartState());
                p.AddModule("FARAeroPartModule").OnStart(StartState());
                _currentGeoModules.Add(g);
            }

            RequestUpdateVoxel(false);

            enabled = true;
        }

        public override Activation GetActivation() => Activation.FlightScene | Activation.LoadedVessels;

        private PartModule.StartState StartState()
        {
            PartModule.StartState startState = PartModule.StartState.None;
            switch (vessel.situation)
            {
                case Vessel.Situations.PRELAUNCH:
                    startState |= PartModule.StartState.PreLaunch;
                    startState |= PartModule.StartState.Landed;
                    break;
                case Vessel.Situations.DOCKED:
                    startState |= PartModule.StartState.Docked;
                    break;
                case Vessel.Situations.ORBITING:
                case Vessel.Situations.ESCAPING:
                    startState |= PartModule.StartState.Orbital;
                    break;
                case Vessel.Situations.SUB_ORBITAL:
                    startState |= PartModule.StartState.SubOrbital;
                    break;
                case Vessel.Situations.SPLASHED:
                    startState |= PartModule.StartState.Splashed;
                    break;
                case Vessel.Situations.FLYING:
                    startState |= PartModule.StartState.Flying;
                    break;
                case Vessel.Situations.LANDED:
                    startState |= PartModule.StartState.Landed;
                    break;
            }

            return startState;
        }

        private void FixedUpdate()
        {
            if (_vehicleAero == null)
                return;
            if (_vehicleAero.CalculationCompleted)
            {
                BumpSnapshotVersion();
                _vehicleAero.GetNewAeroData(out _currentAeroModules,
                                            out _unusedAeroModules,
                                            out _currentAeroSections,
                                            out _legacyWingModels);

                Exposure.VesselBounds = _vehicleAero.VoxelBounds;

                if (_flightGUI is null)
                    _flightGUI = vessel.GetComponent<FlightGUI>();

                _flightGUI.UpdateAeroModules(_currentAeroModules, _legacyWingModels);

                foreach (FARAeroPartModule a in _unusedAeroModules)
                {
                    a.SetShielded(true);
                    a.ForceLegacyAeroUpdates();
                }

                foreach (FARAeroPartModule a in _currentAeroModules)
                {
                    a.SetShielded(false);
                    a.ForceLegacyAeroUpdates();
                }

                _vesselIntakeRamDrag.UpdateAeroData(_currentAeroModules);
                BumpSnapshotVersion();
            }

            // the body FAR's shock and wind math takes (FARAeroUtil.CurrentBody): the active vessel's, kept up to date here
            // on the main thread, where its curves may be rebuilt (the editor's analysis windows set the body they analyse,
            // which flight otherwise kept, as it kept Kerbin past the first SOI change)
            if (FlightGlobals.ready && vessel && vessel == FlightGlobals.ActiveVessel && vessel.mainBody != null)
                FARAeroUtil.UpdateCurrentActiveBody(vessel.mainBody);
            if (FlightGlobals.ready && _currentAeroSections != null && vessel)
            {
                long at0 = System.Diagnostics.Stopwatch.GetTimestamp();
                CalculateAndApplyVesselAeroProperties();
                PartHydrodynamics.ProfileVesselTicks += System.Diagnostics.Stopwatch.GetTimestamp() - at0;
            }
            if (_currentGeoModules.Count > geoModulesReady)
                CheckGeoModulesReady();
            if (_stockRotors.FixedUpdate(vessel))
            {
                _refreshPoses = true;
                RequestUpdateVoxel(false);
            }
            if (_updateRateLimiter < FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate)
                _updateRateLimiter++;
            else if (_updateQueued)
                VesselUpdate(_recalcGeoModules);
            // its parts' water model readied before they are wet (a look every PrewarmEvery steps)
            if (++_prewarmTick >= PrewarmEvery)
            {
                _prewarmTick = 0;
                long pt0 = System.Diagnostics.Stopwatch.GetTimestamp();
                PartHydrodynamics.PrewarmVessel(vessel);
                PartHydrodynamics.ProfilePrewarmTicks += System.Diagnostics.Stopwatch.GetTimestamp() - pt0;
            }
        }

        private const int PrewarmEvery = 10;
        private int _prewarmTick;

        private void CalculateAndApplyVesselAeroProperties()
        {
            float atmDensity = (float)vessel.atmDensity;

            if (atmDensity <= 0)
            {
                MachNumber = 0;
                ReynoldsNumber = 0;
                return;
            }

            MachNumber = vessel.mach;
            ReynoldsNumber = FARAeroUtil.CalculateReynoldsNumber(vessel.atmDensity,
                                                                 Length,
                                                                 vessel.srfSpeed,
                                                                 MachNumber,
                                                                 FARAtmosphere.GetTemperature(vessel),
                                                                 FARAtmosphere.GetAdiabaticIndex(vessel));
            float skinFrictionDragCoefficient = (float)FARAeroUtil.SkinFrictionDrag(ReynoldsNumber, MachNumber);

            float pseudoKnudsenNumber = (float)(MachNumber / (ReynoldsNumber + MachNumber));

            Vector3 frameVel = Krakensbane.GetFrameVelocityV3f();

            //start from the top and come down to improve performance if it needs to remove anything
            for (int i = _currentAeroModules.Count - 1; i >= 0; i--)
            {
                FARAeroPartModule m = _currentAeroModules[i];
                if (m != null && m.part != null && m.part.partTransform != null)
                    m.UpdateVelocityAndAngVelocity(frameVel);
                else
                    _currentAeroModules.RemoveAt(i);
            }

            foreach (FARAeroSection aeroSection in _currentAeroSections)
                aeroSection.FlightCalculateAeroForces((float)MachNumber,
                                                      (float)(ReynoldsNumber / Length),
                                                      pseudoKnudsenNumber,
                                                      skinFrictionDragCoefficient);

            _vesselIntakeRamDrag.ApplyIntakeRamDrag((float)MachNumber, vessel.srf_velocity.normalized);

            long wt0 = System.Diagnostics.Stopwatch.GetTimestamp();
            foreach (FARAeroPartModule m in _currentAeroModules)
                m.ApplyForces(_hydrodynamics);
            // the water: the wet parts' hulls, once all of them are in
            _hydrodynamics.Solve(vessel);
            if (FARDebugValues.hydrodynamics)
                _hydrodynamics.Crush(vessel);
            foreach (FARAeroPartModule m in _currentAeroModules)
                if (FARDebugValues.hydrodynamics && m.part.submergedPortion > 0 && m.Hydrodynamics != null)
                    m.worldSpaceHydroForce = m.Hydrodynamics.LastForce;
            // the water tearing parts off (gear legs, engine pods): decoupled once every part's check is done
            if (FARDebugValues.hydrodynamics && FARDebugValues.allowStructuralFailures && !CheatOptions.UnbreakableJoints && !vessel.packed)
            {
                List<FARAeroPartModule> torn = null;
                foreach (FARAeroPartModule m in _currentAeroModules)
                    if (m.WaterTearsOff(TimeWarp.fixedDeltaTime))
                        (torn ??= new List<FARAeroPartModule>()).Add(m);
                if (torn != null)
                    foreach (FARAeroPartModule m in torn)
                        if (m != null && m.part != null)
                            m.TearOffByWater();
            }
            PartHydrodynamics.ProfileVesselWaterTicks += System.Diagnostics.Stopwatch.GetTimestamp() - wt0;
            PartHydrodynamics.ProfileVesselSteps++;
        }

        public void SimulateAeroProperties(
            out Vector3 aeroForce,
            out Vector3 aeroTorque,
            Vector3 velocityWorldVector,
            double altitude
        )
        {
            SimulateAeroPropertiesAt(out aeroForce,
                                   out aeroTorque,
                                   velocityWorldVector,
                                   vessel.CurrentPosition(altitude),
                                   Planetarium.GetUniversalTime());
        }

        private static bool loggedOffMainThread;
        private static bool loggedNoSlot;

        public void SimulateAeroPropertiesAt(
            out Vector3 aeroForce,
            out Vector3 aeroTorque,
            Vector3 velocityWorldVector,
            Vector3d position,
            double ut
        )
        {
            // The live vessel is read here (transforms, rigidbodies, the atmosphere functions), which only the main
            // thread may do; another thread predicts from a snapshot (FARAPI.CaptureVesselSnapshot).
            if (!MainThread.IsMainThread)
            {
                if (!loggedOffMainThread)
                {
                    loggedOffMainThread = true;
                    FARLogAnyThread.Warning("FARVesselAero.SimulateAeroProperties called off the main thread; returning zero. " +
                                            "Use FARAPI.CaptureVesselSnapshot and FARAPI.CalculateSnapshotAeroForcesAt.");
                }

                aeroForce = aeroTorque = Vector3.zero;
                return;
            }

            // The atmosphere depends on latitude, longitude and time (sun heating), custom or not.
            CachedSimResults memo;
            lock (lastSimResultsLock)
                memo = lastSimResults;
            long modelVersion = SnapshotVersion;
            int atmosphereVersion = FARAtmosphere.Version;
            int forceModifierVersion = FARAeroPartModule.ForceModifierVersion;
            if (memo.ModelVersion == modelVersion && memo.AtmosphereVersion == atmosphereVersion &&
                memo.ForceModifierVersion == forceModifierVersion &&
                velocityWorldVector.NearlyEqual(memo.VelocityVector) &&
                position.NearlyEqual(memo.Position) &&
                ut.NearlyEqual(memo.UT))
            {
                aeroForce = memo.Force;
                aeroTorque = memo.Torque;
                return;
            }

            var center = new FARCenterQuery();

            //Calculate main gas properties (the game's temperature at the point, so the density is the game's)
            GasProperties properties =
                FARAtmosphere.GetPredictionGasProperties(vessel.mainBody, position, ut);

            if (properties.Pressure <= 0 || properties.Temperature <= 0)
            {
                aeroForce = Vector3.zero;
                aeroTorque = Vector3.zero;
                return;
            }

            float velocityMag = velocityWorldVector.magnitude;
            float machNumber = (float)(velocityMag / properties.SpeedOfSound);
            // The viscosity takes the temperature the flight's Reynolds number does (FARAtmosphere.GetTemperature, the
            // altitude curve unless a custom function is set), not the density's.
            float reynoldsNumber = (float)FARAeroUtil.CalculateReynoldsNumber(properties.Density,
                                                                              Length,
                                                                              velocityMag,
                                                                              machNumber,
                                                                              FARAtmosphere.GetTemperature(vessel.mainBody, position, ut),
                                                                              properties.AdiabaticIndex);

            float reynoldsPerLength = reynoldsNumber / (float)Length;
            float skinFriction = (float)FARAeroUtil.SkinFrictionDrag(reynoldsNumber, machNumber);

            float pseudoKnudsenNumber = machNumber / (reynoldsNumber + machNumber);

            if (_currentAeroSections != null)
            {
                // Everything the prediction computes goes to a slot of its own. The wings, their interactions and the
                // control surfaces keep their working state per slot, and slot 0 is the flight's: evaluating on it
                // overwrote the lift slope, stall, aerodynamic center and neighbour values the next physics frame
                // reads, so any caller (a trajectory predictor, an autopilot) changed how the vessel flew, and each
                // prediction started from whatever the flight or the last prediction left.
                SimThreadContext.PredictionCall call = SimThreadContext.BeginPrediction(velocityWorldVector);
                if (call == null)
                {
                    // Only when a prediction is made from inside another on the main thread and every other slot is
                    // busy: the main thread does not wait for other threads.
                    if (!loggedNoSlot)
                    {
                        loggedNoSlot = true;
                        FARLogger.Warning("FARVesselAero.SimulateAeroProperties: no prediction slot free for a nested call; returning zero.");
                    }

                    aeroForce = aeroTorque = Vector3.zero;
                    return;
                }

                try
                {
                    call.ExternalTemperature =
                        FARBaseAerodynamics.StockExternalTemperature(vessel.mainBody, properties.Temperature, velocityMag, machNumber);
                    foreach (FARAeroSection curSection in _currentAeroSections)
                        curSection?.PredictionCalculateAeroForces((float)properties.Density,
                                                                  machNumber,
                                                                  reynoldsPerLength,
                                                                  pseudoKnudsenNumber,
                                                                  skinFriction,
                                                                  velocityWorldVector,
                                                                  center);

                    SimulateWings(_legacyWingModels, true, velocityWorldVector, machNumber, properties.Density, center);

                    // The flight path adds intake ram drag after the sections; without it the prediction's drag was low
                    // by the whole ram drag, which grows toward Mach 1 (5-7% of an Aeris 4A's drag below 20 km).
                    _vesselIntakeRamDrag?.SimulateIntakeRamDrag(machNumber, velocityWorldVector, (float)properties.Density, center);
                }
                finally
                {
                    SimThreadContext.EndPrediction(call);
                }
            }

            aeroForce = center.force;
            aeroTorque = center.TorqueAt(vessel.CoM);

            lock (lastSimResultsLock)
                lastSimResults = new CachedSimResults(velocityWorldVector, position, ut, aeroForce, aeroTorque,
                                                      modelVersion, atmosphereVersion, forceModifierVersion);
        }

        /// <summary>
        /// The wings at one condition on the calling thread's prediction slot. A wing reads its upstream neighbours'
        /// lift slope, stall, sweep and Cd0 as last calculated on the slot, so every wing starts from the same fixed
        /// state and passes are repeated until no wing's Cl, Cd or stall changes (at most MaxPredictionPasses), then
        /// the forces are taken. The answer depends on the inputs alone. A shielded wing (under a tenth of its area
        /// exposed) applies no force in flight and is left out of the editor's analyses, so it is left out here too.
        /// </summary>
        private static void SimulateWings(
            IList<FARWingAerodynamicModel> wings,
            bool live,
            Vector3 velocity,
            float machNumber,
            double density,
            FARCenterQuery center
        )
        {
            // live: the vessel's wing list, where a destroyed wing is found with Unity's == null and each wing's
            // prediction state is reset here. From a snapshot the wings are the captured ones (C# references,
            // reset and given their captured state beforehand), and no Unity call is made.
            int n = wings.Count;
            if (live)
                foreach (FARWingAerodynamicModel w in wings)
                    w?.BeginPredictionState();

            var offsets = new int[n + 1];
            for (int i = 0; i < n; i++)
                offsets[i + 1] = offsets[i] + (IsMissing(wings[i], live) ? 0 : wings[i].PredictionStateLength);
            var solve = new WingSolve(wings, live, offsets, velocity, machNumber, density);
            if (!VerifyPasses)
            {
                solve.Run(false);
                solve.AddForces(center);
                return;
            }

            // FAR_VERIFY_PASSES: the same solve again calling every wing in every pass, from the same start, and the two
            // compared bit for bit (forces, points and every wing's end state); the selective answer is the one used
            double[] start = solve.Snapshot();
            solve.Run(false);
            double[] selective = solve.Snapshot();
            int calls = solve.Calls;
            var check = new WingSolve(wings, live, offsets, velocity, machNumber, density);
            check.Load(start);
            check.Run(true);
            bool same = SameBits(selective, check.Snapshot(), 0, selective.Length) && solve.SameForces(check);
            check.Load(selective);
            solve.AddForces(center);
            lock (VerifyLock)
            {
                verifyCount++;
                verifyCalls += calls;
                verifyFullCalls += check.Calls;
                if (!same)
                    verifyMismatches++;
                if (!same || verifyCount % 100 == 0)
                    FARLogger.Info($"Prediction pass check: {verifyCount} predictions, {verifyMismatches} differ; wing calls " +
                                   $"{verifyCalls} selective, {verifyFullCalls} calling every wing" +
                                   (same ? "" : $" (this one differs, {n} wings)"));
            }
        }

        private static readonly bool VerifyPasses = Environment.GetEnvironmentVariable("FAR_VERIFY_PASSES") == "1";
        private static readonly object VerifyLock = new object();
        private static long verifyCount, verifyMismatches, verifyCalls, verifyFullCalls;

        /// <summary>
        /// The wings solved at one condition (SimulateWings). Pass after pass until no wing's Cl, Cd or stall changes (at
        /// most MaxPredictionPasses), then one more for the forces. A wing's call reads its own state, the state of the
        /// wings ahead of it in the list as this pass left them and of those behind it as the pass before left them
        /// (its neighbours and the wing whose downwash it takes: AddStateSources). After the first pass a wing is called
        /// only when one of those changed since its last call; otherwise the call would give its last answer again bit
        /// for bit, so that answer is kept, and its state is unchanged.
        /// </summary>
        private sealed class WingSolve
        {
            private readonly IList<FARWingAerodynamicModel> wings;
            private readonly bool live;
            private readonly int[] offsets;
            private readonly Vector3 velocity;
            private readonly float machNumber;
            private readonly double density;
            private readonly int n;
            private readonly bool[] skip;
            // each wing's sources by index; null: one is outside the list (no record of it), so always call the wing
            private readonly int[][] sources;
            private readonly double[] state, fresh, last;
            private readonly Vector3d[] forces, points;
            private readonly bool[] took;
            public int Calls;

            public WingSolve(IList<FARWingAerodynamicModel> wings, bool live, int[] offsets, Vector3 velocity, float machNumber,
                             double density)
            {
                this.wings = wings;
                this.live = live;
                this.offsets = offsets;
                this.velocity = velocity;
                this.machNumber = machNumber;
                this.density = density;
                n = wings.Count;
                skip = new bool[n];
                var index = new Dictionary<FARWingAerodynamicModel, int>(n, ByReference.Instance);
                for (int i = 0; i < n; i++)
                {
                    skip[i] = IsMissing(wings[i], live) || wings[i].GetShielded();
                    if (!IsMissing(wings[i], live))
                        index[wings[i]] = i;
                }

                sources = new int[n][];
                var found = new List<FARWingAerodynamicModel>();
                var ids = new List<int>();
                for (int i = 0; i < n; i++)
                {
                    if (skip[i])
                        continue;
                    found.Clear();
                    ids.Clear();
                    wings[i].AddStateSources(found);
                    bool known = true;
                    foreach (FARWingAerodynamicModel src in found)
                    {
                        if (ReferenceEquals(src, null) || ReferenceEquals(src, wings[i]))
                            continue;
                        if (!index.TryGetValue(src, out int j))
                        {
                            known = false;
                            break;
                        }

                        if (!ids.Contains(j))
                            ids.Add(j);
                    }

                    sources[i] = known ? ids.ToArray() : null;
                }

                state = new double[offsets[n]];
                fresh = new double[offsets[n]];
                last = new double[3 * n];
                forces = new Vector3d[n];
                points = new Vector3d[n];
                took = new bool[n];
                // the state each wing starts from: what its first call reads
                for (int i = 0; i < n; i++)
                    if (!IsMissing(wings[i], live))
                        wings[i].PredictionState(state, offsets[i], false);
            }

            /// <summary>The passes and the last one's forces; every wing called in every pass when all.</summary>
            public void Run(bool all)
            {
                // moved: whether a wing's state changed at its call in the pass before (prev) and in this one (now)
                var prev = new bool[n];
                var now = new bool[n];
                for (int pass = 0; pass < MaxPredictionPasses; pass++)
                {
                    bool changed = Pass(all || pass == 0, prev, now) || pass == 0;
                    bool[] t = prev;
                    prev = now;
                    now = t;
                    if (!changed)
                        break;
                }

                Pass(all, prev, now);
            }

            /// <summary>One pass; whether any wing's Cl, Cd or stall changed.</summary>
            private bool Pass(bool all, bool[] prev, bool[] now)
            {
                bool changed = false;
                for (int i = 0; i < n; i++)
                {
                    now[i] = false;
                    if (skip[i])
                        continue;
                    if (!all && !prev[i] && !SourceMoved(i, prev, now))
                        continue;
                    FARWingAerodynamicModel w = wings[i];
                    Calls++;
                    took[i] = w.PredictionForce(velocity, machNumber, density, out forces[i], out points[i]);
                    w.PredictionState(fresh, offsets[i], false);
                    if (!SameBits(fresh, state, offsets[i], offsets[i + 1]))
                    {
                        now[i] = true;
                        Array.Copy(fresh, offsets[i], state, offsets[i], offsets[i + 1] - offsets[i]);
                    }

                    w.GetPredictionState(out double cl, out double cd, out double stallFraction);
                    if (cl != last[3 * i] || cd != last[3 * i + 1] || stallFraction != last[3 * i + 2])
                        changed = true;
                    last[3 * i] = cl;
                    last[3 * i + 1] = cd;
                    last[3 * i + 2] = stallFraction;
                }

                return changed;
            }

            private bool SourceMoved(int i, bool[] prev, bool[] now)
            {
                int[] src = sources[i];
                if (src == null)
                    return true;
                foreach (int j in src)
                    if (j > i ? prev[j] : now[j])
                        return true;
                return false;
            }

            public void AddForces(FARCenterQuery center)
            {
                for (int i = 0; i < n; i++)
                    if (!skip[i] && took[i])
                        center.AddForce(points[i], forces[i]);
            }

            /// <summary>Every wing's state as it stands on the slot now.</summary>
            public double[] Snapshot()
            {
                var buf = new double[offsets[n]];
                for (int i = 0; i < n; i++)
                    if (!IsMissing(wings[i], live))
                        wings[i].PredictionState(buf, offsets[i], false);
                return buf;
            }

            /// <summary>Every wing's state on the slot set to buf's, and this solve's start with it.</summary>
            public void Load(double[] buf)
            {
                for (int i = 0; i < n; i++)
                    if (!IsMissing(wings[i], live))
                        wings[i].PredictionState(buf, offsets[i], true);
                Array.Copy(buf, state, buf.Length);
            }

            public bool SameForces(WingSolve other)
            {
                for (int i = 0; i < n; i++)
                {
                    if (skip[i])
                        continue;
                    if (took[i] != other.took[i])
                        return false;
                    if (took[i] && !(SameVector(forces[i], other.forces[i]) && SameVector(points[i], other.points[i])))
                        return false;
                }

                return true;
            }

            private static bool SameVector(Vector3d a, Vector3d b) =>
                BitConverter.DoubleToInt64Bits(a.x) == BitConverter.DoubleToInt64Bits(b.x) &&
                BitConverter.DoubleToInt64Bits(a.y) == BitConverter.DoubleToInt64Bits(b.y) &&
                BitConverter.DoubleToInt64Bits(a.z) == BitConverter.DoubleToInt64Bits(b.z);
        }

        private static bool SameBits(double[] a, double[] b, int from, int to)
        {
            for (int i = from; i < to; i++)
                if (BitConverter.DoubleToInt64Bits(a[i]) != BitConverter.DoubleToInt64Bits(b[i]))
                    return false;
            return true;
        }

        /// <summary>Wings by reference (a Unity object's own equality is a main-thread call).</summary>
        private sealed class ByReference : IEqualityComparer<FARWingAerodynamicModel>
        {
            public static readonly ByReference Instance = new ByReference();
            public bool Equals(FARWingAerodynamicModel a, FARWingAerodynamicModel b) => ReferenceEquals(a, b);
            public int GetHashCode(FARWingAerodynamicModel w) => System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(w);
        }

        private static bool IsMissing(FARWingAerodynamicModel w, bool live)
        {
            return live ? w == null : ReferenceEquals(w, null);
        }

        private static bool loggedSnapshotOffMainThread;
        private static bool loggedSnapshotAtmosphere;
        private static readonly HashSet<string> loggedSnapshotExceptions = new HashSet<string>();

        /// <summary>
        ///     The vessel's aerodynamic model as it stands now, for predictions on any thread; null when there is none
        ///     yet (not voxelized) or off the main thread. See <see cref="FARVesselSnapshot" />.
        /// </summary>
        internal FARVesselSnapshot CaptureSnapshot()
        {
            if (!MainThread.IsMainThread)
            {
                if (!loggedSnapshotOffMainThread)
                {
                    loggedSnapshotOffMainThread = true;
                    FARLogAnyThread.Warning("FARAPI.CaptureVesselSnapshot called off the main thread; returning null.");
                }

                return null;
            }

            if (!enabled || !vessel || _vehicleAero == null || _currentAeroSections == null || _legacyWingModels == null)
                return null;

            FARAeroUtil.EnsureCurves();
            CelestialBody body = vessel.mainBody;
            var snapshot = new FARVesselSnapshot
            {
                Vessel = vessel,
                CaptureUT = Planetarium.GetUniversalTime(),
                Aero = this,
                AeroVersion = SnapshotVersion,
                Body = body,
                CenterOfMass = vessel.CoM,
                Length = Length,
                AdiabaticIndex = FARAeroUtil.CurrentAdiabaticIndex,
                VesselAdiabaticIndex = FARAtmosphere.GetAdiabaticIndex(vessel),
                Shock = FARBaseAerodynamics.ShockTemperatureParameters.Capture(body),
                BodyData = FARAeroUtil.currentBodyData,
                RamDrag = _vesselIntakeRamDrag?.Capture()
            };

            // Sections and the part modules they apply force to.
            var sections = new List<FARAeroSection>(_currentAeroSections.Count);
            var modules = new HashSet<FARAeroPartModule>(ObjectReferenceEqualityComparer<FARAeroPartModule>.Default);
            foreach (FARAeroSection section in _currentAeroSections)
            {
                if (section is null)
                    continue;
                sections.Add(section);
                section.CollectAeroModules(modules);
            }

            var moduleList = new List<FARAeroPartModule>(modules.Count);
            var moduleStates = new List<FARAeroPartModule.SnapshotState>(modules.Count);
            bool forceModifiers = false;
            foreach (FARAeroPartModule m in modules)
            {
                if (m == null || m.part == null || m.part.partTransform == null)
                    continue;
                moduleList.Add(m);
                moduleStates.Add(m.CaptureSnapshotState());
                forceModifiers |= m.AeroForceModifier != null;
            }

            snapshot.Sections = sections.ToArray();
            snapshot.Modules = moduleList.ToArray();
            snapshot.ModuleStates = moduleStates.ToArray();

            // Every wing on the vessel (a wing reads its neighbours' state), and the ones whose forces are summed.
            var wings = new List<FARWingAerodynamicModel>();
            var wingStates = new List<FARWingAerodynamicModel.SnapshotState>();
            foreach (Part p in vessel.parts)
            {
                if (p == null || p.partTransform == null)
                    continue;
                foreach (PartModule pm in p.Modules)
                {
                    if (!(pm is FARWingAerodynamicModel w) || w == null)
                        continue;
                    wings.Add(w);
                    wingStates.Add(w.CaptureSnapshotState());
                }
            }

            var simulated = new List<FARWingAerodynamicModel>(_legacyWingModels.Count);
            foreach (FARWingAerodynamicModel w in _legacyWingModels)
                if (w != null && wings.Contains(w))
                    simulated.Add(w);

            snapshot.Wings = wings.ToArray();
            snapshot.WingStates = wingStates.ToArray();
            snapshot.SimulatedWings = simulated.ToArray();
            snapshot.GeometryVersion = snapshot.WingGeometryVersion();

            // The atmosphere: the default functions reproduced for the body (checked against the live ones here),
            // custom functions called as they are.
            snapshot.CustomPressure = FARAtmosphere.PressureIsCustom;
            snapshot.CustomTemperature = FARAtmosphere.TemperatureIsCustom;
            snapshot.CustomAdiabaticIndex = FARAtmosphere.AdiabaticIndexIsCustom;
            snapshot.CustomGasConstant = FARAtmosphere.GasConstantIsCustom;
            snapshot.CustomThreadSafe = FARAtmosphere.PropertiesThreadSafe;
            snapshot.PressureFunction = FARAtmosphere.PredictionPressureFunction;
            snapshot.TemperatureFunction = FARAtmosphere.PredictionTemperatureFunction;
            snapshot.AdiabaticIndexFunction = FARAtmosphere.PredictionAdiabaticIndexFunction;
            snapshot.GasConstantFunction = FARAtmosphere.PredictionGasConstantFunction;

            bool anyCustom = snapshot.CustomPressure || snapshot.CustomTemperature || snapshot.CustomAdiabaticIndex ||
                             snapshot.CustomGasConstant;
            bool allCustom = snapshot.CustomPressure && snapshot.CustomTemperature && snapshot.CustomAdiabaticIndex &&
                             snapshot.CustomGasConstant;
            var atmosphere = new AtmosphereSnapshot(body);
            snapshot.Atmosphere = atmosphere.IsExact ? atmosphere : null;
            if (!atmosphere.IsExact && !allCustom)
                WarnSnapshotAtmosphere(body, "its curves use weighted tangents or a looping wrap mode");
            if (snapshot.Atmosphere != null && !CheckAtmosphere(snapshot, body))
                snapshot.Atmosphere = null;
            snapshot.OffMainThread = (allCustom || snapshot.Atmosphere != null) &&
                                     (!anyCustom || snapshot.CustomThreadSafe) &&
                                     !forceModifiers;
            return snapshot;
        }

        // The reproduced default atmosphere against the live one at the vessel and halfway up the atmosphere.
        private bool CheckAtmosphere(FARVesselSnapshot snapshot, CelestialBody body)
        {
            double ut = snapshot.CaptureUT;
            var points = new List<Vector3d> {vessel.CurrentPosition()};
            if (body.atmosphere)
                points.Add(vessel.CurrentPosition(body.atmosphereDepth * 0.5));
            foreach (Vector3d point in points)
            {
                if (snapshot.AtmosphereMatchesLive(point, ut, out string difference))
                    continue;
                WarnSnapshotAtmosphere(body, difference);
                return false;
            }

            return true;
        }

        private static void WarnSnapshotAtmosphere(CelestialBody body, string why)
        {
            if (loggedSnapshotAtmosphere)
                return;
            loggedSnapshotAtmosphere = true;
            FARLogger.Warning($"Vessel snapshot: the atmosphere of {body.bodyName} could not be reproduced exactly " +
                              $"({why}); predictions from its snapshots run on the main thread only.");
        }

        /// <summary>
        ///     The aerodynamic force and torque (about the captured center of mass) from a snapshot, at a velocity (world
        ///     frame of the capture), a place and a time. Any thread when the snapshot allows it; false when it does not,
        ///     when the snapshot is stale (before or after the solve), or when the solve failed. With control inputs
        ///     (pitch, yaw, roll; all NaN: none) every control surface is deflected as it would be for them
        ///     (FARControllableSurface.ApplySnapshotControls); a NaN among others counts as 0.
        /// </summary>
        internal bool SimulateSnapshot(
            FARVesselSnapshot snapshot,
            Vector3 velocityWorldVector,
            Vector3d latLonAltitude,
            double ut,
            out Vector3 aeroForce,
            out Vector3 aeroTorque,
            double pitch = double.NaN,
            double yaw = double.NaN,
            double roll = double.NaN
        )
        {
            bool controls = !(double.IsNaN(pitch) && double.IsNaN(yaw) && double.IsNaN(roll));
            aeroForce = aeroTorque = Vector3.zero;
            bool mainThread = MainThread.IsMainThread;
            if (!mainThread && !snapshot.OffMainThread)
                return false;
            if (!snapshot.IsCurrent)
                return false;

            try
            {
                if (!snapshot.TryGetGasProperties(latLonAltitude, ut, mainThread, out GasProperties properties))
                    return false;
                if (properties.Pressure <= 0 || properties.Temperature <= 0)
                    return StillCurrent(snapshot);

                float velocityMag = velocityWorldVector.magnitude;
                float machNumber = (float)(velocityMag / properties.SpeedOfSound);

                var center = new FARCenterQuery();
                SimThreadContext.PredictionCall call = SimThreadContext.BeginPrediction(velocityWorldVector);
                if (call == null)
                    return false;
                try
                {
                    call.Stamp = SimThreadContext.NewStamp();
                    call.AdiabaticIndex = snapshot.AdiabaticIndex;
                    call.VesselAdiabaticIndex = snapshot.VesselAdiabaticIndex;
                    call.BodyData = snapshot.BodyData;
                    call.ExternalTemperature =
                        FARBaseAerodynamics.StockExternalTemperature(in snapshot.Shock, properties.Temperature, velocityMag, machNumber);

                    // Inside the call, so the viscosity is the captured body's. The viscosity takes the temperature
                    // the flight's Reynolds number does, not the density's.
                    float reynoldsNumber = (float)FARAeroUtil.CalculateReynoldsNumber(properties.Density,
                                                                                      snapshot.Length,
                                                                                      velocityMag,
                                                                                      machNumber,
                                                                                      snapshot.ReynoldsTemperature(latLonAltitude, ut, in properties),
                                                                                      properties.AdiabaticIndex);
                    float reynoldsPerLength = reynoldsNumber / (float)snapshot.Length;
                    float skinFriction = (float)FARAeroUtil.SkinFrictionDrag(reynoldsNumber, machNumber);
                    float pseudoKnudsenNumber = machNumber / (reynoldsNumber + machNumber);

                    for (int i = 0; i < snapshot.Modules.Length; i++)
                        snapshot.Modules[i].InstallSnapshotState(in snapshot.ModuleStates[i], call.Stamp);
                    for (int i = 0; i < snapshot.Wings.Length; i++)
                    {
                        snapshot.Wings[i].BeginPredictionState();
                        snapshot.Wings[i].InstallSnapshotState(in snapshot.WingStates[i], call.Stamp);
                    }

                    if (controls)
                        foreach (FARWingAerodynamicModel w in snapshot.Wings)
                            if (w is FARControllableSurface surface)
                                surface.ApplySnapshotControls(double.IsNaN(pitch) ? 0 : pitch,
                                                              double.IsNaN(yaw) ? 0 : yaw,
                                                              double.IsNaN(roll) ? 0 : roll,
                                                              velocityWorldVector,
                                                              properties.Density);

                    foreach (FARAeroSection section in snapshot.Sections)
                        section.PredictionCalculateAeroForces((float)properties.Density,
                                                              machNumber,
                                                              reynoldsPerLength,
                                                              pseudoKnudsenNumber,
                                                              skinFriction,
                                                              velocityWorldVector,
                                                              center);

                    SimulateWings(snapshot.SimulatedWings, false, velocityWorldVector, machNumber, properties.Density, center);

                    if (snapshot.RamDrag != null)
                        VesselIntakeRamDrag.SimulateIntakeRamDrag(snapshot.RamDrag,
                                                                  machNumber,
                                                                  velocityWorldVector,
                                                                  (float)properties.Density,
                                                                  center);
                }
                finally
                {
                    SimThreadContext.EndPrediction(call);
                }

                aeroForce = center.force;
                aeroTorque = center.TorqueAt(snapshot.CenterOfMass);
            }
            catch (Exception e)
            {
                // A snapshot that went stale mid-solve can be read while the voxel thread refills its sections; an
                // exception from a current one is a bug, logged once per exception type (from the main thread).
                if (snapshot.IsCurrent)
                {
                    bool first;
                    lock (loggedSnapshotExceptions)
                        first = loggedSnapshotExceptions.Add(e.GetType().FullName ?? "?");
                    if (first)
                        FARLogAnyThread.Exception(e, "while predicting from a vessel snapshot");
                }

                aeroForce = aeroTorque = Vector3.zero;
                return false;
            }

            return StillCurrent(snapshot);
        }

        private static bool StillCurrent(FARVesselSnapshot snapshot)
        {
            // Every read of the snapshot's parts is done before the version is read again.
            Thread.MemoryBarrier();
            return snapshot.IsCurrent;
        }


        private void TriggerIGeometryUpdaters()
        {
            foreach (GeometryPartModule geoModule in _currentGeoModules)
                geoModule.RunIGeometryUpdaters();
        }

        private void CheckGeoModulesReady()
        {
            geoModulesReady = 0;
            for (int i = 0; i < _currentGeoModules.Count; i++)
            {
                GeometryPartModule g = _currentGeoModules[i];
                if (g == null)
                {
                    _currentGeoModules.RemoveAt(i);
                    i--;
                }
                else
                {
                    geoModulesReady++;
                }
            }
        }

        public void AnimationVoxelUpdate()
        {
            if (_updateRateLimiter == FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate)
                _updateRateLimiter = FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate - 2;
            RequestUpdateVoxel(false);
        }

        public void VesselUpdateEvent(Vessel v)
        {
            if (v != vessel)
                return;
            BumpSnapshotVersion();
            if (_vehicleAero == null)
            {
                _vehicleAero = new VehicleAerodynamics();
                _vesselIntakeRamDrag = new VesselIntakeRamDrag();
            }

            RequestUpdateVoxel(true);
        }

        public void RequestUpdateVoxel(bool recalcGeoModules)
        {
            if (_updateRateLimiter > FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate)
                _updateRateLimiter = FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate - 2;
            _updateQueued = true;
            _recalcGeoModules |= recalcGeoModules;
        }

        public void VesselUpdate(bool recalcGeoModules)
        {
            if (vessel == null)
            {
                vessel = gameObject.GetComponent<Vessel>();
                if (vessel == null || vessel.vesselTransform == null)
                    return;
            }

            if (_vehicleAero == null)
            {
                _vehicleAero = new VehicleAerodynamics();
                _vesselIntakeRamDrag = new VesselIntakeRamDrag();
            }

            //this has been updated recently in the past; queue an update and return
            if (_updateRateLimiter < FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate)
            {
                _updateQueued = true;
                return;
            }

            _updateRateLimiter = 0;
            _updateQueued = false;
            if (vessel.rootPart.HasModuleImplementingFast<LaunchClamp>())
            {
                DisableModule();
                return;
            }

            if (recalcGeoModules)
            {
                _currentGeoModules.Clear();
                geoModulesReady = 0;
                foreach (Part p in vessel.Parts)
                {
                    GeometryPartModule g = p.FindModuleImplementingFast<GeometryPartModule>();
                    if (g is null)
                        continue;
                    _currentGeoModules.Add(g);
                    if (g.Ready)
                        geoModulesReady++;
                }
            }

            if (_currentGeoModules.Count > geoModulesReady)
            {
                _updateRateLimiter = FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate - 2;
                _updateQueued = true;
                return;
            }

            if (_currentGeoModules.Count == 0)
            {
                DisableModule();
                FARLogger.Info("Disabling FARVesselAero on " + vessel.name + " due to no FARGeometryModules on board");
            }

            TriggerIGeometryUpdaters();
            if (VoxelizationThreadpool.RunInMainThread)
                for (int i = _currentGeoModules.Count - 1; i >= 0; --i)
                {
                    if (_currentGeoModules[i].Ready)
                        continue;
                    _updateRateLimiter = FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate - 2;
                    _updateQueued = true;
                    return;
                }

            _voxelCount = VoxelCountFromType();
            // the meshes' places are taken at the first voxelization only (later ones reuse them: the flex at load stays
            // in every model after); from the as-built shape (FARDebugValues.rigidVoxelPose) they are taken each time,
            // the same whatever the craft's flex then; and once after a servo moved parts (StockRotors)
            bool takeMeshes = !setup || FARDebugValues.rigidVoxelPose || _refreshPoses;
            if (!_vehicleAero.TryVoxelUpdate(vessel.vesselTransform.worldToLocalMatrix,
                                             vessel.vesselTransform.localToWorldMatrix,
                                             _voxelCount,
                                             vessel.Parts,
                                             _currentGeoModules,
                                             takeMeshes,
                                             vessel))
            {
                _updateRateLimiter = FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate - 2;
                _updateQueued = true;
            }
            else if (takeMeshes)
            {
                _refreshPoses = false;
                _stockRotors.MarkVoxelized();
            }

            if (!_updateQueued)
                setup = true;

            FARLogger.Info("Updating vessel voxel for " + vessel.vesselName);
        }

        //TODO: have this grab from a config file
        private int VoxelCountFromType()
        {
            if (!vessel.isCommandable)
                return vessel.parts.Count >= 2 ? FARSettingsScenarioModule.VoxelSettings.numVoxelsDebrisVessel : 200;

            return FARSettingsScenarioModule.VoxelSettings.numVoxelsControllableVessel;
        }

        public override void OnLoadVessel()
        {
            if (vessel.loaded)
                if (ModUtils.IsBDArmoryInstalled && vessel.rootPart.Modules.Contains("MissileLauncher") &&
                    vessel.parts.Count == 1)
                {
                    vessel.rootPart.dragModel = Part.DragModel.CUBE;
                    enabled = false;
                    return;
                }

            VesselUpdateEvent(vessel);
            GameEvents.onVesselStandardModification.Add(VesselUpdateEvent);

            base.OnLoadVessel();
        }

        private void Unsubscribe()
        {
            GameEvents.onVesselStandardModification.Remove(VesselUpdateEvent);
        }

        public override void OnUnloadVessel()
        {
            BumpSnapshotVersion();
            Unsubscribe();

            base.OnUnloadVessel();
        }

        private void OnDestroy()
        {
            BumpSnapshotVersion();
            Unsubscribe();
            DisableModule();
            // a voxel model kept (debugInFlight), or one still being built when the vessel goes (a voxelization ending
            // outside flight skips its own cleanup), gives its chunks back to the pool here or nowhere
            _vehicleAero?.ForceCleanup();
        }

        private void DisableModule()
        {
            enabled = false;
        }

        public bool HasEverValidVoxelization()
        {
            return FlightGlobals.ready && _currentAeroSections != null && vessel;
        }

        public bool HasValidVoxelizationCurrently()
        {
            return FlightGlobals.ready && _currentAeroSections != null && vessel && !_updateQueued;
        }
    }
}
