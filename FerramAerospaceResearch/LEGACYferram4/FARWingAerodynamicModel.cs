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
using FerramAerospaceResearch;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.Settings;
using KSP.Localization;
using KSPCommunityFixes;
using UnityEngine;

// ReSharper disable once CheckNamespace
namespace ferram4
{
    /// <summary>
    ///     This calculates the lift and drag on a wing in the atmosphere
    ///     It uses Prandtl lifting line theory to calculate the basic lift and drag coefficients and includes compressibility
    ///     corrections for subsonic and supersonic flows; transonic regime has placeholder
    /// </summary>
    public class FARWingAerodynamicModel : FARBaseAerodynamics, IPartMassModifier
    {
        protected const double criticalCl = 1.6;
        // rawAoAmax is read by FARWingInteraction from upstream wings (per-thread
        // safety: synced from _scratch at end of DoCalculateForces). AoAmax/liftslope
        // /rawLiftSlope/cosSweepAngle/piARe/minStall now live in WingScratch.
        public double rawAoAmax = 15;

        [KSPField(isPersistant = false, guiActive = false, guiActiveEditor = false)]
        public float wingBaseMassMultiplier = 1f;

        [KSPField(isPersistant = false, guiActive = false, guiActiveEditor = true)]
        public float curWingMass = 1;

        private float desiredMass;
        private float baseMass;

        [KSPField(guiName = "FARWingMassStrength", isPersistant = true, guiActiveEditor = true, guiActive = false),
         UI_FloatRange(maxValue = 4.0f, minValue = 0.05f, scene = UI_Scene.Editor, stepIncrement = 0.05f)]
        public float massMultiplier = 1.0f;

        public float oldMassMultiplier = -1f;

        // a panel of a hull's skin, not a foil (FARDebugValues.hydrodynamics): the water on it is the hull's (its
        // strips, its pressure; the air it encloses with the others its buoyancy), not this wing model's lift and drag
        // at the water's density. A wing panel can't tell the two apart: a rudder or a hydrofoil in the water and a
        // hull's bottom plate are the same part. Its lift and drag in the air are its wing model's still. Shown in the
        // editor only with hydrodynamics and the Show hull plate toggle option on (FARAeroPartModule.UpdateHullPlateToggle)
        [KSPField(guiName = "Water: hull plate", isPersistant = true, guiActiveEditor = false, guiActive = false),
         UI_Toggle(scene = UI_Scene.Editor)]
        public bool hullPlate;

        /// <summary>A hull plate with FAR's hydrodynamics on: the hull model's in the water, no foil.</summary>
        public bool IsHullPlate => hullPlate && FARDebugValues.hydrodynamics;

        // its load in the water over its joint's break force, smoothed (the aero failure check)
        private double waterStress;

        /// <summary>Its smoothed load in the water over its joint's break force (1: it tears off; tests).</summary>
        internal double WaterStress => waterStress;

        /// <summary>The wing's centroid its last forces were worked out at (world space; tests).</summary>
        internal Vector3d LastCentroid => CurWingCentroid;

        [KSPField(isPersistant = false)] public double MAC;

        public double MAC_actual;

        [KSPField(isPersistant = false)] public double e;

        [KSPField(isPersistant = false)] public int nonSideAttach; //This is for ailerons and the small ctrl surf

        [KSPField(isPersistant = false)] public double TaperRatio;

        [KSPField(isPersistant = false, guiActive = true, guiName = "FARWingStalled")]
        protected double stall;

        // Per-call mutable state (minStall, piARe, cosSweepAngle, effective_b_2,
        // effective_MAC, effective_AR, transformed_AR) lives in _scratch - see
        // WingScratch.cs for the full set.

        [KSPField(isPersistant = false)] public double b_2; //span

        public double b_2_actual; //span

        [KSPField(isPersistant = false)] public double MidChordSweep;

        /// <summary>
        ///     The vessel body model's critical Mach (VehicleAerodynamics.CriticalMach, set as it updates): where its pressure
        ///     drag, the area rule's with this wing's volume in it, starts rising to its sonic value. This wing's own drag
        ///     divergence (TransonicWaveDrag) hands over to it from there to Mach 1, by its rise (TransonicRise).
        /// </summary>
        public double BodyCriticalMach = 0.85;

        //thickness / chord: the meshes' depth normal to the wing over the root chord with the wings right behind it (a
        //control surface's), from UpdateThicknessRatio on the main thread
        private double thicknessRatio = DefaultThicknessRatio;
        //the thickness ratio of the section this panel is part of: the wing's ahead of it for a control surface behind its
        //panel (FARWingInteraction.SectionThicknessRatio), its own otherwise - the skin friction's form factor's
        private double sectionThicknessRatio = DefaultThicknessRatio;
        //the thickness ratio the wave drag takes (TransonicWaveDrag, SupersonicWaveDrag): the section's, a control
        //surface's own part of it the wing it is attached to's. A control surface is the back of its wing's section; its
        //own mesh is a stock slab as deep as the wing's (0.1875 m) on a short chord, 25 to 36 % thick, and wherever no wing
        //counted ahead of it (a shielded panel, the flow along its span) it drew that much wave drag (issue 203)
        private double waveThicknessRatio = DefaultThicknessRatio;
        private bool hasWingsDownstream;

        internal double ThicknessRatio => thicknessRatio;
        internal double SectionThicknessRatio => sectionThicknessRatio;
        private const double DefaultThicknessRatio = 0.1;

        //Korn's airfoil technology factor (0.87 a conventional section, 0.95 a supercritical one)
        private const double KornTechnologyFactor = 0.95;

        private double MidChordSweepSideways;

        private ArrowPointer liftArrow;
        private ArrowPointer dragArrow;

        private bool fieldsVisible;

        // ReSharper disable once NotAccessedField.Global -> unity
        [KSPField(isPersistant = false,
                  guiActive = false,
                  guiActiveEditor = false,
                  guiFormat = "F3",
                  guiUnits = "FARUnitKN")]
        public float dragForceWing;

        // ReSharper disable once NotAccessedField.Global -> unity
        [KSPField(isPersistant = false,
                  guiActive = false,
                  guiActiveEditor = false,
                  guiFormat = "F3",
                  guiUnits = "FARUnitKN")]
        public float liftForceWing;

        // rawLiftSlope/liftslope live on _scratch (per-call). zeroLiftCdIncrement is
        // setup-time geometry and stays here.
        protected double zeroLiftCdIncrement;

        private double refAreaChildren;

        public Vector3d AerodynamicCenter = Vector3d.zero;

        /// <summary>
        ///     Where the lift of the surface's own angle of attack acts: the aerodynamic centre without the shifts weighted
        ///     by the present lift (the flap interaction's and the stall's). A control surface's potential torque puts its
        ///     deflection's lift here (FARControllableSurface.GetPotentialTorque): at the present centre a rudder near
        ///     zero lift moved it by up to a chord with the sideslip, its yaw torque 40 % with it
        /// </summary>
        public Vector3d OwnLiftCenter = Vector3d.zero;

        private Vector3d CurWingCentroid = Vector3d.zero;
        private Vector3d ParallelInPlane = Vector3d.zero;
        private Vector3d perp = Vector3d.zero;
        private Vector3d liftDirection = Vector3d.zero;

        [KSPField(isPersistant = false)] public Vector3 rootMidChordOffsetFromOrig;

        // in local coordinates
        private Vector3d localWingCentroid = Vector3d.zero;
        private Vector3d sweepPerpLocal, sweepPerp2Local;

        private Vector3d ParallelInPlaneLocal = Vector3d.zero;

        private FARWingInteraction wingInteraction;
        internal FARWingInteraction WingInteraction => wingInteraction;
        // the aspect ratio the lift slope uses, and the panel's own (semispan over chord), as last computed
        internal double EffectiveAR => _scratch.effective_AR;
        internal double OwnAR => _scratch.transformed_AR;
        private FARAeroPartModule aeroModule;

        public short srfAttachNegative = 1;

        private FARWingAerodynamicModel parentWing;
        private bool updateMassNextFrame;
        [KSPField(isPersistant = true)] public float massOverride = float.MinValue;

        public float? MassOverride
        {
            get { return (massOverride > float.MinValue) ? massOverride : null; }
            set
            {
                Fields[nameof(curWingMass)].guiActiveEditor = value is not null;
                Fields[nameof(massMultiplier)].guiActiveEditor = value is not null;
                massOverride = value ?? float.MinValue;
            }
        }

        protected double ClIncrementFromRear;

        public double YmaxForce = double.MaxValue;
        public double XZmaxForce = double.MaxValue;

        public Vector3 worldSpaceForce;

        protected double NUFAR_areaExposedFactor;
        protected double NUFAR_totalExposedAreaFactor;
        // the less exposed face's area for the shielding: with FARDebugValues.wingSharedVoxels the voxels it shares with
        // parts on it that own them counted too (FARAeroPartModule.WingClaimedAreas), else NUFAR_areaExposedFactor
        protected double NUFAR_shieldExposedFactor;

        /// <summary>
        ///     The share of the panel's two faces the air reaches, from the voxels: its exposed top and bottom over twice its
        ///     area, at most 1 - the skin friction's. A root inside a fuselage or the underside over a nacelle has no flow of
        ///     its own (that part's surface takes the friction there). 1 until the voxels give it.
        /// </summary>
        internal double WettedFraction { get; private set; } = 1;

        // Per-call mutable state, thread-local so the parallel heatmap sweep can evaluate
        // independent (Mach, altitude) cells against the same wing module concurrently.
        // The single-threaded flight/editor paths transparently use the calling thread's
        // instance (the main thread), so behaviour there is unchanged.
        // One scratch per thread slot (see SimThreadContext). Indexing an array by a [ThreadStatic]
        // slot is far cheaper than ThreadLocal.Value under Mono, which dominated the parallel sweep.
        // Each slot is used by a single thread at a time, so the lazy create needs no synchronization.
        // A slot's scratch, once created, is never replaced or written by anything but the thread using the
        // slot, so every access during a solve returns the same object and nothing else changes it mid-solve.
        private readonly WingScratch[] _scratchSlots = new WingScratch[SimThreadContext.MaxSlots];

        internal WingScratch _scratch
        {
            get
            {
                int s = SimThreadContext.Slot;
                WingScratch sc = _scratchSlots[s];
                if (sc == null)
                {
                    sc = new WingScratch {rawAoAmax = rawAoAmax, transformed_AR = b_2_actual / MAC_actual};
                    _scratchSlots[s] = sc;
                }

                return sc;
            }
        }

        // Geometry changed: refresh the geometry-derived value in slot 0's scratch (flight and the serial
        // editor tabs), as the instance field was refreshed before. The rest (effective AR/MAC/span, stall)
        // persists across a geometry update as the instance fields did; dropping the scratch reset it and
        // made the first evaluation after a rebuild differ from the original code. Other slots are left alone:
        // another thread may be solving on one, and a solve sets transformed_AR (CalculateSubsonicLiftSlope)
        // before anything reads it, so the seed only matters to slot 0's first evaluation. Slots not yet
        // created seed from the geometry.
        private void ReseedScratch(double transformedAR)
        {
            WingScratch sc = _scratchSlots[0];
            if (sc != null)
                sc.transformed_AR = transformedAR;
        }

        // Snapshot of this part's transform, non-null only while a sweep is running. A sweep
        // worker's solve reads geometry from it (SweepGeom) instead of the Unity Transform,
        // which is main-thread-only; flight, the single-threaded tabs and the main thread's
        // own solves during a sweep read the live transform exactly as before. Also captures
        // the two other main-thread reads on the solve path (rigidbody mass and the physics
        // timestep).
        public FrozenPartTransform? SimGeom;
        private double simRbMass;
        private double simFixedDeltaTime;

        /// <summary>The sweep's frozen geometry on a sweep worker (SimThreadContext.InSweep), else none.</summary>
        internal FrozenPartTransform? SweepGeom
        {
            get { return SimThreadContext.InSweep ? SimGeom : null; }
        }

        private bool massScaleReady;
        public double FinalLiftSlope { get; private set; }

        public float GetModuleMass(float defaultMass, ModifierStagingSituation sit)
        {
            if (MassOverride is not null)
                return (float)MassOverride;
            if (massScaleReady)
                return desiredMass - baseMass;
            return 0;
        }

        public ModifierChangeWhen GetModuleMassChangeWhen()
        {
            return ModifierChangeWhen.FIXED;
        }

        // TweakScale's rescale (TweakScaleEvent)
        [KSPEvent]
        public void OnPartScaleChanged(BaseEventDetails data)
        {
            TweakScaleEvent.Handle(this, data, OnRescale);
        }

        // TweakScale Rescaled's Harmony transpiler finds this method by its name alone and rewrites the MassScale lookup
        // below by matching its instructions exactly. Keep the name unique (an overload makes the patch fail) and that
        // line as it is; Rescaled logs "Successfully patched ferram4.FARWingAerodynamicModel.OnRescale" when it matched
        public void OnRescale(float linearScale)
        {
            b_2_actual = linearScale * b_2;
            MAC_actual = linearScale * MAC;
            if (part.Modules.Contains("TweakScale"))
            {
                PartModule m = part.Modules["TweakScale"];
                float massScale = (float)m.Fields.GetValue("MassScale");
                baseMass = part.partInfo.partPrefab.mass + part.partInfo.partPrefab.mass * (massScale - 1);
                FARLogger.Info("TweakScale massScale for FAR usage: " + massScale);
            }

            massScaleReady = false;

            StartInitialization();
        }

        public void NUFAR_ClearExposedAreaFactor()
        {
            NUFAR_areaExposedFactor = 0;
            NUFAR_totalExposedAreaFactor = 0;
            NUFAR_shieldExposedFactor = 0;
        }

        public void NUFAR_CalculateExposedAreaFactor()
        {
            FARAeroPartModule a = part.FindModuleImplementingFast<FARAeroPartModule>();

            NUFAR_areaExposedFactor = Math.Min(a.ProjectedAreas.kN, a.ProjectedAreas.kP);
            NUFAR_totalExposedAreaFactor = Math.Max(a.ProjectedAreas.kN, a.ProjectedAreas.kP);
            FARAeroPartModule.ProjectedArea claimed = a.WingClaimedAreas;
            NUFAR_shieldExposedFactor = FARDebugValues.wingSharedVoxels
                                            ? Math.Min(a.ProjectedAreas.kN + claimed.kN, a.ProjectedAreas.kP + claimed.kP)
                                            : NUFAR_areaExposedFactor;
        }

        public void NUFAR_SetExposedAreaFactor()
        {
            List<Part> counterparts = part.symmetryCounterparts;
            double counterpartsCount = 1;
            double sum = NUFAR_areaExposedFactor;
            double totalExposedSum = NUFAR_totalExposedAreaFactor;
            double shieldSum = NUFAR_shieldExposedFactor;

            foreach (Part p in counterparts)
            {
                if (p == null)
                    continue;
                FARWingAerodynamicModel model = this is FARControllableSurface
                                                    ? p.FindModuleImplementingFast<FARControllableSurface>()
                                                    : p.FindModuleImplementingFast<FARWingAerodynamicModel>();

                ++counterpartsCount;
                sum += model.NUFAR_areaExposedFactor;
                totalExposedSum += model.NUFAR_totalExposedAreaFactor;
                shieldSum += model.NUFAR_shieldExposedFactor;
            }

            double tmp = 1 / counterpartsCount;
            sum *= tmp;
            totalExposedSum *= tmp;
            shieldSum *= tmp;

            NUFAR_areaExposedFactor = sum;
            NUFAR_totalExposedAreaFactor = totalExposedSum;
            NUFAR_shieldExposedFactor = shieldSum;

            foreach (Part p in counterparts)
            {
                if (p == null)
                    continue;
                FARWingAerodynamicModel model = this is FARControllableSurface
                                                    ? p.FindModuleImplementingFast<FARControllableSurface>()
                                                    : p.FindModuleImplementingFast<FARWingAerodynamicModel>();

                model.NUFAR_areaExposedFactor = sum;
                model.NUFAR_totalExposedAreaFactor = totalExposedSum;
                model.NUFAR_shieldExposedFactor = shieldSum;
            }
        }

        public void NUFAR_UpdateShieldingStateFromAreaFactor()
        {
            isShielded = NUFAR_shieldExposedFactor < 0.1 * S;
            double faces = NUFAR_areaExposedFactor + NUFAR_totalExposedAreaFactor;
            WettedFraction = faces > 0 && S > 0 ? Math.Min(faces / (2 * S), 1) : 1;
            FARWingInteraction.InvalidateWingGroups(part);
        }

        /// <summary>
        ///     Whether the voxels find this panel covered by other parts: shielded, for a control surface at rest (a
        ///     deflected one comes out of the cover, see FARControllableSurface.CheckShielded). Changes only with the voxels
        /// </summary>
        internal bool ShieldedAtRest => NUFAR_shieldExposedFactor < 0.1 * S;

        public double GetStall()
        {
            return _scratch.stall;
        }

        /// <summary>
        /// Puts this wing's scratch on the calling thread's slot (a prediction's) back to the fixed starting state, so
        /// nothing a previous prediction or the flight left is carried into this one.
        /// </summary>
        internal virtual void BeginPredictionState()
        {
            int s = SimThreadContext.Slot;
            WingScratch sc = _scratchSlots[s];
            if (sc == null)
                _scratchSlots[s] = sc = new WingScratch();
            sc.Reset(b_2_actual / MAC_actual);
            wingInteraction?.BeginPredictionState();
        }

        /// <summary>
        /// The live state the solve reads from the part and the game, captured on the main thread with a vessel
        /// snapshot so a snapshot prediction can run on any thread.
        /// </summary>
        internal struct SnapshotState
        {
            public FrozenPartTransform Geom;
            public double RbMass;
            public double FixedDeltaTime;
            public bool Shielded;
            public double SubmergedPortion;
            public double SubmergedLiftScalar;
            public double SubmergedDragScalar;
            public ControlSurfaceScratch Control;
        }

        /// <summary>Captures what the solve reads live from this wing's part. Main thread.</summary>
        internal virtual SnapshotState CaptureSnapshotState()
        {
            // the wing group a prediction off the main thread takes its aspect ratio from
            wingInteraction?.ResolveWingGroup();
            return new SnapshotState
            {
                Geom = new FrozenPartTransform(part_transform),
                RbMass = part.rb != null ? part.rb.mass : FARAeroUtil.EditorRigidbodyMass(part),
                FixedDeltaTime = TimeWarp.fixedDeltaTime,
                Shielded = isShielded,
                SubmergedPortion = part.submergedPortion,
                SubmergedLiftScalar = part.submergedLiftScalar,
                SubmergedDragScalar = part.submergedDragScalar
            };
        }

        /// <summary>
        /// Puts captured state on the calling thread's slot for the snapshot prediction with this stamp, after
        /// <see cref="BeginPredictionState" />.
        /// </summary>
        internal virtual void InstallSnapshotState(in SnapshotState state, long stamp)
        {
            WingScratch sc = _scratch;
            sc.CapturedGeom = state.Geom;
            sc.CapturedRbMass = state.RbMass;
            sc.CapturedFixedDeltaTime = state.FixedDeltaTime;
            sc.CapturedShielded = state.Shielded;
            sc.CapturedSubmergedPortion = state.SubmergedPortion;
            sc.CapturedSubmergedLiftScalar = state.SubmergedLiftScalar;
            sc.CapturedSubmergedDragScalar = state.SubmergedDragScalar;
            sc.CaptureStamp = stamp;
        }

        /// <summary>This slot's scratch, and whether it holds the state captured for the current snapshot prediction.</summary>
        private bool SnapshotInstalled(out WingScratch sc)
        {
            long stamp = SimThreadContext.SnapshotStamp;
            if (stamp == 0)
            {
                sc = null;
                return false;
            }

            sc = _scratch;
            return sc.CaptureStamp == stamp;
        }

        /// <summary>
        /// The geometry the solve reads: the snapshot's inside a snapshot prediction, the sweep's frozen copy during a
        /// parallel sweep, else none (the live transform).
        /// </summary>
        internal FrozenPartTransform? SolveGeom
        {
            get
            {
                if (SimThreadContext.LiveOnly)
                    return null;
                return SnapshotInstalled(out WingScratch sc) ? sc.CapturedGeom : SweepGeom;
            }
        }

        /// <summary>The wing's forward (normal) direction as the solve sees it.</summary>
        internal Vector3 SolveForward
        {
            get
            {
                if (SimThreadContext.LiveOnly)
                    return transform.forward;
                FrozenPartTransform? g = SolveGeom;
                return g.HasValue ? g.Value.Forward : transform.forward;
            }
        }

        /// <summary>
        /// Inside a snapshot prediction, whether this wing was captured with the snapshot: a wing that was not (it
        /// was destroyed, or added since) is left out, as the flight leaves out a destroyed neighbour.
        /// </summary>
        internal bool CapturedForSolve
        {
            get { return SnapshotInstalled(out WingScratch _); }
        }

        /// <summary>This slot's lift and drag coefficients and stall, for a prediction's convergence check.</summary>
        internal void GetPredictionState(out double cl, out double cd, out double stallFraction)
        {
            WingScratch sc = _scratch;
            cl = sc.Cl;
            cd = sc.Cd;
            stallFraction = sc.stall;
        }

        /// <summary>
        /// Shielded state as the solve should see it. Plain wings use the (sweep-invariant) instance
        /// field; control surfaces override this to read the per-thread value, since they rewrite
        /// shielded state from their deflection every trim step and the instance field would race.
        /// </summary>
        public virtual bool GetShielded()
        {
            return SnapshotInstalled(out WingScratch sc) ? sc.CapturedShielded : isShielded;
        }

        public double GetRawAoAmax()
        {
            return _scratch.rawAoAmax;
        }

        public double GetCdInduced()
        {
            return _scratch.CdInduced;
        }

        public double GetCdProfile()
        {
            return _scratch.CdProfile;
        }

        // Editor velocity comes from the thread-local scratch so that a neighbour wing read
        // during the parallel sweep (FARWingInteraction) sees the value from the calling
        // thread's cell, not whichever thread last touched the shared instance field.
        public override Vector3d GetVelocity()
        {
            if (!HighLogic.LoadedSceneIsFlight)
                return _scratch.velocityEditor;
            return base.GetVelocity();
        }

        // The CoL marker path sets the velocity on every module before evaluating any of them, so the
        // upstream-wing reads in FARWingInteraction see it; that has to land in the scratch GetVelocity reads.
        public override void SetEditorVelocity(Vector3d vel)
        {
            if (SimThreadContext.Slot == 0)
                base.SetEditorVelocity(vel);
            _scratch.velocityEditor = vel;
        }

        /// <summary>
        /// Snapshots the Unity reads on the editor solve path (the part transform, rigidbody mass and
        /// physics timestep) into plain data so the sweep can run on worker threads. Must be called on
        /// the main thread. Pass false to release the snapshot when the sweep ends, restoring the live
        /// transform path used by flight and the single-threaded tabs.
        /// </summary>
        public virtual void SetSimGeometry(bool capture)
        {
            if (!capture)
            {
                SimGeom = null;
                return;
            }

            SimGeom = new FrozenPartTransform(part_transform);
            // no rigidbody in the editor: the mass its rigidbody will have in flight
            simRbMass = part.rb != null ? part.rb.mass : FARAeroUtil.EditorRigidbodyMass(part);
            simFixedDeltaTime = TimeWarp.fixedDeltaTime;
            // the wing group the sweep's workers take their aspect ratio from
            wingInteraction?.ResolveWingGroup();
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public double GetCl()
        // {
        //     double ClUpwards = 1;
        //     if (HighLogic.LoadedSceneIsFlight)
        //         ClUpwards = Vector3.Dot(liftDirection, -vessel.vesselTransform.forward);
        //     ClUpwards *= Cl;

        //     return ClUpwards;
        // }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public double GetCd()
        // {
        //     return Cd;
        // }

        public Vector3d GetAerodynamicCenter()
        {
            return _scratch.AerodynamicCenter;
        }

        public double GetMAC()
        {
            return _scratch.effective_MAC;
        }

        public double Getb_2()
        {
            return _scratch.effective_b_2;
        }

        public Vector3d GetLiftDirection()
        {
            return liftDirection;
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // public double GetRawLiftSlope()
        // {
        //     return _scratch.rawLiftSlope;
        // }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // public double GetCosSweepAngle()
        // {
        //     return _scratch.cosSweepAngle;
        // }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // public double GetCd0()
        // {
        //     return _scratch.zeroLiftCdIncrement;
        // }

        /// <summary>
        /// Editor-side force evaluation.
        /// </summary>
        /// <param name="skinFrictionOverride">
        /// Skin friction coefficient to use instead of the editor's default constant. Outside
        /// flight, DoCalculateForces cannot derive skin friction itself: the editor sim passes a
        /// unit velocity vector (so that q works out to exactly 1 and forces come out as
        /// coefficients), which makes the Reynolds number meaningless. It therefore falls back to a
        /// fixed 0.005, which is roughly double the true value at sea-level Reynolds numbers and
        /// below it at low ones. Callers that know the real flight condition being simulated can
        /// supply the correct value here; passing null preserves the historical behaviour.
        /// </param>
        public Vector3d ComputeForceEditor(
            Vector3d velocityVector,
            double M,
            double density,
            double? skinFrictionOverride = null
        )
        {
            _scratch.velocityEditor = velocityVector;
            if (SimThreadContext.Slot == 0)
            {
                velocityEditor = velocityVector;
                rho = density;
            }

            double AoA = CalculateAoA(velocityVector);
            return CalculateForces(velocityVector, M, AoA, density, true, skinFrictionOverride);
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // public void ComputeClCdEditor(Vector3d velocityVector, double M, double density)
        // {
        //     _scratch.velocityEditor = velocityVector;
        //     if (SimThreadContext.Slot == 0)
        //     {
        //         velocityEditor = velocityVector;
        //         rho = density;
        //     }

        //     double AoA = CalculateAoA(velocityVector);
        //     CalculateForces(velocityVector, M, AoA, density);
        // }

        protected override void ResetCenterOfLift()
        {
            _scratch.stall = 0;
            if (SimThreadContext.Slot != 0)
                return;
            rho = 1;
            stall = 0;
        }

        public override Vector3d PrecomputeCenterOfLift(
            Vector3d velocity,
            double MachNumber,
            double density,
            FARCenterQuery center
        )
        {
            if (!PredictionForce(velocity, MachNumber, density, out Vector3d force, out Vector3d at))
                return Vector3.zero;
            center.AddForce(at, force);
            return force;
        }

        /// <summary>
        /// The force on the calling thread's slot and the point PrecomputeCenterOfLift adds it at (the slot's own
        /// aerodynamic center: the instance field is the flight's, slot 0, and a prediction does not write it). False,
        /// and nothing to add, when the force could not be taken.
        /// </summary>
        internal bool PredictionForce(Vector3d velocity, double machNumber, double density, out Vector3d force, out Vector3d at)
        {
            try
            {
                double AoA = CalculateAoA(velocity);
                force = CalculateForces(velocity, machNumber, AoA, density, double.PositiveInfinity, false);
                at = _scratch.AerodynamicCenter;
                return true;
            }
            catch
            {
                //FIX ME!!!
                //Yell at KSP devs so that I don't have to engage in bad code practice
                force = at = Vector3d.zero;
                return false;
            }
        }

        /// <summary>The number of values <see cref="PredictionState" /> writes.</summary>
        internal virtual int PredictionStateLength =>
            WingScratch.StateLength + (wingInteraction != null ? WingInteractionScratch.StateLength : 0);

        /// <summary>
        /// The wing's state on the calling thread's slot, everything a later force call (its own or a neighbour's) can
        /// read, into buf from k on, or with load, set from there: a flight prediction compares it pass to pass
        /// (FARVesselAero.SimulateWings). Returns the index after the last value.
        /// </summary>
        internal virtual int PredictionState(double[] buf, int k, bool load)
        {
            k = _scratch.State(buf, k, load);
            return wingInteraction != null ? wingInteraction._scratch.State(buf, k, load) : k;
        }

        /// <summary>
        /// The wings whose state on the slot this one's force call reads (its neighbours and the wing whose downwash it
        /// takes), added to into; nothing without interactions.
        /// </summary>
        internal void AddStateSources(List<FARWingAerodynamicModel> into) => wingInteraction?.AddStateSources(into);


        public void EditorClClear(bool reset_stall)
        {
            _scratch.Cl = 0;
            _scratch.Cd = 0;
            if (reset_stall)
                _scratch.stall = 0;
            if (SimThreadContext.Slot != 0)
                return;
            Cl = Cd = 0;
            if (reset_stall)
                stall = 0;
        }

        private void PrecomputeCentroid()
        {
            Vector3d WC = rootMidChordOffsetFromOrig;
            if (nonSideAttach <= 0)
                WC += -b_2_actual /
                      3 *
                      (1 + TaperRatio * 2) /
                      (1 + TaperRatio) *
                      (Vector3d.right * srfAttachNegative +
                       Vector3d.up * Math.Tan(MidChordSweep * FARMathUtil.deg2rad));
            else
                WC += -MAC_actual * 0.7 * Vector3d.up;

            localWingCentroid = WC;
        }

        /// <summary>A point and a direction (world) in the frame WingCentroid's offset is in: main thread</summary>
        internal Vector3 LocalOfPoint(Vector3 world) => part_transform.InverseTransformDirection(world - part.partTransform.position);

        internal Vector3 LocalOfDirection(Vector3 world) => part_transform.InverseTransformDirection(world);

        // and back, as WingCentroid takes its offset
        private Vector3 PointOfLocal(Vector3 local)
        {
            if (!SimThreadContext.LiveOnly)
            {
                FrozenPartTransform? g = SolveGeom;
                if (g.HasValue)
                    return g.Value.TransformDirection(local) + g.Value.Position;
            }

            return part_transform.TransformDirection(local) + part.partTransform.position;
        }

        private Vector3 DirectionOfLocal(Vector3 local)
        {
            if (!SimThreadContext.LiveOnly)
            {
                FrozenPartTransform? g = SolveGeom;
                if (g.HasValue)
                    return g.Value.TransformDirection(local);
            }

            return part_transform.TransformDirection(local);
        }

        public Vector3 WingCentroid()
        {
            if (SimThreadContext.LiveOnly)
                return part_transform.TransformDirection(localWingCentroid) + part.partTransform.position;
            FrozenPartTransform? g = SolveGeom;
            if (g.HasValue)
                return g.Value.TransformDirection(localWingCentroid) + g.Value.Position;
            return part_transform.TransformDirection(localWingCentroid) + part.partTransform.position;
        }

        /// <summary>
        ///     The corners of this panel's planform as FAR models it (world), in order around it: root leading edge, root
        ///     trailing edge, tip trailing edge, tip leading edge
        /// </summary>
        internal void PlanformCorners(Vector3[] corners)
        {
            Vector3d rootMid = rootMidChordOffsetFromOrig;
            Vector3d tipMid;
            double rootChord, tipChord;
            if (nonSideAttach <= 0)
            {
                // MAC_actual is the mean chord (S = b_2 MAC): rootChord (1 + taper) / 2
                double taper = TaperRatio;
                rootChord = 2 * MAC_actual / (1 + taper);
                tipChord = rootChord * taper;
                tipMid = rootMid -
                         b_2_actual *
                         (Vector3d.right * srfAttachNegative + Vector3d.up * Math.Tan(MidChordSweep * FARMathUtil.deg2rad));
            }
            else
            {
                // a control surface hung from its leading edge, centered on its centroid
                Vector3d centroid = rootMid - MAC_actual * 0.7 * Vector3d.up;
                rootMid = centroid + 0.5 * b_2_actual * Vector3d.right;
                tipMid = centroid - 0.5 * b_2_actual * Vector3d.right;
                rootChord = tipChord = MAC_actual;
            }

            Vector3 origin = part.partTransform.position;
            corners[0] = origin + part_transform.TransformDirection(rootMid + 0.5 * rootChord * Vector3d.up);
            corners[1] = origin + part_transform.TransformDirection(rootMid - 0.5 * rootChord * Vector3d.up);
            corners[2] = origin + part_transform.TransformDirection(tipMid - 0.5 * tipChord * Vector3d.up);
            corners[3] = origin + part_transform.TransformDirection(tipMid + 0.5 * tipChord * Vector3d.up);
        }

        private Vector3d CalculateAerodynamicCenter(double MachNumber, double AoA, Vector3d WC)
        {
            Vector3d AC_offset = Vector3d.zero;
            if (nonSideAttach <= 0 && FARDebugValues.datcomAerodynamicCenter)
            {
                // DATCOM's wing-alone centre for the whole wing's planform, as a fraction of this panel's chord ahead of
                // its centroid (mid-chord)
                double tmp = Math.Cos(AoA);
                double f = DatcomCenterFraction(MachNumber);
                AC_offset = _scratch.effective_MAC * (0.5 - f) * tmp * tmp * _scratch.ParallelInPlane;
                // the share of the lift that is the body strip's between the wing's roots (BodyLiftFactor) at the strip's
                // own centre (the root's chord, midway in to the center), not this panel's: a swept wing's exposed
                // panels' centre lies well aft of the strip's
                FARWingInteraction.StripSource strip = wingInteraction?.StripFrom();
                if (strip != null)
                {
                    Vector3d le = PointOfLocal(strip.LeadingEdge), fwd = DirectionOfLocal(strip.Forward);
                    // subsonic the strip as a wing of the root's chord, its centre the wing's fraction of it; supersonic
                    // DATCOM's carry-over centre (Figure 4.3.2.2-37A), faired in from Mach 1 to 1.2
                    double behind = 0.5 - (0.5 - f) * tmp * tmp;
                    if (MachNumber > 1)
                    {
                        // the chart read at beta 0.98 whatever the Mach, as Digital DATCOM reads it (its BETA=.98 before
                        // the look-up)
                        const double beta = 0.98;
                        double carry = WingAerodynamicCenter.CarryoverCenterFraction(beta * strip.BodyWidth / strip.Chord,
                                                                                    beta / Math.Max(strip.TanLE, 1e-3));
                        behind += Math.Min((MachNumber - 1) / 0.2, 1) * (carry - behind);
                    }

                    Vector3d stripCentre = le - fwd * (strip.Chord * behind);
                    // the share the lift carries onto the body: the strip's, or with the supersonic wing-body interference
                    // what it carries past Mach 0.8 (CarryShare: supersonic the panels' lift has no strip without it)
                    double share = CarryShare(MachNumber, AoA, strip.Share);
                    if (double.IsNaN(share))
                        share = strip.Share;
                    AC_offset += share * (stripCentre - (WC + AC_offset));
                }
            }
            else if (nonSideAttach <= 0)
            {
                double tmp = Math.Cos(AoA);
                tmp *= tmp;
                if (MachNumber < 0.85)
                {
                    AC_offset = _scratch.effective_MAC * 0.25 * _scratch.ParallelInPlane;
                }
                else if (MachNumber > 1.4)
                {
                    AC_offset = _scratch.effective_MAC * 0.10 * _scratch.ParallelInPlane;
                }
                else if (MachNumber >= 1)
                {
                    AC_offset = _scratch.effective_MAC * (-0.375 * MachNumber + 0.625) * _scratch.ParallelInPlane;
                }
                //This is for the transonic instability, which is lessened for highly swept wings
                else
                {
                    double sweepFactor = _scratch.cosSweepAngle * _scratch.cosSweepAngle * tmp;
                    if (MachNumber < 0.9)
                        AC_offset = _scratch.effective_MAC * ((MachNumber - 0.85) * 2 * sweepFactor + 0.25) * _scratch.ParallelInPlane;
                    else
                        AC_offset = _scratch.effective_MAC * ((1 - MachNumber) * sweepFactor + 0.25) * _scratch.ParallelInPlane;
                }

                AC_offset *= tmp;
            }

            // the panels in line along the flow (a wing and the control surface on its trailing edge) lift as one section:
            // its centre the same fraction f of their chord together, f the share of this panel's own chord its centre
            // above is behind its leading edge (DATCOM's, or 0.5 less FAR's forward offset). From this panel's centre
            // that is chordAhead (1 - f) - f chordBehind forward: a trailing-edge flap's moves up by (1 - f) of the wing's
            // chord, the wing's back by f of the flap's
            _scratch.CombinedChordShift = 0;
            if (nonSideAttach <= 0 && FARDebugValues.combinedChordCenter && wingInteraction != null && _scratch.effective_MAC > 0)
            {
                double tmp = Math.Cos(AoA);
                tmp *= tmp;
                double f = 0.5 - Vector3d.Dot(AC_offset, _scratch.ParallelInPlane) / (_scratch.effective_MAC * Math.Max(tmp, 1e-6));
                wingInteraction.ChordsInLine(_scratch.ParallelInPlaneLocal.y, out double ahead, out double behind);
                if (ahead > 0 || behind > 0)
                {
                    _scratch.CombinedChordShift = (ahead * (1 - f) - f * behind) * tmp;
                    AC_offset += _scratch.CombinedChordShift * _scratch.ParallelInPlane;
                }
            }

            WC += AC_offset;

            return WC; //WC updated to AC
        }

        /// <summary>
        ///     The aerodynamic centre behind the MAC's leading edge (a fraction of it) DATCOM gives the wing this panel is part
        ///     of at the Mach: that wing's aspect ratio, leading-edge sweep and taper (FARWingInteraction.GroupPlanform), or
        ///     the panel's own when it is a wing of its own
        /// </summary>
        private double DatcomCenterFraction(double machNumber)
        {
            double ar = _scratch.effective_AR, tanLE, taper;
            if (wingInteraction == null || !wingInteraction.GroupPlanform(out tanLE, out taper))
            {
                taper = TaperRatio > 1 ? 1 / TaperRatio : TaperRatio;
                double tanMid = Math.Abs(Math.Tan(MidChordSweep * FARMathUtil.deg2rad));
                tanLE = tanMid + 2 / Math.Max(ar, 0.25) * (1 - taper) / (1 + taper);
            }

            return WingAerodynamicCenter.FractionOfMac(machNumber, ar, tanLE, taper, thicknessRatio);
        }

        public override void Initialization()
        {
            base.Initialization();
            if (b_2_actual.NearlyEqual(0))
            {
                b_2_actual = b_2;
                MAC_actual = MAC;
            }

            if (baseMass <= 0)
                //part.prefabMass is apparently not set until the end of part.Start(), which runs after Start() for PartModules
                baseMass = part.partInfo.partPrefab.mass;

            StartInitialization();
            if (HighLogic.LoadedSceneIsEditor)
            {
                part.OnEditorAttach += OnWingAttach;
                part.OnEditorDetach += OnWingDetach;
            }


            OnVesselPartsChange += UpdateThisWingInteractions;
            if (MassOverride is not null)
            {
                Fields[nameof(curWingMass)].guiActiveEditor = false;
                Fields[nameof(massMultiplier)].guiActiveEditor = false;
            }
        }

        private long geometryVersion;

        /// <summary>
        /// Changes whenever something a prediction reads from this wing is rebuilt on the main thread (its geometry,
        /// its neighbour lists and exposures): bumped before and after each rebuild, so a snapshot prediction that
        /// overlaps one sees it changed. Any thread.
        /// </summary>
        internal long GeometryVersion => Interlocked.Read(ref geometryVersion);

        /// <summary>Marks a rebuild of wing state predictions read (see <see cref="GeometryVersion"/>). Main thread.</summary>
        internal void BumpGeometryVersion()
        {
            Interlocked.Increment(ref geometryVersion);
        }

        public void StartInitialization()
        {
            // One bump pair around the whole rebuild: between the geometry's and the neighbours' own pairs, a new
            // interaction with empty neighbour lists replaces the old one, and a snapshot prediction running in that
            // gap alone would see no version change.
            BumpGeometryVersion();
            try
            {
                MathAndFunctionInitialization();
                aeroModule = part.GetComponent<FARAeroPartModule>();

                if (aeroModule == null)
                    FARLogger.Error("Could not find FARAeroPartModule on same part as FARWingAerodynamicModel!");

                OnWingAttach();
                massScaleReady = true;
                wingInteraction = new FARWingInteraction(this, part, rootMidChordOffsetFromOrig, srfAttachNegative);
                UpdateThisWingInteractions();
            }
            finally
            {
                BumpGeometryVersion();
            }
        }

        public void MathAndFunctionInitialization()
        {
            BumpGeometryVersion();
            try
            {
                MathAndFunctionInitializationCore();
            }
            finally
            {
                BumpGeometryVersion();
            }
        }

        private void MathAndFunctionInitializationCore()
        {
            S = b_2_actual * MAC_actual;

            if (part.srfAttachNode.originalOrientation.x < 0)
                srfAttachNegative = -1;

            double transformedAR = b_2_actual / MAC_actual;
            ReseedScratch(transformedAR);

            MidChordSweepSideways = (1 - TaperRatio) / (1 + TaperRatio);

            MidChordSweepSideways =
                (Math.PI * 0.5 -
                 Math.Atan(Math.Tan(MidChordSweep * FARMathUtil.deg2rad) +
                           MidChordSweepSideways * 4 / transformedAR)) *
                MidChordSweepSideways *
                0.5;

            double sweepHalfChord = MidChordSweep * FARMathUtil.deg2rad;

            //Vector perpendicular to midChord line
            sweepPerpLocal = Vector3d.up * Math.Cos(sweepHalfChord) +
                             Vector3d.right * Math.Sin(sweepHalfChord) * srfAttachNegative;
            //Vector perpendicular to midChord line2
            sweepPerp2Local = Vector3d.up * Math.Sin(MidChordSweepSideways) -
                              Vector3d.right * Math.Cos(MidChordSweepSideways) * srfAttachNegative;

            PrecomputeCentroid();

            if (!FARDebugValues.allowStructuralFailures)
                return;
            foreach (FARPartStressTemplate temp in FARAeroStress.StressTemplates)
                if (temp.Name == "wingStress")
                {
                    FARPartStressTemplate template = temp;

                    YmaxForce = template.YMaxStress; //in MPa
                    YmaxForce *= S;

                    XZmaxForce = template.XZMaxStress;
                    XZmaxForce *= S;
                    break;
                }

            double maxForceMult = Math.Pow(massMultiplier, FARAeroUtil.massStressPower);
            YmaxForce *= maxForceMult;
            XZmaxForce *= maxForceMult;
        }

        public void EditorUpdateWingInteractions()
        {
            // the editor's parts as they are now, not the list this wing took when it last looked
            UpdateShipPartsList();
            UpdateThisWingInteractions();
        }

        public void UpdateThisWingInteractions()
        {
            BumpGeometryVersion();
            try
            {
                if (VesselPartList == null)
                    VesselPartList = GetShipPartList();
                if (wingInteraction == null)
                    wingInteraction = new FARWingInteraction(this, part, rootMidChordOffsetFromOrig, srfAttachNegative);

                wingInteraction.UpdateWingInteraction(VesselPartList, nonSideAttach == 1);
                UpdateThicknessRatio();
            }
            finally
            {
                BumpGeometryVersion();
            }
        }

        /// <summary>
        ///     The wing's thickness ratio for its drag divergence: its meshes' depth along the part's normal (z) over the root
        ///     chord, the wings right behind it (a control surface) counted in the chord as the one section they make. With
        ///     the old-model fixes a control surface's movable section is measured at rest (as the planform is,
        ///     FARControllableSurface.RestTransform): measured deflected, its depth took in chord x sin(deflection) - an
        ///     F-104's all-moving tailplanes, remeasured at 11.8 deg when its gear retracted, flew 24 % thick, their wave
        ///     drag 15 times the tails' own at Mach 1.1.
        /// </summary>
        private void UpdateThicknessRatio()
        {
            double lo = double.MaxValue, hi = double.MinValue;
            Transform frame = part_transform != null ? part_transform : part.partTransform;
            Transform section = null;
            Matrix4x4 toRest = Matrix4x4.identity;
            bool atRest = FARDebugValues.modelFixes && this is FARControllableSurface surface &&
                          surface.RestTransform(out section, out toRest);
            foreach (MeshFilter mf in part.FindModelComponents<MeshFilter>())
            {
                Mesh mesh = mf.sharedMesh;
                if (mesh is null)
                    continue;
                Matrix4x4 meshToWorld = mf.transform.localToWorldMatrix;
                if (atRest && mf.transform.IsChildOf(section))
                    meshToWorld = toRest * meshToWorld;
                Matrix4x4 toWing = frame.worldToLocalMatrix * meshToWorld;
                Bounds b = mesh.bounds;
                for (int k = 0; k < 8; k++)
                {
                    Vector3 corner = b.center + Vector3.Scale(b.extents,
                                                              new Vector3((k & 1) == 0 ? -1 : 1,
                                                                          (k & 2) == 0 ? -1 : 1,
                                                                          (k & 4) == 0 ? -1 : 1));
                    double z = toWing.MultiplyPoint3x4(corner).z;
                    lo = Math.Min(lo, z);
                    hi = Math.Max(hi, z);
                }
            }

            double downstream = wingInteraction?.DownstreamChord() ?? 0;
            hasWingsDownstream = downstream > 0.05 * MAC_actual;
            double rootChord = 2 * MAC_actual / (1 + TaperRatio) * (1 + downstream / Math.Max(MAC_actual, 1e-3));
            thicknessRatio = hi > lo && rootChord > 0
                                 ? ((hi - lo) / rootChord).Clamp(0.01, 0.3)
                                 : DefaultThicknessRatio;
            chordWithDownstream = 1 + downstream / Math.Max(MAC_actual, 1e-3);

            //this one's section, and the ones behind it, which take theirs from this one
            UpdateSectionThicknessRatio();
            List<FARWingAerodynamicModel> behind = wingInteraction?.DownstreamWings;
            if (behind != null)
                foreach (FARWingAerodynamicModel w in behind)
                    w?.UpdateSectionThicknessRatio();
            //and the control surfaces attached to it, whose own part of the section is this wing's
            foreach (Part child in part.children)
                if (child != null && child.FindModuleImplementing<FARControllableSurface>() is FARControllableSurface c)
                    ((FARWingAerodynamicModel)c).UpdateSectionThicknessRatio();
        }

        private void UpdateSectionThicknessRatio()
        {
            sectionThicknessRatio = wingInteraction?.SectionThicknessRatio(thicknessRatio) ?? thicknessRatio;
            double own = thicknessRatio;
            if (this is FARControllableSurface && part.parent != null &&
                part.parent.FindModuleImplementing<FARWingAerodynamicModel>() is FARWingAerodynamicModel wing &&
                !(wing is FARControllableSurface))
                own = Math.Min(own, wing.thicknessRatio);
            waveThicknessRatio = this is FARControllableSurface ? wingInteraction?.SectionThicknessRatio(own) ?? own : thicknessRatio;
        }

        /// <summary>
        ///     The skin friction's form factor, its rise over a flat plate's from the section's thickness (the speed-up
        ///     over it and the pressure drag of its boundary layer): Torenbeek's 1 + 2.7 t/c + 100 (t/c)^4 (1.31 at 11 %,
        ///     1.08 at 3 %) subsonic. Supersonic the thickness's pressure drag is wave drag, the body model's (the wing is
        ///     voxelized with the vessel): 1 from Mach 1.2, blended from Mach 1.
        /// </summary>
        internal static double FormFactor(double thicknessRatio, double machNumber)
        {
            double tc = thicknessRatio.Clamp(0, 0.3);
            double subsonic = 1 + 2.7 * tc + 100 * tc * tc * tc * tc;
            double supersonic = ((machNumber - 1) / 0.2).Clamp(0, 1);
            return subsonic + (1 - subsonic) * supersonic;
        }

        //the section's chord (this wing's and the ones behind it) over this wing's own
        private double chordWithDownstream = 1;

        /// <summary>
        ///     The wing's own drag divergence below Mach 1: Korn's equation for the drag divergence Mach (its half-chord sweep,
        ///     thickness ratio and lift), Lock's law above the critical Mach (20 (M - Mcrit)^4, Mcrit = Mdd - (0.1 / 80)^1/3,
        ///     0.002 at Mdd) up to DATCOM 4.1.5.1's transonic peak (0.025 cos^2.5 sweep at 10 % thick, by transonic similarity
        ///     (t/c)^5/3). It hands over to the body model's area-rule wave drag (with this wing's volume in it) as that
        ///     rises from its critical Mach to its sonic value, and is gone by Mach 1. A control surface behind a panel is that
        ///     panel's section: the panel carries the section's (by its chord over its own), the surface none.
        /// </summary>
        /// <summary>
        ///     The panel inside the voxel model's surface (less than a tenth of its area exposed: the geometric test
        ///     shielding is from, a control surface's at any deflection): its volume is the body's, in the area rule's
        ///     wave drag, and it has none of its own. A stock control surface used as a fuselage panel otherwise drew an
        ///     isolated 19 % thick wing's (issue 203)
        /// </summary>
        private bool Buried => NUFAR_areaExposedFactor < 0.1 * S && !NUFAR_totalExposedAreaFactor.NearlyEqual(0);

        private double TransonicWaveDrag(double M, double cl)
        {
            if (M >= 1)
                return 0;
            if (wingInteraction != null && wingInteraction.HasWingsUpstream && wingInteraction.EffectiveUpstreamInfluence > 0.5)
                return 0;
            if (Buried)
                return 0;
            double cosSweep = Math.Max(_scratch.cosSweepAngle, 0.1);
            double cos2 = cosSweep * cosSweep;
            double dragDivergenceMach = KornTechnologyFactor / cosSweep - waveThicknessRatio / cos2 - cl / (10 * cos2 * cosSweep);
            double criticalMach = dragDivergenceMach - 0.10772173450159418;
            if (M <= criticalMach)
                return 0;
            double x = M - criticalMach;
            x *= x;
            double cd = 20 * x * x;
            double peak = 0.025 * Math.Pow(cosSweep, 2.5) * Math.Pow(waveThicknessRatio / 0.1, 5.0 / 3.0);
            if (cd > peak)
                cd = peak;
            double bodyCriticalMach = BodyCriticalMach.Clamp(0.5, 0.99);
            if (M > bodyCriticalMach)
                cd *= 1 - VehicleAerodynamics.TransonicRise((M - bodyCriticalMach) / (1 - bodyCriticalMach));

            return cd * chordWithDownstream;
        }

        public virtual void FixedUpdate()
        {
            // With unity objects, "foo" or "foo != null" calls a method to check if
            // it's destroyed. !(foo is null) just checks if it is actually null.
            if (HighLogic.LoadedSceneIsFlight && FlightGlobals.ready && !isShielded)
            {
                Rigidbody rb = part.Rigidbody;
                Vessel partVessel = part.vessel;

                if (!rb || !partVessel || partVessel.packed)
                    return;

                // Check that rb is not destroyed, but vessel is just not null
                if (partVessel.atmDensity > 0)
                {
                    _scratch.CurWingCentroid = CurWingCentroid = WingCentroid();

                    // a foil under the water on a hull: its force on the hull (WaterHost), its velocity the hull's
                    // there (the force and the motion it acts on one body's: a light foil's own rigidbody shaking on
                    // its joint, its lift pushing the hull and not it, nothing damped it: a jet boat's hydrofoil drove
                    // its hull's roll and pitch from it, MN of lift tilted into thrust), the hull's upwash added
                    Part host = IsHullPlate ? null : WaterHost();
                    waterHostMass = host != null ? host.rb.mass : 0;
                    Rigidbody moving = host != null ? host.rb : rb;
                    Vector3d velocity = moving.GetPointVelocity(CurWingCentroid) +
                                        Krakensbane.GetFrameVelocity() -
                                        FARAtmosphere.GetWind(FlightGlobals.currentMainBody, part, rb.position);
                    // the motion the force acts on, through still water (no upwash, not relaxed)
                    Vector3d motion = velocity;
                    if (host != null && HostHull(host) != null)
                        velocity += HullUpwash(host);

                    double v_scalar = velocity.magnitude;

                    // water's contribution to rho: the wing is a foil in it (a rudder, keel, dive plane, hydrofoil; with
                    // FARDebugValues.hydrodynamics PartHydrodynamics gives it its buoyancy only)
                    // (a hull plate: the air on its dry share only, the hull model has the water)
                    double waterRho = 0;
                    if (IsHullPlate)
                    {
                        rho = part.atmDensity * (1 - part.submergedPortion);
                    }
                    else if (partVessel.mainBody.ocean)
                    {
                        waterRho = partVessel.mainBody.oceanDensity * 1000 * part.submergedPortion;
                        rho = waterRho + part.atmDensity * (1 - part.submergedPortion);
                    }
                    else
                    {
                        rho = part.atmDensity;
                    }

                    // (a foil in the water on a hull: the flow across it relaxed, RelaxedWaterFlow)
                    if (host != null)
                    {
                        velocity = RelaxedWaterFlow(velocity, host, rho);
                        v_scalar = velocity.magnitude;
                    }
                    else
                    {
                        waterCrossWas = null;
                        // in the air: the vessel's propellers' slipstreams on the panel (a dry one: a wet one's rho
                        // is the water's too)
                        if (waterRho <= 0 && part.submergedPortion < 1)
                        {
                            velocity = FerramAerospaceResearch.FARAeroComponents.Propwash.Apply(this, partVessel, velocity, part.atmDensity);
                            v_scalar = velocity.magnitude;
                        }
                    }

                    double machNumber = partVessel.mach;
                    if (rho > 0 && v_scalar > 0.1)
                    {
                        double AoA = CalculateAoA(velocity);
                        double failureForceScaling = FARAeroUtil.GetFailureForceScaling(partVessel);
                        Vector3d force = DoCalculateForces(velocity, machNumber, AoA, rho, failureForceScaling);

                        worldSpaceForce = force;

                        // a foil lying flat at the surface planes on its lower side (PartHydrodynamics.PlaningFoilShare): the
                        // water's share of its force cut to a planing plate's, none of it pulling the foil down into the
                        // water. By the square of how flat it lies (a rudder or keel through the surface: both sides wet),
                        // fading out as it goes wholly under (a hydrofoil)
                        if (waterRho > 0 && FARDebugValues.hydrodynamics && part.submergedPortion < 1)
                        {
                            Vector3d up = partVessel.upAxis;
                            double flat = Vector3d.Dot((Vector3d)part_transform.forward, up);
                            double surf = flat * flat * Math.Min(1, (1 - part.submergedPortion) / 0.1);
                            if (surf > 0)
                            {
                                Vector3d water = force * (waterRho / rho), air = force - water;
                                double vert = Vector3d.Dot(water, up);
                                if (vert < 0)
                                    water -= up * (vert * surf);
                                water *= 1 - surf * (1 - FerramAerospaceResearch.FARAeroComponents.PartHydrodynamics.PlaningFoilShare);
                                force = air + water;
                                worldSpaceForce = force;
                            }
                        }

                        // a foil in still water only takes energy from the motion it acts on: its lift is across the
                        // flow, its drag against it. Worked out from the relaxed flow (RelaxedWaterFlow), which lags
                        // the motion, the lift of a foil pitching and heaving with its hull leans into the motion and
                        // pushes it on: a plane ditching at 60 m/s had its wings drive it 20-40 m under the sea at up to
                        // 145 m/s (WaterTests.Behaviour_PlaneDitchesInTheSea), 260-370 MJ of work against its 36 MJ.
                        // Its lift is cut back till the force no longer pushes (a lift that leans, not a bigger one: taken
                        // across the motion instead, a plunging wing's grew to twice its own); its drag too, across the
                        // motion, if that alone pushes
                        if (waterRho > 0 && FARDebugValues.hydrodynamics && Vector3d.Dot(force, motion) > 0)
                        {
                            Vector3d flowN = velocity / v_scalar;
                            Vector3d drag = Vector3d.Dot(force, flowN) * flowN, lift = force - drag;
                            double pDrag = Vector3d.Dot(drag, motion), pLift = Vector3d.Dot(lift, motion);
                            if (pLift > 0)
                                lift *= Math.Min(1, Math.Max(0, -pDrag) / pLift);
                            force = drag + lift;
                            double along = Vector3d.Dot(force, motion), m2 = motion.sqrMagnitude;
                            if (along > 0 && m2 > 1e-6)
                                force -= motion * (along / m2);
                            worldSpaceForce = force;
                        }

                        if (part.submergedPortion > 0 && !FARDebugValues.hydrodynamics)
                        {
                            Vector3 velNorm = velocity / v_scalar;
                            Vector3 worldSpaceDragForce = Vector3.Dot(velNorm, force) * velNorm;
                            Vector3 worldSpaceLiftForce = worldSpaceForce - worldSpaceDragForce;

                            Vector3 waterDragForce, waterLiftForce;
                            if (part.submergedPortion < 1)
                            {
                                float waterFraction = (float)(waterRho / rho);

                                waterDragForce = worldSpaceDragForce * waterFraction; //calculate areaDrag vector
                                waterLiftForce = worldSpaceLiftForce * waterFraction;

                                worldSpaceDragForce -= waterDragForce;
                                worldSpaceLiftForce -= waterLiftForce;

                                waterDragForce *= Math.Min((float)part.submergedDragScalar, 1);
                                waterLiftForce *= (float)part.submergedLiftScalar;
                            }
                            else
                            {
                                waterDragForce = worldSpaceDragForce * Math.Min((float)part.submergedDragScalar, 1);
                                waterLiftForce = worldSpaceLiftForce * (float)part.submergedLiftScalar;

                                worldSpaceDragForce = worldSpaceLiftForce = Vector3.zero;
                            }

                            // the water's drag as a force along the flow, at most half of what stops the body's motion
                            // through the water in a step (the body: WaterHost's, the panel's own without one). It was
                            // five times this as the rigidbody's drag (hackWaterDragVal): Unity's linear drag damps the
                            // panel's whole velocity, not its motion through the water, and a light panel's to a standstill
                            // in a step, its joint snapping it back: a B9 wing dipped in a wave bounced off like rubber
                            double dragMax = 0.5 * (rb.mass + waterHostMass) * v_scalar / TimeWarp.fixedDeltaTime;
                            if (waterDragForce.magnitude > dragMax)
                                waterDragForce *= (float)(dragMax / waterDragForce.magnitude);

                            waterLiftForce *= (float)PhysicsGlobals.BuoyancyWaterLiftScalarEnd;
                            if (part.partBuoyancy.splashedCounter < PhysicsGlobals.BuoyancyWaterDragTimer)
                                waterLiftForce *=
                                    (float)(part.partBuoyancy.splashedCounter / PhysicsGlobals.BuoyancyWaterDragTimer);

                            double waterLiftScalar;
                            //reduce lift drastically when wing is in water
                            if (part.submergedPortion < 0.05)
                            {
                                waterLiftScalar = 396.0 * part.submergedPortion;
                                waterLiftScalar -= 39.6;
                                waterLiftScalar *= part.submergedPortion;
                                waterLiftScalar++;
                            }
                            else if (part.submergedPortion > 0.95)
                            {
                                waterLiftScalar = 396.0 * part.submergedPortion;
                                waterLiftScalar -= 752.4;
                                waterLiftScalar *= part.submergedPortion;
                                waterLiftScalar += 357.4;
                            }
                            else
                            {
                                waterLiftScalar = 0.01;
                            }

                            waterLiftForce *= (float)waterLiftScalar;
                            worldSpaceLiftForce *= (float)waterLiftScalar;

                            force = worldSpaceDragForce + worldSpaceLiftForce + waterLiftForce + waterDragForce;
                            worldSpaceForce = force;
                        }

                        Vector3d scaledForce = worldSpaceForce;
                        //This accounts for the effect of flap effects only being handled by the rearward surface
                        scaledForce *= S / (S + wingInteraction.EffectiveUpstreamArea);

                        Vector3 forward = part_transform.forward;
                        double forwardScaledForceMag = Vector3d.Dot(scaledForce, forward);
                        Vector3d forwardScaledForce = forwardScaledForceMag * (Vector3d)forward;

                        // a foil in the water on a hull (WaterHost): its force goes on the hull, so its own joint never
                        // carries it. It tears off as that joint would (its break force: KSP's breakingForce x 50), on its
                        // load smoothed over FARAeroPartModule.WaterBreakTau (a splash's one-step spike breaks nothing): a
                        // ditching plane's 100 kg winglet took 2.9 MN at 60 m/s through the hull's rigidbody, and the
                        // joints it strained flung the plane 40 m/s up in three steps. (FAR's aero failure limits are the
                        // air's: a boat's B9 rudder's is 1.4 kN, reached at 4 m/s)
                        double jointLimit = host != null && part.attachJoint != null && part.attachJoint.Joint != null
                                                ? part.attachJoint.Joint.breakForce
                                                : double.PositiveInfinity;
                        bool wetStress = waterRho > 0 && FARDebugValues.hydrodynamics && FARDebugValues.allowStructuralFailures &&
                                         !CheatOptions.UnbreakableJoints && jointLimit > 0 && !double.IsInfinity(jointLimit);
                        waterStress = wetStress
                                          ? waterStress + (force.magnitude / jointLimit - waterStress) *
                                            (1 - Math.Exp(-TimeWarp.fixedDeltaTime / Math.Max(1e-3, FARAeroPartModule.WaterBreakTau)))
                                          : 0;
                        if (wetStress && waterStress > 1 ||
                            Math.Abs(forwardScaledForceMag) >
                            YmaxForce * failureForceScaling * (1 + part.submergedPortion * 1000) ||
                            (scaledForce - forwardScaledForce).magnitude >
                            XZmaxForce * failureForceScaling * (1 + part.submergedPortion * 1000))
                            if (part.parent && !partVessel.packed)
                            {
                                if (wetStress && waterStress > 1)
                                    FARLogger.Info($"{part.partInfo.title} torn off by the water: {force.magnitude:F0} kN on its joint, smoothed {waterStress:F2}x its break force " +
                                                   $"{jointLimit:G4} kN; {part.submergedPortion:F2} under at {v_scalar:F1} m/s");
                                partVessel.SendMessage("AerodynamicFailureStatus");
                                string msg = Localizer.Format("FARFlightLogAeroFailure",
                                                              KSPUtil.PrintTimeStamp(FlightLogger.met),
                                                              part.partInfo.title);
                                FlightLogger.eventLog.Add(msg);
                                // no break force, or what came off keeps its stage icons
                                part.decouple();
                                if (FARDebugValues.aeroFailureExplosions)
                                    FXMonger.Explode(part, AerodynamicCenter, 1);
                                // (broken off: its force on itself, not the hull it left)
                                host = null;
                            }

                        // (the crush cap, PartHydrodynamics.CrushG: a wet foil's force counted raw, applied at the vessel's
                        // scale; its tear-off above sees it raw)
                        if (waterRho > 0 && PartHydrodynamics.CrushG > 0 && FARDebugValues.hydrodynamics &&
                            partVessel.GetComponent<FARVesselAero>()?.Hydrodynamics is VesselHydrodynamics vh)
                        {
                            vh.AddFoil(host != null ? host : part, force);
                            force *= vh.CrushScale;
                        }
                        (host != null ? host : part).AddForceAtPosition(force, AerodynamicCenter);
                    }
                    else
                    {
                        stall = _scratch.stall = 0;
                        wingInteraction.ResetWingInteractions();
                    }
                }
                else
                {
                    stall = _scratch.stall = 0;
                    wingInteraction.ResetWingInteractions();
                }
            }
            else
            {
                if (isShielded)
                    Cl = Cd = Cm = stall = _scratch.stall = 0;
                if (!(liftArrow is null))
                {
                    Destroy(liftArrow);
                    liftArrow = null;
                }

                // ReSharper disable once InvertIf
                if (!(dragArrow is null))
                {
                    Destroy(dragArrow);
                    dragArrow = null;
                }
            }
        }

        //This version also updates the wing centroid
        public Vector3d CalculateForces(
            Vector3d velocity,
            double MachNumber,
            double AoA,
            double density,
            bool updateAeroArrows = true,
            double? skinFrictionOverride = null
        )
        {
            _scratch.CurWingCentroid = WingCentroid();
            if (SimThreadContext.Slot == 0)
                CurWingCentroid = _scratch.CurWingCentroid;

            return DoCalculateForces(velocity,
                                     MachNumber,
                                     AoA,
                                     density,
                                     1,
                                     updateAeroArrows,
                                     skinFrictionOverride);
        }

        public Vector3d CalculateForces(
            Vector3d velocity,
            double MachNumber,
            double AoA,
            double density,
            double failureForceScaling,
            bool updateAeroArrows = true,
            double? skinFrictionOverride = null
        )
        {
            _scratch.CurWingCentroid = WingCentroid();
            if (SimThreadContext.Slot == 0)
                CurWingCentroid = _scratch.CurWingCentroid;

            return DoCalculateForces(velocity,
                                     MachNumber,
                                     AoA,
                                     density,
                                     failureForceScaling,
                                     updateAeroArrows,
                                     skinFrictionOverride);
        }

        private Vector3d DoCalculateForces(
            Vector3d velocity,
            double MachNumber,
            double AoA,
            double density,
            double failureForceScaling,
            bool updateAeroArrows = true,
            double? skinFrictionOverride = null
        )
        {
            double v_scalar = velocity.magnitude;

            bool snapshot = SnapshotInstalled(out WingScratch captured);
            FrozenPartTransform? geom = snapshot ? captured.CapturedGeom : SweepGeom;
            Vector3 forward = geom.HasValue ? geom.Value.Forward : part_transform.forward;

            // a tail in the downwash of the wing ahead (FARDebugValues.wingDownwash): its angle of attack less the
            // downwash angle, and the flow it meets turned down with it, so that its lift stays normal to that flow
            if (FARDebugValues.wingDownwash && wingInteraction != null && v_scalar > 0)
            {
                Vector3 local = geom.HasValue
                                    ? geom.Value.InverseTransformDirection((Vector3)velocity)
                                    : part_transform.InverseTransformDirection((Vector3)velocity);
                double eps = wingInteraction.DownwashAngle(local, MachNumber);
                Vector3d inPlane = Vector3d.Exclude(forward, velocity);
                if (eps != 0 && inPlane.sqrMagnitude > 1e-12 * v_scalar * v_scalar)
                {
                    AoA -= eps;
                    double flowAngle = Math.Asin(Vector3d.Dot(forward, velocity / v_scalar).Clamp(-1, 1)) - eps;
                    velocity = v_scalar * (Math.Cos(flowAngle) * inPlane.normalized + Math.Sin(flowAngle) * (Vector3d)forward);
                }
            }

            Vector3d velocity_normalized = velocity / v_scalar;

            double q = density * v_scalar * v_scalar * 0.0005; //dynamic pressure, q

            //Projection of velocity vector onto the plane of the wing
            _scratch.ParallelInPlane = Vector3d.Exclude(forward, velocity).normalized;
            //This just gives the vector to cross with the velocity vector
            _scratch.perp = Vector3d.Cross(forward, _scratch.ParallelInPlane).normalized;
            _scratch.liftDirection = Vector3d.Cross(_scratch.perp, velocity).normalized;

            _scratch.ParallelInPlaneLocal = geom.HasValue
                                                ? geom.Value.InverseTransformDirection(_scratch.ParallelInPlane)
                                                : part_transform.InverseTransformDirection(_scratch.ParallelInPlane);

            // Calculate the adjusted AC position (uses ParallelInPlane)
            _scratch.AerodynamicCenter = CalculateAerodynamicCenter(MachNumber, AoA, _scratch.CurWingCentroid);
            _scratch.OwnLiftCenter = _scratch.AerodynamicCenter;

            //Throw AoA into lifting line theory and adjust for part exposure and compressibility effects

            // Outside flight the Reynolds number cannot be derived here: the editor sim passes a
            // unit velocity vector so that q comes out to exactly 1 and forces read as
            // coefficients, which makes v_scalar useless for this. The 0.005 fallback is roughly
            // double the true coefficient at sea-level Reynolds numbers and below it at low ones,
            // so callers that know the real condition being simulated can pass it in instead.
            // A prediction takes the external temperature of the simulated condition, not the vessel's: in vacuum that
            // is ~4 K and at 7 km/s a shock temperature of thousands of K.
            double skinFrictionDrag = skinFrictionOverride ??
                                      (HighLogic.LoadedSceneIsFlight
                                           ? FARAeroUtil.SkinFrictionDrag(density,
                                                                          _scratch.effective_MAC,
                                                                          v_scalar,
                                                                          MachNumber,
                                                                          SimThreadContext.Prediction?.ExternalTemperature ??
                                                                          vessel.externalTemperature,
                                                                          SimThreadContext.Prediction?.VesselAdiabaticIndex ??
                                                                          FARAtmosphere.GetAdiabaticIndex(vessel))
                                           : 0.005);


            //account for thickness: the section's (FARDebugValues.wettedFriction), else a flat tenth
            skinFrictionDrag *= FARDebugValues.wettedFriction ? FormFactor(sectionThicknessRatio, MachNumber) : 1.1;

            CalculateCoefficients(MachNumber, AoA, skinFrictionDrag);


            //lift and drag vectors
            Vector3d L, D;
            double submergedPortion = snapshot ? captured.CapturedSubmergedPortion : part.submergedPortion;
            // (stock's water scalars on the legacy water model only: with FARDebugValues.hydrodynamics the water's density
            // is in q, as for any foil)
            if (failureForceScaling >= 1 && submergedPortion > 0 && !FARDebugValues.hydrodynamics)
            {
                double submergedLiftScalar = snapshot ? captured.CapturedSubmergedLiftScalar : part.submergedLiftScalar;
                double submergedDragScalar = snapshot ? captured.CapturedSubmergedDragScalar : part.submergedDragScalar;
                //lift; submergedDynPreskPa handles lift
                L = _scratch.liftDirection *
                    (_scratch.Cl * S) *
                    q *
                    (submergedPortion * submergedLiftScalar + 1 - submergedPortion);
                //drag is parallel to velocity vector
                D = -velocity_normalized *
                    (_scratch.Cd * S) *
                    q *
                    (submergedPortion * submergedDragScalar + 1 - submergedPortion);
            }
            else
            {
                //lift; submergedDynPreskPa handles lift
                L = _scratch.liftDirection * (_scratch.Cl * S) * q;
                //drag is parallel to velocity vector
                D = -velocity_normalized * (_scratch.Cd * S) * q;
            }

            // Arrow display touches Unity objects (ArrowPointer create/destroy); skip it on the
            // frozen sweep path, which may run off the main thread.
            if (updateAeroArrows && !geom.HasValue)
                UpdateAeroDisplay(L, D);

            Vector3d force = L + D;
            if (double.IsNaN(force.sqrMagnitude) || double.IsNaN(_scratch.AerodynamicCenter.sqrMagnitude))
            {
                FARLogAnyThread.Warning("Error: Aerodynamic force = " +
                                        force.magnitude +
                                        " AC Loc = " +
                                        _scratch.AerodynamicCenter.magnitude +
                                        " AoA = " +
                                        AoA +
                                        "\n\rMAC = " +
                                        _scratch.effective_MAC +
                                        " B_2 = " +
                                        _scratch.effective_b_2 +
                                        " sweepAngle = " +
                                        _scratch.cosSweepAngle +
                                        "\n\rMidChordSweep = " +
                                        MidChordSweep +
                                        " MidChordSweepSideways = " +
                                        MidChordSweepSideways +
                                        "\n\r at " +
                                        (part.partInfo != null ? part.partInfo.name : "?"));
                force = _scratch.AerodynamicCenter = _scratch.OwnLiftCenter = Vector3d.zero;
            }

            bool sweep = !snapshot && SweepGeom.HasValue;
            // (a foil under the water on a hull: the force is the hull's, the hull's mass with its own)
            double rbMass = snapshot ? captured.CapturedRbMass : sweep ? simRbMass : part.rb.mass + waterHostMass;
            double fixedDt = snapshot ? captured.CapturedFixedDeltaTime : sweep ? simFixedDeltaTime : TimeWarp.fixedDeltaTime;
            double numericalControlFactor = rbMass * v_scalar * 0.67 / (force.magnitude * fixedDt);
            force *= Math.Min(numericalControlFactor, 1);

            // Sync scratch back to instance fields for KSPField/observable consumers and the UI.
            // NOTE: the solve path itself never reads these instance fields - downstream wings and
            // the sim read the per-slot scratch via the Get*() accessors (GetStall/GetRawAoAmax/
            // GetCd0/GetCdInduced/GetAerodynamicCenter). Do not reintroduce a direct instance read on
            // the solve path. Only slot 0 (flight and the serial editor tabs, on the main thread)
            // writes them: a worker or another slot writing here would race with the main thread and
            // change what the flight and the UI see.
            if (SimThreadContext.Slot != 0)
                return force;
            Cl = _scratch.Cl;
            Cd = _scratch.Cd;
            CdInduced = _scratch.CdInduced;
            CdProfile = _scratch.CdProfile;
            stall = _scratch.stall;
            e = _scratch.e;
            rawAoAmax = _scratch.rawAoAmax;
            AerodynamicCenter = _scratch.AerodynamicCenter;
            OwnLiftCenter = _scratch.OwnLiftCenter;
            liftDirection = _scratch.liftDirection;

            return force;
        }

        private void Update()
        {
            if (updateMassNextFrame)
            {
                GetRefAreaChildren();
                UpdateMassToAccountForArea();
                updateMassNextFrame = false;
            }
            else if (HighLogic.LoadedSceneIsEditor && !massMultiplier.NearlyEqual(oldMassMultiplier))
            {
                GetRefAreaChildren();
                UpdateMassToAccountForArea();
            }
        }

        [KSPEvent]
        public void OnWingAttach()
        {
            if (part.parent)
                parentWing = part.parent.GetComponent<FARWingAerodynamicModel>();

            GetRefAreaChildren();

            UpdateMassToAccountForArea();
        }

        public void OnWingDetach()
        {
            if (!(parentWing is null))
                parentWing.updateMassNextFrame = true;
        }

        private void UpdateMassToAccountForArea()
        {
            float supportedArea = (float)(refAreaChildren + S);
            if (!(parentWing is null))
                //if any supported area has been transferred to another part, we must remove it from here
                supportedArea *= 0.66666667f;
            curWingMass = supportedArea * (float)FARAeroUtil.massPerWingAreaSupported * massMultiplier;

            desiredMass = curWingMass * wingBaseMassMultiplier;

            oldMassMultiplier = massMultiplier;
        }

        private void GetRefAreaChildren()
        {
            refAreaChildren = 0;

            foreach (Part p in part.children)
            {
                FARWingAerodynamicModel childWing = p.GetComponent<FARWingAerodynamicModel>();
                if (childWing is null)
                    continue;

                //Take 1/3 of the area of the child wings
                refAreaChildren += (childWing.refAreaChildren + childWing.S) * 0.33333333333333333333;
            }

            if (parentWing is null)
                return;
            parentWing.GetRefAreaChildren();
            parentWing.UpdateMassToAccountForArea();
        }

        // the last step's water host's mass (t; 0: none): the numerical limiter's mass with the part's own
        private double waterHostMass;
        // the flow across the water foil last step, as relaxed (m/s; null: none)
        private double? waterCrossWas;

        /// <summary>
        /// A foil's flow in the water with its part across the foil (along its normal) relaxed toward this step's from
        /// last step's by 1/(1 + k): k the step's stiffness, c dt / m, c the force's change with that flow (q S its lift
        /// slope / U) and m the host's mass where the foil acts (its rotation about its CoM with it). A water foil is
        /// stiff: a jet boat's 8 m2 hydrofoils at 31 m/s, c about 450 kN per m/s on a cargo bay of a few tonnes (k near
        /// 2; on a step's time scale the joints hold it no closer to the rest of the boat), their angle of attack's sign
        /// flipping every step and growing to MN either way. Relaxed (an implicit step's) it settles for any k, and
        /// its steady value is this step's: nothing changes for a foil the step is long enough for (k small: a sub's
        /// fins). The flow, not the force: the force follows the water at once (a foil out of it loses its lift then).
        /// </summary>
        private Vector3d RelaxedWaterFlow(Vector3d velocity, Part host, double rho)
        {
            Vector3d n = part_transform.forward;
            double cross = Vector3d.Dot(velocity, n), v = velocity.magnitude;
            Rigidbody hrb = host.rb;
            double c = 0.5 * rho * v * 0.001 * S * Math.Max(_scratch.liftslope, 0);   // kN per m/s across
            Vector3 r = (Vector3)AerodynamicCenter - hrb.worldCenterOfMass;
            Vector3 it = hrb.inertiaTensor;
            double iMin = Math.Max(1e-6, Math.Min(it.x, Math.Min(it.y, it.z)));
            double mEff = 1 / (1 / Math.Max(1e-6, hrb.mass) + r.sqrMagnitude / iMin);
            double k = c * TimeWarp.fixedDeltaTime / mEff;
            double relaxed = waterCrossWas.HasValue ? waterCrossWas.Value + (cross - waterCrossWas.Value) / (1 + k) : cross;
            waterCrossWas = relaxed;
            return velocity + n * (relaxed - cross);
        }

        /// <summary>
        /// A foil in the water on another part (PartHydrodynamics' water: a submarine's fins, a float's water rudder, a
        /// wing's tip caught in a wave): the part that takes its force (null: none), the first of its parents that is not
        /// a foil itself (a rudder on a keel fin, a B9 wing's outer panel look past the panels to the body they are on). A
        /// foil is light (a B9 fin: 2 kg) and the water 800 times the air's density: on its own part its force went
        /// through its joint, and FAR's numerical limiter (a step's force under 67% of the part's own momentum) held it
        /// to under a kN at submarine speeds, its fins no use at speed; a floatplane's wing panel dipped in a wave shook
        /// on its joint, its own motion driving its lift, until the wings came off. On the body, its force moves the
        /// vessel as before; the limiter counts the body's mass. HostHull: the body's hull in the water, if it is one.
        /// </summary>
        private Part WaterHost()
        {
            // (with FAR's hydrodynamics or without: its water as thick air on a wing panel the same light part)
            if (part.submergedPortion <= 0)
                return null;
            Part p = part.parent;
            for (int hop = 0; hop < 32 && p != null && p.Modules.Contains<FARWingAerodynamicModel>(); hop++)
                p = p.parent;
            if (p == null || p.rb == null || p.Modules.Contains<FARWingAerodynamicModel>())
                return null;
            return PartHydrodynamics.FoilHostAnyBody || HostHull(p) != null ? p : null;
        }

        // the host's hull in the water (this step's or last: the results are pooled, another hull's once it is dry)
        private static HullResult HostHull(Part host)
        {
            PartHydrodynamics hd = host.Modules.GetModule<FARAeroPartModule>()?.Hydrodynamics;
            HullResult hull = hd?.LastHull;
            return hull != null && hull.Parts.Contains(hd) ? hull : null;
        }

        /// <summary>
        /// A foil standing out of a hull under the water (a submarine's fins, planes, rudders; its parent a hull part of
        /// PartHydrodynamics'): the crossflow the hull's turning sweeps it through (the hull's angular velocity about
        /// the vessel's CoM, normal to the foil) amplified by the body (slender-body theory's K_W(B): the body's upwash
        /// at the foil, Pitts, Nielsen and Kaattari, NACA Report 1307), its velocity's added part. In a steady drift
        /// the body's own lift's vortices wash the amplification out at its stern (the foils' side force on a drifting
        /// SUBOFF meets Roddy's captive tests without it); turning, the body carries little lift and the foils feel it
        /// all (his rotary tests: the fins' Y'r about twice their own strip theory's). Faded out as the hull comes to
        /// the surface (a float's rudder). PartHydrodynamics.FoilHullUpwash its share.
        /// </summary>
        private Vector3d HullUpwash(Part hullPart)
        {
            double share = PartHydrodynamics.FoilHullUpwash;
            HullResult hull = HostHull(hullPart);
            if (share <= 0 || hull == null || hull.Surface >= 1)
                return Vector3d.zero;
            // the foil's root and tip radii off the hull's axis (its part's long axis through its origin)
            Vector3 axis = hullPart.partTransform.up;
            Vector3 off = Vector3.ProjectOnPlane(CurWingCentroid - hullPart.partTransform.position, axis);
            double d = off.magnitude, half = 0.5 * b_2_actual;
            double tip = d + half, root = Math.Max(0, d - half);
            if (tip <= 1e-3)
                return Vector3d.zero;
            double tau = Math.Min(root / tip, 0.999);
            // K_W(B) (NACA Rep. 1307, eq. 39): 1 with no body, 2 with no exposed span
            double k = (1 + tau * tau * tau * tau) * (0.5 * Math.Atan(0.5 * (1 / Math.Max(tau, 1e-6) - tau)) + Math.PI / 4) -
                       tau * tau * ((1 / Math.Max(tau, 1e-6) - tau) + 2 * Math.Atan(tau));
            k *= 2 / (Math.PI * (1 - tau) * (1 - tau));
            // the turning's crossflow at the foil, normal to it
            Vector3 n = part_transform.forward;
            Vector3 r = CurWingCentroid - (Vector3)part.vessel.CoMD;
            double un = Vector3.Dot(Vector3.Cross(hullPart.rb.angularVelocity, r), n);
            return (Vector3d)n * ((k - 1) * un * share * (1 - hull.Surface));
        }

        public virtual double CalculateAoA(Vector3d velocity)
        {
            Vector3 forward;
            if (SimThreadContext.LiveOnly)
                forward = part_transform.forward;
            else
            {
                FrozenPartTransform? g = SolveGeom;
                forward = g.HasValue ? g.Value.Forward : part_transform.forward;
            }
            double PerpVelocity = Vector3d.Dot(forward, velocity.normalized);
            return Math.Asin(PerpVelocity.Clamp(-1, 1));
        }

        //Calculates camber and flap effects due to wing interactions
        private void CalculateWingCamberInteractions(
            double MachNumber,
            double AoA,
            out double ACshift,
            out double ACweight,
            out double ACshiftAoA
        )
        {
            ACshift = 0;
            ACweight = 0;
            ACshiftAoA = 0;
            _scratch.ClIncrementFromRear = 0;

            _scratch.rawAoAmax = CalculateAoAmax(MachNumber);

            _scratch.liftslope = _scratch.rawLiftSlope;
            wingInteraction.UpdateOrientationForInteraction(_scratch.ParallelInPlaneLocal);
            wingInteraction.CalculateEffectsOfUpstreamWing(AoA,
                                                           MachNumber,
                                                           _scratch.ParallelInPlaneLocal,
                                                           ref ACweight,
                                                           ref ACshift,
                                                           ref _scratch.ClIncrementFromRear,
                                                           ref ACshiftAoA);
            double effectiveUpstreamInfluence = wingInteraction.EffectiveUpstreamInfluence;

            if (effectiveUpstreamInfluence > 0)
            {
                effectiveUpstreamInfluence = wingInteraction.EffectiveUpstreamInfluence;

                _scratch.AoAmax = wingInteraction.EffectiveUpstreamAoAMax;
                _scratch.liftslope *= 1 - effectiveUpstreamInfluence;
                _scratch.liftslope += wingInteraction.EffectiveUpstreamLiftSlope;

                _scratch.cosSweepAngle *= 1 - effectiveUpstreamInfluence;
                _scratch.cosSweepAngle += wingInteraction.EffectiveUpstreamCosSweepAngle;
                _scratch.cosSweepAngle = _scratch.cosSweepAngle.Clamp(0d, 1d);
            }
            else
            {
                _scratch.liftslope = _scratch.rawLiftSlope;
                _scratch.AoAmax = 0;
            }

            _scratch.AoAmax += _scratch.rawAoAmax;
        }

        /// <summary>
        ///     The AC shift that puts the lift this surface makes at its own angle of attack (ClAoA, of its Cl) shiftAoA
        ///     forward: as a shift of the point the whole Cl acts at, no more than twice shiftAoA (a Cl near zero, the
        ///     deflection's lift cancelling the angle of attack's, would throw the point far out)
        /// </summary>
        private double AoALiftShift(double shiftAoA, double ClAoA)
        {
            if (shiftAoA == 0 || _scratch.Cl == 0)
                return 0;
            return shiftAoA * (ClAoA / _scratch.Cl).Clamp(-2, 2);
        }

        //Calculates current stall fraction based on previous stall fraction and current data.
        private void DetermineStall(double AoA)
        {
            double lastStall = _scratch.stall;
            double effectiveUpstreamStall = wingInteraction.EffectiveUpstreamStall;

            if (SimThreadContext.Prediction != null)
            {
                _scratch.stall = SteadyStall(Math.Abs(AoA), effectiveUpstreamStall);
                return;
            }

            _scratch.stall = 0;
            double absAoA = Math.Abs(AoA);

            if (absAoA > _scratch.AoAmax)
            {
                _scratch.stall = ((absAoA - _scratch.AoAmax) * 10).Clamp(0, 1);
                _scratch.stall = Math.Max(_scratch.stall, lastStall);
                _scratch.stall += effectiveUpstreamStall;
            }
            else if (absAoA < _scratch.AoAmax)
            {
                _scratch.stall = 1 - ((_scratch.AoAmax - absAoA) * 25).Clamp(0, 1);
                _scratch.stall = Math.Min(_scratch.stall, lastStall);
                _scratch.stall += effectiveUpstreamStall;
            }
            else
            {
                _scratch.stall = lastStall;
            }

            _scratch.stall = _scratch.stall.Clamp(0, 1);
            if (_scratch.stall < 1e-5)
                _scratch.stall = 0;
        }


        /// <summary>
        ///     The stall a wing settles to when this condition is held, flown into from unstalled flight: the value the
        ///     update below converges to, applied each physics frame from 0 with the upstream stall held. Above the stall
        ///     angle it grows by the upstream stall every frame, so any upstream stall ends fully stalled; without it, it
        ///     is the stall for this angle. Below the stall angle it takes the upstream stall on top of the residual
        ///     stall near the stall angle, or stays 0. A prediction has no history to latch, so this replaces it.
        /// </summary>
        private double SteadyStall(double absAoA, double upstreamStall)
        {
            double s;
            if (absAoA > _scratch.AoAmax)
                s = upstreamStall > 0 ? 1 : ((absAoA - _scratch.AoAmax) * 10).Clamp(0, 1);
            else if (absAoA < _scratch.AoAmax)
                s = upstreamStall > 0 ? 1 - ((_scratch.AoAmax - absAoA) * 25).Clamp(0, 1) + upstreamStall : 0;
            else
                s = 0;

            s = s.Clamp(0, 1);
            return s < 1e-5 ? 0 : s;
        }

        /// <summary>
        ///     This calculates the lift and drag coefficients
        /// </summary>
        private void CalculateCoefficients(double MachNumber, double AoA, double skinFrictionCoefficient)
        {
            _scratch.minStall = 0;

            _scratch.rawLiftSlope = CalculateSubsonicLiftSlope(MachNumber); // / AoA;     //Prandtl lifting Line


            CalculateWingCamberInteractions(MachNumber, AoA, out double ACshift, out double ACweight, out double ACshiftAoA);
            DetermineStall(AoA);

            double beta = Math.Sqrt(MachNumber * MachNumber - 1);
            if (double.IsNaN(beta) || beta < 0.66332495807107996982298654733414)
                beta = 0.66332495807107996982298654733414;

            double TanSweep = Math.Sqrt((1 - _scratch.cosSweepAngle * _scratch.cosSweepAngle).Clamp(0, 1)) / _scratch.cosSweepAngle;
            double beta_TanSweep = beta / TanSweep;
            //supersonic, a panel of a wing on a body lifts as that whole wing: its leading edge with its aspect ratio
            //(DATCOM's charts are for the wing's planform, not a strip of it, whose edge on an ogee runs from 60 to 80 deg)
            //(FARDebugValues.supersonicWingLift; off the panel's own half-chord sweep, as before). A panel of no such wing
            //(a T-tail's halves across the fin, a wing of its own) its own leading edge's: cosSweepAngle's sweep is the
            //half-chord's plus 2 (1 - taper) / ((1 + taper) A) on the panel's semispan aspect ratio, twice the leading
            //edge's (the F-104's stabilator 40 deg for its 24.5: its supersonic lift 1.13 times 2-D for 1.03)
            double TanSweepLE = !FARDebugValues.supersonicWingLift
                                    ? TanSweep
                                    : !double.IsNaN(_scratch.groupTanSweepLE)
                                        ? Math.Max(_scratch.groupTanSweepLE, 1e-3)
                                        : Math.Max(TanSweep - (1 - TaperRatio) / ((1 + TaperRatio) * Math.Max(_scratch.transformed_AR, 1e-3)), 1e-3);
            double beta_TanSweepLE = beta / TanSweepLE;
            //the supersonic lift's edge: the lifting planform's, chines and strakes ahead of the root in it (LiftEdgeTan)
            double liftTanSweepLE = LiftEdgeTan(TanSweepLE, beta);
            double beta_LiftTanSweepLE = beta / liftTanSweepLE;


            //no thickness wave drag here (CdCompressibilityZeroLiftIncrement): the wing is voxelized with the vessel,
            //so its volume is in the body model's area distribution and its wave drag is counted there - all but the
            //sections' own past a supersonic leading edge, SupersonicWaveDrag below
            //(FARDebugValues.wingWaveDrag; off DATCOM's compressibility increment, as before)
            double Cd0 = 2 * skinFrictionCoefficient;
            //the friction on the faces the air reaches (a root inside the fuselage has none; FARDebugValues.wettedFriction);
            //the whole panel's sets e below
            double CdFriction = FARDebugValues.wettedFriction ? Cd0 * WettedFraction : Cd0;
            if (FARDebugValues.wingWaveDrag)
                _scratch.zeroLiftCdIncrement = 0;
            else
            {
                double increment = CdCompressibilityZeroLiftIncrement(MachNumber, _scratch.cosSweepAngle, TanSweep, beta_TanSweep, beta);
                Cd0 += increment;
                CdFriction += increment;
            }
            _scratch.CdProfile = CdFriction; // zero-lift + skin friction; the induced part is captured per branch
            //the floor below is the plate's crossflow drag (CdMax sin^2 AoA): its Mach is the crossflow's, M sin(AoA), as the
            //body model's crossflow drag takes it; the freestream Mach raised it with speed at any angle (+18 % at Mach 0.93)
            //(FARDebugValues.supersonicWingLift; off the freestream Mach's, the floor CdMax sin^2 AoA)
            double crossflowMach = FARDebugValues.supersonicWingLift ? MachNumber * Math.Abs(Math.Sin(AoA)) : 0;
            double CdMax = FARDebugValues.supersonicWingLift
                               ? CdMaxFlatPlate(crossflowMach, Math.Sqrt(Math.Max(crossflowMach * crossflowMach - 1, 0.44)))
                               : CdMaxFlatPlate(MachNumber, beta);
            _scratch.e = FARAeroUtil.CalculateOswaldsEfficiencyNitaScholz(_scratch.effective_AR, _scratch.cosSweepAngle, Cd0, TaperRatio);
            _scratch.piARe = _scratch.effective_AR * _scratch.e * Math.PI;

            double CosAoA = Math.Cos(AoA);

            if (MachNumber <= 0.8)
            {
                double Cn = _scratch.liftslope;
                _scratch.FinalLiftSlope = _scratch.liftslope;
                double sinAoA = Math.Sqrt((1 - CosAoA * CosAoA).Clamp(0, 1));
                _scratch.Cl = Cn * CosAoA * Math.Sign(AoA);

                double ClAoA = 0;
                if (FARDebugValues.linearFlapLift)
                {
                    // the increment from a surface hinged behind this one is a normal-force increment already (lift
                    // slope times the deflection): its lift is that times cos AoA, not times sin AoA again
                    _scratch.Cl *= sinAoA;
                    ClAoA = _scratch.Cl;
                    _scratch.Cl += _scratch.ClIncrementFromRear * CosAoA;
                }
                else
                {
                    _scratch.Cl += _scratch.ClIncrementFromRear;
                    _scratch.Cl *= sinAoA;
                }

                if (Math.Abs(_scratch.Cl) > Math.Abs(ACweight))
                    ACshift *= Math.Abs(ACweight / _scratch.Cl).Clamp(0, 1);
                ACshift += AoALiftShift(ACshiftAoA, ClAoA);
                _scratch.Cd = _scratch.Cl * _scratch.Cl / _scratch.piARe; //Drag due to 3D effects on wing and base constant
                _scratch.CdInduced = _scratch.Cd;
                _scratch.Cd += CdFriction;
            }
            /*
             * Supersonic nonlinear lift / drag code
             *
             */
            else if (MachNumber > 1.4)
            {
                double coefMult = 2 / (FARAeroUtil.CurrentAdiabaticIndex * MachNumber * MachNumber);

                double supersonicLENormalForceFactor = SupersonicWingBody(LiftEdgeFactor(beta, TanSweepLE, liftTanSweepLE) * SupersonicBodyStrip(),
                                                                          MachNumber, AoA, beta, beta_LiftTanSweepLE);

                double normalForce = GetSupersonicPressureDifference(MachNumber, AoA, DetachmentSweepTan(TanSweepLE));
                _scratch.FinalLiftSlope = coefMult * normalForce * supersonicLENormalForceFactor;

                _scratch.Cl = _scratch.FinalLiftSlope * CosAoA * Math.Sign(AoA);
                //no more than the plate's normal force gives, as below
                _scratch.Cd = DragDueToLift(beta * _scratch.Cl * _scratch.Cl / _scratch.piARe,
                                            Math.Abs(_scratch.Cl) * Math.Tan(Math.Min(Math.Abs(AoA), 1.5)), beta_TanSweepLE, 1);
                _scratch.CdInduced = _scratch.Cd;

                _scratch.Cd += CdFriction;
            }
            /*
             * Transonic nonlinear lift / drag code
             * This uses a blend of subsonic and supersonic aerodynamics to try and smooth the gap between the two regimes
             */
            else
            {
                //This determines the weight of supersonic flow; subsonic uses 1-this
                double supScale = 2 * MachNumber;
                supScale -= 6.6;
                supScale *= MachNumber;
                supScale += 6.72;
                supScale *= MachNumber;
                supScale += -2.176;
                supScale *= -4.6296296296296296296296296296296;

                double Cn = _scratch.liftslope;
                double sinAoA = Math.Sqrt((1 - CosAoA * CosAoA).Clamp(0, 1));
                _scratch.Cl = Cn * CosAoA * sinAoA * Math.Sign(AoA);

                if (MachNumber <= 1)
                {
                    double ClAoA = _scratch.Cl;
                    _scratch.Cl += _scratch.ClIncrementFromRear * (FARDebugValues.linearFlapLift ? CosAoA : sinAoA);
                    if (Math.Abs(_scratch.Cl) > Math.Abs(ACweight))
                        ACshift *= Math.Abs(ACweight / _scratch.Cl).Clamp(0, 1);
                    ACshift += AoALiftShift(ACshiftAoA, ClAoA);
                }

                _scratch.FinalLiftSlope = Cn * (1 - supScale);
                _scratch.Cl *= 1 - supScale;

                double M = MachNumber.Clamp(1.2, double.PositiveInfinity);

                double coefMult = 2 / (FARAeroUtil.CurrentAdiabaticIndex * M * M);

                double supersonicLENormalForceFactor = SupersonicWingBody(LiftEdgeFactor(beta, TanSweepLE, liftTanSweepLE) * SupersonicBodyStrip(),
                                                                          M, AoA, beta, beta_LiftTanSweepLE);

                //at least linear theory's: near Mach 1.2 the diamond's lower-surface shock detaches past ~4 deg of turn
                //and the shock-expansion pressures fall 27 % short of it at 5 deg (38 % at 8) - the lift this blend takes
                //for all of Mach 0.8-1.2 - where the leading-edge factor above is fitted to linear theory; from Mach 1.3 the
                //shock-expansion pressures are the larger, as above Mach 1.4
                double normalForce = GetSupersonicPressureDifference(M, AoA, DetachmentSweepTan(TanSweepLE));
                if (FARDebugValues.supersonicWingLift)
                    normalForce = Math.Max(normalForce, LinearSupersonicPressureDifference(M, AoA));

                double supersonicLiftSlope = coefMult * normalForce * supersonicLENormalForceFactor * supScale;
                _scratch.FinalLiftSlope += supersonicLiftSlope;


                _scratch.Cl += CosAoA * Math.Sign(AoA) * supersonicLiftSlope;

                double effectiveBeta = beta * supScale + (1 - supScale);

                //linear theory's drag due to lift grows with beta, past what the panel's normal force can give: no more
                //than Cl tan(AoA), the force normal to a plate without leading-edge suction (at Mach 20 and 40 deg the
                //linear term was 2.5 times it: the orbiter's L/D half the real one)
                _scratch.Cd = DragDueToLift(effectiveBeta * _scratch.Cl * _scratch.Cl / _scratch.piARe,
                                            Math.Abs(_scratch.Cl) * Math.Tan(Math.Min(Math.Abs(AoA), 1.5)), beta_TanSweepLE,
                                            supScale);
                _scratch.CdInduced = _scratch.Cd;

                _scratch.Cd += CdFriction;
            }

            //AC shift due to flaps
            Vector3d ACShiftVec;
            if (!double.IsNaN(ACshift) && MachNumber <= 1)
                ACShiftVec = ACshift * _scratch.ParallelInPlane;
            else
                ACShiftVec = Vector3d.zero;

            // the deflection's share of the lift (the flap interaction's, ACweight) stays where the flap effect puts it:
            // only the angle of attack's moves to the combined chord's centre (CalculateAerodynamicCenter)
            if (_scratch.CombinedChordShift != 0 && MachNumber <= 1 && Math.Abs(_scratch.Cl) > 1e-9)
                ACShiftVec -= Math.Min(Math.Abs(ACweight / _scratch.Cl), 1) * _scratch.CombinedChordShift * _scratch.ParallelInPlane;

            //Stalling effects
            _scratch.stall = _scratch.stall.Clamp(_scratch.minStall, 1);

            //AC shift due to stall
            if (_scratch.stall > 0)
                ACShiftVec -= 0.75 / criticalCl * MAC_actual * Math.Abs(_scratch.Cl) * _scratch.stall * _scratch.ParallelInPlane * CosAoA;

            _scratch.Cl -= _scratch.Cl * _scratch.stall * 0.769;
            _scratch.Cd += _scratch.Cd * _scratch.stall * 3;
            //the plate's normal force taken as drag (no leading-edge suction): a stalled plate's, CdMax sin AoA, in a
            //subsonic crossflow; a supersonic crossflow's is Newtonian, CdMax sin^2 AoA (the orbiter's wings at Mach 20 and
            //40 deg: 0.75 for the shock-expansion pressures' 0.47), blended over crossflow Mach 1 to 2
            double sinAbsAoA = Math.Sqrt(Math.Max(1 - CosAoA * CosAoA, 0));
            double newtonian = (crossflowMach - 1).Clamp(0, 1);
            newtonian *= newtonian * (3 - 2 * newtonian);
            //with FARDebugValues.supersonicPlateDrag only where the flow round the panel is subsonic or stalled: past
            //Mach 1 (faded out to 1.4) a panel under an attached shock has its shock-expansion pressures' normal force,
            //its drag DragDueToLift's (the X-15's wing at Mach 5.3 and 10 deg: crossflow Mach 0.9, the subsonic plate's
            //CdMax sin^2 a 0.066 for the attached normal force's 0.028); past the shock's detachment (the 5 deg before
            //Mach's maximum deflection; the orbiter at Mach 2 and 30-45 deg) the flow behind it is subsonic: the floor.
            //The shock is the leading edge's, in the plane normal to it (AttachedLeadingEdgeShock): behind a subsonic edge
            //(a 60 deg delta at Mach 2) there is none, and the floor holds as below Mach 1
            //with no Newtonian share, the released expression, for its rounding
            double plateFloor = newtonian > 0
                                    ? CdMax * sinAbsAoA * sinAbsAoA * Math.Pow(sinAbsAoA, newtonian)
                                    : CdMax * (1 - CosAoA * CosAoA);
            if (FARDebugValues.supersonicPlateDrag && _scratch.stall <= 0 && MachNumber > 1)
            {
                double supersonicFlow = ((MachNumber - 1) / 0.4).Clamp(0, 1);
                supersonicFlow *= supersonicFlow * (3 - 2 * supersonicFlow);
                //the diamond section's front face (GetSupersonicPressureDifference)
                double attached = AttachedLeadingEdgeShock(MachNumber, Math.Abs(AoA) + 0.05, PanelSweepTan(TanSweepLE));
                plateFloor *= 1 - supersonicFlow * attached;
            }
            _scratch.Cd = Math.Max(_scratch.Cd, plateFloor);

            //the wing's own drag divergence (its sections' shocks), beside the crossflow floor; supersonic, the thickness
            //wave drag of its sections past a supersonic leading edge, which the body model's area rule does not see
            //(FARDebugValues.wingWaveDrag; off the compressibility increment in Cd0 above)
            if (FARDebugValues.wingWaveDrag)
            {
                _scratch.zeroLiftCdIncrement = TransonicWaveDrag(MachNumber, Math.Abs(_scratch.Cl)) +
                                               SupersonicWaveDrag(MachNumber, beta, TanSweepLE);
                _scratch.Cd += _scratch.zeroLiftCdIncrement;
            }

            //the own angle's lift: the centre above, with linear flap lift moved forward as AoALiftShift moves it when it
            //is all of the lift (no ratio of the present lift, which a surface near zero lift makes wander)
            _scratch.OwnLiftCenter = _scratch.AerodynamicCenter;
            if (MachNumber <= 1 && !double.IsNaN(ACshiftAoA))
                _scratch.OwnLiftCenter += ACshiftAoA * _scratch.ParallelInPlane;

            _scratch.AerodynamicCenter += ACShiftVec;

            _scratch.Cl *= wingInteraction.ClInterferenceFactor;

            _scratch.FinalLiftSlope *= wingInteraction.ClInterferenceFactor;
            // Read by GetPotentialTorque (the control authority SAS and autopilots see), so only slot 0 sets it.
            if (SimThreadContext.Slot == 0)
                FinalLiftSlope = _scratch.FinalLiftSlope;

            _scratch.ClIncrementFromRear = 0;
        }

        /// <summary>
        ///     The drag due to lift supersonic: linear theory's (beta Cl^2 / pi A e, which takes the leading edge's suction)
        ///     no more than the plate's (Cl tan a, the normal force's tilt back, none). With FARDebugValues.supersonicPlateDrag
        ///     the plate's where the leading edge is supersonic (beta cot(sweep) past 1, faded in from 0.8 to 1.2): ahead of
        ///     a supersonic edge the air cannot turn round it, so no suction (the X-15's wing at Mach 5.3 and 22 deg: 0.11 for
        ///     the plate's 0.18; flight's axial force grew with the angle, FAR's fell to nothing); behind a subsonic one,
        ///     as before (Concorde at Mach 2: 0.47). supersonicShare: the supersonic flow's share of the panel's lift
        /// </summary>
        private static double DragDueToLift(double linear, double plate, double betaCotSweep, double supersonicShare)
        {
            //linear theory's alone with neither FARDebugValues.supersonicWingLift nor supersonicPlateDrag (as before)
            if (!FARDebugValues.supersonicWingLift && !FARDebugValues.supersonicPlateDrag)
                return linear;
            double cd = Math.Min(linear, plate);
            if (!FARDebugValues.supersonicPlateDrag)
                return cd;
            double edge = ((betaCotSweep - 0.8) / 0.4).Clamp(0, 1);
            edge *= edge * (3 - 2 * edge);
            return cd + edge * supersonicShare.Clamp(0, 1) * (plate - cd);
        }

        //Calculates effect of the Mach cone being in front of, along, or behind the leading edge of the wing
        private double CalculateSupersonicLEFactor(double beta, double TanSweep, double beta_TanSweep)
        {
            double SupersonicLEFactor;
            double ARTanSweep = _scratch.effective_AR * TanSweep;

            if (beta_TanSweep < 1) //"subsonic" leading edge, scales with Tan Sweep
            {
                if (beta_TanSweep < 0.5)
                {
                    SupersonicLEFactor = 1.57 * _scratch.effective_AR;
                    SupersonicLEFactor /= ARTanSweep + 0.5;
                }
                else
                {
                    SupersonicLEFactor = (1.57 - 0.28 * (beta_TanSweep - 0.5)) * _scratch.effective_AR;
                    SupersonicLEFactor /= ARTanSweep + 0.5 - (beta_TanSweep - 0.5) * 0.25;
                }

                SupersonicLEFactor *= beta;
            }
            else //"supersonic" leading edge, scales with beta
            {
                beta_TanSweep = 1 / beta_TanSweep;

                SupersonicLEFactor = 1.43 * ARTanSweep;
                SupersonicLEFactor /= ARTanSweep + 0.375;
                SupersonicLEFactor--;
                SupersonicLEFactor *= beta_TanSweep;
                SupersonicLEFactor++;
            }

            return SupersonicLEFactor;
        }

        //This models the wing using a symmetric diamond airfoil

        /// <summary>
        ///     The thickness wave drag the body model misses supersonic. Its area rule takes the cross-sections normal to
        ///     the flight path, Mach 1's: right for a slender wing behind a subsonic leading edge (beta cot(sweep) &lt; 1,
        ///     as Concorde's at Mach 2), whose sections see subsonic flow normal to it, short of the sections' own shocks
        ///     past a supersonic one. There linear theory's sheared (infinite swept) wing of diamond section: the
        ///     two-dimensional 4 (t/c)^2 / beta at the Mach normal to the edge, Mn = M cos(sweep), on its thickness there
        ///     and turned back to the stream, 4 (t/c)^2 cos(sweep) / sqrt(Mn^2 - 1) (DATCOM 4.1.5.1-C's 0.009216 / beta at
        ///     4.8 % thick, unswept). The sonic edge's singular peak held at its Mn 1.2 value (beta 0.663, as the lift's);
        ///     faded in from Mn 0.95 to 1.05, and from Mach 1 to 1.2, where the body model's sonic peak holds the wing's
        ///     volume. The XF-104 (thin straight wing, T-tail) measured about twice its area rule's wave drag at Mach
        ///     1.1-1.4 (NACA RM SL54E14), the tails half the rise over the wing-body's (RM SL54K19a): an apex-cone share
        ///     of the sections' drag left a trapezoid wing and its tails next to none. A control surface behind a panel is
        ///     that panel's section, as in TransonicWaveDrag.
        ///     With FARDebugValues.wholeWingAspectRatio off, that apex-cone share as before: 4 (t/c)^2 / beta on the share
        ///     1 - tan(sweep) / beta outside the Mach cone from a delta's apex, the same faded in from Mach 1 to 1.2.
        /// </summary>
        private double SupersonicWaveDrag(double M, double beta, double tanSweep)
        {
            if (M <= 1)
                return 0;
            if (wingInteraction != null && wingInteraction.HasWingsUpstream && wingInteraction.EffectiveUpstreamInfluence > 0.5)
                return 0;
            if (Buried)
                return 0;
            double onset = ((M - 1) / 0.2).Clamp(0, 1);
            onset *= onset * (3 - 2 * onset);
            double tc2 = waveThicknessRatio * waveThicknessRatio;
            if (!FARDebugValues.wholeWingAspectRatio)
            {
                double outside = 1 - tanSweep / beta;
                return outside <= 0 ? 0 : 4 * tc2 / beta * outside * onset * chordWithDownstream;
            }

            double cosSweep = 1 / Math.Sqrt(1 + tanSweep * tanSweep);
            double normalMach = M * cosSweep;
            double edge = ((normalMach - 0.95) / 0.1).Clamp(0, 1);
            if (edge <= 0)
                return 0;
            edge *= edge * (3 - 2 * edge);
            double betaNormal = Math.Max(Math.Sqrt(Math.Max(normalMach * normalMach - 1, 0)), 0.66332495807107996982298654733414);
            return 4 * tc2 * cosSweep / betaNormal * edge * onset * chordWithDownstream;
        }

        /// <summary>
        ///     Linear (Ackeret) theory's pressure difference across a flat plate, over the freestream pressure: the
        ///     pressure coefficients +-2 AoA / beta on its faces, by gamma M^2 / 2 - GetSupersonicPressureDifference's
        ///     units (its lift coefficient 4 AoA / beta by 2 / (gamma M^2)).
        /// </summary>
        private static double LinearSupersonicPressureDifference(double M, double AoA)
        {
            double beta = Math.Sqrt(Math.Max(M * M - 1, 1e-4));
            return FARAeroUtil.CurrentAdiabaticIndex * M * M * 2 * Math.Abs(AoA) / beta;
        }

        private static double GetSupersonicPressureDifference(double M, double AoA, double tanSweepLE = double.NaN)
        {
            double maxSinBeta = FARAeroUtil.CalculateSinMaxShockAngle(M, FARAeroUtil.CurrentAdiabaticIndex);
            double minSinBeta = 1 / M;

            //In radians, Corresponds to ~2.8 degrees or approximately what you would get from a ~4.8% thick diamond airfoil
            const double halfAngle = 0.05;

            double AbsAoA = Math.Abs(AoA);

            //Region 1 is the upper surface ahead of the max thickness
            double angle1 = halfAngle - AbsAoA;
            double M1;
            //pressure ratio wrt to freestream pressure
            double p1 = angle1 >= 0
                            ? ShockWaveCalculation(angle1, M, out M1, maxSinBeta, minSinBeta)
                            : PMExpansionCalculation(Math.Abs(angle1), M, out M1);

            //Region 2 is the upper surface behind the max thickness
            double p2 = PMExpansionCalculation(2 * halfAngle, M1) * p1;

            //Region 3 is the lower surface ahead of the max thickness
            double angle3 = halfAngle + AbsAoA;
            //pressure ratio wrt to freestream pressure
            double p3 = ShockWaveCalculation(angle3, M, out double M3, maxSinBeta, minSinBeta);

            //Region 4 is the lower surface behind the max thickness
            double p4 = PMExpansionCalculation(2 * halfAngle, M3) * p3;

            //past the leading edge shock's detachment, modified Newtonian on the lower surface (below)
            double newtonian = DetachedLeadingEdgeShare(M, AbsAoA + halfAngle, tanSweepLE);
            if (newtonian > 0)
            {
                double q = 0.5 * FARAeroUtil.CurrentAdiabaticIndex * M * M;
                double cpMax = (FARAeroUtil.RayleighPitotTubeStagPressure(M) - 1) / q;
                double s3 = Math.Sin(angle3);
                double s4 = Math.Sin(Math.Max(AbsAoA - halfAngle, 0));
                p3 += newtonian * (1 + cpMax * s3 * s3 * q - p3);
                p4 += newtonian * (1 + cpMax * s4 * s4 * q - p4);
            }

            double pRatio = (p3 + p4 - (p1 + p2)) * 0.5;

            return pRatio;
        }

        /// <summary>
        ///     The share of a panel's lower surface past the detachment of its leading edge's shock, which takes modified
        ///     Newtonian pressures (Cp max sin^2 of the surface's angle to the stream) for the two-dimensional wedge's, as
        ///     hypersonic impact methods do (Gentry's HABP: tangent wedge while the shock is attached, Newtonian past):
        ///     the oblique shock of a strip is a swept wing's only while the leading edge's is attached. In the plane
        ///     normal to the edge the surface turns the flow through atan(tan(angle) / cos(sweep)) at the normal Mach
        ///     M sqrt(sin^2 a + cos^2 a cos^2 sweep); faded in over the 5 deg before that Mach's maximum deflection, and
        ///     over crossflow Mach 1 to 2 (Newtonian holds only hypersonic: a highly swept edge at Mach 3 and 5 deg has a
        ///     subsonic normal Mach - the leading edge factor's). The orbiter's wings (45 deg edge) at Mach 20 detach
        ///     between 30 and 40 deg, where the 2D pressures gave its panels a normal force of 0.95 on their area, its
        ///     ADDB 0.75 on its planform (modified Newtonian 0.76). NaN sweep: none.
        /// </summary>
        internal static double DetachedLeadingEdgeShare(double M, double angle, double tanSweepLE)
        {
            if (double.IsNaN(tanSweepLE) || angle <= 0)
                return 0;
            double hypersonic = (M * Math.Sin(Math.Min(angle, 0.5 * Math.PI)) - 1).Clamp(0, 1);
            if (hypersonic <= 0)
                return 0;
            hypersonic *= hypersonic * (3 - 2 * hypersonic);

            double cosSweep = 1 / Math.Sqrt(1 + tanSweepLE * tanSweepLE);
            double sinA = Math.Sin(angle), cosA = Math.Cos(angle);
            double normalMach = M * Math.Sqrt(sinA * sinA + cosA * cosA * cosSweep * cosSweep);
            double turn = Math.Atan(Math.Tan(Math.Min(angle, 1.5)) / cosSweep);
            double maxTurn = MaxDeflection(normalMach, FARAeroUtil.CurrentAdiabaticIndex);
            double detached = ((turn - maxTurn) / (5 * FARMathUtil.deg2rad) + 1).Clamp(0, 1);
            detached *= detached * (3 - 2 * detached);
            return detached * hypersonic;
        }

        /// <summary>
        ///     How far a panel's leading-edge shock is attached (1) or detached (0): in the plane normal to the edge, the
        ///     surface's turn atan(tan(angle) / cos(sweep)) against the maximum deflection at the normal Mach
        ///     M sqrt(sin^2 a + cos^2 a cos^2 sweep), faded over the 5 deg before it (as DetachedLeadingEdgeShare); a
        ///     subsonic edge (normal Mach 1 or less) has no attached shock: 0
        /// </summary>
        internal static double AttachedLeadingEdgeShock(double M, double angle, double tanSweepLE)
        {
            double cosSweep = 1 / Math.Sqrt(1 + tanSweepLE * tanSweepLE);
            double sinA = Math.Sin(angle), cosA = Math.Cos(angle);
            double normalMach = M * Math.Sqrt(sinA * sinA + cosA * cosA * cosSweep * cosSweep);
            double turn = Math.Atan(Math.Tan(Math.Min(angle, 1.5)) / cosSweep);
            double attached = ((MaxDeflection(normalMach, FARAeroUtil.CurrentAdiabaticIndex) - turn) /
                               (5 * FARMathUtil.deg2rad)).Clamp(0, 1);
            return attached * attached * (3 - 2 * attached);
        }

        /// <summary>The largest deflection (rad) an attached oblique shock turns a stream of Mach M through; 0 subsonic</summary>
        internal static double MaxDeflection(double M, double gamma)
        {
            if (M <= 1)
                return 0;
            double sinBeta = FARAeroUtil.CalculateSinMaxShockAngle(M, gamma);
            double beta = Math.Asin(sinBeta.Clamp(0, 1));
            double m2s2 = M * M * sinBeta * sinBeta;
            return Math.Atan(2 / Math.Tan(beta) * (m2s2 - 1) / (M * M * (gamma + Math.Cos(2 * beta)) + 2));
        }

        //Calculates pressure ratio of turning a supersonic flow through a particular angle using a shockwave
        private static double ShockWaveCalculation(
            double angle,
            double inM,
            out double outM,
            double maxSinBeta,
            double minSinBeta
        )
        {
            double sinBeta =
                FARAeroUtil.CalculateSinWeakObliqueShockAngle(inM, FARAeroUtil.CurrentAdiabaticIndex, angle);
            if (double.IsNaN(sinBeta))
                sinBeta = maxSinBeta;

            //(FARDebugValues.modelFixes: the old call dropped its result)
            if (FARDebugValues.modelFixes)
                sinBeta = sinBeta.Clamp(minSinBeta, maxSinBeta);

            double normalInM = sinBeta * inM;
            normalInM = normalInM.Clamp(1, double.PositiveInfinity);

            //sqrt(Mn2^2 + (M cos beta)^2) took the tangential Mach as unchanged through the shock: hypersonic, a Mach
            //behind it several times too high, and the expansion over the diamond's back half took most of the lower
            //face's pressure (at 40 deg a normal force of 0.91 at Mach 10 and 0.71 at Mach 20, for 1.09 and 1.05: it
            //fell with Mach where it should hold). The corrected Mach (Mn2 / sin(beta - theta)) with
            //FARDebugValues.newtonianDetachedWing, whose Newtonian past detachment it was set with: alone it took the
            //orbiter's lift from 0.87 to 1.10 of its ADDB's at Mach 20 and 40 deg
            if (FARDebugValues.newtonianDetachedWing)
            {
                outM = FARAeroUtil.ObliqueShockDownstreamMach(inM, sinBeta);
            }
            else
            {
                double tanM = inM * Math.Sqrt((1 - sinBeta * sinBeta).Clamp(0, 1));
                double normalOutM = FARAeroUtil.MachBehindShockCalc(normalInM);
                outM = Math.Sqrt(normalOutM * normalOutM + tanM * tanM);
            }

            double pRatio = FARAeroUtil.PressureBehindShockCalc(normalInM);

            return pRatio;
        }

        //Calculates pressure ratio due to turning a supersonic flow through a Prandtl-Meyer Expansion
        private static double PMExpansionCalculation(double angle, double inM, out double outM)
        {
            inM = inM.Clamp(1, double.PositiveInfinity);
            double nu1 = FARAeroUtil.PrandtlMeyerMachEval((float)inM);
            double theta = angle * FARMathUtil.rad2deg;
            double nu2 = nu1 + theta;
            if (nu2 >= FARAeroUtil.maxPrandtlMeyerTurnAngle)
                nu2 = FARAeroUtil.maxPrandtlMeyerTurnAngle;
            outM = FARAeroUtil.PrandtlMeyerAngleEval((float)nu2);

            return FARAeroUtil.StagnationPressureCalc(inM) / FARAeroUtil.StagnationPressureCalc(outM);
        }

        //Calculates pressure ratio due to turning a supersonic flow through a Prandtl-Meyer Expansion
        private static double PMExpansionCalculation(double angle, double inM)
        {
            inM = inM.Clamp(1, double.PositiveInfinity);
            double nu1 = FARAeroUtil.PrandtlMeyerMachEval((float)inM);
            double theta = angle * FARMathUtil.rad2deg;
            double nu2 = nu1 + theta;
            if (nu2 >= FARAeroUtil.maxPrandtlMeyerTurnAngle)
                nu2 = FARAeroUtil.maxPrandtlMeyerTurnAngle;
            float outM = FARAeroUtil.PrandtlMeyerAngleEval((float)nu2);

            return FARAeroUtil.StagnationPressureCalc(inM) / FARAeroUtil.StagnationPressureCalc(outM);
        }

        //Short calculation for peak AoA for stalling
        protected double CalculateAoAmax(double MachNumber)
        {
            double StallAngle;
            if (MachNumber < 0.8)
            {
                StallAngle = criticalCl / _scratch.liftslope;
            }
            else if (MachNumber > 1.4)
            {
                StallAngle = 1.0471975511965977461542144610932; //60 degrees in radians
            }
            else
            {
                double tmp = criticalCl / _scratch.liftslope;
                StallAngle = (MachNumber - 0.8) *
                             (1.0471975511965977461542144610932 - tmp) *
                             1.6666666666666666666666666666667 +
                             tmp;
            }

            return StallAngle;
        }

        //Calculates subsonic liftslope
        private double CalculateSubsonicLiftSlope(double MachNumber)
        {
            double CosPartAngle = Vector3.Dot(sweepPerpLocal, _scratch.ParallelInPlaneLocal).Clamp(-1, 1);
            double tmp = Vector3.Dot(sweepPerp2Local, _scratch.ParallelInPlaneLocal).Clamp(-1, 1);

            //Based on perpendicular vector find which line is the right one
            double sweepHalfChord = Math.Abs(CosPartAngle) > Math.Abs(tmp) ? CosPartAngle : tmp;

            CosPartAngle = _scratch.ParallelInPlaneLocal.y.Clamp(-1, 1);

            CosPartAngle *= CosPartAngle;
            //Get the squared values for the angles
            double SinPartAngle2 = (1d - CosPartAngle).Clamp(0, 1);

            _scratch.effective_b_2 = Math.Max(b_2_actual * CosPartAngle, MAC_actual * SinPartAngle2);
            _scratch.effective_MAC = MAC_actual * CosPartAngle + b_2_actual * SinPartAngle2;
            _scratch.transformed_AR = _scratch.effective_b_2 / _scratch.effective_MAC;

            //convert to tangent
            sweepHalfChord = Math.Sqrt(Math.Max(1 - sweepHalfChord * sweepHalfChord, 0)) / sweepHalfChord;

            SetSweepAngle(sweepHalfChord);

            _scratch.effective_AR = wingInteraction.SpanChainedAR(_scratch.transformed_AR,
                                                                  out double bodyLiftFactor,
                                                                  out double groupTanSweep,
                                                                  out _scratch.groupTanSweepLE);

            //Even this range of effective ARs is large, but it keeps the Oswald's Efficiency numbers in check
            _scratch.effective_AR = _scratch.effective_AR.Clamp(0.25, 30d);

            if (MachNumber < 0.9)
                tmp = 1d - MachNumber * MachNumber;
            else
                tmp = 0.19;

            // a wing on a bare body lifts as the whole wing through the body: that wing's half-chord sweep
            double sweepTmp = double.IsNaN(groupTanSweep) ? sweepHalfChord : groupTanSweep;
            sweepTmp *= sweepTmp;

            tmp += sweepTmp;
            tmp = tmp * _scratch.effective_AR * _scratch.effective_AR;
            tmp += 4;
            tmp = Math.Sqrt(tmp);
            tmp += 2;
            tmp = 1 / tmp;
            tmp *= 2 * Math.PI;

            // and the panels carry that wing's lift on the body between its roots
            _scratch.bodyLiftFactor = bodyLiftFactor;
            return tmp * _scratch.effective_AR * bodyLiftFactor;
        }

        /// <summary>
        ///     The body strip's lift on the supersonic lift too (FARDebugValues.supersonicBodyStrip): the panels carry the lift
        ///     of the body between the wing's roots at any Mach (slender-body theory's carry-over), not only below Mach 1,
        ///     where the subsonic lift slope takes it (bodyLiftFactor); 1 without
        /// </summary>
        private double SupersonicBodyStrip() => FARDebugValues.supersonicBodyStrip ? _scratch.bodyLiftFactor : 1;

        /// <summary>
        ///     The supersonic lift factor of a panel of a wing on a body (FARDebugValues.supersonicWingBody; else farFactor,
        ///     FAR's leading-edge factor): linear theory's for the whole wing through the body, its leading edge's (1 past a
        ///     supersonic edge, a delta's m (pi/2) / E(sqrt(1 - m^2)) behind a subsonic one) less the tips' Mach cones'
        ///     half lift, times the wing-body interference K_W(B) + K_B(W) (Pitts, Nielsen and Kaattari, NACA TR 1307):
        ///     slender-body theory's K_W on the body's width over the span, and the lift the wing carries onto the body
        ///     no more than slender-body theory's, nor than the planar field behind the root's leading edge, between its
        ///     Mach lines and over the body that is there behind it, gives. FAR's leading-edge factor on swept wings
        ///     carried part of that (the orbiter's panels at 1.27 times 2-D, linear theory's 0.9), on straight ones none
        ///     (the X-15's 1.11 for its 1.6 at Mach 1.9). Faded back to farFactor as the crossflow turns supersonic (M sin
        ///     AoA 0.6 to 1.4), where the panel's normal force is the plate's, not linear theory's
        /// </summary>
        private double SupersonicWingBody(double farFactor, double machNumber, double AoA, double beta, double m) =>
            WingBodyLift(farFactor, machNumber, AoA, beta, m, out _);

        /// <summary>
        ///     SupersonicWingBody's factor, and carryShare: the share of it the wing carries onto the body (K_B(W)'s), whose
        ///     lift acts at the carry-over's centre (CalculateAerodynamicCenter); NaN when the wing is not one on a body
        /// </summary>
        private double WingBodyLift(double farFactor, double machNumber, double AoA, double beta, double m, out double carryShare)
        {
            carryShare = double.NaN;
            if (!FARDebugValues.supersonicWingBody || wingInteraction == null ||
                !wingInteraction.WingOnBody(out double d, out double b, out double cr, out double afterbody,
                                            out double exposed, out double taper, out double rootTanLE))
                return farFactor;
            // a wing on a flat body that runs on ahead of its root (a chine, a blended body: FARDebugValues.planformEdge's
            // PlanformEdgeTan): that body is part of the lifting planform, not a body of revolution beside the wing whose
            // upwash and carry-over K_W(B), K_B(W) give - counted again on it they double its share (the SR-71A's flight
            // CNalpha x1.13-1.21 at Mach 1.8-3 with them, x0.86-1.15 without; its Cmalpha three times too stable)
            if (FARDebugValues.planformEdge && !double.IsNaN(wingInteraction.PlanformEdgeTan()))
                return farFactor;
            // a wing whose root sits on a flat body (FARDebugValues.flatBodyWing: the XB-70A's duct box under its wing,
            // the body there 2.6 times as broad as deep): the same - wing and body lift as one planform
            if (FARDebugValues.flatBodyWing &&
                wingInteraction.RootBodyFlatness() >= FerramAerospaceResearch.FARAeroComponents.VehicleAerodynamics.FlatBodyRatio)
                return farFactor;
            carryShare = 0;
            double fade = ((machNumber * Math.Abs(Math.Sin(AoA)) - 0.6) / 0.8).Clamp(0, 1);
            fade *= fade * (3 - 2 * fade);
            if (fade >= 1)
                return farFactor;

            // linear theory: the leading edge, then the tips' Mach cones (half the lift over c_t^2 / 2 beta each)
            double linear = LinearEdgeFactor(m);
            double tipLoss = 2 * taper * taper / (Math.Max(_scratch.effective_AR, 0.25) * (1 + taper) * (1 + taper) * beta);
            linear *= 1 - Math.Min(tipLoss, 0.5);

            double tau = (d / b).Clamp(0, 0.9);
            double kw = SlenderKWingBody(tau);
            double kbSlender = (1 + tau) * (1 + tau) - kw;
            double kbPlanar = cr * cr * PlanarCarryover(beta * d / cr, afterbody / cr) / (beta * exposed);
            // the interference raises the loading near the root, as the root panel's own edge loads it: a double delta's
            // glove, its edge far behind the Mach cone, carries a small part of 2-D (the orbiter's 81 deg glove 0.4 at
            // Mach 2), as the planar carry-over's root chord of 2-D loading does not
            double root = double.IsNaN(rootTanLE) ? 1 : LinearEdgeFactor(beta / Math.Max(rootTanLE, 1e-3));
            double carried = root * Math.Max(Math.Min(kbSlender, kbPlanar), 0);
            double k = 1 + root * (kw - 1) + carried;
            double total = linear * k + fade * (farFactor - linear * k);
            if (total > 0)
                carryShare = (1 - fade) * linear * carried / total;
            return total;
        }

        /// <summary>
        ///     The share of a panel's lift that is the lift its wing carries onto the body: subsonic the body strip's
        ///     (stripShare, the lift slope's BodyLiftFactor), past Mach 0.8 the supersonic lift's - with
        ///     FARDebugValues.supersonicWingBody its K_B(W) (WingBodyLift), else none - blended in as the transonic lift
        ///     blends the two; NaN subsonic or with supersonicBodyStrip (the strip's share as before). Read from the
        ///     geometry the last lift found, as the centre's charts are
        /// </summary>
        private double CarryShare(double machNumber, double AoA, double stripShare)
        {
            // with supersonicBodyStrip the supersonic lift carries the strip's too: its share as before
            if (machNumber <= 0.8 || FARDebugValues.supersonicBodyStrip)
                return double.NaN;
            // without the wing-body interference the supersonic lift carries none onto the body (the strip's fades out
            // with the subsonic lift's share of the transonic blend): the F-104's panels at M1.8 had 35 % of their lift
            // at the carry-over's centre for none carried, the wing's centre at 59 % MAC for DATCOM's 47.5
            double carry = 0;
            if (FARDebugValues.supersonicWingBody && !double.IsNaN(_scratch.groupTanSweepLE))
            {
                double mach = Math.Max(machNumber, 1.2);
                double beta = Math.Sqrt(mach * mach - 1);
                double tanLE = LiftEdgeTan(Math.Max(_scratch.groupTanSweepLE, 1e-3), beta);
                WingBodyLift(CalculateSupersonicLEFactor(beta, tanLE, beta / tanLE), machNumber > 1.4 ? machNumber : mach, AoA,
                             beta, beta / tanLE, out carry);
                if (double.IsNaN(carry))
                    carry = 0;
            }

            double sup = TransonicSupersonicWeight(machNumber);
            return (1 - sup) * stripShare + sup * carry;
        }

        /// <summary>
        ///     The leading-edge sweep (tangent) the supersonic lift takes: with FARDebugValues.planformEdge the lifting
        ///     planform's when a flat body (chine, strake) ahead of the root makes it the more swept
        ///     (FARWingInteraction.PlanformEdgeTan), else the wing's own, tanLE. Faded in as the wing's own edge turns
        ///     supersonic (beta cot(sweep) 0.6 to 1): behind a subsonic edge of its own the wing already lifts as a slender
        ///     wing, whose lift its span sets, not its sweep; the chine's sweep counts where it keeps subsonic an edge that
        ///     would be supersonic (the YF-12A's from Mach 1.8: x0.70-0.85 at Mach 1.1-1.6 when taken there too). Only the
        ///     lift: the drag due to lift and the sections' wave drag keep the wing's edge
        /// </summary>
        private double LiftEdgeTan(double tanLE, double beta)
        {
            if (!FARDebugValues.planformEdge || wingInteraction == null)
                return tanLE;
            double planform = wingInteraction.PlanformEdgeTan();
            if (double.IsNaN(planform) || planform <= tanLE)
                return tanLE;
            double fade = ((beta / Math.Max(tanLE, 1e-3) - 0.6) / 0.4).Clamp(0, 1);
            fade *= fade * (3 - 2 * fade);
            return tanLE + fade * (planform - tanLE);
        }

        /// <summary>
        ///     The supersonic leading-edge lift factor at the lift's edge (LiftEdgeTan): with the planform's edge, no more
        ///     than the wing's own edge gives - in linear theory a more swept, subsonic edge never lifts more than a
        ///     supersonic one (4 / beta is the most). FAR's factor behind a supersonic edge falls below the near-sonic
        ///     subsonic edge's, so the planform's edge, near sonic itself by Mach 3 (the YF-12A's 71 deg), had lifted the
        ///     wing above its own: the SR-71A's CNalpha x1.14 at Mach 3 for x1.01 on its own edge
        /// </summary>
        private double LiftEdgeFactor(double beta, double tanLE, double liftTanLE)
        {
            double f = CalculateSupersonicLEFactor(beta, liftTanLE, beta / liftTanLE);
            if (FARDebugValues.planformEdge && liftTanLE > tanLE)
                f = Math.Min(f, CalculateSupersonicLEFactor(beta, tanLE, beta / tanLE));
            return f;
        }

        /// <summary>The supersonic lift's weight in the transonic blend (CalculateCoefficients' supScale): 0 to Mach 0.8, 1 past 1.4</summary>
        private static double TransonicSupersonicWeight(double M)
        {
            if (M <= 0.8)
                return 0;
            if (M >= 1.4)
                return 1;
            double s = 2 * M;
            s -= 6.6;
            s *= M;
            s += 6.72;
            s *= M;
            s += -2.176;
            s *= -4.6296296296296296296296296296296;
            return s.Clamp(0, 1);
        }

        /// <summary>
        ///     Linear theory's lift of a wing behind its leading edge over 2-D (4 / beta): 1 past a supersonic edge
        ///     (m = beta cot(sweep) of 1 or more), a delta's m (pi/2) / E(sqrt(1 - m^2)) behind a subsonic one
        /// </summary>
        private static double LinearEdgeFactor(double m) => m >= 1 ? 1 : m * (0.5 * Math.PI) / EllipticE(m * m);

        /// <summary>Slender-body theory's K_W(B), the wing's lift beside a body over its own alone; tau the body's width over the span</summary>
        private static double SlenderKWingBody(double tau)
        {
            if (tau <= 1e-6)
                return 1;
            double inv = 1 / tau, t2 = tau * tau;
            double num = 2 / Math.PI *
                         ((1 + t2 * t2) * (0.5 * Math.Atan(0.5 * (inv - tau)) + 0.25 * Math.PI) -
                          t2 * ((inv - tau) + 2 * Math.Atan(tau)));
            return num / ((1 - tau) * (1 - tau));
        }

        /// <summary>
        ///     The lift one wing half carries onto the body, in root chords squared over beta: the 2-D loading's share
        ///     acos(beta y / x) / pi behind the root's leading edge (the field of a lifting edge's end), over the body's width
        ///     (p = beta d / c_r, both sides of the center) and from each point's Mach line from the root to one root chord
        ///     behind it, or the body's end (q = afterbody / c_r) when that is sooner. The chordwise integral in closed form
        /// </summary>
        private static double PlanarCarryover(double p, double q)
        {
            if (!(p > 0))
                return 0;
            const int n = 24;
            double sum = 0;
            for (int i = 0; i < n; i++)
            {
                double u = (i + 0.5) / n * p;
                double hi = Math.Min(u + 1, 1 + Math.Max(q, 0));
                if (hi <= u)
                    continue;
                double top = hi * Math.Acos(Math.Min(1, u / hi)) - u * Math.Log(hi + Math.Sqrt(Math.Max(hi * hi - u * u, 0)));
                sum += (top + u * Math.Log(u)) / Math.PI;
            }

            return sum * p / n;
        }

        /// <summary>The complete elliptic integral of the second kind E, of m1 = 1 - k^2 (Hastings' fit, 4e-5)</summary>
        private static double EllipticE(double m1)
        {
            if (m1 <= 0)
                return 1;
            m1 = Math.Min(m1, 1);
            return 1 + m1 * (0.4630151 + 0.1077812 * m1) + m1 * (0.2452727 + 0.0412496 * m1) * Math.Log(1 / m1);
        }

        /// <summary>
        ///     The leading edge sweep (tangent) whose shock's detachment DetachedLeadingEdgeShare takes, with
        ///     FARDebugValues.newtonianDetachedWing (NaN without): the panel's own edge - a strip of a double delta has
        ///     the strake's or the wing's, not the whole wing's - from its mid-chord sweep and taper; a control surface,
        ///     the wing's (fallback)
        /// </summary>
        private double DetachmentSweepTan(double fallback) =>
            FARDebugValues.newtonianDetachedWing ? PanelSweepTan(fallback) : double.NaN;

        /// <summary>The panel's own leading edge sweep (tangent): see DetachmentSweepTan</summary>
        private double PanelSweepTan(double fallback)
        {
            if (nonSideAttach > 0 || b_2_actual <= 0)
                return fallback;
            double rootChord = 2 * MAC_actual / (1 + TaperRatio);
            return Math.Abs(Math.Tan(MidChordSweep * FARMathUtil.deg2rad) + rootChord * (1 - TaperRatio) / (2 * b_2_actual));
        }

        //Transforms cos sweep of the midchord to cosine(sweep of the leading edge)
        private void SetSweepAngle(double tanSweepHalfChord)
        {
            double tmp = (1d - TaperRatio) / (1d + TaperRatio);
            tmp *= 2d / _scratch.transformed_AR;
            tanSweepHalfChord += tmp;
            _scratch.cosSweepAngle = 1d / Math.Sqrt(1d + tanSweepHalfChord * tanSweepHalfChord);
            if (_scratch.cosSweepAngle > 1d)
                _scratch.cosSweepAngle = 1d;
        }


        /// <summary>
        ///     Calculates Cd at 90 degrees AoA so that the numbers are done correctly
        /// </summary>
        internal static double CdMaxFlatPlate(double M, double beta)
        {
            if (M < 0.5)
                return 2;
            if (M > 1.2)
                return 0.4 / (beta * beta) + 1.75;
            if (M >= 1)
                return 3.39 - 0.609091 * M;
            double result = M - 0.5;
            result *= result;
            return result * 2 + 2;
        }

        /// <summary>
        ///     This modifies the Cd to account for compressibility effects due to increasing Mach number
        /// </summary>
        private double CdCompressibilityZeroLiftIncrement(
            double M,
            double SweepAngle,
            double TanSweep,
            double beta_TanSweep,
            double beta
        )
        {
            double thisInteractionFactor = 1;
            if (wingInteraction.HasWingsUpstream)
            {
                if (wingInteraction.EffectiveUpstreamInfluence > 0.99)
                {
                    _scratch.zeroLiftCdIncrement = wingInteraction.EffectiveUpstreamCd0;
                    return _scratch.zeroLiftCdIncrement;
                }

                thisInteractionFactor = 1 - wingInteraction.EffectiveUpstreamInfluence;
            }

            //Based on the method of DATCOM Section 4.1.5.1-C
            if (M > 1.4)
            {
                //Subsonic leading edge
                if (beta_TanSweep < 1)
                    //This constant is due to airfoil shape and thickness
                    _scratch.zeroLiftCdIncrement = 0.009216 / TanSweep;
                //Supersonic leading edge
                else
                    _scratch.zeroLiftCdIncrement = 0.009216 / beta;
                _scratch.zeroLiftCdIncrement *= thisInteractionFactor;
                _scratch.zeroLiftCdIncrement +=
                    wingInteraction.EffectiveUpstreamCd0 * wingInteraction.EffectiveUpstreamInfluence;
                return _scratch.zeroLiftCdIncrement;
            }


            //Based on the method of DATCOM Section 4.1.5.1-B
            double tmp = 1 / Math.Sqrt(SweepAngle);

            double dd_MachNumber = 0.8 * tmp; //Find Drag Divergence Mach Number

            if (M < dd_MachNumber) //If below this number,
            {
                _scratch.zeroLiftCdIncrement = 0;
                return 0;
            }

            double peak_MachNumber = 1.1 * tmp;

            double peak_Increment = 0.025 * FARMathUtil.PowApprox(SweepAngle, 2.5);

            if (M > peak_MachNumber)
            {
                _scratch.zeroLiftCdIncrement = peak_Increment;
            }
            else
            {
                tmp = dd_MachNumber - peak_MachNumber;
                tmp = tmp * tmp * tmp;
                tmp = 1 / tmp;

                double CdIncrement = 2 * M;
                CdIncrement -= 3 * (dd_MachNumber + peak_MachNumber);
                CdIncrement *= M;
                CdIncrement += 6 * dd_MachNumber * peak_MachNumber;
                CdIncrement *= M;
                CdIncrement += dd_MachNumber * dd_MachNumber * (dd_MachNumber - 3 * peak_MachNumber);
                CdIncrement *= tmp;
                CdIncrement *= peak_Increment;

                _scratch.zeroLiftCdIncrement = CdIncrement;
            }

            double scalingMachNumber = Math.Min(peak_MachNumber, 1.2);

            if (M < scalingMachNumber)
            {
                _scratch.zeroLiftCdIncrement *= thisInteractionFactor;
                _scratch.zeroLiftCdIncrement +=
                    wingInteraction.EffectiveUpstreamCd0 * wingInteraction.EffectiveUpstreamInfluence;
                return _scratch.zeroLiftCdIncrement;
            }

            double scale = (M - 1.4) / (scalingMachNumber - 1.4);
            _scratch.zeroLiftCdIncrement *= scale;
            scale = 1 - scale;

            //Subsonic leading edge
            if (beta_TanSweep < 1)
                //This constant is due to airfoil shape and thickness
                _scratch.zeroLiftCdIncrement += 0.009216 / TanSweep * scale;
            //Supersonic leading edge
            else
                _scratch.zeroLiftCdIncrement += 0.009216 / beta * scale;
            _scratch.zeroLiftCdIncrement *= thisInteractionFactor;
            _scratch.zeroLiftCdIncrement += wingInteraction.EffectiveUpstreamCd0 * wingInteraction.EffectiveUpstreamInfluence;

            return _scratch.zeroLiftCdIncrement;
        }

        public override void OnLoad(ConfigNode node)
        {
            base.OnLoad(node);
            if (node.HasValue("b_2"))
                double.TryParse(node.GetValue("b_2"), out b_2);
            if (node.HasValue("MAC"))
                double.TryParse(node.GetValue("MAC"), out MAC);
            if (node.HasValue("TaperRatio"))
                double.TryParse(node.GetValue("TaperRatio"), out TaperRatio);
            if (node.HasValue("nonSideAttach"))
                int.TryParse(node.GetValue("nonSideAttach"), out nonSideAttach);
            if (node.HasValue("MidChordSweep"))
                double.TryParse(node.GetValue("MidChordSweep"), out MidChordSweep);
            if (node.HasValue("massOverride") && float.TryParse(node.GetValue("massOverride"), out float mass))
                MassOverride = mass;
        }

        private void UpdateAeroDisplay(Vector3 lift, Vector3 drag)
        {
            if (PhysicsGlobals.AeroForceDisplay)
            {
                if (liftArrow == null)
                {
                    liftArrow = ArrowPointer.Create(part_transform,
                                                    localWingCentroid,
                                                    lift,
                                                    lift.magnitude * FARKSPAddonFlightScene.FARAeroForceDisplayScale,
                                                    FARConfig.GUIColors.ClColor,
                                                    true);
                }
                else
                {
                    liftArrow.Direction = lift;
                    liftArrow.Length = lift.magnitude * FARKSPAddonFlightScene.FARAeroForceDisplayScale;
                }

                if (dragArrow == null)
                {
                    dragArrow = ArrowPointer.Create(part_transform,
                                                    localWingCentroid,
                                                    drag,
                                                    drag.magnitude * FARKSPAddonFlightScene.FARAeroForceDisplayScale,
                                                    FARConfig.GUIColors.CdColor,
                                                    true);
                }
                else
                {
                    dragArrow.Direction = drag;
                    dragArrow.Length = drag.magnitude * FARKSPAddonFlightScene.FARAeroForceDisplayScale;
                }
            }
            else
            {
                if (!(liftArrow is null))
                {
                    Destroy(liftArrow);
                    liftArrow = null;
                }

                if (!(dragArrow is null))
                {
                    Destroy(dragArrow);
                    dragArrow = null;
                }
            }

            if (PhysicsGlobals.AeroDataDisplay)
            {
                if (!fieldsVisible)
                {
                    Fields["dragForceWing"].guiActive = true;
                    Fields["liftForceWing"].guiActive = true;
                    fieldsVisible = true;
                }

                dragForceWing = drag.magnitude;
                liftForceWing = lift.magnitude;
            }
            else if (fieldsVisible)
            {
                Fields["dragForceWing"].guiActive = false;
                Fields["liftForceWing"].guiActive = false;
                fieldsVisible = false;
            }
        }

        protected override void OnDestroy()
        {
            base.OnDestroy();

            if (liftArrow != null)
            {
                Destroy(liftArrow);
                liftArrow = null;
            }

            if (dragArrow != null)
            {
                Destroy(dragArrow);
                dragArrow = null;
            }

            // ReSharper disable once InvertIf
            if (wingInteraction != null)
            {
                wingInteraction.Destroy();
                wingInteraction = null;
            }
        }
    }
}
