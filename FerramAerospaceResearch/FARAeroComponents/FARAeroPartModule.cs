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
using ferram4;
using FerramAerospaceResearch.FARGUI.FAREditorGUI;
using FerramAerospaceResearch.FARGUI.FARFlightGUI;
using FerramAerospaceResearch.FARPartGeometry;
using FerramAerospaceResearch.RealChuteLite;
using FerramAerospaceResearch.Settings;
using KSP.Localization;
using KSPCommunityFixes;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    //Used to hold relevant aero data for each part before applying it
    public class FARAeroPartModule : PartModule, ILiftProvider
    {
        public static float waterSlowDragNew = -1;
        public static float minVelVesselMultNew;

        // ReSharper disable once ConvertToConstant.Local
        private readonly bool partStressOverride = false; // currently not changed
        public Vector3 partLocalVel;
        public Vector3 partLocalVelNorm;
        public Vector3 partLocalAngVel;

        // Snapshot of this part's transform and CoM offset, non-null only while a heatmap sweep
        // is running. When set, the parallel body-section force evaluation (SimulatedForceContext)
        // reads geometry from it instead of the Unity Transform, which is main-thread-only.
        public ferram4.FrozenPartTransform? SimGeom;
        public Vector3 SimCoMOffset;

        /// <summary>
        /// SimGeom on a sweep worker (SimThreadContext.InSweep), else none: the main thread's own evaluations during
        /// a sweep read the live transform, as they do outside one.
        /// </summary>
        public ferram4.FrozenPartTransform? SweepGeom
        {
            get { return ferram4.SimThreadContext.InSweep ? SimGeom : null; }
        }

        /// <summary>
        /// Captures (or, with capture=false, releases) the transform snapshot the parallel sweep
        /// reads from. Must be called on the main thread.
        /// </summary>
        public void SetSimGeometry(bool capture)
        {
            if (!capture)
            {
                SimGeom = null;
                return;
            }

            SimGeom = new ferram4.FrozenPartTransform(part.partTransform);
            SimCoMOffset = part.CoMOffset;
        }

        /// <summary>
        /// The live state the body-section forces read from this part, captured on the main thread with a vessel
        /// snapshot so a snapshot prediction can run on any thread.
        /// </summary>
        internal struct SnapshotState
        {
            public ferram4.FrozenPartTransform Geom;
            public Vector3 CoMOffset;
            public Vector3 AngularVelocity;

            // The part's AeroForceModifier at capture: one set later does not reach the snapshot's predictions.
            public Func<Part, Vector3, Vector3> ForceModifier;
        }

        // Per prediction slot (the top PredictionSlots, the only ones that predict from snapshots), allocated with the
        // part's first capture: most parts are never captured.
        private SnapshotState[] slotSnapshotState;
        private long[] slotSnapshotStamp;

        private static int PredictionIndex(int slot)
        {
            return slot - (ferram4.SimThreadContext.MaxSlots - ferram4.SimThreadContext.PredictionSlots);
        }

        /// <summary>Captures what the section forces read live from this part. Main thread.</summary>
        internal SnapshotState CaptureSnapshotState()
        {
            if (slotSnapshotStamp == null)
            {
                slotSnapshotState = new SnapshotState[ferram4.SimThreadContext.PredictionSlots];
                slotSnapshotStamp = new long[ferram4.SimThreadContext.PredictionSlots];
            }

            return new SnapshotState
            {
                Geom = new ferram4.FrozenPartTransform(part.partTransform),
                CoMOffset = part.CoMOffset,
                AngularVelocity = partLocalAngVel,
                ForceModifier = AeroForceModifier
            };
        }

        /// <summary>Puts captured state on the calling thread's slot for the snapshot prediction with this stamp.</summary>
        internal void InstallSnapshotState(in SnapshotState state, long stamp)
        {
            int i = PredictionIndex(ferram4.SimThreadContext.Slot);
            slotSnapshotState[i] = state;
            slotSnapshotStamp[i] = stamp;
        }

        /// <summary>
        /// Inside a snapshot prediction, this part's captured state when it was captured with the snapshot. False
        /// outside one, and for a part that was not captured.
        /// </summary>
        internal bool TryGetSnapshotState(out SnapshotState state)
        {
            long stamp = ferram4.SimThreadContext.SnapshotStamp;
            int i = PredictionIndex(ferram4.SimThreadContext.Slot);
            if (stamp != 0 && slotSnapshotStamp != null && i >= 0 && slotSnapshotStamp[i] == stamp)
            {
                state = slotSnapshotState[i];
                return true;
            }

            state = default;
            return false;
        }

        /// <summary>The part's angular velocity (part frame) as the section forces take it: the captured one in a snapshot prediction.</summary>
        internal Vector3 SolveAngularVelocity
        {
            get { return TryGetSnapshotState(out SnapshotState state) ? state.AngularVelocity : partLocalAngVel; }
        }

        private Vector3 worldSpaceVelNorm;
        public Vector3 worldSpaceAeroForce;
        public Vector3 worldSpaceTorque;

        public Vector3 totalWorldSpaceAeroForce;

        private Vector3 partLocalForce;
        private Vector3 partLocalTorque;

        public float hackWaterDragVal;

        // the water forces of the last physics step (FARDebugValues.hydrodynamics), kN
        public Vector3 worldSpaceHydroForce;
        private PartHydrodynamics hydrodynamics;
        internal PartHydrodynamics Hydrodynamics => hydrodynamics;
        // its water model, made now if it has none yet (a dry part's mesh: what closes a hull in above the water)
        internal PartHydrodynamics EnsureHydrodynamics() => hydrodynamics ??= new PartHydrodynamics(part);

        private ProjectedArea projectedArea;
        private double partStressMaxY = double.MaxValue;
        private double partStressMaxXZ = double.MaxValue;
        private double partForceMaxY = double.MaxValue;
        private double partForceMaxXZ = double.MaxValue;

        private ArrowPointer liftArrow;
        private ArrowPointer dragArrow;
        private ArrowPointer momentArrow;

        private DummyAirstreamShield shield;

        private bool fieldsVisible;

        // ReSharper disable once NotAccessedField.Global -> unity
        [KSPField(isPersistant = false,
                  guiActive = false,
                  guiActiveEditor = false,
                  guiFormat = "F3",
                  guiUnits = "FARUnitKN")]
        public float dragForce;

        // ReSharper disable once NotAccessedField.Global -> unity
        [KSPField(isPersistant = false,
                  guiActive = false,
                  guiActiveEditor = false,
                  guiFormat = "F3",
                  guiUnits = "FARUnitKN")]
        public float liftForce;

        // a boat's hull or a float (FARDebugValues.hydrodynamics): its bottom holds the water's pressure as a hull plate's
        // does (PartHydrodynamics.HullPlateStrength, not a fuselage's BottomStrength). Only the bottom's strength: its
        // water and buoyancy stay a closed part's. A boat built of other parts than hull plates (a fuselage float, a
        // tank hull) is marked so by its maker; nothing else tells it from a fuselage ditching. Shown only as
        // UpdateHullPlateToggle says: on a part a hull is made of (HullShaped), not a wing panel (its own,
        // FARWingAerodynamicModel.hullPlate, shown by the same option) or a thin plate (a hull plate already), and only
        // with the model option on.
        // Set, it holds with the toggle hidden
        [KSPField(guiName = "Water: hull plate", isPersistant = true, guiActiveEditor = false, guiActive = false),
         UI_Toggle(scene = UI_Scene.Editor)]
        public bool hullPlate;

        /// <summary>The hull plate toggle shown or hidden: in the editor, with hydrodynamics and the model option
        /// (FARDebugValues.showHullPlateToggle) on, on a part a hull is made of (HullShaped; or one marked already, to
        /// unmark it) that is neither a FAR wing nor a thin plate (PartHydrodynamics.IsThinPlate, the test the water model makes in flight, on its FAR meshes as
        /// they are now). A FAR wing's or control surface's own toggle (FARWingAerodynamicModel.hullPlate) with the same
        /// option, on every wing panel.</summary>
        internal void UpdateHullPlateToggle()
        {
            bool option = HighLogic.LoadedSceneIsEditor && FARDebugValues.hydrodynamics && FARDebugValues.showHullPlateToggle;
            FARWingAerodynamicModel wing = part.FindModuleImplementingFast<FARWingAerodynamicModel>() ??
                                           part.FindModuleImplementingFast<FARControllableSurface>();
            if (wing != null)
                wing.Fields[nameof(FARWingAerodynamicModel.hullPlate)].guiActiveEditor = option;
            Fields[nameof(hullPlate)].guiActiveEditor = option && wing == null && (hullPlate || HullShaped(part)) &&
                                                        !PartHydrodynamics.IsThinPlate(part);
        }

        /// <summary>
        /// A part a boat's hull or a float is made of: a procedural part, or a fuel tank, a structural part or a cargo
        /// bay by its category (a fuselage is one of these), not a strut or a fuel line, or an aerodynamic part that is
        /// neither an intake nor a lifting surface (a nose or tail cone: a float's bow). Not an engine, a cockpit or
        /// command pod, a wheel or the like: their bottoms are no hull.
        /// </summary>
        internal static bool HullShaped(Part part)
        {
            if (part.Modules.Contains("ProceduralPart"))
                return true;
            if (part is CompoundPart || part.partInfo == null)
                return false;
            switch (part.partInfo.category)
            {
                case PartCategories.FuelTank:
                case PartCategories.Structural:
                case PartCategories.Payload:
                    return true;
                case PartCategories.Aero:
                    return part.FindModuleImplementing<ModuleResourceIntake>() == null &&
                           part.FindModuleImplementing<ModuleLiftingSurface>() == null;
                default:
                    return false;
            }
        }

        /// <summary>UpdateHullPlateToggle on each part of the editor's ship (a model option changed).</summary>
        internal static void UpdateHullPlateToggles()
        {
            if (!HighLogic.LoadedSceneIsEditor || EditorLogic.fetch == null || EditorLogic.fetch.ship == null)
                return;
            foreach (Part p in EditorLogic.fetch.ship.parts)
                if (p != null && p.FindModuleImplementing<FARAeroPartModule>() is FARAeroPartModule m)
                    m.UpdateHullPlateToggle();
        }

        // its water state that outlives a flight (its bottom's failure): saved in its
        // node, the water model reading and writing it directly
        internal readonly HydroState waterState = new HydroState();

        private Transform partTransform;

        private MaterialColorUpdater materialColorUpdater;
        private ModuleLiftingSurface stockAeroSurfaceModule;
        private bool updateVisualization;
        public FARWingAerodynamicModel LegacyWingModel { get; private set; }

        private Func<Part, Vector3, Vector3> aeroForceModifier;

        public Func<Part, Vector3, Vector3> AeroForceModifier
        {
            get { return aeroForceModifier; }
            set
            {
                aeroForceModifier = value;
                ForceModifierVersion++;
            }
        }

        /// <summary>Changes each time any part's modifier is set: a prediction made before it is stale.</summary>
        internal static int ForceModifierVersion { get; private set; }

        public ProjectedArea ProjectedAreas
        {
            get { return projectedArea; }
        }

        // TODO 1.2: provide actual implementation of new 1.2 methods

        public bool DisableBodyLift
        {
            get { return false; }
        }

        public bool IsLifting
        {
            get { return true; }
        }

        public void OnCenterOfLiftQuery(CenterOfLiftQuery CoLMarker)
        {
            // Compute the actual center ourselves once per frame
            // Feed the precomputed values to the vanilla indicator
            CoLMarker.pos = EditorAeroCenter.VesselRootLocalAeroCenter; //hacking the old stuff to work with the new
            CoLMarker.pos = EditorLogic.RootPart.partTransform.localToWorldMatrix.MultiplyPoint3x4(CoLMarker.pos);
            CoLMarker.dir = Vector3.zero;
            CoLMarker.lift = 1;
        }

        /// <summary>
        ///     A part with a stock lifting surface and no voxels of its own shielded from the airstream (stock then gives
        ///     it no lift or drag) when it lies inside the craft's voxels (VehicleAerodynamics,
        ///     FARDebugValues.buriedStockSurfaces); nothing else sets such a part's flag
        /// </summary>
        public bool StockSurfaceBuried { get; private set; }

        /// <summary>The voxel test's answer for such a part: inside the craft's filled voxels (false with the option off)</summary>
        public bool StockSurfaceInside { get; private set; }

        /// <summary>
        ///     Such a part on a turning rotor some of whose blades the voxel test leaves outside: the rotor's blades all sweep
        ///     the same disc, so none of them is shielded (StockRotors, each physics step)
        /// </summary>
        public bool StockRotorExposed { get; private set; }

        public void SetStockSurfaceInside(bool inside)
        {
            StockSurfaceInside = inside;
            SetStockSurfaceBuried(inside && !StockRotorExposed);
        }

        public void SetStockRotorExposed(bool exposed)
        {
            if (StockRotorExposed == exposed)
                return;
            StockRotorExposed = exposed;
            SetStockSurfaceBuried(StockSurfaceInside && !exposed);
        }

        private void SetStockSurfaceBuried(bool value)
        {
            if (StockSurfaceBuried == value)
                return;
            StockSurfaceBuried = value;
            part.ShieldedFromAirstream = value;
            if (value)
                part.AddShield(shield);
            else
                part.RemoveShield(shield);
        }

        public void SetShielded(bool value)
        {
            part.ShieldedFromAirstream = value;
            if (!value)
            {
                part.RemoveShield(shield);
                return;
            }

            part.AddShield(shield);
            worldSpaceAeroForce = Vector3.zero;
            worldSpaceTorque = Vector3.zero;

            totalWorldSpaceAeroForce = Vector3.zero;

            partLocalForce = Vector3.zero;
            partLocalTorque = Vector3.zero;

            partLocalAngVel = Vector3.zero;
            partLocalVel = Vector3.zero;
            partLocalVelNorm = Vector3.zero;

            part.dragVectorMag = 0f;
            part.dragVectorDir = Vector3.zero;
            part.dragVectorDirLocal = Vector3.zero;
            part.dragScalar = 0f;

            UpdateAeroDisplay();
        }

        public void ForceLegacyAeroUpdates()
        {
            if (LegacyWingModel != null)
                LegacyWingModel.ForceOnVesselPartsChange();
        }


        /// <summary>
        ///     The exposed faces of the voxels this wing panel shares with other parts that own them (a hinge on it), in the
        ///     part's frame: counted for its shielding (FARWingAerodynamicModel, FARDebugValues.wingSharedVoxels) only
        /// </summary>
        public ProjectedArea WingClaimedAreas { get; private set; }

        public void SetWingClaimedArea(ProjectedArea areas, Matrix4x4 vesselToWorldMatrix)
        {
            var transformed = new ProjectedArea();
            if (!part)
                return;
            Matrix4x4 transformMatrix = part.partTransform.worldToLocalMatrix * vesselToWorldMatrix;
            for (int i = 0; i < 6; i++)
                IncrementAreas(ref transformed, (float)areas[i] * ProjectedArea.FaceDirections[i], transformMatrix);
            transformed.totalArea = transformed.iN + transformed.iP + transformed.jN + transformed.jP + transformed.kN +
                                    transformed.kP;
            WingClaimedAreas = transformed;
        }

        public void SetProjectedArea(ProjectedArea areas, Matrix4x4 vesselToWorldMatrix)
        {
            var transformedArea = new ProjectedArea();
            if (!part)
                return;

            Matrix4x4 transformMatrix = part.partTransform.worldToLocalMatrix * vesselToWorldMatrix;

            for (int i = 0; i < 6; i++)
                IncrementAreas(ref transformedArea, (float)areas[i] * ProjectedArea.FaceDirections[i], transformMatrix);

            projectedArea = transformedArea;
            projectedArea.totalArea = projectedArea.iN +
                                      projectedArea.iP +
                                      projectedArea.jN +
                                      projectedArea.jP +
                                      projectedArea.kN +
                                      projectedArea.kP;

            if (projectedArea.totalArea <= 0)
            {
                part.ShieldedFromAirstream = true;
                part.AddShield(shield);
                if (fieldsVisible)
                {
                    Fields["dragForce"].guiActive = false;
                    Fields["liftForce"].guiActive = false;
                    fieldsVisible = false;
                }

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

                if (!(momentArrow is null))
                {
                    Destroy(momentArrow);
                    momentArrow = null;
                }
            }
            else
            {
                part.ShieldedFromAirstream = false;
                part.RemoveShield(shield);
            }

            double areaForStress = projectedArea.totalArea / 6;
            if (!FARDebugValues.allowStructuralFailures ||
                areaForStress <= 0.1 ||
                part.HasModuleImplementingFast<RealChuteFAR>() ||
                part.HasModuleImplementingFast<ModuleAblator>())
            {
                partForceMaxY = double.MaxValue;
                partForceMaxXZ = double.MaxValue;
                return;
            }

            partForceMaxY = areaForStress * partStressMaxY;
            partForceMaxXZ = areaForStress * partStressMaxXZ;
        }

        private static void IncrementAreas(ref ProjectedArea data, Vector3 vector, Matrix4x4 transformMatrix)
        {
            vector = transformMatrix.MultiplyVector(vector);

            if (vector.x >= 0)
                data.iP += vector.x;
            else
                data.iN -= vector.x;

            if (vector.y >= 0)
                data.jP += vector.y;
            else
                data.jN -= vector.y;

            if (vector.z >= 0)
                data.kP += vector.z;
            else
                data.kN -= vector.z;
        }

        private void Start()
        {
            shield = new DummyAirstreamShield { part = part };

            if (waterSlowDragNew < 0)
            {
                waterSlowDragNew = PhysicsGlobals.BuoyancyWaterDragSlow;
                minVelVesselMultNew = (float)PhysicsGlobals.BuoyancyWaterDragPartVelGreaterVesselMult;
                PhysicsGlobals.BuoyancyWaterDragPartVelGreaterVesselMult = 0;
            }

            part.maximum_drag = 0;
            part.minimum_drag = 0;
            part.angularDrag = 0;
            if (HighLogic.LoadedSceneIsFlight)
                enabled = true;
            else if (HighLogic.LoadedSceneIsEditor)
                enabled = false;

            partLocalVel = Vector3.zero;
            partLocalForce = Vector3.zero;
            partLocalTorque = Vector3.zero;

            if (FARDebugValues.allowStructuralFailures && !partStressOverride)
            {
                FARPartStressTemplate template = FARAeroStress.DetermineStressTemplate(part);
                partStressMaxY = template.YMaxStress;
                partStressMaxXZ = template.XZMaxStress;
            }

            partTransform = part.partTransform;

            materialColorUpdater = new MaterialColorUpdater(partTransform, PhysicsGlobals.TemperaturePropertyID);
            if (part.FindModuleImplementingFast<FARWingAerodynamicModel>() is FARWingAerodynamicModel pm)
                LegacyWingModel = pm;
            else if (part.FindModuleImplementingFast<FARControllableSurface>() is FARControllableSurface pm2)
                LegacyWingModel = pm2;
            else
                LegacyWingModel = null;
            UpdateHullPlateToggle();

            // For handling airbrakes aero visualization
            stockAeroSurfaceModule = part.FindModuleImplementingFast<ModuleAeroSurface>();
        }

        public double ProjectedAreaWorld(Vector3 normalizedDirectionVector)
        {
            return ProjectedAreaLocal(partTransform.worldToLocalMatrix.MultiplyVector(normalizedDirectionVector));
        }

        public double ProjectedAreaLocal(Vector3 normalizedDirectionVector)
        {
            double area = 0;
            if (normalizedDirectionVector.x > 0)
                area += normalizedDirectionVector.x * projectedArea.iP;
            else
                area -= normalizedDirectionVector.x * projectedArea.iN;

            if (normalizedDirectionVector.y > 0)
                area += normalizedDirectionVector.y * projectedArea.jP;
            else
                area -= normalizedDirectionVector.y * projectedArea.jN;

            if (normalizedDirectionVector.z > 0)
                area += normalizedDirectionVector.z * projectedArea.kP;
            else
                area -= normalizedDirectionVector.z * projectedArea.kN;

            return area;
        }

        public void Update()
        {
            CalculateTotalAeroForce();

            AeroVisualizationGUI aeroVizGUI = null;

            if (FlightGUI.vesselFlightGUI != null &&
                vessel != null &&
                FlightGUI.vesselFlightGUI.TryGetValue(vessel, out FlightGUI flightGUI))
                aeroVizGUI = flightGUI.AeroVizGUI;

            if (aeroVizGUI == null)
                return;

            bool anyActive = aeroVizGUI.AnyVisualizationActive;
            if (!anyActive && !updateVisualization ||
                !HighLogic.LoadedSceneIsFlight ||
                PhysicsGlobals.ThermalColorsDebug)
                return;
            Color tintColor = AeroVisualizationTintingCalculation(aeroVizGUI);
            materialColorUpdater.Update(tintColor);

            // this will disable visualization if none are active delayed by 1 frame to clean up any tint
            updateVisualization = anyActive;
        }

        //Do this so FlightGUI can read off of the numbers from this
        private void CalculateTotalAeroForce()
        {
            if (projectedArea.totalArea <= 0.0)
                return;
            totalWorldSpaceAeroForce = worldSpaceAeroForce;

            // Combine forces from legacy wing model
            if (LegacyWingModel != null)
                totalWorldSpaceAeroForce += LegacyWingModel.worldSpaceForce;

            // Handle airbrakes
            if (stockAeroSurfaceModule != null)
                totalWorldSpaceAeroForce += stockAeroSurfaceModule.dragForce + stockAeroSurfaceModule.liftForce;
        }

        //Returns the tinted color if active; else it returns an alpha 0 color
        private Color AeroVisualizationTintingCalculation(AeroVisualizationGUI aeroVizGUI)
        {
            // Disable tinting for low dynamic pressure to prevent flicker
            if (vessel.dynamicPressurekPa <= 0.00001)
                return new Color(0, 0, 0, 0);

            // Stall tinting overrides Cl / Cd tinting
            if (LegacyWingModel != null && aeroVizGUI.TintForStall)
                return new Color((float)(LegacyWingModel.GetStall() * 100.0 / aeroVizGUI.FullySaturatedStall),
                                 0f,
                                 0f,
                                 0.5f);

            if (!aeroVizGUI.TintForCl && !aeroVizGUI.TintForCd)
                return new Color(0, 0, 0, 0);

            double visualizationCl = 0, visualizationCd = 0;

            if (projectedArea.totalArea > 0.0)
            {
                Vector3 worldVelNorm = partTransform.localToWorldMatrix.MultiplyVector(partLocalVelNorm);
                Vector3 worldDragArrow = Vector3.Dot(totalWorldSpaceAeroForce, worldVelNorm) * worldVelNorm;
                Vector3 worldLiftArrow = totalWorldSpaceAeroForce - worldDragArrow;

                double invAndDynPresArea = LegacyWingModel != null ? LegacyWingModel.S : projectedArea.totalArea;
                invAndDynPresArea *= vessel.dynamicPressurekPa;
                invAndDynPresArea = 1 / invAndDynPresArea;
                visualizationCl = worldLiftArrow.magnitude * invAndDynPresArea;
                visualizationCd = worldDragArrow.magnitude * invAndDynPresArea;
            }

            double fullSatCl, satCl = 0, fullSatCd, satCd = 0;

            if (LegacyWingModel != null)
            {
                fullSatCl = aeroVizGUI.FullySaturatedCl;
                fullSatCd = aeroVizGUI.FullySaturatedCd;
            }
            else
            {
                fullSatCl = aeroVizGUI.FullySaturatedClBody;
                fullSatCd = aeroVizGUI.FullySaturatedCdBody;
            }

            if (aeroVizGUI.TintForCl)
                satCl = Math.Abs(visualizationCl / fullSatCl);
            if (aeroVizGUI.TintForCd)
                satCd = Math.Abs(visualizationCd / fullSatCd);

            return new Color((float)satCd, 0.5f * (float)(satCl + satCd), (float)satCl, 0.5f);
        }

        /// <summary>Applies the aero forces of this step; a wet part's water forces (FARDebugValues.hydrodynamics) are
        /// left to hydro, the vessel's, which solves its hulls once every wet part is in (with none, this part alone).</summary>
        public void ApplyForces() => ApplyForces(null);

        // stock's buoyancy scaled down from part.buoyancy's prefab value (HoldStockDisplacement; false: as it is)
        private bool buoyancyScaled;

        // the part's cfg buoyancy, before HoldStockDisplacement scaled it (PartHydrodynamics takes it over from this:
        // the scaled value made its pressure buoyancy on a B9 panel a thousandth of the water it displaces)
        internal float CfgBuoyancy => buoyancyScaled && part.partInfo?.partPrefab != null ? part.partInfo.partPrefab.buoyancy : part.buoyancy;

        /// <summary>
        /// Stock's buoyancy held to the part's drag cube's box. Stock's displacement is that box's volume times its faces'
        /// areas over the box's (each 1 for a box), and a procedural part's areas can be its prefab's while its size is its
        /// own: a 2 kg B9 wing panel 0.3 x 1.1 x 0.1 m displaced 306 m3, 133 kN at 7 % in, 6800 times its weight, and
        /// bounced off the water like rubber (its water rudders too). Stock works it out in the step it applies it, so
        /// part.buoyancy is scaled down while the part is dry, before it touches. FAR's hydrodynamics, once it has taken a
        /// part's buoyancy over (its pressure, or stock's held to its mesh), is left to it.
        /// </summary>
        private void HoldStockDisplacement()
        {
            PartBuoyancy pb = part.partBuoyancy;
            Part prefab = part.partInfo?.partPrefab;
            // (buoyancy from shape off: stock's as it is, the prefab's given back)
            if (!FARDebugValues.shapeBuoyancy)
            {
                if (buoyancyScaled && prefab != null)
                    part.buoyancy = prefab.buoyancy;
                buoyancyScaled = false;
                return;
            }
            if (pb == null || prefab == null || vessel == null || vessel.mainBody == null || !vessel.mainBody.ocean ||
                vessel.altitude > 5000 || hydrodynamics != null && hydrodynamics.StockBuoyancy >= 0)
                return;
            double scale = 1;
            Vector3 s = part.DragCubes.WeightedSize;
            float[] a = part.DragCubes.WeightedArea;
            if (!part.DragCubes.None && pb.overrideCube == null && a != null && a.Length >= 6 && s.x > 0 && s.y > 0 && s.z > 0)
            {
                double xP = a[0] / (s.y * s.z), yP = a[2] / (s.x * s.z), zP = a[4] / (s.x * s.y);
                double over = (Math.Min(xP, zP) + 2 * xP * zP) / 3 * yP;
                if (over > 1 && !double.IsInfinity(over))
                    scale = 1 / over;
            }
            if (scale < 1)
            {
                part.buoyancy = (float)(prefab.buoyancy * scale);
                buoyancyScaled = true;
            }
            else if (buoyancyScaled)
            {
                part.buoyancy = prefab.buoyancy;
                buoyancyScaled = false;
            }
        }

        internal void ApplyForces(VesselHydrodynamics hydro)
        {
            if (!part)
                return;
            HoldStockDisplacement();

            if (float.IsNaN(partLocalForce.sqrMagnitude))
                partLocalForce = Vector3.zero;
            if (float.IsNaN(partLocalTorque.sqrMagnitude))
                partLocalTorque = Vector3.zero;

            Vector3 localForceTemp = Vector3.Dot(partLocalVelNorm, partLocalForce) * partLocalVelNorm;

            partLocalForce = localForceTemp * part.dragScalar + (partLocalForce - localForceTemp) * part.bodyLiftScalar;
            partLocalTorque *= part.dragScalar;

            part.dragScalar = 0;
            part.bodyLiftScalar = 0;

            if (!vessel.packed)
                CheckAeroStressFailure();

            Rigidbody rb = part.Rigidbody;

            if (!rb)
                return;

            worldSpaceAeroForce = partTransform.TransformDirection(partLocalForce);
            worldSpaceTorque = partTransform.TransformDirection(partLocalTorque);
            UpdateAeroDisplay();

            worldSpaceHydroForce = Vector3.zero;
            if (part.submergedPortion <= 0)
            {
                hydrodynamics?.Clear();
                part.AddForce(worldSpaceAeroForce);
            }
            else if (FARDebugValues.hydrodynamics)
            {
                // the aero force is the dry share's already (part.dragScalar); the water's is the part's geometry's
                if (!float.IsNaN(worldSpaceAeroForce.x))
                    part.AddForce(worldSpaceAeroForce);
                hydrodynamics ??= new PartHydrodynamics(part);
                if (hydro != null)
                    hydro.Add(hydrodynamics);
                else
                {
                    var alone = new VesselHydrodynamics();
                    alone.Add(hydrodynamics);
                    alone.Solve(vessel);
                    worldSpaceHydroForce = hydrodynamics.LastForce;
                }
            }
            else
            {
                // (turned off in flight: stock's buoyancy back, the last water forces gone)
                hydrodynamics?.RestoreStockBuoyancy();
                hydrodynamics?.Clear();
                Vector3 worldSpaceDragForce = Vector3.Dot(worldSpaceVelNorm, worldSpaceAeroForce) * worldSpaceVelNorm;
                Vector3 worldSpaceLiftForce = worldSpaceAeroForce - worldSpaceDragForce;

                Vector3 waterDragForce, waterLiftForce;
                if (part.submergedPortion < 1)
                {
                    float waterFraction = (float)(part.submergedDynamicPressurekPa * part.submergedPortion +
                                                  part.dynamicPressurekPa * (1 - part.submergedPortion));
                    waterFraction = (float)(part.submergedDynamicPressurekPa * part.submergedPortion) / waterFraction;

                    waterDragForce = worldSpaceDragForce * waterFraction; //calculate areaDrag vector
                    waterLiftForce = worldSpaceLiftForce * waterFraction;

                    worldSpaceDragForce -= waterDragForce; //remove water drag from this
                    worldSpaceLiftForce -= waterLiftForce;

                    waterDragForce *= (float)Math.Min(part.submergedDragScalar, 1);
                    waterLiftForce *= (float)part.submergedLiftScalar;
                }
                else
                {
                    waterDragForce = worldSpaceDragForce * (float)Math.Min(part.submergedDragScalar, 1);
                    waterLiftForce = worldSpaceLiftForce * (float)part.submergedLiftScalar;
                    worldSpaceDragForce = Vector3.zero;
                }

                hackWaterDragVal += Math.Abs(waterDragForce.magnitude / (rb.mass * rb.velocity.magnitude));

                if (!float.IsNaN(worldSpaceDragForce.x))
                    part.AddForce(worldSpaceDragForce + worldSpaceLiftForce + waterLiftForce);

                worldSpaceAeroForce = worldSpaceDragForce + worldSpaceLiftForce + waterDragForce + waterLiftForce;
            }

            part.AddTorque(worldSpaceTorque);

            partLocalForce = Vector3.zero;
            partLocalTorque = Vector3.zero;
        }

        //just to make water drag work in some possibly sane way
        //PartBuoyancy sets rb.drag to BuoyancyWaterDragSlow plus extra drag on splashdown, replace only the base value
        //must run after PartBuoyancy.FixedUpdate
        public void ApplyWaterDrag()
        {
            // a FAR wing panel in the water: its wing model's drag is the water's, a force on the body it is on
            // (FARWingAerodynamicModel.WaterHost). Stock's rigidbody drag on it is taken off: 0.5 rho v A / m, its area
            // over its mass, and Unity's linear drag damps the panel's whole velocity, not its motion through the
            // water: a light panel (a B9 panel at 7 kg/m2 against FAR's stock wings' 40) lost most of its speed in a
            // step just touching a wave, its joint snapping it and the plane back (a 23 - 50 g jolt, the wing off the
            // water the next step)
            // (a hull plate is a hull's: its water damped as theirs, below. Hydrodynamics off: the old rigidbody drag)
            if (FARDebugValues.hydrodynamics && part.submergedPortion > 0 && LegacyWingModel != null &&
                !LegacyWingModel.IsHullPlate && part.rb != null)
            {
                hackWaterDragVal = 0;
                part.rb.drag = 0;
                if (part.servoRb != null)
                    part.servoRb.drag = 0;
                return;
            }
            bool hydro = FARDebugValues.hydrodynamics && part.submergedPortion > 0;
            if (hydro && PartHydrodynamics.WaterDamping == PartHydrodynamics.WaterDampingMode.None)
            {
                // FAR's water model damps the water's motions itself: the rigidbody keeps the air's angular drag only
                if (part.rb != null)
                {
                    part.rb.drag = 0;
                    part.rb.angularDrag = (float)(part.angularDrag * part.dynamicPressurekPa * (1 - part.submergedPortion) *
                                                  PhysicsGlobals.AngularDragMultiplier);
                }
                return;
            }
            StockWaterDrag();
            Rigidbody rb = part.rb;
            if (!hydro || PartHydrodynamics.WaterDamping != PartHydrodynamics.WaterDampingMode.Explicit || rb == null)
                return;
            // stock's drag and angular drag as forces from the motion now: Unity damps a body's velocity after the
            // step's forces and before the joints act, so on a vessel of several parts it damps each part's share of the
            // forces the joints would pass on and puts a moment on the vessel at rest; and its angular drag scales with
            // the part's own inertia, so a hull of several parts gets a fraction of a one-part hull's pitch damping.
            // A part in a hull last step: the hull applies them as one body (VesselHydrodynamics), from these values
            if (hydrodynamics?.Hull != null)
            {
                hydrodynamics.DampDrag = rb.drag;
                hydrodynamics.DampAngular = rb.angularDrag;
                rb.drag = 0;
                rb.angularDrag = 0;
                return;
            }
            // held under 0.5 / step (Unity's own is implicit: no limit)
            float dt = TimeWarp.fixedDeltaTime, kMax = 0.5f / Math.Max(1e-4f, dt);
            float drag = Math.Min(rb.drag, kMax), angularDrag = Math.Min(rb.angularDrag, kMax);
            Quaternion pr = rb.rotation * rb.inertiaTensorRotation;
            Vector3 w = Quaternion.Inverse(pr) * rb.angularVelocity;
            part.AddForce((Vector3d)(-rb.velocity * (rb.mass * drag)));
            part.AddTorque((Vector3d)(-(pr * Vector3.Scale(w, rb.inertiaTensor)) * angularDrag));
            rb.drag = 0;
            rb.angularDrag = 0;
        }

        // stock's water drag on the part's rigidbody (#178: FAR's water drag in place of stock's base value)
        private void StockWaterDrag()
        {
            if (waterSlowDragNew <= 0 || !vessel || part.submergedPortion <= 0)
                return;
            float drag = Math.Max(hackWaterDragVal, 0f);
            hackWaterDragVal = 0;

            float vel = partLocalVel.magnitude;

            if (vel < PhysicsGlobals.BuoyancyWaterDragMinVel || vel > vessel.srfSpeed * minVelVesselMultNew)
                drag += waterSlowDragNew;

            drag -= PhysicsGlobals.BuoyancyWaterDragSlow;
            if (part.rb != null)
                part.rb.drag = Math.Max(part.rb.drag + drag, 0f);
            if (part.servoRb != null)
                part.servoRb.drag = Math.Max(part.servoRb.drag + drag, 0f);
        }

        public void AddLocalForce(Vector3 localForce, Vector3 localLocation)
        {
            partLocalForce += localForce;
            partLocalTorque += Vector3.Cross(localLocation - part.CoMOffset, localForce);
        }

        public void AddLocalForceAndTorque(Vector3 localForce, Vector3 localTorque, Vector3 localLocation)
        {
            Vector3 localRadVector = localLocation - part.CoMOffset;
            partLocalForce += localForce;
            partLocalTorque += Vector3.Cross(localRadVector, localForce);

            partLocalTorque += localTorque;
        }

        public void UpdateVelocityAndAngVelocity(Vector3 frameVel)
        {
            if (partTransform is null)
                if (part != null)
                    partTransform = part.partTransform;
                else
                    return;

            if (part == null)
                return;

            Rigidbody rb = part.Rigidbody;

            if (rb == null)
                return;

            //world velocity
            partLocalVel = rb.velocity + frameVel - FARAtmosphere.GetWind(FARAeroUtil.CurrentBody, part, rb.position);

            worldSpaceVelNorm = partLocalVel.normalized;
            partLocalVel = partTransform.InverseTransformDirection(partLocalVel);

            partLocalVelNorm = partLocalVel.normalized;

            partLocalAngVel = rb.angularVelocity;
            partLocalAngVel = partTransform.InverseTransformDirection(partLocalAngVel);
        }

        // the water tearing a part off: its drag across the water (horizontal, along the part's horizontal motion: a
        // splashdown's vertical slam is no part of it), smoothed over WaterBreakTau s, past its breakingForce times
        // WaterBreakFactor (kN). KSP's joints hold 50x breakingForce, so a gear leg or an engine pod dragged through the
        // water at speed stayed on at several g; a real one is built for far less drag than the airframe's weight
        public static double WaterBreakFactor = 6, WaterBreakTau = 0.06;
        private double waterDragSmooth;
        internal double WaterDragSmoothed => waterDragSmooth;

        /// <summary>Whether the water has torn this part off this step (WaterBreakFactor); call once a step after the
        /// water's forces are in (worldSpaceHydroForce).</summary>
        internal bool WaterTearsOff(double dt)
        {
            Vector3 up = vessel != null ? (Vector3)vessel.upAxis : Vector3.up;
            Vector3 along = Vector3.ProjectOnPlane(worldSpaceVelNorm, up);
            double drag = 0;
            if (part.submergedPortion > 0 && along.sqrMagnitude > 1e-4f)
                drag = Math.Max(0, -Vector3.Dot(Vector3.ProjectOnPlane(worldSpaceHydroForce, up), along.normalized));
            waterDragSmooth += (drag - waterDragSmooth) * (1 - Math.Exp(-dt / Math.Max(1e-3, WaterBreakTau)));
            return part.parent != null && WaterBreakFactor > 0 && waterDragSmooth > WaterBreakLimit();
        }

        // an engine's mount holds WaterBreakThrustFactor times its most thrust: built for its thrust with a margin (a
        // stock Goliath's 360 kN; its joint's breakingForce, 22 kN x WaterBreakFactor, tore it off at a third of that)
        public static double WaterBreakThrustFactor = 2;

        /// <summary>The water drag that tears this part off (kN): its breakingForce times WaterBreakFactor, an
        /// engine's at least WaterBreakThrustFactor times its most thrust.</summary>
        internal double WaterBreakLimit()
        {
            double limit = part.breakingForce * WaterBreakFactor, thrust = 0;
            foreach (PartModule m in part.Modules)
                if (m is ModuleEngines e)
                    thrust = Math.Max(thrust, e.maxThrust);
            return Math.Max(limit, WaterBreakThrustFactor * thrust);
        }

        /// <summary>Tears off what the water's drag on this part tears: the nearest surface-attached part from it to the
        /// root (itself, or the pod or nacelle it is in), with all that hangs from it. A part stacked all the way to the
        /// root is the airframe's own line (a fuselage, a hull): none of it comes off.</summary>
        internal void TearOffByWater()
        {
            Part torn = part;
            while (torn != null && torn.parent != null && torn.attachMode != AttachModes.SRF_ATTACH)
                torn = torn.parent;
            double drag = waterDragSmooth;
            waterDragSmooth = 0;
            if (torn == null || torn.parent == null)
                return;
            string what = torn == part ? part.partInfo.title : $"{torn.partInfo.title} (with {part.partInfo.title})";
            FARLogger.Info($"{what} torn off by the water: drag {drag:F0} kN on {part.partInfo.title}, limit {WaterBreakLimit():F0} kN");
            FlightLogger.eventLog.Add($"[{KSPUtil.PrintTimeStamp(FlightLogger.met)}]: {what} was torn off by the water.");
            // (what comes off collides with nothing for PartHydrodynamics.TearOffNoContactSec: under its drag it hung back
            // on its stretched joint, into the wing or pylon it was on, and let go it was in the airframe, braked hard by
            // the water (a failed nacelle's scoop, 2 MN) and pressed on by the wing behind it, its drag the airframe's:
            // 5 - 7 m/s off an airliner in three steps, 13 - 19 g. Its colliders, not its pairs' ignores: KSP's
            // CollisionManager sets the two vessels colliding again in the physics steps after a split)
            var offRbs = new List<Rigidbody>();
            if (PartHydrodynamics.TearOffNoContactSec > 0)
            {
                var offParts = new List<Part>(torn.FindChildParts<Part>(true)) { torn };
                foreach (Part p in offParts)
                    if (p != null && p.rb != null && p.rb.detectCollisions)
                        offRbs.Add(p.rb);
            }
            torn.decouple(25);
            if (offRbs.Count > 0)
            {
                foreach (Rigidbody rb in offRbs)
                    rb.detectCollisions = false;
                // (on FAR's own long-lived object: a part of what came off can be destroyed within the time, its
                // coroutines with it, and the rest would never collide again)
                double sec = PartHydrodynamics.TearOffNoContactSec;
                FerramAerospaceResearch.Threading.MainThread.StartCoroutine(() => CollideAgainAfter(offRbs, sec));
            }
        }

        private static System.Collections.IEnumerator CollideAgainAfter(List<Rigidbody> rbs, double sec)
        {
            yield return new WaitForSeconds((float)sec);
            foreach (Rigidbody rb in rbs)
                if (rb != null)
                    rb.detectCollisions = true;
        }

        private void CheckAeroStressFailure()
        {
            if (partForceMaxY * (1 + part.submergedPortion * 1000) < partLocalForce.y ||
                Vector3.ProjectOnPlane(partLocalForce, Vector3.up).magnitude >
                partForceMaxXZ * (1 + part.submergedPortion * 1000))
                ApplyAeroStressFailure();
        }

        private void ApplyAeroStressFailure()
        {
            // the vessel the part failed on: decoupled, the part (and its children) are vessels of their own
            Vessel failedOn = vessel;
            bool failureOccured = false;
            if (part.FindModuleImplementingFast<ModuleProceduralFairing>() is ModuleProceduralFairing fairing)
            {
                fairing.ejectionForce = 0.5f;

                fairing.DeployFairing();
                failureOccured = true;
            }

            List<Part> children = part.children;
            // decouple takes the child out of part.children: from the last back, or every second one stays on.
            // No break force: with one, KSP leaves the stage icons of what came off in the staging list.
            for (int i = children.Count - 1; i >= 0; i--)
            {
                children[i].decouple();
                failureOccured = true;
            }

            if (part.parent)
            {
                part.decouple();
                failureOccured = true;
            }

            if (!failureOccured || !failedOn)
                return;
            failedOn.SendMessage("AerodynamicFailureStatus");
            string msg = Localizer.Format("FARFlightLogAeroFailure",
                                          KSPUtil.PrintTimeStamp(FlightLogger.met),
                                          part.partInfo.title);
            FlightLogger.eventLog.Add(msg);
            if (FARDebugValues.aeroFailureExplosions)
                FXMonger.Explode(part, partTransform.position, (float)projectedArea.totalArea * 0.0005f);
        }

        private void UpdateAeroDisplay()
        {
            Vector3 worldDragArrow = Vector3.zero;
            Vector3 worldLiftArrow = Vector3.zero;

            if ((PhysicsGlobals.AeroForceDisplay || PhysicsGlobals.AeroDataDisplay) && !part.ShieldedFromAirstream)
            {
                Vector3 worldVelNorm = partTransform.localToWorldMatrix.MultiplyVector(partLocalVelNorm);
                worldDragArrow = Vector3.Dot(worldSpaceAeroForce, worldVelNorm) * worldVelNorm;
                worldLiftArrow = worldSpaceAeroForce - worldDragArrow;
            }

            if (PhysicsGlobals.AeroForceDisplay && !part.ShieldedFromAirstream)
            {
                if (liftArrow == null)
                {
                    liftArrow = ArrowPointer.Create(partTransform,
                                                    Vector3.zero,
                                                    worldLiftArrow,
                                                    worldLiftArrow.magnitude *
                                                    FARKSPAddonFlightScene.FARAeroForceDisplayScale,
                                                    FARConfig.GUIColors.ClColor,
                                                    true);
                }
                else
                {
                    liftArrow.Direction = worldLiftArrow;
                    liftArrow.Length = worldLiftArrow.magnitude * FARKSPAddonFlightScene.FARAeroForceDisplayScale;
                }

                if (dragArrow == null)
                {
                    dragArrow = ArrowPointer.Create(partTransform,
                                                    Vector3.zero,
                                                    worldDragArrow,
                                                    worldDragArrow.magnitude *
                                                    FARKSPAddonFlightScene.FARAeroForceDisplayScale,
                                                    FARConfig.GUIColors.CdColor,
                                                    true);
                }
                else
                {
                    dragArrow.Direction = worldDragArrow;
                    dragArrow.Length = worldDragArrow.magnitude * FARKSPAddonFlightScene.FARAeroForceDisplayScale;
                }

                if (FARDebugValues.showMomentArrows)
                {
                    if (momentArrow == null)
                    {
                        momentArrow = ArrowPointer.Create(partTransform,
                                                          Vector3.zero,
                                                          worldSpaceTorque,
                                                          worldSpaceTorque.magnitude *
                                                          FARKSPAddonFlightScene.FARAeroForceDisplayScale,
                                                          FARConfig.GUIColors.CmColor,
                                                          true);
                    }
                    else
                    {
                        momentArrow.Direction = -worldSpaceTorque;
                        momentArrow.Length =
                            worldSpaceTorque.magnitude * FARKSPAddonFlightScene.FARAeroForceDisplayScale;
                    }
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

                if (!(momentArrow is null))
                {
                    Destroy(momentArrow);
                    momentArrow = null;
                }
            }

            if (PhysicsGlobals.AeroDataDisplay && !part.ShieldedFromAirstream)
            {
                if (!fieldsVisible)
                {
                    Fields["dragForce"].guiActive = true;
                    Fields["liftForce"].guiActive = true;
                    fieldsVisible = true;
                }

                dragForce = worldDragArrow.magnitude;
                liftForce = worldLiftArrow.magnitude;
            }
            else if (fieldsVisible)
            {
                Fields["dragForce"].guiActive = false;
                Fields["liftForce"].guiActive = false;
                fieldsVisible = false;
            }
        }

        public override void OnSave(ConfigNode node)
        {
            waterState.Save(node);
            base.OnSave(node);
        }

        public override void OnLoad(ConfigNode node)
        {
            base.OnLoad(node);
            waterState.Load(node);

            if (!FARDebugValues.allowStructuralFailures || !node.HasNode("FARPartStressTemplate"))
                return;
            ConfigNode stressTemplate = node.GetNode("FARPartStressTemplate");
            FARPartStressTemplate defaultTemplate = FARAeroStress.DetermineStressTemplate(part);
            if (stressTemplate.HasValue("YmaxStress"))
                if (!double.TryParse(stressTemplate.GetValue("YmaxStress"), out partStressMaxY))
                    partStressMaxY = defaultTemplate.YMaxStress;
            // ReSharper disable once InvertIf
            if (stressTemplate.HasValue("XZmaxStress"))
                if (!double.TryParse(stressTemplate.GetValue("XZmaxStress"), out partStressMaxXZ))
                    partStressMaxXZ = defaultTemplate.XZMaxStress;
        }

        private void OnDestroy()
        {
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

            if (momentArrow != null)
            {
                Destroy(momentArrow);
                momentArrow = null;
            }

            LegacyWingModel = null;
            stockAeroSurfaceModule = null;
            AeroForceModifier = null;
        }

        public struct ProjectedArea
        {
            public double iP, iN; //area in x direction
            public double jP, jN; //area in y direction
            public double kP, kN; //area in z direction
            public double totalArea;

            public static readonly Vector3d[] FaceDirections =
            {
                Vector3d.right, Vector3d.left, Vector3d.up, Vector3d.down, Vector3d.forward, Vector3d.back
            };

            // a map onto stock cube faces, adds a bit of robustness when mapping from ProjectedAreas to drag cubes faces arrays
            public static readonly int[] FaceMap =
            {
                (int)DragCube.DragFace.XP,
                (int)DragCube.DragFace.XN,
                (int)DragCube.DragFace.YP,
                (int)DragCube.DragFace.YN,
                (int)DragCube.DragFace.ZP,
                (int)DragCube.DragFace.ZN
            };

            // since this is POD struct, use pointer casting for quick indexed access
            public unsafe double this[int index]
            {
                get
                {
                    FARLogger.Assert(index < 7, "Index out of bounds");
                    fixed (ProjectedArea* areas = &this)
                    {
                        return ((double*)areas)[index];
                    }
                }
                set
                {
                    FARLogger.Assert(index < 7, "Index out of bounds");
                    fixed (ProjectedArea* areas = &this)
                    {
                        ((double*)areas)[index] = value;
                    }
                }
            }

            public static ProjectedArea operator +(ProjectedArea a, ProjectedArea b)
            {
                a.iN += b.iN;
                a.iP += b.iP;
                a.jN += b.jN;
                a.jP += b.jP;
                a.kN += b.kN;
                a.kP += b.kP;
                return a;
            }

            public static ProjectedArea operator +(ProjectedArea a, VoxelCrossSection.SideAreaValues b)
            {
                a.iN += b.iN;
                a.iP += b.iP;
                a.jN += b.jN;
                a.jP += b.jP;
                a.kN += b.kN;
                a.kP += b.kP;
                return a;
            }

            public static implicit operator ProjectedArea(VoxelCrossSection.SideAreaValues b)
            {
                var a = new ProjectedArea
                {
                    iN = b.iN,
                    iP = b.iP,
                    jN = b.jN,
                    jP = b.jP,
                    kN = b.kN,
                    kP = b.kP
                };
                return a;
            }
        }
    }
}
