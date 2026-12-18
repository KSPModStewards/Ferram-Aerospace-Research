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
using System.Linq;
using System.Threading;
using ferram4;
using FerramAerospaceResearch.FARPartGeometry;
using FerramAerospaceResearch.FARPartGeometry.GeometryModification;
using FerramAerospaceResearch.FARThreading;
using KSPCommunityFixes;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    internal class VehicleAerodynamics
    {
        private static double[] indexSqrt = new double[1];
        private static readonly object _commonLocker = new object();
        private static Stack<FARAeroSection> currentlyUnusedSections;

        private readonly Dictionary<Part, PartTransformInfo> _partWorldToLocalMatrixDict =
            new Dictionary<Part, PartTransformInfo>(ObjectReferenceEqualityComparer<Part>.Default);

        private readonly Dictionary<FARAeroPartModule, FARAeroPartModule.ProjectedArea> _moduleAndAreasDict =
            new Dictionary<FARAeroPartModule, FARAeroPartModule.ProjectedArea>(ObjectReferenceEqualityComparer<
                                                                                   FARAeroPartModule>.Default);

        // the faces of the voxels each wing panel claims and other parts own (VehicleVoxel.WingClaimAreas), by its module
        // the parts that keep a stock lifting surface and have no voxels of their own (Breaking Ground blades), with
        // points over their meshes (the vessel's frame), and whether most of those lie inside the craft's voxels
        // (FARDebugValues.buriedStockSurfaces)
        private readonly List<KeyValuePair<FARAeroPartModule, Vector3d[]>> _stockCandidates =
            new List<KeyValuePair<FARAeroPartModule, Vector3d[]>>();

        private readonly Dictionary<FARAeroPartModule, bool> _stockBuried = new Dictionary<FARAeroPartModule, bool>();

        private readonly Dictionary<FARAeroPartModule, FARAeroPartModule.ProjectedArea> _wingClaimDict =
            new Dictionary<FARAeroPartModule, FARAeroPartModule.ProjectedArea>(ObjectReferenceEqualityComparer<
                                                                                   FARAeroPartModule>.Default);

        private readonly List<FARAeroPartModule> includedModules = new List<FARAeroPartModule>();
        private readonly List<float> weighting = new List<float>();

        private VehicleVoxel _voxel;
        private VoxelCrossSection[] _vehicleCrossSection = Array.Empty<VoxelCrossSection>();

        /// <summary>
        ///     A body section's outline for the wings' planform (FlatPlanformAhead): its centre and in-plane axes in the
        ///     vehicle's frame (the voxel's local one, the vessel transform's) and the body's breadth along each (m, the
        ///     wings apart, as the Newtonian crossflow's)
        /// </summary>
        private struct PlanformSection
        {
            public Vector3 Center, AxisX, AxisY;
            public float BreadthX, BreadthY;
        }

        // the last voxelization's body sections, replaced whole when it finishes (read from the main thread)
        private PlanformSection[] _planformSections = Array.Empty<PlanformSection>();

        // a body section this much broader across the wing's span than deep is flat: a chine or a strake, part of the
        // lifting planform (a round fuselage, or the X-15's with its side tunnels, is not)
        internal const double FlatPlanformRatio = 1.5;

        // a wing's root body this much broader across the span than deep along the root chord is flat for the wing-body
        // interference (FARDebugValues.flatBodyWing): the XB-70A's duct box 2.6, the YF-12A's chines 4.1; the X-15's
        // side tunnels 1.5, the F-104's 1.4 and a 737's wing root fairing 1.8 are not (their factors stay)
        internal const double FlatBodyRatio = 2.0;
        private double[] _ductedAreaAdjustment = new double[1];

        private int _voxelCount;

        private double _maxCrossSectionArea;

        private Matrix4x4 _worldToLocalMatrix, _localToWorldMatrix;

        private Vector3d _voxelLowerRightCorner;
        private double _voxelElementSize;
        private double _sectionThickness;

        private Vector3 _vehicleMainAxis;
        //CalculateVehicleSpanAxis's: zero for a craft without a plane of symmetry
        private Vector3 _vehicleSpanAxis;
        private List<Part> _vehiclePartList;

        private List<GeometryPartModule> _currentGeoModules;

        private List<FARAeroPartModule> _currentAeroModules = new List<FARAeroPartModule>();
        private List<FARAeroPartModule> _newAeroModules = new List<FARAeroPartModule>();

        private List<FARAeroPartModule> _currentUnusedAeroModules = new List<FARAeroPartModule>();
        private List<FARAeroPartModule> _newUnusedAeroModules = new List<FARAeroPartModule>();
        // wing panels with no voxel of their own at the last update (LEGACY_UpdateWingAerodynamicModels)
        private readonly List<FARWingAerodynamicModel> _orphanWingModels = new List<FARWingAerodynamicModel>();

        private List<FARAeroSection> _currentAeroSections = new List<FARAeroSection>();
        private List<FARAeroSection> _newAeroSections = new List<FARAeroSection>();

        private List<FARWingAerodynamicModel> _legacyWingModels = new List<FARWingAerodynamicModel>();

        private List<ICrossSectionAdjuster> activeAdjusters = new List<ICrossSectionAdjuster>();

        private int validSectionCount;
        private int firstSection;

        private bool visualizing;
        public bool Voxelizing { get; private set; }

        // a ForceCleanup asked for while a voxelization runs, left to the voxelization; under the lock, a voxelization's
        // end (with the cleanup left to it) and ForceCleanup come one after the other
        private readonly object _cleanupLock = new object();
        private volatile bool _cleanupRequested;

        public Bounds VoxelBounds
        {
            get { return _voxel?.Bounds ?? new Bounds(); }
        }

        public VehicleAerodynamics()
        {
            if (currentlyUnusedSections == null)
                currentlyUnusedSections = new Stack<FARAeroSection>();
        }

        public double Length { get; private set; }

        public double MaxCrossSectionArea
        {
            get { return _maxCrossSectionArea; }
        }

        public bool CalculationCompleted { get; private set; }

        public double SonicDragArea { get; private set; }

        public double CriticalMach { get; private set; }

        public double SectionThickness
        {
            get { return _sectionThickness; }
        }

        public void ForceCleanup()
        {
            // while a voxelization runs (queued or on its thread) it does the cleanup when it ends: done now, the model
            // it is building would never be given back to the chunk pool, and it would go on with these cleared under it.
            // The voxelization thread can wait on the main thread's tasks, so this cannot wait for it.
            lock (_cleanupLock)
            {
                if (Voxelizing)
                    _cleanupRequested = true;
                else
                    Cleanup(true);
            }
        }

        /// <summary>
        /// Gives the voxel model's chunks back and drops the lists. Off the main thread (a cleanup left to the
        /// voxelization) only the chunks: clearing the debug voxel mesh waits on the main thread, which runs no FAR tasks
        /// once the editor has gone, and the mesh goes with the scene.
        /// </summary>
        private void Cleanup(bool onMainThread)
        {
            if (_voxel != null)
            {
                if (onMainThread)
                    _voxel.CleanupVoxel();
                else
                    _voxel.RecycleVoxelChunks();
                _voxel = null;
            }

            _vehicleCrossSection = null;
            _ductedAreaAdjustment = null;

            _currentAeroModules = null;
            _newAeroModules = null;

            _currentUnusedAeroModules = null;
            _newUnusedAeroModules = null;

            _currentAeroSections = null;
            _newAeroSections = null;

            _legacyWingModels = null;

            _vehiclePartList = null;

            activeAdjusters = null;
        }

        private static void GenerateIndexSqrtLookup(int numStations)
        {
            indexSqrt = new double[numStations];
            for (int i = 0; i < numStations; i++)
                indexSqrt[i] = Math.Sqrt(i);
        }

        //Used by other classes to update their aeroModule and aeroSection lists
        //When these functions fire, all the data that was once restricted to the voxelization thread is passed over to the main unity thread

        public void GetNewAeroData(
            out List<FARAeroPartModule> aeroModules,
            out List<FARAeroPartModule> unusedAeroModules,
            out List<FARAeroSection> aeroSections,
            out List<FARWingAerodynamicModel> legacyWingModel
        )
        {
            CalculationCompleted = false;
            List<FARAeroPartModule> tmpAeroModules = _currentAeroModules;
            aeroModules = _currentAeroModules = _newAeroModules;
            _newAeroModules = tmpAeroModules;

            List<FARAeroSection> tmpAeroSections = _currentAeroSections;
            aeroSections = _currentAeroSections = _newAeroSections;
            _newAeroSections = tmpAeroSections;

            tmpAeroModules = _currentUnusedAeroModules;
            unusedAeroModules = _currentUnusedAeroModules = _newUnusedAeroModules;
            _newUnusedAeroModules = tmpAeroModules;


            legacyWingModel = LEGACY_UpdateWingAerodynamicModels();
        }

        public void GetNewAeroData(out List<FARAeroPartModule> aeroModules, out List<FARAeroSection> aeroSections)
        {
            CalculationCompleted = false;
            List<FARAeroPartModule> tmpAeroModules = _currentAeroModules;
            aeroModules = _currentAeroModules = _newAeroModules;
            _newAeroModules = tmpAeroModules;

            List<FARAeroSection> tmpAeroSections = _currentAeroSections;
            aeroSections = _currentAeroSections = _newAeroSections;
            _newAeroSections = tmpAeroSections;

            tmpAeroModules = _currentUnusedAeroModules;
            _currentUnusedAeroModules = _newUnusedAeroModules;
            _newUnusedAeroModules = tmpAeroModules;

            LEGACY_UpdateWingAerodynamicModels();
        }

        private List<FARWingAerodynamicModel> LEGACY_UpdateWingAerodynamicModels()
        {
            _legacyWingModels.Clear();
            foreach (FARAeroPartModule aeroModule in _currentAeroModules)
            {
                Part p = aeroModule.part;
                if (!p)
                    continue;
                if (p.FindModuleImplementingFast<FARWingAerodynamicModel>() is FARWingAerodynamicModel w)
                {
                    w.BodyCriticalMach = CriticalMach;
                    w.isShielded = false;
                    w.NUFAR_ClearExposedAreaFactor();
                    _legacyWingModels.Add(w);
                }
                else if (p.FindModuleImplementingFast<FARControllableSurface>() is FARControllableSurface c)
                {
                    c.BodyCriticalMach = CriticalMach;
                    c.isShielded = false;
                    c.NUFAR_ClearExposedAreaFactor();
                    _legacyWingModels.Add(c);
                }
            }

            // with FARDebugValues.modelFixes the panels with no voxel of their own (a hinge on one took them all) measured
            // too, on no faces of their own (their projected areas cleared, see CalculateVesselAeroProperties) and those
            // they share (wingSharedVoxels): left as they were, they kept the last voxelization's exposure, and their
            // mirror images averaged it in. Not in the list returned: no voxel, no part in the body's sections
            _orphanWingModels.Clear();
            if (FARDebugValues.modelFixes && _currentUnusedAeroModules != null)
                foreach (FARAeroPartModule aeroModule in _currentUnusedAeroModules)
                    if (aeroModule && aeroModule.part &&
                        aeroModule.part.FindModuleImplementingFast<FARWingAerodynamicModel>() is FARWingAerodynamicModel orphan)
                    {
                        orphan.isShielded = false;
                        orphan.NUFAR_ClearExposedAreaFactor();
                        _orphanWingModels.Add(orphan);
                    }

            foreach (FARWingAerodynamicModel w in _legacyWingModels.Concat(_orphanWingModels))
                w.NUFAR_CalculateExposedAreaFactor();

            foreach (FARWingAerodynamicModel w in _legacyWingModels.Concat(_orphanWingModels))
                w.NUFAR_SetExposedAreaFactor();
            foreach (FARWingAerodynamicModel w in _legacyWingModels.Concat(_orphanWingModels))
                w.NUFAR_UpdateShieldingStateFromAreaFactor();
            return _legacyWingModels;
        }

        //returns various data for use in displaying outside this class

        public Matrix4x4 VoxelAxisToLocalCoordMatrix()
        {
            return Matrix4x4.TRS(Vector3.zero, Quaternion.FromToRotation(_vehicleMainAxis, Vector3.up), Vector3.one);
        }

        public double FirstSectionXOffset()
        {
            double offset = Vector3d.Dot(_vehicleMainAxis, _voxelLowerRightCorner);
            offset += firstSection * _sectionThickness;

            return offset;
        }

        public double[] GetPressureCoeffs()
        {
            var pressureCoeffs = new double[validSectionCount];
            return GetPressureCoeffs(pressureCoeffs);
        }

        public double[] GetPressureCoeffs(double[] pressureCoeffs)
        {
            for (int i = firstSection; i < validSectionCount + firstSection; i++)
                pressureCoeffs[i - firstSection] = _vehicleCrossSection[i].cpSonicForward;

            return pressureCoeffs;
        }


        public double[] GetCrossSectionAreas()
        {
            var areas = new double[validSectionCount];
            return GetCrossSectionAreas(areas);
        }

        public double[] GetCrossSectionAreas(double[] areas)
        {
            for (int i = firstSection; i < validSectionCount + firstSection; i++)
                areas[i - firstSection] = _vehicleCrossSection[i].area;

            return areas;
        }

        public double[] GetCrossSection2ndAreaDerivs()
        {
            var areaDerivs = new double[validSectionCount];
            return GetCrossSection2ndAreaDerivs(areaDerivs);
        }

        public double[] GetCrossSection2ndAreaDerivs(double[] areaDerivs)
        {
            for (int i = firstSection; i < validSectionCount + firstSection; i++)
                areaDerivs[i - firstSection] = _vehicleCrossSection[i].secondAreaDeriv;

            return areaDerivs;
        }

        //Handling for display of debug voxels

        private void ClearDebugVoxel()
        {
            _voxel?.ClearVisualVoxels();
            visualizing = false;
        }

        private void DisplayDebugVoxels(Matrix4x4 localToWorldMatrix)
        {
            // none while a new one is built
            if (_voxel == null)
                return;
            _voxel.VisualizeVoxel(localToWorldMatrix);
            visualizing = true;
        }

        public void DebugVisualizeVoxels(Matrix4x4 localToWorldMatrix)
        {
            if (visualizing)
                ClearDebugVoxel();
            else
                DisplayDebugVoxels(localToWorldMatrix);
        }

        //This function will attempt to voxelize the vessel, as long as it isn't being voxelized currently all data that is on the Unity thread should be processed here before being passed to the other threads
        public bool TryVoxelUpdate(
            Matrix4x4 worldToLocalMatrix,
            Matrix4x4 localToWorldMatrix,
            int voxelCount,
            List<Part> vehiclePartList,
            List<GeometryPartModule> currentGeoModules,
            bool updateGeometryPartModules = true,
            Vessel vessel = null
        )
        {
            //set to true when this function ends; only continue to voxelizing if the voxelization thread has not been queued
            //this should catch conditions where this function is called again before the voxelization thread starts
            if (Voxelizing)
                return false;
            //only continue if the voxelizing thread has not locked this object
            if (!Monitor.TryEnter(this, 0))
                return false;
            try
            {
                //ensure that the main thread isn't going to try to read the updated section data while it is being worked with
                CalculationCompleted = false;
                //Bunch of voxel setup data
                _voxelCount = voxelCount;

                _worldToLocalMatrix = worldToLocalMatrix;
                _localToWorldMatrix = localToWorldMatrix;
                _vehiclePartList = vehiclePartList;
                _currentGeoModules = currentGeoModules;

                _partWorldToLocalMatrixDict.Clear();

                foreach (GeometryPartModule g in _currentGeoModules)
                {
                    _partWorldToLocalMatrixDict.Add(g.part, new PartTransformInfo(g.part.partTransform));
                    if (updateGeometryPartModules)
                        g.UpdateTransformMatrixList(_worldToLocalMatrix);
                }

                CaptureStockCandidates(vehiclePartList, currentGeoModules, worldToLocalMatrix);

                _vehicleMainAxis = CalculateVehicleMainAxis();
                _vehicleSpanAxis = CalculateVehicleSpanAxis();
                //If the voxel still exists, cleanup everything so we can continue;
                visualizing = false;

                // its chunks go back to the pool for the new one: nothing may use or give back the old one after this
                _voxel?.CleanupVoxel();
                _voxel = null;

                //set flag so that this function can't run again before voxelizing completes and queue voxelizing thread
                Voxelizing = true;
                VoxelizationThreadpool.Instance.QueueVoxelization(() => CreateVoxel(vessel));
                return true;
            }
            finally
            {
                Monitor.Exit(this);
            }
        }

        // Main thread: each part with a stock lifting surface (ModuleLiftingSurface) and no voxels of its own, with points
        // over its meshes - each mesh's bounds' centre and corners a fifth of the way in - in the vessel's frame
        private void CaptureStockCandidates(List<Part> parts, List<GeometryPartModule> geoModules, Matrix4x4 worldToLocal)
        {
            _stockCandidates.Clear();
            if (parts == null)
                return;
            var voxelized = new HashSet<Part>();
            if (geoModules != null)
                foreach (GeometryPartModule g in geoModules)
                    if (g != null)
                        voxelized.Add(g.part);
            foreach (Part p in parts)
            {
                if (p == null || voxelized.Contains(p) || p.FindModuleImplementingFast<ModuleLiftingSurface>() == null)
                    continue;
                if (!(p.FindModuleImplementingFast<FARAeroPartModule>() is FARAeroPartModule m))
                    continue;
                var points = new List<Vector3d>();
                foreach (MeshFilter mf in p.FindModelComponents<MeshFilter>())
                {
                    if (mf == null || mf.sharedMesh == null || !mf.gameObject.activeInHierarchy)
                        continue;
                    Bounds b = mf.sharedMesh.bounds;
                    Matrix4x4 toLocal = worldToLocal * mf.transform.localToWorldMatrix;
                    points.Add(toLocal.MultiplyPoint3x4(b.center));
                    for (int c = 0; c < 8; c++)
                    {
                        var corner = new Vector3((c & 1) == 0 ? -1 : 1, (c & 2) == 0 ? -1 : 1, (c & 4) == 0 ? -1 : 1);
                        points.Add(toLocal.MultiplyPoint3x4(b.center + Vector3.Scale(b.extents * 0.8f, corner)));
                    }
                }

                _stockCandidates.Add(new KeyValuePair<FARAeroPartModule, Vector3d[]>(m, points.ToArray()));
            }
        }

        //And this actually creates the voxel and then begins the aero properties determination
        private void CreateVoxel(Vessel vessel = null)
        {
            lock (this) //lock this object to prevent race with main thread
            {
                try
                {
                    // cleaned up before it started or while it was built: nobody wants the result
                    if (_cleanupRequested)
                        return;
                    //Actually voxelize it
                    _voxel = VehicleVoxel.CreateNewVoxel(_currentGeoModules, _voxelCount, vessel: vessel);
                    if (_cleanupRequested)
                        return;
                    if (_vehicleCrossSection.Length < _voxel.MaxArrayLength)
                        _vehicleCrossSection = _voxel.EmptyCrossSectionArray;

                    _voxelLowerRightCorner = _voxel.LocalLowerRightCorner;
                    _voxelElementSize = _voxel.ElementSize;

                    CalculateVesselAeroProperties();
                    CalculationCompleted = true;
                }
                catch (Exception e)
                {
                    ThreadSafeDebugLogger.Exception(e);
                }
                finally
                {
                    //Always, when we finish up, if we're in flight, cleanup the voxel
                    if (HighLogic.LoadedSceneIsFlight && !FARConfig.Voxelization.DebugInFlight && _voxel != null)
                    {
                        _voxel.CleanupVoxel();
                        _voxel = null;
                    }

                    //And unset the flag so that the main thread can queue it again, a cleanup left to this done first
                    lock (_cleanupLock)
                    {
                        if (_cleanupRequested)
                            Cleanup(false);
                        _cleanupRequested = false;
                        Voxelizing = false;
                    }
                }
            }
        }


        /// <summary>
        /// The craft's span axis (vessel frame, across the main axis), the one of its two lateral axes its wings' area
        /// lies along: where one holds twice the other's (CalculateVehicleMainAxis' rule), the craft has a plane of
        /// symmetry across it, a plane's. Zero for none: a rocket, cruciform or three fins, no wings. Each panel counts
        /// its area by how far its span (its part's x) points along each.
        /// </summary>
        private Vector3 CalculateVehicleSpanAxis()
        {
            Vector3 main = _vehicleMainAxis.normalized;
            Vector3[] axes = { Vector3.right, Vector3.up, Vector3.forward };
            int along = 0;
            for (int k = 1; k < 3; k++)
                if (Math.Abs(Vector3.Dot(axes[k], main)) > Math.Abs(Vector3.Dot(axes[along], main)))
                    along = k;
            Vector3 a = Vector3.ProjectOnPlane(axes[(along + 1) % 3], main).normalized;
            Vector3 b = Vector3.Cross(main, a).normalized;

            double sa = 0, sb = 0;
            foreach (Part p in _vehiclePartList)
            {
                if (p == null || !(p.FindModuleImplementingFast<FARWingAerodynamicModel>() is FARWingAerodynamicModel w) ||
                    !(w.S > 0))
                    continue;
                Vector3 span = _worldToLocalMatrix.MultiplyVector(p.partTransform.right).normalized;
                sa += w.S * Math.Abs(Vector3.Dot(span, a));
                sb += w.S * Math.Abs(Vector3.Dot(span, b));
            }

            if (sa > 2 * sb)
                return a;
            if (sb > 2 * sa)
                return b;
            return Vector3.zero;
        }

        private Vector3 CalculateVehicleMainAxis()
        {
            Vector3 axis = Vector3.zero;
            var hitParts = new HashSet<Part>();

            bool hasPartsForAxis = false;

            foreach (Part p in _vehiclePartList)
            {
                if (p == null || hitParts.Contains(p))
                    continue;

                // Could be left null if a launch clamp
                var geoModule = p.FindModuleImplementingFast<GeometryPartModule>();

                hitParts.Add(p);

                Vector3 tmpCandVector = Vector3.zero;
                Vector3 candVector = Vector3.zero;

                //intakes are probably pointing in the direction we're gonna be going in
                if (p.FindModuleImplementingFast<ModuleResourceIntake>() is ModuleResourceIntake intake)
                {
                    Transform intakeTrans = p.FindModelTransform(intake.intakeTransformName);
                    if (!(intakeTrans is null))
                        candVector = intakeTrans.TransformDirection(Vector3.forward);
                }
                //aggregate wings for later calc...
                else if (geoModule == null ||
                         geoModule.IgnoreForMainAxis ||
                         p.HasModuleImplementingFast<FARWingAerodynamicModel>() ||
                         p.HasModuleImplementingFast<FARControllableSurface>() ||
                         p.HasModuleImplementingFast<ModuleWheelBase>() ||
                         p.Modules.Contains("KSPWheelBase"))
                {
                    continue;
                }
                else
                {
                    if (p.srfAttachNode != null && p.srfAttachNode.attachedPart != null)
                    {
                        tmpCandVector = p.srfAttachNode.orientation;
                        tmpCandVector = new Vector3(0,
                                                    Math.Abs(tmpCandVector.x) + Math.Abs(tmpCandVector.z),
                                                    Math.Abs(tmpCandVector.y));

                        if (p.srfAttachNode.position.sqrMagnitude.NearlyEqual(0) && tmpCandVector == Vector3.forward)
                            tmpCandVector = Vector3.up;

                        if (tmpCandVector.z > tmpCandVector.x && tmpCandVector.z > tmpCandVector.y)
                            tmpCandVector = Vector3.forward;
                        else if (tmpCandVector.y > tmpCandVector.x && tmpCandVector.y > tmpCandVector.z)
                            tmpCandVector = Vector3.up;
                        else
                            tmpCandVector = Vector3.right;
                    }
                    else
                    {
                        tmpCandVector = Vector3.up;
                    }

                    candVector = p.partTransform.TransformDirection(tmpCandVector);
                }

                foreach (Part q in p.symmetryCounterparts)
                {
                    if (q == null || hitParts.Contains(q))
                        continue;

                    hitParts.Add(q);

                    //intakes are probably pointing in the direction we're gonna be going in
                    if (q.FindModuleImplementingFast<ModuleResourceIntake>() is ModuleResourceIntake intake2)
                    {
                        Transform intakeTrans = q.FindModelTransform(intake2.intakeTransformName);
                        if (!(intakeTrans is null))
                            candVector += intakeTrans.TransformDirection(Vector3.forward);
                    }
                    else
                    {
                        candVector += q.partTransform.TransformDirection(tmpCandVector);
                    }
                }

                //set that we will get a valid axis out of this operation
                hasPartsForAxis = true;

                candVector = _worldToLocalMatrix.MultiplyVector(candVector);
                candVector.x = Math.Abs(candVector.x);
                candVector.y = Math.Abs(candVector.y);
                candVector.z = Math.Abs(candVector.z);

                Vector3 size = geoModule.overallMeshBounds.size;

                axis += size.x * size.y * size.z * candVector; //scale part influence by approximate size
            }

            if (axis == Vector3.zero)
                axis = Vector3.up; //something in case things fall through somehow

            if (!hasPartsForAxis)
                return Vector3.up; //welp, no parts that we can rely on for determining the axis; fall back to up
            float dotProdX = Math.Abs(Vector3.Dot(axis, Vector3.right));
            float dotProdY = Math.Abs(Vector3.Dot(axis, Vector3.up));
            float dotProdZ = Math.Abs(Vector3.Dot(axis, Vector3.forward));

            if (dotProdY > 2 * dotProdX && dotProdY > 2 * dotProdZ)
                return Vector3.up;

            if (dotProdX > 2 * dotProdY && dotProdX > 2 * dotProdZ)
                return Vector3.right;

            if (dotProdZ > 2 * dotProdX && dotProdZ > 2 * dotProdY)
                return Vector3.forward;

            //Otherwise, now we need to use axis, since it's obviously not close to anything else
            return axis.normalized;
        }

        //Smooths out area and area 2nd deriv distributions to deal with noise in the representation
        private static unsafe void GaussianSmoothCrossSections(
            VoxelCrossSection[] vehicleCrossSection,
            double stdDevCutoff,
            double lengthPercentFactor,
            double sectionThickness,
            double length,
            int frontIndex,
            int backIndex,
            int areaSmoothingIterations,
            int derivSmoothingIterations,
            double areaAheadOfFront,
            double areaBehindBack
        )
        {
            double stdDev = length * lengthPercentFactor;
            int numVals = (int)Math.Ceiling(stdDevCutoff * stdDev / sectionThickness);

            if (numVals <= 1)
                return;

            double* gaussianFactors = stackalloc double[numVals];
            double* prevUncorrectedVals = stackalloc double[numVals];
            double* futureUncorrectedVals = stackalloc double[numVals - 1];

            double invVariance = 1 / (stdDev * stdDev);

            //calculate Gaussian factors for each of the points that will be hit
            for (int i = 0; i < numVals; i++)
            {
                double factor = i * sectionThickness;
                factor *= factor;
                gaussianFactors[i] = Math.Exp(-0.5 * factor * invVariance);
            }

            //then sum them up...
            double sum = 0;
            for (int i = 0; i < numVals; i++)
                if (i == 0)
                    sum += gaussianFactors[i];
                else
                    sum += 2 * gaussianFactors[i];

            double invSum = 1 / sum; //and then use that to normalize the factors

            for (int i = 0; i < numVals; i++)
                gaussianFactors[i] *= invSum;

            //first smooth the area itself.  This has a greater effect on the 2nd deriv due to the effect of noise on derivatives
            for (int j = 0; j < areaSmoothingIterations; j++)
            {
                for (int i = 0; i < numVals; i++)
                    //set all the vals to 0 to prevent screwups between iterations
                    prevUncorrectedVals[i] = vehicleCrossSection[frontIndex].area;

                for (int i = frontIndex; i <= backIndex; i++) //area smoothing pass
                {
                    for (int k = numVals - 1; k > 0; k--)
                        prevUncorrectedVals[k] = prevUncorrectedVals[k - 1]; //shift prev vals down
                    double curValue = vehicleCrossSection[i].area;
                    prevUncorrectedVals[0] = curValue; //and set the central value


                    for (int k = 0; k < numVals - 1; k++) //update future vals
                        if (i + k < backIndex)
                            futureUncorrectedVals[k] = vehicleCrossSection[i + k + 1].area;
                        else
                            futureUncorrectedVals[k] = vehicleCrossSection[backIndex].area;
                    curValue = 0; //zero for coming calculations...

                    double borderScaling = 1; //factor to correct for the 0s lurking at the borders of the curve...

                    for (int k = 0; k < numVals; k++)
                    {
                        double val = prevUncorrectedVals[k];
                        double gaussianFactor = gaussianFactors[k];

                        curValue += gaussianFactor * val; //central and previous values;
                        if (val.NearlyEqual(0))
                            borderScaling -= gaussianFactor;
                    }

                    for (int k = 0; k < numVals - 1; k++)
                    {
                        double val = futureUncorrectedVals[k];
                        double gaussianFactor = gaussianFactors[k + 1];

                        curValue += gaussianFactor * val; //future values
                        if (val.NearlyEqual(0))
                            borderScaling -= gaussianFactor;
                    }

                    if (borderScaling > 0)
                        curValue /= borderScaling; //and now all of the 0s beyond the edge have been removed

                    vehicleCrossSection[i].area = curValue;
                }
            }

            CalculateCrossSectionSecondDerivs(vehicleCrossSection, numVals, frontIndex, backIndex, sectionThickness,
                                              areaAheadOfFront, areaBehindBack);

            //and now smooth the derivs
            for (int j = 0; j < derivSmoothingIterations; j++)
            {
                for (int i = 0; i < numVals; i++)
                    //set all the vals to 0 to prevent screwups between iterations
                    prevUncorrectedVals[i] = vehicleCrossSection[frontIndex].secondAreaDeriv;

                for (int i = frontIndex; i <= backIndex; i++) //deriv smoothing pass
                {
                    for (int k = numVals - 1; k > 0; k--)
                        prevUncorrectedVals[k] = prevUncorrectedVals[k - 1]; //shift prev vals down
                    double curValue = vehicleCrossSection[i].secondAreaDeriv;
                    prevUncorrectedVals[0] = curValue; //and set the central value


                    for (int k = 0; k < numVals - 1; k++) //update future vals
                        if (i + k < backIndex)
                            futureUncorrectedVals[k] = vehicleCrossSection[i + k + 1].secondAreaDeriv;
                        else
                            futureUncorrectedVals[k] = vehicleCrossSection[backIndex].secondAreaDeriv;
                    curValue = 0; //zero for coming calculations...

                    double borderScaling = 1; //factor to correct for the 0s lurking at the borders of the curve...

                    for (int k = 0; k < numVals; k++)
                    {
                        double val = prevUncorrectedVals[k];
                        double gaussianFactor = gaussianFactors[k];

                        curValue += gaussianFactor * val; //central and previous values;
                        if (val.NearlyEqual(0))
                            borderScaling -= gaussianFactor;
                    }

                    for (int k = 0; k < numVals - 1; k++)
                    {
                        double val = futureUncorrectedVals[k];
                        double gaussianFactor = gaussianFactors[k + 1];

                        curValue += gaussianFactor * val; //future values
                        if (val.NearlyEqual(0))
                            borderScaling -= gaussianFactor;
                    }

                    if (borderScaling > 0)
                        curValue /= borderScaling; //and now all of the 0s beyond the edge have been removed

                    vehicleCrossSection[i].secondAreaDeriv = curValue;
                }
            }
        }

        //Based on http://www.holoborodko.com/pavel/downloads/NoiseRobustSecondDerivative.pdf
        private static unsafe void CalculateCrossSectionSecondDerivs(
            VoxelCrossSection[] vehicleCrossSection,
            int oneSidedFilterLength,
            int frontIndex,
            int backIndex,
            double sectionThickness,
            double areaAheadOfFront,
            double areaBehindBack
        )
        {
            if (oneSidedFilterLength < 2)
            {
                oneSidedFilterLength = 2;
                ThreadSafeDebugLogger.Info("Needed to adjust filter length up");
            }
            else if (oneSidedFilterLength > 40)
            {
                oneSidedFilterLength = 40;
                ThreadSafeDebugLogger.Info("Reducing filter length to prevent overflow");
            }

            int M = oneSidedFilterLength;
            int N = M * 2 + 1;
            long* sK = stackalloc long[M + 1];

            for (int i = 0; i <= M; i++)
                sK[i] = CalculateSk(i, M, N);
            double denom = Math.Pow(2, N - 3);
            denom *= sectionThickness * sectionThickness;
            denom = 1 / denom;

            int lowIndex = Math.Max(frontIndex - 1, 0);
            int highIndex = Math.Min(backIndex + 1, vehicleCrossSection.Length - 1);

            for (int i = lowIndex + M; i <= highIndex - M; i++)
            {
                double secondDeriv = 0;
                if (i >= frontIndex && i <= backIndex)
                    secondDeriv = sK[0] * vehicleCrossSection[i].area;

                for (int k = 1; k <= M; k++)
                {
                    double forwardArea, backwardArea;

                    if (i + k <= backIndex)
                        backwardArea = vehicleCrossSection[i + k].area;
                    else
                        backwardArea = areaBehindBack; //an exhaust plume past the end, else nothing

                    if (i - k >= frontIndex)
                        forwardArea = vehicleCrossSection[i - k].area;
                    else
                        forwardArea = areaAheadOfFront;

                    secondDeriv += sK[k] * (forwardArea + backwardArea);
                }

                vehicleCrossSection[i].secondAreaDeriv = secondDeriv * denom;
            }

            //forward difference
            for (int i = frontIndex; i < lowIndex + M; i++)
            {
                double secondDeriv = 0;

                secondDeriv += vehicleCrossSection[i].area;
                if (i + 2 <= backIndex)
                    secondDeriv += vehicleCrossSection[i + 2].area;
                if (i + 1 <= backIndex)
                    secondDeriv -= 2 * vehicleCrossSection[i + 1].area;

                secondDeriv /= sectionThickness * sectionThickness;

                vehicleCrossSection[i].secondAreaDeriv = secondDeriv;
            }

            //backward difference
            for (int i = highIndex - M + 1; i <= backIndex; i++)
            {
                double secondDeriv = 0;

                secondDeriv += vehicleCrossSection[i].area;
                if (i - 2 >= frontIndex)
                    secondDeriv += vehicleCrossSection[i - 2].area;
                if (i - 1 >= frontIndex)
                    secondDeriv -= 2 * vehicleCrossSection[i - 1].area;

                secondDeriv /= sectionThickness * sectionThickness;

                vehicleCrossSection[i].secondAreaDeriv = secondDeriv;
            }
        }

        private static long CalculateSk(long k, int M, int N)
        {
            if (k > M)
                return 0;
            if (k == M)
                return 1;
            long val = (2 * N - 10) * CalculateSk(k + 1, M, N);
            val -= (N + 2 * k + 3) * CalculateSk(k + 2, M, N);
            val /= N - 2 * k - 1;

            return val;
        }

        private void AdjustCrossSectionForAirDucting(
            VoxelCrossSection[] vehicleCrossSection,
            List<GeometryPartModule> geometryModules,
            int front,
            int back,
            ref double maxCrossSectionArea
        )
        {
            foreach (GeometryPartModule g in geometryModules)
                g.GetICrossSectionAdjusters(activeAdjusters, _worldToLocalMatrix, _vehicleMainAxis);

            double intakeArea = 0;
            double engineExitArea = 0;

            foreach (ICrossSectionAdjuster adjuster in activeAdjusters)
                switch (adjuster)
                {
                    case AirbreathingEngineCrossSectionAdjuster _:
                        engineExitArea += Math.Abs(adjuster.AreaRemovedFromCrossSection());
                        break;
                    case IntakeCrossSectionAdjuster _:
                        intakeArea += Math.Abs(adjuster.AreaRemovedFromCrossSection());
                        break;
                    case IntegratedIntakeEngineCrossSectionAdjuster _:
                        engineExitArea += Math.Abs(adjuster.AreaRemovedFromCrossSection());
                        intakeArea += Math.Abs(adjuster.AreaRemovedFromCrossSection());
                        break;
                }

            //if they exist, go through the calculations
            if (!intakeArea.NearlyEqual(0) && !engineExitArea.NearlyEqual(0))
            {
                if (_ductedAreaAdjustment.Length != vehicleCrossSection.Length)
                    _ductedAreaAdjustment = new double[vehicleCrossSection.Length];


                int frontMostIndex = -1, backMostIndex = -1;

                //sweep through entire vehicle
                for (int i = 0; i < _ductedAreaAdjustment.Length; i++)
                {
                    double ductedArea = 0; //area based on the voxel size
                    double voxelCountScale = _voxelElementSize * _voxelElementSize;
                    //and all the intakes / engines
                    if (i >= front && i <= back)
                    {
                        foreach (ICrossSectionAdjuster adjuster in activeAdjusters)
                        {
                            if (adjuster.IntegratedCrossSectionIncreaseDecrease())
                                continue;

                            if (adjuster.AreaRemovedFromCrossSection().NearlyEqual(0))
                                continue;

                            Part p = adjuster.GetPart();

                            //see if you can find that in this section
                            if (!vehicleCrossSection[i]
                                 .partSideAreaValues.TryGetValue(p, out VoxelCrossSection.SideAreaValues val))
                                continue;
                            if (adjuster.AreaRemovedFromCrossSection() > 0)
                                ductedArea += Math.Max(0,
                                                       val.crossSectionalAreaCount * voxelCountScale +
                                                       adjuster.AreaThreshold());
                            else
                                ductedArea -= Math.Max(0,
                                                       val.crossSectionalAreaCount * voxelCountScale +
                                                       adjuster.AreaThreshold());
                        }

                        ductedArea *= 0.75;

                        if (!ductedArea.NearlyEqual(0))
                            if (frontMostIndex < 0)
                                frontMostIndex = i;
                            else
                                backMostIndex = i;
                    }

                    _ductedAreaAdjustment[i] = ductedArea;
                }

                double tmpArea = _ductedAreaAdjustment[0];

                for (int i = 1; i < _ductedAreaAdjustment.Length; i++)
                {
                    double areaAdjustment = _ductedAreaAdjustment[i];
                    double prevAreaAdjustment = tmpArea;

                    tmpArea = areaAdjustment; //store for next iteration

                    if (areaAdjustment <= 0 || prevAreaAdjustment <= 0)
                        continue;
                    double areaChange = areaAdjustment - prevAreaAdjustment;
                    if (areaChange > 0)
                        //this transforms this into a change in area, but only for increases (intakes)
                    {
                        _ductedAreaAdjustment[i] = areaChange;
                    }
                    else
                    {
                        tmpArea = prevAreaAdjustment;
                        _ductedAreaAdjustment[i] = 0;
                    }
                }

                tmpArea = _ductedAreaAdjustment[_ductedAreaAdjustment.Length - 1];

                for (int i = _ductedAreaAdjustment.Length - 1; i >= 0; i--)
                {
                    double areaAdjustment = _ductedAreaAdjustment[i];
                    double prevAreaAdjustment = tmpArea;

                    tmpArea = areaAdjustment; //store for next iteration

                    if (areaAdjustment >= 0 || prevAreaAdjustment >= 0)
                        continue;
                    double areaChange = areaAdjustment - prevAreaAdjustment;
                    if (areaChange < 0)
                        //this transforms this into a change in area, but only for decreases (engines)
                    {
                        _ductedAreaAdjustment[i] = areaChange;
                    }
                    else
                    {
                        tmpArea = prevAreaAdjustment;
                        _ductedAreaAdjustment[i] = 0;
                    }
                }

                for (int i = _ductedAreaAdjustment.Length - 1; i >= 0; i--)
                {
                    double areaAdjustment = 0;
                    for (int j = 0; j <= i; j++)
                        areaAdjustment += _ductedAreaAdjustment[j];

                    _ductedAreaAdjustment[i] = areaAdjustment;
                }

                for (int i = 0; i < vehicleCrossSection.Length; i++)
                {
                    double ductedArea = 0; //area based on the voxel size
                    double actualArea = 0; //area based on intake and engine data

                    //and all the intakes / engines
                    foreach (ICrossSectionAdjuster adjuster in activeAdjusters)
                    {
                        if (!adjuster.IntegratedCrossSectionIncreaseDecrease())
                            continue;

                        Part p = adjuster.GetPart();

                        //see if you can find that in this section
                        if (!vehicleCrossSection[i]
                             .partSideAreaValues.TryGetValue(p, out VoxelCrossSection.SideAreaValues val))
                            continue;
                        ductedArea += val.crossSectionalAreaCount;
                        actualArea += adjuster.AreaRemovedFromCrossSection();
                    }

                    ductedArea *= _voxelElementSize * _voxelElementSize * 0.75;

                    if (Math.Abs(actualArea) < Math.Abs(ductedArea))
                        ductedArea = actualArea;

                    if (!ductedArea.NearlyEqual(0))
                        if (i < frontMostIndex)
                            frontMostIndex = i;
                        else if (i > backMostIndex)
                            backMostIndex = i;

                    _ductedAreaAdjustment[i] += ductedArea;
                }

                int index = _ductedAreaAdjustment.Length - 1;
                double endVoxelArea = _ductedAreaAdjustment[index];

                double currentArea = endVoxelArea;

                while (currentArea > 0)
                {
                    currentArea -= endVoxelArea;
                    _ductedAreaAdjustment[index] = currentArea;

                    --index;

                    if (index < 0)
                        break;

                    currentArea = _ductedAreaAdjustment[index];
                }

                maxCrossSectionArea = 0;
                //put upper limit on area lost
                for (int i = 0; i < vehicleCrossSection.Length; i++)
                {
                    double areaUnchanged = vehicleCrossSection[i].area;
                    double areaChanged = -_ductedAreaAdjustment[i];
                    if (areaChanged > 0)
                        areaChanged = 0;
                    areaChanged += areaUnchanged;

                    double tmpTotalArea = Math.Max(0.15 * areaUnchanged, areaChanged);
                    if (tmpTotalArea > maxCrossSectionArea)
                        maxCrossSectionArea = tmpTotalArea;

                    vehicleCrossSection[i].area = tmpTotalArea;
                }
            }

            AddExhaustPlumes(vehicleCrossSection, geometryModules, front, back, ref maxCrossSectionArea);
            AddRocketBells(vehicleCrossSection, geometryModules, front, back, ref maxCrossSectionArea);

            activeAdjusters.Clear();
        }

        /// <summary>
        ///     A rocket's nozzle holds its exhaust: from the throat to the exit its cross-sections are taken full to the bell's
        ///     outline (FARDebugValues.rocketBellPlume). A bell modelled as a thin shell voxelizes hollow, its area the shell's
        ///     (RO's F-1, about 1.5 m2 of its 9.8 m2 exit): the vehicle's area then closes to almost nothing past its base, a
        ///     boattail the plume doesn't have, and the base its plume fills (NozzleExitArea) is the shell's. The engine: its
        ///     outer end (in its vertices the end farther from the vehicle's middle, in its sections the end nearer the
        ///     vehicle's end) at the vehicle's end and not a tip, its exit (not an escape tower, nor an upper stage's engine
        ///     in its interstage). The outline: its largest vertex distance from its own axis (through its meshes' bounds,
        ///     along the vehicle's) in each of its sections, between its vertices interpolated, from the exit in no wider
        ///     than nearer the exit (the bell, then its throat's circle: not the turbopumps or a manifold ring). The fill: the
        ///     outline less the engine's share of the section's area (its voxel count scaled to the section's area, a thin
        ///     shell's voxels being partly filled); its count in the section at least the outline's, for its exit's base.
        /// </summary>
        private void AddRocketBells(
            VoxelCrossSection[] sections,
            List<GeometryPartModule> geometryModules,
            int front,
            int back,
            ref double maxCrossSectionArea
        )
        {
            if (back <= front || !FARDebugValues.rocketBellPlume)
                return;
            Vector3 axis = _vehicleMainAxis.normalized;
            double voxelArea = _voxelElementSize * _voxelElementSize;
            int count = back - front + 1;
            //the vehicle's middle along the axis (its parts' bounds' centres), in the vertices' frame
            double middle = 0;
            int parts = 0;
            foreach (GeometryPartModule g in geometryModules)
                if (g.part != null)
                {
                    middle += Vector3.Dot(g.overallMeshBounds.center, axis);
                    parts++;
                }

            if (parts == 0)
                return;
            middle /= parts;
            //each section's area over its parts' voxel counts: a part's count is of every voxel it touches, a thin shell's
            //(a bell's) only partly filled, so its share of the area is its count scaled by this
            var share = new double[count];
            for (int i = front; i <= back; i++)
            {
                double counted = 0;
                if (sections[i].partSideAreaValues != null)
                    foreach (VoxelCrossSection.SideAreaValues v in sections[i].partSideAreaValues.Values)
                        counted += v.crossSectionalAreaCount * voxelArea;
                share[i - front] = counted > 0 ? Math.Min(sections[i].area / counted, 1) : 1;
            }
            foreach (GeometryPartModule g in geometryModules)
            {
                Part p = g.part;
                if (p == null || g.meshDataList == null || RocketEngine(p) == null)
                    continue;
                Vector3 centre = g.overallMeshBounds.center;
                //the sections the engine's voxels are in and its vertices' span along the axis, matched at its outer end:
                //in the vertices the end farther from the vehicle's middle, in the sections the end nearer the vehicle's end
                int vFirst = -1, vLast = -1;
                for (int i = front; i <= back; i++)
                    if (sections[i].partSideAreaValues != null && sections[i].partSideAreaValues.ContainsKey(p))
                    {
                        if (vFirst < 0)
                            vFirst = i;
                        vLast = i;
                    }

                double aMin = double.MaxValue, aMax = double.MinValue;
                foreach (GeometryMesh m in g.meshDataList)
                {
                    if (m == null || !m.valid || !m.gameObjectActiveInHierarchy)
                        continue;
                    foreach (Vector3 v in m.vertices)
                    {
                        double a = Vector3.Dot(v, axis);
                        aMin = Math.Min(aMin, a);
                        aMax = Math.Max(aMax, a);
                    }
                }

                if (vFirst < 0 || vLast <= vFirst || aMax <= aMin)
                {
                    ThreadSafeDebugLogger.Info($"Rocket bell {p.partInfo.name}: skipped, voxels in sections {vFirst}-{vLast}, " +
                                               $"vertices {aMin:F2}-{aMax:F2} m along the axis");
                    continue;
                }

                bool outerAtMax = aMax - middle > middle - aMin;
                bool outerAtLast = back - vLast < vFirst - front;
                double perIndex = (aMax - aMin) / (vLast - vFirst + 1);
                var radius = new double[count];
                foreach (GeometryMesh m in g.meshDataList)
                {
                    if (m == null || !m.valid || !m.gameObjectActiveInHierarchy)
                        continue;
                    foreach (Vector3 v in m.vertices)
                    {
                        double a = Vector3.Dot(v, axis);
                        int k = (int)Math.Floor((outerAtMax ? aMax - a : a - aMin) / perIndex);
                        k = Math.Max(0, Math.Min(k, vLast - vFirst));
                        int i = outerAtLast ? vLast - k : vFirst + k;
                        Vector3 d = v - centre;
                        double r = (d - axis * Vector3.Dot(d, axis)).magnitude;
                        if (r > radius[i - front])
                            radius[i - front] = r;
                    }
                }

                int first = Array.FindIndex(radius, r => r > 0), last = Array.FindLastIndex(radius, r => r > 0);
                if (first < 0 || last <= first)
                {
                    ThreadSafeDebugLogger.Info($"Rocket bell {p.partInfo.name}: skipped, outline in {first}-{last} (voxels {vFirst}-{vLast})");
                    continue;
                }
                //the sections between the engine's vertices: their outline between theirs
                for (int j = first + 1, k = first; j <= last; j++)
                {
                    if (radius[j] <= 0)
                        continue;
                    for (int q = k + 1; q < j; q++)
                        radius[q] = radius[k] + (radius[j] - radius[k]) * (q - k) / (j - k);
                    k = j;
                }

                //the exit: the outer end, at the end of the vehicle and not a tip (the exhaust leaves there: not an escape
                //tower, its tip at the end and its cover's skirt inside, nor an upper stage's engine in its interstage)
                int exit = outerAtLast ? last : first, inner = outerAtLast ? first : last, step = outerAtLast ? -1 : 1;
                int end = outerAtLast ? back : front;
                if (Math.Abs(exit + front - end) > Math.Max(3, 0.03 * (back - front)) || radius[exit] < 0.5 * radius[inner])
                {
                    ThreadSafeDebugLogger.Info($"Rocket bell {p.partInfo.name}: skipped, outer end {exit + front} (r {radius[exit]:F2} m) " +
                                               $"not an exit at the vehicle's {end} (inner r {radius[inner]:F2} m)");
                    continue;
                }

                //the exhaust's outline: from the exit in, the engine's own no wider than it is nearer the exit - the bell,
                //then its throat's circle up the rest (not the turbopumps or a manifold ring, nor a fairing around its top)
                for (int j = exit + step; j >= first && j <= last; j += step)
                    radius[j] = Math.Min(radius[j], radius[j - step]);
                double filled = 0;
                for (int j = first; j <= last; j++)
                {
                    int i = j + front;
                    double outline = Math.PI * radius[j] * radius[j];
                    Dictionary<Part, VoxelCrossSection.SideAreaValues> shares = sections[i].partSideAreaValues;
                    double own = 0;
                    VoxelCrossSection.SideAreaValues values = null;
                    if (shares != null && shares.TryGetValue(p, out values))
                        own = values.crossSectionalAreaCount * voxelArea * share[j];
                    double fill = outline - own;
                    if (fill <= 0)
                        continue;
                    sections[i].area += fill;
                    filled += fill;
                    if (values != null)
                        values.crossSectionalAreaCount = Math.Max(values.crossSectionalAreaCount, outline / voxelArea);
                    else if (shares != null)
                        shares[p] = new VoxelCrossSection.SideAreaValues { crossSectionalAreaCount = outline / voxelArea };
                    if (sections[i].area > maxCrossSectionArea)
                        maxCrossSectionArea = sections[i].area;
                }

                ThreadSafeDebugLogger.Info($"Rocket bell {p.partInfo.name}: sections {first + front}-{last + front}, exit " +
                                           $"{exit + front} r {radius[exit]:F2} m, throat r {radius[inner]:F2} m, " +
                                           $"filled {filled * _sectionThickness:F2} m3");
            }
        }

        //the area the air-breathing engines' exhaust carries past the vehicle's back (and front, for one facing aft)
        private double _plumeAreaBehindBack, _plumeAreaAheadOfFront;
        //the engines exhausting toward the back: their nozzles' last sections and plume areas (BluntBaseArea)
        private readonly List<(int nozzle, double plume)> _aftPlumes = new List<(int nozzle, double plume)>();

        /// <summary>
        ///     A jet's exhaust carries on behind its nozzle at about the nozzle's area, so the area distribution doesn't close
        ///     to nothing behind each air-breathing engine: that closure is a base a jet-filled afterbody doesn't have, and
        ///     was charged as wave and base drag (a third of the Concorde's at Mach 1, at its four nacelles' ends). The plume's
        ///     area is the engine's own at its last sections (the nozzle, as voxelized), no more than its exit area. Behind
        ///     the nozzle it fills what the skin around the engine (the parts other than wings whose bounds hold the engine's
        ///     axis: a fuselage, a nacelle pod) leaves as it closes, so the section's area is that skin's or the plume's,
        ///     whichever is more; engines in one skin share it. Past the vehicle's end the plume runs on. Engines are taken
        ///     to run, as the intake ducting above takes them to.
        /// </summary>
        private void AddExhaustPlumes(
            VoxelCrossSection[] sections,
            List<GeometryPartModule> geometryModules,
            int front,
            int back,
            ref double maxCrossSectionArea
        )
        {
            _plumeAreaBehindBack = 0;
            _plumeAreaAheadOfFront = 0;
            _aftPlumes.Clear();
            if (back <= front || !FARDebugValues.airBreathingFlow)
                return;

            //the way the section index runs along the main axis
            double indexAlongAxis = Vector3d.Dot(sections[back].centroid - sections[front].centroid, (Vector3d)_vehicleMainAxis);
            if (indexAlongAxis.NearlyEqual(0))
                return;
            double voxelArea = _voxelElementSize * _voxelElementSize;
            Vector3 axis = _vehicleMainAxis.normalized;

            //each skin's engines: their nozzle sections and plume areas, by exhaust direction
            var groups = new Dictionary<string, (int step, List<Part> skin, List<(int nozzle, double plume)> engines)>();
            foreach (ICrossSectionAdjuster adjuster in activeAdjusters)
            {
                Vector3 forward, axisPoint;
                switch (adjuster)
                {
                    case AirbreathingEngineCrossSectionAdjuster engine:
                        forward = engine.ForwardVector;
                        axisPoint = engine.AxisPoint;
                        break;
                    case IntegratedIntakeEngineCrossSectionAdjuster intakeEngine:
                        forward = intakeEngine.ForwardVector;
                        axisPoint = intakeEngine.AxisPoint;
                        break;
                    default:
                        continue;
                }

                //+1: the exhaust leaves toward the back index
                double exhaustAlongIndex = -Vector3.Dot(forward, axis) * Math.Sign(indexAlongAxis);
                int step;
                if (exhaustAlongIndex > 0.9)
                    step = 1;
                else if (exhaustAlongIndex < -0.9)
                    step = -1;
                else
                    continue;

                Part p = adjuster.GetPart();
                int nozzle = -1;
                for (int i = step > 0 ? back : front; i >= front && i <= back; i -= step)
                    if (sections[i].partSideAreaValues.ContainsKey(p))
                    {
                        nozzle = i;
                        break;
                    }

                if (nozzle < 0)
                    continue;

                double nozzleArea = 0;
                for (int n = 0, i = nozzle; n < 3 && i >= front && i <= back; n++, i -= step)
                    if (sections[i].partSideAreaValues.TryGetValue(p, out VoxelCrossSection.SideAreaValues val))
                        nozzleArea = Math.Max(nozzleArea, val.crossSectionalAreaCount * voxelArea);

                double exitArea = Math.Abs(adjuster.AreaRemovedFromCrossSection());
                double plume = exitArea > 0 ? Math.Min(nozzleArea, exitArea) : nozzleArea;
                if (plume <= 0)
                    continue;

                //the skin around the engine: other parts, not wings, whose bounds hold its axis
                var skin = new List<Part>();
                foreach (GeometryPartModule g in geometryModules)
                {
                    Part q = g.part;
                    if (q == null || q == p || IsWing(q))
                        continue;
                    Bounds b = g.overallMeshBounds;
                    b.Expand((float)_voxelElementSize);
                    Vector3 onAxis = axisPoint + axis * Vector3.Dot(b.center - axisPoint, axis);
                    if (b.Contains(onAxis))
                        skin.Add(q);
                }

                skin.Sort((x, y) => x.GetInstanceID().CompareTo(y.GetInstanceID()));
                string key = step + ":" + string.Join(",", skin.ConvertAll(q => q.GetInstanceID().ToString()).ToArray());
                if (!groups.TryGetValue(key, out var group))
                {
                    group = (step, skin, new List<(int, double)>());
                    groups.Add(key, group);
                }

                group.engines.Add((nozzle, plume));
            }

            foreach (var (step, skin, engines) in groups.Values)
            {
                double total = 0;
                foreach ((int _, double plume) in engines)
                    total += plume;

                for (int i = step > 0 ? front : back; i >= front && i <= back; i += step)
                {
                    double plumes = 0;
                    foreach ((int nozzle, double plume) in engines)
                        if ((i - nozzle) * step > 0)
                            plumes += plume;
                    if (plumes <= 0)
                        continue;

                    double skinArea = 0;
                    foreach (Part q in skin)
                        if (sections[i].partSideAreaValues.TryGetValue(q, out VoxelCrossSection.SideAreaValues val))
                            skinArea += val.crossSectionalAreaCount * voxelArea;

                    if (plumes <= skinArea)
                        continue;
                    sections[i].area += plumes - skinArea;
                    if (sections[i].area > maxCrossSectionArea)
                        maxCrossSectionArea = sections[i].area;
                }

                if (step > 0)
                {
                    _plumeAreaBehindBack += total;
                    _aftPlumes.AddRange(engines);
                }
                else
                    _plumeAreaAheadOfFront += total;
            }
        }

        private static bool IsWing(Part p)
        {
            //the part's module list, not GetComponent: this runs on the voxelization thread
            foreach (PartModule m in p.Modules)
                if (m is FARWingAerodynamicModel)
                    return true;
            return false;
        }

        // each cross-section's wings' share of its area (m2), as voxelized: what slender-body lift leaves out of the
        // adjusted area (the intakes' ducts and the plumes counted, the smoothing done)
        private double[] _wingArea = Array.Empty<double>();
        // the area the air ducting took off each section (AdjustCrossSectionForAirDucting: an intake's captured stream,
        // an engine's duct; negative where it added), for the body's lift on its outside (FARDebugValues.intakeBodyLift)
        private double[] _ductArea = Array.Empty<double>();

        // each cross-section's area before the smoothing (the ducts and plumes adjusted): a blunt base's, the step at
        // the end, which the smoothing spreads forward (the X-15's fins' blunt trailing edges, 1.3 of its 3.2 m2, half gone
        // from the last section)
        private double[] _rawArea = Array.Empty<double>();

        // the blunt base's area (m2) the subsonic base drag is on, the plume filling it taken off (BluntBaseArea)
        internal double BaseArea { get; private set; }

        // the body's length over the diameter of its largest cross-section without the wings (the crossflow's
        // finite-length factor's fineness)
        internal double BodyFineness { get; private set; }

        /// <summary>
        ///     The blunt base at the back, less the plume behind it (the areas before the smoothing count the plumes): the
        ///     largest such area within half its equivalent diameter (sqrt(A / pi)) of the back - an end closing at 45 deg
        ///     or more on average is all base, the separated flow's (the X-15's fins' blunt trailing edges and its
        ///     fuselage's end: 3.3 m2 closing over 0.36 m, the last slice 1.6 of it, the smoothed last section 2.1); a tail
        ///     cone (the 737's, Concorde's), a nozzle with its plume next to none. Within one diameter took the 737's
        ///     tail cone 2.8 m from its end (5.5 m2).
        /// </summary>
        private double BluntBaseArea(int front, int back, out int baseIndex)
        {
            baseIndex = back;
            double best = Math.Max(_rawArea[back] - PlumeAt(back), 0);
            double reach = Math.Sqrt(_maxCrossSectionArea / Math.PI);
            for (int j = back - 1; j >= front; j--)
            {
                double distance = (back - j) * _sectionThickness;
                if (distance > reach)
                    break;
                double a = _rawArea[j] - PlumeAt(j);
                if (a > best && distance <= Math.Sqrt(a / Math.PI))
                {
                    best = a;
                    baseIndex = j;
                }
            }

            return best;
        }

        // the plume area filling section j: the aft-facing engines' whose nozzles end at or ahead of it (a nozzle further
        // back fills nothing here)
        private double PlumeAt(int j)
        {
            double plume = 0;
            foreach ((int nozzle, double area) in _aftPlumes)
                if (nozzle <= j)
                    plume += area;
            return plume;
        }

        /// <summary>
        ///     The bases inside the body (FindInteriorBases): each one's last section, its area and its rocket engines with
        ///     their shares of it, as BaseRockets gives them
        /// </summary>
        private readonly List<(int index, double area, List<(ModuleEngines engine, float share)> rockets)> _interiorBases =
            new List<(int index, double area, List<(ModuleEngines engine, float share)> rockets)>();

        internal IReadOnlyList<(int index, double area, List<(ModuleEngines engine, float share)> rockets)> InteriorBases =>
            _interiorBases;

        // each interior base's first section, as _interiorBases lists them
        private readonly List<int> _interiorBaseStarts = new List<int>();

        // with FARDebugValues.supersonicBases: the area each section's forward pressure is figured on at least
        // (BaseHoldFloor); 0 elsewhere
        private double[] _baseHoldFloor = Array.Empty<double>();

        // the forward pressure curves' second pass writes its backward curve here, unused
        private readonly FARFloatCurve _unusedPressureCurve = new FARFloatCurve(7);

        //FARDebugValues.transonicRise read once a calculation: its sections' curves all of one layout, to merge
        private bool _transonicRise;

        /// <summary>
        ///     With FARDebugValues.supersonicBases, each blunt base held open for the forward pressure curves: from the
        ///     smoothed area's peak at the base's start (walking back up it no further than the largest cross-section's
        ///     equivalent radius: the smoothing spreads the fall forward) to the back, the area no less than the peak's.
        ///     The base's wake and the plumes fill the closure behind a base, so it is no boattail: no wave drag, no sonic
        ///     base drag from its fall (the Space Shuttle stack's tank dome, booster skirts and orbiter base took CA 0.3 at
        ///     Mach 2 as wave drag, the Saturn V's tail 0.19); the base drags by its own pressure instead
        ///     (FARAeroSection.AddBaseArea). The bases: the interior ones (FindInteriorBases) and the one at the back if 2 %
        ///     of the largest cross-section or more (a jet's plume fills its own)
        /// </summary>
        private void BaseHoldFloor(int front, int back, int endBaseIndex)
        {
            if (_baseHoldFloor.Length < _vehicleCrossSection.Length)
                _baseHoldFloor = new double[_vehicleCrossSection.Length];
            Array.Clear(_baseHoldFloor, 0, _baseHoldFloor.Length);
            if (!FARDebugValues.supersonicBases)
                return;
            var starts = new List<int>(_interiorBaseStarts);
            if (BaseArea >= 0.02 * _maxCrossSectionArea)
                starts.Add(endBaseIndex);
            int reach = (int)Math.Ceiling(Math.Sqrt(_maxCrossSectionArea / Math.PI) / _sectionThickness);
            foreach (int start in starts)
            {
                int h = start;
                int limit = Math.Max(front, start - reach);
                while (h > limit && _vehicleCrossSection[h - 1].area >= _vehicleCrossSection[h].area)
                    h--;
                double held = _vehicleCrossSection[h].area;
                for (int i = h; i <= back; i++)
                    _baseHoldFloor[i] = Math.Max(_baseHoldFloor[i], held);
            }
        }

        /// <summary>
        ///     With FARDebugValues.supersonicBases, the vessel's base plumes (FARAeroSection.BasePlumes): its bases' area
        ///     (the interior ones and the one at the back if 2 % of the largest cross-section or more) and the rocket
        ///     engines with parts from its first base to the back, each with its nozzle's exit there (NozzleExitArea); null
        ///     with no base or no rocket
        /// </summary>
        private FARAeroSection.BasePlumes BasePlumesBehind(int back, int endBaseIndex)
        {
            if (!FARDebugValues.supersonicBases)
                return null;
            var plumes = new FARAeroSection.BasePlumes();
            int first = int.MaxValue;
            for (int k = 0; k < _interiorBases.Count; k++)
            {
                plumes.BaseArea += (float)_interiorBases[k].area;
                first = Math.Min(first, _interiorBaseStarts[k]);
            }

            if (BaseArea >= 0.02 * _maxCrossSectionArea)
            {
                plumes.BaseArea += (float)BaseArea;
                first = Math.Min(first, endBaseIndex);
            }

            if (first > back || plumes.BaseArea <= 0)
                return null;
            double voxelArea = _voxelElementSize * _voxelElementSize;
            var areas = new Dictionary<Part, double[]>();
            for (int j = first; j <= back; j++)
            {
                Dictionary<Part, VoxelCrossSection.SideAreaValues> parts = _vehicleCrossSection[j].partSideAreaValues;
                if (parts == null)
                    continue;
                foreach (KeyValuePair<Part, VoxelCrossSection.SideAreaValues> pair in parts)
                {
                    if (!areas.TryGetValue(pair.Key, out double[] a))
                        areas[pair.Key] = a = new double[back - first + 1];
                    a[j - first] = pair.Value.crossSectionalAreaCount * voxelArea;
                }
            }

            foreach (KeyValuePair<Part, double[]> pair in areas)
            {
                ModuleEngines rocket = RocketEngine(pair.Key);
                double exit = rocket == null ? 0 : NozzleExitArea(pair.Value);
                if (exit > 0)
                    plumes.Rockets.Add((rocket, (float)exit));
            }

            return plumes.Rockets.Count > 0 ? plumes : null;
        }

        // a section's area for the forward pressure curves: its own, or its base's held open (BaseHoldFloor)
        private double PressureArea(int index) => Math.Max(_vehicleCrossSection[index].area, _baseHoldFloor[index]);

        // a section's body area for its bases: its area before the smoothing (the plumes counted) less its wings' (a wing's
        // trailing edge is the wing model's)
        private double BaseBodyArea(int index) => Math.Max(_rawArea[index] - _wingArea[index], 0);

        /// <summary>
        ///     The blunt bases ahead of the one at the back (BluntBaseArea, from its first section): each fall of the body's
        ///     area (BaseBodyArea) as steep as a base there, closing over no more than its equivalent radius (sqrt(A / pi):
        ///     45 deg or more on average), and at least 10 % of the largest cross-section (5 % took steps a craft's build left:
        ///     the F-104's canopy's end, 0.11 m2, 5 % on its subsonic drag). A launch stack's: the Space Shuttle's
        ///     External Tank's aft dome, its boosters' skirts and its orbiter's base end well ahead of the main engines'
        ///     exits, at the stack's back (which alone had a base, and none: 0.01 m2). Each falling run is one base, its
        ///     sections each falling by more than 0.5 % of the largest (a noisy or gentle closure breaks into pieces too
        ///     small or too long to count); its rockets the engines whose parts end in it (a nozzle reaching on behind the
        ///     run fills nothing of it).
        /// </summary>
        private void FindInteriorBases(int front, int end)
        {
            _interiorBases.Clear();
            _interiorBaseStarts.Clear();
            double minArea = 0.1 * _maxCrossSectionArea, step = 0.005 * _maxCrossSectionArea;
            int j = front;
            while (j < end)
            {
                int b = j;
                while (b < end && BaseBodyArea(b + 1) < BaseBodyArea(b) - step)
                    b++;
                if (b == j)
                {
                    j++;
                    continue;
                }

                double drop = BaseBodyArea(j) - BaseBodyArea(b);
                if (drop >= minArea && (b - j) * _sectionThickness <= Math.Sqrt(drop / Math.PI) && !AirBreathingIn(j, b + 1))
                {
                    _interiorBases.Add((b, drop, BaseRockets(j, b, drop, true)));
                    _interiorBaseStarts.Add(j);
                }
                j = b;
            }
        }

        /// <summary>
        ///     Whether an intake or an air-breathing engine has parts in the sections: their areas' falls are the intake
        ///     ducting taken out and the nacelles' ends, which the ducts and the jets' plumes carry on (AddExhaustPlumes),
        ///     not bases (as bases they took Concorde's subsonic drag 9 % up at its nacelles' ends and the F-104's 38 % at its
        ///     intakes)
        /// </summary>
        private bool AirBreathingIn(int from, int to)
        {
            for (int j = Math.Max(from, 0); j <= Math.Min(to, _vehicleCrossSection.Length - 1); j++)
            {
                Dictionary<Part, VoxelCrossSection.SideAreaValues> parts = _vehicleCrossSection[j].partSideAreaValues;
                if (parts == null)
                    continue;
                foreach (Part p in parts.Keys)
                {
                    if (p == null)
                        continue;
                    foreach (PartModule m in p.Modules)
                        if (m is ModuleResourceIntake || m is ModuleEngines && RocketEngine(p) == null)
                            return true;
                }
            }

            return false;
        }

        /// <summary>
        ///     The rocket engines (no air intake) with parts in the base, from its first section to its last, and each one's
        ///     share of the base: its nozzle's exit there (NozzleExitArea) over the base's area, the shares no more than all
        ///     of it; with mustEnd only the engines whose parts end there. A running one's plume fills its share
        ///     (FARAeroSection.PowerOffBaseDrag).
        /// </summary>
        private List<(ModuleEngines engine, float share)> BaseRockets(int baseIndex, int back, double baseArea, bool mustEnd = false)
        {
            if (baseArea <= 0)
                return null;
            double voxelArea = _voxelElementSize * _voxelElementSize;
            // each part's cross-section in each section from the base to the back (0 where it has none)
            var areas = new Dictionary<Part, double[]>();
            for (int j = baseIndex; j <= back; j++)
            {
                Dictionary<Part, VoxelCrossSection.SideAreaValues> parts = _vehicleCrossSection[j].partSideAreaValues;
                if (parts == null)
                    continue;
                foreach (KeyValuePair<Part, VoxelCrossSection.SideAreaValues> pair in parts)
                {
                    if (!areas.TryGetValue(pair.Key, out double[] a))
                        areas[pair.Key] = a = new double[back - baseIndex + 1];
                    a[j - baseIndex] = pair.Value.crossSectionalAreaCount * voxelArea;
                }
            }

            List<(ModuleEngines engine, float share)> rockets = null;
            double total = 0;
            foreach (KeyValuePair<Part, double[]> pair in areas)
            {
                ModuleEngines rocket = RocketEngine(pair.Key);
                if (rocket == null)
                    continue;
                if (mustEnd && back + 1 < _vehicleCrossSection.Length &&
                    _vehicleCrossSection[back + 1].partSideAreaValues is Dictionary<Part, VoxelCrossSection.SideAreaValues> next &&
                    next.TryGetValue(pair.Key, out VoxelCrossSection.SideAreaValues behind) && behind.crossSectionalAreaCount > 0)
                    continue;
                double exit = NozzleExitArea(pair.Value);
                if (exit <= 0)
                    continue;
                double share = Math.Min(exit / baseArea, Math.Max(1 - total, 0));
                total += share;
                rockets ??= new List<(ModuleEngines engine, float share)>();
                rockets.Add((rocket, (float)share));
            }

            return rockets;
        }

        /// <summary>
        ///     An engine part's nozzle exit (m2) from its cross-sections, front to back: its last one, where the plume leaves
        ///     it, or the one ahead of that when the last is under half of it (the part ending a sliver into its last
        ///     section). Not its largest: a mount or shroud wider than the nozzle (the stock Rhino tapers from its 3.75 m
        ///     top to a 2.5 m exit) took the Saturn V's five F-1s (Rhinos at 1.4) for 0.93 of its base, not their 0.42.
        /// </summary>
        internal static double NozzleExitArea(double[] areas)
        {
            int j = areas.Length - 1;
            while (j >= 0 && areas[j] <= 0)
                j--;
            if (j < 0)
                return 0;
            return j > 0 && areas[j] < 0.5 * areas[j - 1] ? areas[j - 1] : areas[j];
        }

        // the part's rocket engine: an engine module that takes in no air (FAR's air-breathers: AJE's jets, IntakeAir or
        // RealFuels' IntakeAtm among its propellants); null if none. The part's module list, not GetComponent: this runs on
        // the voxelization thread
        private static ModuleEngines RocketEngine(Part p)
        {
            if (p == null)
                return null;
            foreach (PartModule m in p.Modules)
            {
                if (!(m is ModuleEngines e) || e.GetType().Name.StartsWith("ModuleEnginesAJE", StringComparison.Ordinal))
                    continue;
                bool air = false;
                if (e.propellants != null)
                    foreach (Propellant prop in e.propellants)
                        air |= prop.name != null && prop.name.StartsWith("Intake", StringComparison.Ordinal);
                if (!air)
                    return e;
            }

            return null;
        }

        // a section's body area for slender-body lift: its area less its wings'; with FARDebugValues.intakeBodyLift its
        // outside's, the air ducting's area put back: an intake turns the stream it captures with the body (its normal
        // force 2 q alpha A_c, slender-body theory's for the area's growth), and the jet leaves along the axis (the
        // F-104's 0.64 m2 of intakes took 40 % of its body's destabilizing moment off: 0.006 per deg for 0.010, its wind
        // tunnel model with faired inlets 0.013, NACA RM L56H06)
        private double BodyLiftArea(int index) =>
            Math.Max(_vehicleCrossSection[index].area - _wingArea[index] +
                     (FARDebugValues.intakeBodyLift && index < _ductArea.Length ? _ductArea[index] : 0), 0);

        /// <summary>
        ///     The body's centroid line at a section (FARDebugValues.bodySectionAxes): the least-squares line through its
        ///     body centroids (VoxelCrossSection.bodyCentroid, its wings and fins left out) within halfWindow sections each
        ///     way, weighted by their body areas, pointing to the front and 2 section thicknesses long along the vessel's axis
        ///     (as the neighbours' centroids' difference it replaces). The neighbours alone, two sections apart, swung the
        ///     F-104's sections 7-10 deg with the voxels' steps, its canopy and intakes, and its fin pulled its tail's up
        ///     (12-28 deg, capped at 10). The vessel's axis where fewer than three sections of the window have a body.
        /// </summary>
        private Vector3 BodyAxisAt(int index, int front, int back, int halfWindow, float towardFront)
        {
            var axis = (Vector3d)_vehicleMainAxis;
            double sw = 0, swt = 0, swtt = 0;
            Vector3d swc = Vector3d.zero, swtc = Vector3d.zero;
            int n = 0;
            for (int j = Math.Max(front, index - halfWindow); j <= Math.Min(back, index + halfWindow); j++)
            {
                double w = _vehicleCrossSection[j].bodyArea;
                if (!(w > 0))
                    continue;
                Vector3d c = _vehicleCrossSection[j].bodyCentroid;
                double t = Vector3d.Dot(c, axis);
                sw += w;
                swt += w * t;
                swtt += w * t * t;
                swc += w * c;
                swtc += w * t * c;
                n++;
            }

            double den = sw * swtt - swt * swt;
            Vector3d line = axis;
            if (n >= 3 && den > 1e-12 * sw * sw)
            {
                Vector3d slope = (sw * swtc - swt * swc) / den;
                line += slope - Vector3d.Dot(slope, axis) * axis;
            }

            return (Vector3)(line * (towardFront * 2 * _sectionThickness));
        }

        // SupersonicBodyLoads' result: [section from the front][FARAeroSection.SupersonicBodyMachs]
        private float[][] _supersonicBodyLoads = new float[0][];

        /// <summary>
        ///     The body's supersonic normal force by section (FARDebugValues.supersonicBodyLift; as the slender-body force, m2
        ///     of area change, at FARAeroSection.SupersonicBodyMachs). Slender-body theory's (the area's change) less, where
        ///     the body closes, the share of its download a closing afterbody does not get supersonic (1 - exp(-s / 0.4
        ///     beta), s calibres into the closing: a 6 deg boattail 20-30 % of slender theory's at Mach 1.6-4.6, NASA TM-78813;
        ///     DATCOM 4.2.1.1-22A), plus the lift the body behind a nose carries on: each growing section sheds k(M) times its
        ///     area growth, which the body behind it takes up as exp(-calibres / beta) (no shorter than 0.3 calibres), each
        ///     section taking (1 - its radius's slope over the steepest ahead)^3 of what reaches it (a cone's own surface
        ///     none, a cylinder's all). k = 1.1 (1 - exp(-(M - 1) / 0.5)). Fitted to cone- and ogive-cylinders: NACA TR 1328
        ///     (Mach 3 to 6.3, noses 3 to 7 calibres, cylinders 0 to 10), NASA TM-78813 (Mach 1.6 to 4.6), NACA TN 3716 and
        ///     NASA TM X-56 (Mach 2): CN_alpha rms 0.14 per rad on the base area (slender theory 0.89), centre of pressure
        ///     0.18 calibres (1.2). At Mach 1 it is slender-body theory's
        /// </summary>
        private float[][] SupersonicBodyLoads(int front, int numSections)
        {
            float[] machs = FARAeroSection.SupersonicBodyMachs;
            int n = numSections + 1, g = machs.Length;
            if (_supersonicBodyLoads.Length < n)
            {
                var grown = new float[n][];
                Array.Copy(_supersonicBodyLoads, grown, _supersonicBodyLoads.Length);
                for (int i = _supersonicBodyLoads.Length; i < n; i++)
                    grown[i] = new float[g];
                _supersonicBodyLoads = grown;
            }

            var area = new double[n];
            var radius = new double[n];
            double maxArea = 0;
            for (int i = 0; i < n; i++)
            {
                area[i] = BodyLiftArea(front + i);
                radius[i] = Math.Sqrt(area[i] / Math.PI);
                maxArea = Math.Max(maxArea, area[i]);
            }
            // calibres on a section whose own diameter is a sliver of the body's (a tip) count on 5 % of the largest
            double minDiameter = 0.1 * Math.Sqrt(maxArea / Math.PI);

            for (int m = 0; m < g; m++)
            {
                double mach = machs[m];
                double beta = Math.Sqrt(Math.Max(mach * mach - 1, 0));
                double k = 1.1 * (1 - Math.Exp(-(mach - 1) / 0.5));
                double decayLength = Math.Max(beta, 0.3);
                double carry = 0, steepest = 0, closing = 0;
                for (int i = 0; i < n; i++)
                {
                    // the slender-body force's area change (as the sections take it: central, one-sided at the ends)
                    double prev = i == 0 ? _plumeAreaAheadOfFront : area[i - 1];
                    double next = i == numSections ? _plumeAreaBehindBack : area[i + 1];
                    double dA = i == 0 ? next - area[i] : i == numSections ? area[i] - prev : 0.5 * (next - prev);
                    double rPrev = i == 0 ? radius[i] : radius[i - 1], rNext = i == numSections ? radius[i] : radius[i + 1];
                    double slope = (rNext - rPrev) / ((i == 0 || i == numSections ? 1 : 2) * _sectionThickness);
                    double calibres = _sectionThickness / Math.Max(2 * radius[i], minDiameter);

                    double load = dA;
                    if (dA < 0)
                    {
                        closing += calibres;
                        load *= beta > 0 ? 1 - Math.Exp(-closing / (0.4 * beta)) : 1;
                    }
                    else
                        closing = 0;

                    double taken = carry * (1 - Math.Exp(-calibres / decayLength));
                    carry -= taken;
                    steepest = Math.Max(steepest, slope);
                    double w = steepest > 0 ? (1 - slope / steepest).Clamp(0, 1) : 1;
                    load += taken * w * w * w;
                    carry += k * Math.Max(dA, 0);
                    _supersonicBodyLoads[i][m] = (float)load;
                }
            }

            return _supersonicBodyLoads;
        }

        /// <summary>
        ///     How far (m) the body stays flat ahead of a wing's root (FARDebugValues.planformEdge): from the root's leading
        ///     edge forward, the sections broader across the span than FlatPlanformRatio times their depth and at least
        ///     minHalfBreadth to each side - a chine or strake running on from the wing, the lifting planform's leading
        ///     edge ahead of it. One section that is not (voxel noise) is passed over. 0 for none, or before the first
        ///     voxelization. All in the vehicle's frame (the vessel transform's local one)
        /// </summary>
        /// <summary>The body sections FlatPlanformAhead reads: a new object at each voxelization (a cache's key)</summary>
        internal object PlanformVersion => _planformSections;

        internal double FlatPlanformAhead(Vector3 localRoot, Vector3 localForward, Vector3 localSpan, double minHalfBreadth)
        {
            PlanformSection[] sections = _planformSections;
            if (sections.Length == 0 || localForward.sqrMagnitude < 1e-6f || localSpan.sqrMagnitude < 1e-6f)
                return 0;
            Vector3 forward = localForward.normalized, span = localSpan.normalized;
            var ahead = new List<KeyValuePair<double, int>>();
            for (int i = 0; i < sections.Length; i++)
            {
                double d = Vector3.Dot(sections[i].Center - localRoot, forward);
                if (d >= -_sectionThickness)
                    ahead.Add(new KeyValuePair<double, int>(d, i));
            }
            ahead.Sort((a, b) => a.Key.CompareTo(b.Key));

            double reach = 0;
            int misses = 0;
            foreach (KeyValuePair<double, int> at in ahead)
            {
                PlanformSection p = sections[at.Value];
                bool xAcross = Math.Abs(Vector3.Dot(p.AxisX, span)) >= Math.Abs(Vector3.Dot(p.AxisY, span));
                double across = xAcross ? p.BreadthX : p.BreadthY, deep = xAcross ? p.BreadthY : p.BreadthX;
                if (across >= FlatPlanformRatio * deep && 0.5 * across >= minHalfBreadth)
                {
                    reach = Math.Max(reach, at.Key);
                    misses = 0;
                }
                else if (++misses > 1)
                    break;
            }

            return reach;
        }

        /// <summary>
        ///     How flat the body is along a wing's root (FARDebugValues.flatBodyWing): the median, over the body sections
        ///     from the root's leading edge back one root chord, of the section's breadth across the span over its depth
        ///     (the wings apart). NaN for no section there, or before the first voxelization. All in the vehicle's frame
        /// </summary>
        internal double BodyFlatnessAlong(Vector3 localRoot, Vector3 localForward, Vector3 localSpan, double chord)
        {
            PlanformSection[] sections = _planformSections;
            if (sections.Length == 0 || !(chord > 0) || localForward.sqrMagnitude < 1e-6f || localSpan.sqrMagnitude < 1e-6f)
                return double.NaN;
            Vector3 forward = localForward.normalized, span = localSpan.normalized;
            var ratios = new List<double>();
            foreach (PlanformSection p in sections)
            {
                double d = Vector3.Dot(p.Center - localRoot, forward);
                if (d > _sectionThickness || d < -chord)
                    continue;
                bool xAcross = Math.Abs(Vector3.Dot(p.AxisX, span)) >= Math.Abs(Vector3.Dot(p.AxisY, span));
                double across = xAcross ? p.BreadthX : p.BreadthY, deep = xAcross ? p.BreadthY : p.BreadthX;
                if (across > 0 && deep > 0)
                    ratios.Add(across / deep);
            }
            if (ratios.Count == 0)
                return double.NaN;
            ratios.Sort();
            return ratios[ratios.Count / 2];
        }

        private void CalculateVesselAeroProperties()
        {
            _voxel.CrossSectionData(_vehicleCrossSection,
                                    _vehicleMainAxis,
                                    out int front,
                                    out int back,
                                    out _sectionThickness,
                                    out _maxCrossSectionArea,
                                    IsWing);

            if (_wingArea.Length != _vehicleCrossSection.Length)
                _wingArea = new double[_vehicleCrossSection.Length];
            for (int i = 0; i < _vehicleCrossSection.Length; i++)
            {
                double body = _vehicleCrossSection[i].bodyArea;
                //a section of wings only (a delta's or a tail's past the fuselage's end) has no body: all its area the wings'
                _wingArea[i] = Math.Max(_vehicleCrossSection[i].area - body, 0);
            }

            int numSections = back - front;
            Length = _sectionThickness * numSections;

            double voxelVolume = _voxel.Volume;

            double filledVolume = 0;
            for (int i = front; i <= back; i++)
            {
                if (double.IsNaN(_vehicleCrossSection[i].area))
                    ThreadSafeDebugLogger.Error("FAR VOXEL ERROR: Voxel CrossSection Area is NaN at section " + i);

                filledVolume += _vehicleCrossSection[i].area;
            }

            filledVolume *= _sectionThickness; //total volume taken up by the filled voxel

            //determines how fine the grid is compared to the vehicle.  Accounts for loss in precision and added smoothing because of unused sections of voxel volume
            double gridFillednessFactor = filledVolume / voxelVolume;

            gridFillednessFactor *= 25; //used to handle relatively empty, but still alright, planes
            double stdDevCutoff = 3;
            stdDevCutoff *= gridFillednessFactor;
            if (stdDevCutoff < 0.5)
                stdDevCutoff = 0.5;
            if (stdDevCutoff > 3)
                stdDevCutoff = 3;

            double invMaxRadFactor = 1f / Math.Sqrt(_maxCrossSectionArea / Math.PI);

            //vehicle length / max diameter, as calculated from sect thickness * num sections / (2 * max radius)
            double finenessRatio = _sectionThickness * numSections * 0.5 * invMaxRadFactor;

            int extraLowFinenessRatioDerivSmoothingPasses = (int)Math.Round((5f - finenessRatio) * 0.5f) *
                                                            FARSettingsScenarioModule.Settings.numDerivSmoothingPasses;
            if (extraLowFinenessRatioDerivSmoothingPasses < 0)
                extraLowFinenessRatioDerivSmoothingPasses = 0;

            int extraAreaSmoothingPasses = (int)Math.Round((gridFillednessFactor / 25.0 - 0.5) * 4.0);
            if (extraAreaSmoothingPasses < 0)
                extraAreaSmoothingPasses = 0;


            ThreadSafeDebugLogger.Info("Std dev for smoothing: " +
                                       stdDevCutoff +
                                       " voxel total vol: " +
                                       voxelVolume +
                                       " filled vol: " +
                                       filledVolume);

            if (_ductArea.Length != _vehicleCrossSection.Length)
                _ductArea = new double[_vehicleCrossSection.Length];
            for (int i = 0; i < _vehicleCrossSection.Length; i++)
                _ductArea[i] = _vehicleCrossSection[i].area;

            AdjustCrossSectionForAirDucting(_vehicleCrossSection,
                                            _currentGeoModules,
                                            front,
                                            back,
                                            ref _maxCrossSectionArea);

            //the area the ducting took off (BodyLiftArea): not the jet plumes' it adds behind the nozzles (AddExhaustPlumes,
            //called in it), which put back would take the plumes off the body's lift area (the F-104's 0.85 m2: a
            //download along its tail's sections, tilted to their centroids' line, that cut its zero-lift CD 0.0026)
            for (int i = 0; i < _vehicleCrossSection.Length; i++)
                _ductArea[i] = Math.Max(_ductArea[i] - _vehicleCrossSection[i].area, 0);

            if (_rawArea.Length != _vehicleCrossSection.Length)
                _rawArea = new double[_vehicleCrossSection.Length];
            for (int i = 0; i < _vehicleCrossSection.Length; i++)
                _rawArea[i] = _vehicleCrossSection[i].area;

            GaussianSmoothCrossSections(_vehicleCrossSection,
                                        stdDevCutoff,
                                        FARSettingsScenarioModule.Settings.gaussianVehicleLengthFractionForSmoothing,
                                        _sectionThickness,
                                        Length,
                                        front,
                                        back,
                                        FARSettingsScenarioModule.Settings.numAreaSmoothingPasses +
                                        extraAreaSmoothingPasses,
                                        FARSettingsScenarioModule.Settings.numDerivSmoothingPasses +
                                        extraLowFinenessRatioDerivSmoothingPasses,
                                        _plumeAreaAheadOfFront,
                                        _plumeAreaBehindBack);

            CalculateSonicPressure(_vehicleCrossSection, front, back, _sectionThickness);
            LocalInclination(front,
                             back,
                             Length * FARSettingsScenarioModule.Settings.gaussianVehicleLengthFractionForSmoothing,
                             stdDevCutoff,
                             FARSettingsScenarioModule.Settings.numAreaSmoothingPasses + extraAreaSmoothingPasses);

            validSectionCount = numSections;
            firstSection = front;

            //recalc these with adjusted cross-sections
            invMaxRadFactor = 1f / Math.Sqrt(_maxCrossSectionArea / Math.PI);

            //vehicle length / max diameter, as calculated from sect thickness * num sections / (2 * max radius)
            finenessRatio = _sectionThickness * numSections * 0.5 * invMaxRadFactor;

            //skin friction and pressure drag for a body, taken from 1978 USAF Stability And Control DATCOM, Section 4.2.3.1, Paragraph A
            //pressure drag for a subsonic / transonic body due to skin friction
            double viscousDragFactor = 60 / (finenessRatio * finenessRatio * finenessRatio) + 0.0025 * finenessRatio;
            viscousDragFactor++;
            //with FARDebugValues.wettedFriction each section's friction is its own surface area times this form factor
            //(dividing by numSections here left a body 1/numSections of its subsonic friction, and Mach 2's full area a
            //jump above Mach 1)
            if (!FARDebugValues.wettedFriction)
                viscousDragFactor /= numSections; //fraction of viscous drag applied to each section

            //with FARDebugValues.transonicRise the fineness ratio's critical Mach alone: an uneven area distribution
            //raises the sonic drag the transonic rise climbs to (its wave drag), so it isn't charged twice by an earlier
            //start
            CriticalMach = CalculateCriticalMachNumber(finenessRatio);
            if (!FARDebugValues.transonicRise)
                CriticalMach *= CriticalMachFactorForUnsmoothCrossSection(_vehicleCrossSection,
                                                                          finenessRatio,
                                                                          _sectionThickness);

            float lowFinenessRatioFactor = 1f;
            lowFinenessRatioFactor += 1f / (1 + 0.5f * (float)finenessRatio);
            //with FARDebugValues.bodySonicPressure 1 / (1 + fineness / 2), the share of the low fineness model; off one more
            //(the post-decrement's)
            float lowFinenessRatioBlendFactor = FARDebugValues.bodySonicPressure
                                                    ? --lowFinenessRatioFactor
                                                    : lowFinenessRatioFactor--;
            //the sign of the sonic pressure's term (cP times the area's change): off the old behavior's, the other way
            float sonicPressureSign = FARDebugValues.bodySonicPressure ? 1 : -1;

            _moduleAndAreasDict.Clear();

            var tmpAeroModules =
                new HashSet<FARAeroPartModule>(ObjectReferenceEqualityComparer<FARAeroPartModule>.Default);
            SonicDragArea = 0;

            if (_newAeroSections.Capacity < numSections + 1)
                _newAeroSections.Capacity = numSections + 1;

            int aeroSectionIndex = 0;
            FARAeroSection prevSection = null;
            BaseArea = BluntBaseArea(front, front + numSections, out int baseIndex);
            List<(ModuleEngines engine, float share)> baseRockets = BaseRockets(baseIndex, front + numSections, BaseArea);
            FindInteriorBases(front, baseIndex);
            BaseHoldFloor(front, front + numSections, baseIndex);
            FARAeroSection.BasePlumes basePlumes = BasePlumesBehind(front + numSections, baseIndex);
            //the body's fineness (its own largest cross-section, the wings out) for the crossflow's finite-length factor
            double maxBodyArea = 0;
            for (int j = front; j <= front + numSections; j++)
                maxBodyArea = Math.Max(maxBodyArea, BodyLiftArea(j));
            BodyFineness = maxBodyArea > 0 ? Length / (2 * Math.Sqrt(maxBodyArea / Math.PI)) : finenessRatio;
            float crossflowEta = (float)FARAeroSection.CrossflowEtaForFineness(BodyFineness);
            float[][] supersonicBodyLoads = SupersonicBodyLoads(front, numSections);
            //the body centroid line's window (BodyAxisAt): a diameter of the body's largest section each way
            int bodyAxisHalfWindow = Math.Max(2, (int)Math.Ceiling(2 * Math.Sqrt(maxBodyArea / Math.PI) / _sectionThickness));
            float bodyAxisTowardFront =
                Vector3d.Dot(_vehicleCrossSection[front].centroid - _vehicleCrossSection[back].centroid, (Vector3d)_vehicleMainAxis) < 0 ? -1 : 1;
            //the vehicle's wetted area, the wings' too: the forebody whose boundary layer sets the base pressure
            double vehicleWettedArea = 0;
            var planform = new List<PlanformSection>(numSections + 1);

            _transonicRise = FARDebugValues.transonicRise;
            for (int i = 0; i <= numSections; i++) //index in the cross sections
            {
                int index = i + front; //index along the actual body

                double prevArea, nextArea;

                double curArea = _vehicleCrossSection[index].area;
                if (i == 0)
                    prevArea = _plumeAreaAheadOfFront;
                else
                    prevArea = _vehicleCrossSection[index - 1].area;
                if (i == numSections)
                    nextArea = _plumeAreaBehindBack;
                else
                    nextArea = _vehicleCrossSection[index + 1].area;

                FARAeroSection currentSection = null;

                if (aeroSectionIndex < _newAeroSections.Count)
                    currentSection = _newAeroSections[aeroSectionIndex];
                else
                    lock (_commonLocker)
                    {
                        if (currentlyUnusedSections.Count > 0)
                            currentSection = currentlyUnusedSections.Pop();
                    }

                if (currentSection == null)
                    currentSection = FARAeroSection.CreateNewAeroSection();

                FARFloatCurve xForcePressureAoA0 = currentSection.xForcePressureAoA0;
                FARFloatCurve xForcePressureAoA180 = currentSection.xForcePressureAoA180;
                FARFloatCurve xForceSkinFriction = currentSection.xForceSkinFriction;

                //Potential and Viscous lift calculations
                float potentialFlowNormalForce;
                if (i == 0)
                    potentialFlowNormalForce = (float)(nextArea - curArea);
                else if (i == numSections)
                    potentialFlowNormalForce = (float)(curArea - prevArea);
                else
                    potentialFlowNormalForce = (float)(nextArea - prevArea) * 0.5f; //calculated from area change

                // slender-body theory's (FARDebugValues.slenderBodyLift): the body's own area's change, uncapped
                double bodyPrev = i == 0 ? _plumeAreaAheadOfFront : BodyLiftArea(index - 1);
                double bodyNext = i == numSections ? _plumeAreaBehindBack : BodyLiftArea(index + 1);
                double bodyCur = BodyLiftArea(index);
                float slenderBodyNormalForce = (float)(i == 0 ? bodyNext - bodyCur
                                                       : i == numSections ? bodyCur - bodyPrev
                                                       : 0.5 * (bodyNext - bodyPrev));

                //the pressure curves: once on the sections' own areas; again, the forward curve alone from Mach 1 up, on
                //the areas with the bases held open where they differ (BaseHoldFloor; the subsonic point and the backward
                //curve stay the body's own)
                double heldPrev = i == 0 ? prevArea : PressureArea(index - 1);
                double heldCur = PressureArea(index);
                double heldNext = i == numSections ? Math.Max(nextArea, _baseHoldFloor[index]) : PressureArea(index + 1);
                bool heldOpen = FARDebugValues.supersonicBases &&
                                (heldPrev != prevArea || heldCur != curArea || heldNext != nextArea);
                float hypersonicMomentForward = 0, hypersonicMomentBackward = 0;
                double flatnessRatio = _vehicleCrossSection[index].flatnessRatio;
                Vector3d subsonicPointAoA0 = default;
                for (int pass = 0; pass < (heldOpen ? 2 : 1); pass++)
                {
                    double pPrev = pass == 0 ? prevArea : heldPrev;
                    double pCur = pass == 0 ? curArea : heldCur;
                    double pNext = pass == 0 ? nextArea : heldNext;
                    FARFloatCurve aoa0 = xForcePressureAoA0;
                    FARFloatCurve aoa180 = pass == 0 ? xForcePressureAoA180 : _unusedPressureCurve;
                    float pressureNormalForce = pass == 0
                                                    ? potentialFlowNormalForce
                                                    : (float)(i == 0 ? pNext - pCur
                                                              : i == numSections ? pCur - pPrev
                                                              : 0.5 * (pNext - pPrev));

                    float areaChangeMax = (float)Math.Min(Math.Min(pNext, pPrev) * 0.1, Length * 0.01);

                    float sonicBaseDrag = 0.21f;

                    sonicBaseDrag *= pressureNormalForce; //area base drag acts over

                    if (pressureNormalForce > areaChangeMax)
                        pressureNormalForce = areaChangeMax;
                    else if (pressureNormalForce < -areaChangeMax)
                        pressureNormalForce = -areaChangeMax;
                    else if (!areaChangeMax.NearlyEqual(0))
                        //some scaling for small changes in cross-section
                        sonicBaseDrag *= Math.Abs(pressureNormalForce / areaChangeMax);

                    if (flatnessRatio >= 1)
                        sonicBaseDrag /= (float)(flatnessRatio * flatnessRatio);
                    else
                        sonicBaseDrag *= (float)(flatnessRatio * flatnessRatio);

                    float hypersonicDragForward =
                        (float)CalculateHypersonicDrag(pPrev, pCur, _sectionThickness); //negative forces
                    float hypersonicDragBackward = (float)CalculateHypersonicDrag(pNext, pCur, _sectionThickness);

                    float hypersonicDragForwardFrac = 0, hypersonicDragBackwardFrac = 0;

                    if (!pCur.NearlyEqual(pPrev))
                        hypersonicDragForwardFrac = Math.Abs(hypersonicDragForward * 0.5f / (float)(pCur - pPrev));
                    if (!pCur.NearlyEqual(pNext))
                        hypersonicDragBackwardFrac = Math.Abs(hypersonicDragBackward * 0.5f / (float)(pCur - pNext));

                    hypersonicDragForwardFrac *= hypersonicDragForwardFrac; //^2
                    hypersonicDragForwardFrac *= hypersonicDragForwardFrac; //^4

                    hypersonicDragBackwardFrac *= hypersonicDragBackwardFrac; //^2
                    hypersonicDragBackwardFrac *= hypersonicDragBackwardFrac; //^4

                    if (flatnessRatio >= 1)
                    {
                        hypersonicDragForwardFrac /= (float)(flatnessRatio * flatnessRatio);
                        hypersonicDragBackwardFrac /= (float)(flatnessRatio * flatnessRatio);
                    }
                    else
                    {
                        hypersonicDragForwardFrac *= (float)(flatnessRatio * flatnessRatio);
                        hypersonicDragBackwardFrac *= (float)(flatnessRatio * flatnessRatio);
                    }

                    if (pass == 0)
                    {
                        hypersonicMomentForward = (float)CalculateHypersonicMoment(pPrev, pCur, _sectionThickness);
                        hypersonicMomentBackward = (float)CalculateHypersonicMoment(pNext, pCur, _sectionThickness);
                    }


                    aoa0.SetPoint(6, new Vector3d(35, hypersonicDragForward, 0));
                    aoa180.SetPoint(6, new Vector3d(35, -hypersonicDragBackward, 0));

                    float sonicAoA0Drag, sonicAoA180Drag;

                    double cPSonicForward = _vehicleCrossSection[index].cpSonicForward;
                    double cPSonicBackward = _vehicleCrossSection[index].cpSonicBackward;

                    double areaForForces = (pCur + pPrev - (pNext + pCur)) * 0.5;

                    if (sonicBaseDrag > 0) //occurs with increase in area; force applied at 180 AoA
                    {
                        //hypersonic drag used as a proxy for effects due to flow separation
                        aoa0.SetPoint(0,
                                      new Vector3d(CriticalMach,
                                                   0.325f *
                                                   hypersonicDragForward *
                                                   hypersonicDragForwardFrac *
                                                   lowFinenessRatioFactor,
                                                   0));
                        aoa180.SetPoint(0,
                                        new Vector3d(CriticalMach,
                                                     (sonicBaseDrag * 0.2f -
                                                      0.325f *
                                                      hypersonicDragBackward *
                                                      hypersonicDragBackwardFrac) *
                                                     lowFinenessRatioFactor,
                                                     0));


                        hypersonicDragBackwardFrac += 1f; //avg fracs with 1 to get intermediate frac
                        hypersonicDragBackwardFrac *= 0.5f;

                        hypersonicDragForwardFrac += 1f;
                        hypersonicDragForwardFrac *= 0.5f;

                        sonicAoA0Drag = (float)(sonicPressureSign * cPSonicForward * areaForForces) +
                                        0.3f * hypersonicDragForward * hypersonicDragForwardFrac;
                        //at high finenessRatios, use the entire above section for sonic drag
                        sonicAoA0Drag *= 1 - lowFinenessRatioBlendFactor;
                        //at very low finenessRatios, use a boosted version of the hypersonic drag
                        sonicAoA0Drag += hypersonicDragForward *
                                         hypersonicDragForwardFrac *
                                         lowFinenessRatioBlendFactor *
                                         1.4f;

                        sonicAoA180Drag = (float)(sonicPressureSign * cPSonicBackward * areaForForces) +
                                          sonicBaseDrag -
                                          0.3f * hypersonicDragBackward * hypersonicDragBackwardFrac;
                        //at high finenessRatios, use the entire above section for sonic drag
                        sonicAoA180Drag *= 1 - lowFinenessRatioBlendFactor;
                        //at very low finenessRatios, use a boosted version of the hypersonic drag
                        sonicAoA180Drag += (-hypersonicDragBackward * hypersonicDragBackwardFrac * 1.4f + sonicBaseDrag) *
                                           lowFinenessRatioBlendFactor;
                    }
                    else if (sonicBaseDrag < 0)
                    {
                        aoa0.SetPoint(0,
                                      new Vector3d(CriticalMach,
                                                   (sonicBaseDrag * 0.2f +
                                                    0.325f *
                                                    hypersonicDragForward *
                                                    hypersonicDragForwardFrac) *
                                                   lowFinenessRatioFactor,
                                                   0));
                        aoa180.SetPoint(0,
                                        new Vector3d(CriticalMach,
                                                     -(0.325f *
                                                       hypersonicDragBackward *
                                                       hypersonicDragBackwardFrac) *
                                                     lowFinenessRatioFactor,
                                                     0));

                        hypersonicDragBackwardFrac += 1f; //avg fracs with 1 to get intermediate frac
                        hypersonicDragBackwardFrac *= 0.5f;

                        hypersonicDragForwardFrac += 1f;
                        hypersonicDragForwardFrac *= 0.5f;

                        sonicAoA0Drag = (float)(sonicPressureSign * cPSonicForward * areaForForces) +
                                        sonicBaseDrag +
                                        0.3f * hypersonicDragForward * hypersonicDragForwardFrac;
                        //at high finenessRatios, use the entire above section for sonic drag
                        sonicAoA0Drag *= 1 - lowFinenessRatioBlendFactor;
                        //at very low finenessRatios, use a boosted version of the hypersonic drag
                        sonicAoA0Drag += (hypersonicDragForward * hypersonicDragForwardFrac * 1.4f + sonicBaseDrag) *
                                         lowFinenessRatioBlendFactor;

                        sonicAoA180Drag = (float)(sonicPressureSign * cPSonicBackward * areaForForces) -
                                          0.3f * hypersonicDragBackward * hypersonicDragBackwardFrac;
                        //at high finenessRatios, use the entire above section for sonic drag
                        sonicAoA180Drag *= 1 - lowFinenessRatioBlendFactor;
                        //at very low finenessRatios, use a boosted version of the hypersonic drag
                        sonicAoA180Drag += -hypersonicDragBackward *
                                           hypersonicDragBackwardFrac *
                                           1.4f *
                                           lowFinenessRatioBlendFactor;
                    }
                    else
                    {
                        aoa0.SetPoint(0,
                                      new Vector3d(CriticalMach,
                                                   0.325f *
                                                   hypersonicDragForward *
                                                   hypersonicDragForwardFrac *
                                                   lowFinenessRatioFactor,
                                                   0));
                        aoa180.SetPoint(0,
                                        new Vector3d(CriticalMach,
                                                     -(0.325f *
                                                       hypersonicDragBackward *
                                                       hypersonicDragBackwardFrac) *
                                                     lowFinenessRatioFactor,
                                                     0));

                        hypersonicDragBackwardFrac += 1f; //avg fracs with 1 to get intermediate frac
                        hypersonicDragBackwardFrac *= 0.5f;

                        hypersonicDragForwardFrac += 1f;
                        hypersonicDragForwardFrac *= 0.5f;

                        sonicAoA0Drag = (float)(sonicPressureSign * cPSonicForward * areaForForces) +
                                        0.3f * hypersonicDragForward * hypersonicDragForwardFrac;
                        //at high finenessRatios, use the entire above section for sonic drag
                        sonicAoA0Drag *= 1 - lowFinenessRatioBlendFactor;
                        //at very low finenessRatios, use a boosted version of the hypersonic drag
                        sonicAoA0Drag += hypersonicDragForward *
                                         hypersonicDragForwardFrac *
                                         lowFinenessRatioBlendFactor *
                                         1.4f;

                        sonicAoA180Drag = (float)(sonicPressureSign * cPSonicBackward * areaForForces) -
                                          0.3f * hypersonicDragBackward * hypersonicDragBackwardFrac;
                        //at high finenessRatios, use the entire above section for sonic drag
                        sonicAoA180Drag *= 1 - lowFinenessRatioBlendFactor;
                        //at very low finenessRatios, use a boosted version of the hypersonic drag
                        sonicAoA180Drag += -hypersonicDragBackward *
                                           hypersonicDragBackwardFrac *
                                           1.4f *
                                           lowFinenessRatioBlendFactor;
                    }

                    float diffSonicHyperAoA0 = Math.Abs(sonicAoA0Drag) - Math.Abs(hypersonicDragForward);
                    float diffSonicHyperAoA180 = Math.Abs(sonicAoA180Drag) - Math.Abs(hypersonicDragBackward);
                    //the points below are hypersonic + (sonic - hypersonic) / sqrt(M^2 - 1), their slopes the factor's times
                    //sonic - hypersonic (FARDebugValues.supersonicDragSlopes): the magnitudes' difference has the forward
                    //curve's sign wrong where both are drag (negative), a hump between Mach 2 and 5
                    if (FARDebugValues.supersonicDragSlopes)
                    {
                        diffSonicHyperAoA0 = sonicAoA0Drag - hypersonicDragForward;
                        diffSonicHyperAoA180 = sonicAoA180Drag + hypersonicDragBackward;
                    }


                    aoa0.SetPoint(2, new Vector3d(1f, sonicAoA0Drag, 0));
                    aoa180.SetPoint(2, new Vector3d(1f, sonicAoA180Drag, 0));
                    SetTransonicRisePoint(aoa0, CriticalMach, sonicAoA0Drag, _transonicRise);
                    SetTransonicRisePoint(aoa180, CriticalMach, sonicAoA180Drag, _transonicRise);

                    //need to recalc slope here
                    aoa0.SetPoint(3,
                                  new Vector3d(2f,
                                               sonicAoA0Drag * 0.5773503f +
                                               (1 - 0.5773503f) * hypersonicDragForward,
                                               -0.2735292 * diffSonicHyperAoA0));
                    aoa180.SetPoint(3,
                                    new Vector3d(2f,
                                                 sonicAoA180Drag * 0.5773503f -
                                                 (1 - 0.5773503f) * hypersonicDragBackward,
                                                 -0.2735292 * diffSonicHyperAoA180));

                    aoa0.SetPoint(4,
                                  new Vector3d(5f,
                                               sonicAoA0Drag * 0.2041242f +
                                               (1 - 0.2041242f) * hypersonicDragForward,
                                               -0.04252587f * diffSonicHyperAoA0));
                    aoa180.SetPoint(4,
                                    new Vector3d(5f,
                                                 sonicAoA180Drag * 0.2041242f -
                                                 (1 - 0.2041242f) * hypersonicDragBackward,
                                                 -0.04252587f * diffSonicHyperAoA180));

                    aoa0.SetPoint(5,
                                  new Vector3d(10f,
                                               sonicAoA0Drag * 0.1005038f +
                                               (1 - 0.1005038f) * hypersonicDragForward,
                                               -0.0101519f * diffSonicHyperAoA0));
                    aoa180.SetPoint(5,
                                    new Vector3d(10f,
                                                 sonicAoA180Drag * 0.1005038f -
                                                 (1 - 0.1005038f) * hypersonicDragBackward,
                                                 -0.0101519f * diffSonicHyperAoA180));

                    if (pass == 0)
                    {
                        potentialFlowNormalForce = pressureNormalForce; //as capped above
                        subsonicPointAoA0 = aoa0.GetPoint(0);
                    }
                    else
                        aoa0.SetPoint(0, subsonicPointAoA0);
                }

                //steep surfaces by their own slope (FARDebugValues.localInclination): the forward curve on the areas its
                //last pass used, the backward on the section's own
                if (_localIncl != null)
                {
                    ApplyLocalInclination(xForcePressureAoA0,
                                          index,
                                          0.5 * ((heldOpen ? heldNext : nextArea) - (heldOpen ? heldPrev : prevArea)),
                                          _localIncl.Forward,
                                          _localIncl.HandForward,
                                          -1,
                                          true);
                    ApplyLocalInclination(xForcePressureAoA180,
                                          index,
                                          0.5 * (prevArea - nextArea),
                                          _localIncl.Backward,
                                          _localIncl.HandBackward,
                                          1,
                                          false);
                }

                Vector3 xRefVector;
                if (index == front || index == back)
                {
                    xRefVector = _vehicleMainAxis;
                }
                else
                {
                    xRefVector = _vehicleCrossSection[index - 1].centroid - _vehicleCrossSection[index + 1].centroid;
                    //along the body's own centroid line, its wings and fins left out (FARDebugValues.bodySectionAxes)
                    if (FARDebugValues.bodySectionAxes)
                        xRefVector = BodyAxisAt(index, front, back, bodyAxisHalfWindow, bodyAxisTowardFront);
                    Vector3 offMainAxisVec = Vector3.ProjectOnPlane(xRefVector, _vehicleMainAxis);
                    float tanAoA = offMainAxisVec.magnitude / (2f * (float)_sectionThickness);
                    if (tanAoA > 0.17632698070846497347109038686862f)
                    {
                        offMainAxisVec.Normalize();
                        offMainAxisVec *= 0.17632698070846497347109038686862f; //max acceptable is 10 degrees
                        xRefVector = _vehicleMainAxis + offMainAxisVec;
                    }

                    xRefVector.Normalize();
                }

                Vector3 nRefVector = Matrix4x4
                                     .TRS(Vector3.zero,
                                          Quaternion.FromToRotation(_vehicleMainAxis, xRefVector),
                                          Vector3.one)
                                     .MultiplyVector(_vehicleCrossSection[index].flatNormalVector);

                //the section frame's in-plane axes, turned with it as the flat normal is: the body's Newtonian crossflow
                //widths are along them (VoxelCrossSection.newtonWidthXLo...)
                Matrix4x4 toSection = Matrix4x4.TRS(Vector3.zero, Quaternion.FromToRotation(_vehicleMainAxis, xRefVector), Vector3.one);
                Vector3 sxVector = _localToWorldMatrix.MultiplyVector(toSection.MultiplyVector(_vehicleCrossSection[index].sectionXAxis));
                Vector3 syVector = _localToWorldMatrix.MultiplyVector(toSection.MultiplyVector(_vehicleCrossSection[index].sectionYAxis));
                planform.Add(new PlanformSection
                {
                    Center = (Vector3)_vehicleCrossSection[index].centroid,
                    AxisX = toSection.MultiplyVector(_vehicleCrossSection[index].sectionXAxis).normalized,
                    AxisY = toSection.MultiplyVector(_vehicleCrossSection[index].sectionYAxis).normalized,
                    BreadthX = (float)_vehicleCrossSection[index].newtonBreadthX,
                    BreadthY = (float)_vehicleCrossSection[index].newtonBreadthY
                });

                Vector3 centroid = _localToWorldMatrix.MultiplyPoint3x4(_vehicleCrossSection[index].centroid);
                xRefVector = _localToWorldMatrix.MultiplyVector(xRefVector);
                nRefVector = _localToWorldMatrix.MultiplyVector(nRefVector);

                Dictionary<Part, VoxelCrossSection.SideAreaValues> includedPartsAndAreas =
                    _vehicleCrossSection[index].partSideAreaValues;

                float weightingFactor = 0;

                double surfaceArea = 0;
                foreach (KeyValuePair<Part, VoxelCrossSection.SideAreaValues> pair in includedPartsAndAreas)
                {
                    VoxelCrossSection.SideAreaValues areas = pair.Value;

                    Part key = pair.Key;
                    //with FARDebugValues.wettedFriction: wings take their skin friction in their own model
                    //(FARWingAerodynamicModel, 2 Cf); not again here. The exposed voxel faces are the surface's staircase
                    //on the grid (4/pi of a round body's): each part's divided by its mesh's mean of that, so the friction
                    //is on the surface the air wets. Off: every part's exposed faces, as they are
                    double partFaces = areas.iN + areas.iP + areas.jN + areas.jP + areas.kN + areas.kP;
                    double partWetted = partFaces / _voxel.SurfaceStaircaseFactor(key);
                    vehicleWettedArea += partWetted;
                    if (!FARDebugValues.wettedFriction)
                        surfaceArea += partFaces;
                    else if (key is null || !key.HasModuleImplementingFast<FARWingAerodynamicModel>())
                        surfaceArea += partWetted;
                    if (key is null)
                        continue;

                    if (!(key.FindModuleImplementingFast<FARAeroPartModule>() is FARAeroPartModule m))
                        continue;

                    includedModules.Add(m);

                    if (_moduleAndAreasDict.ContainsKey(m))
                        _moduleAndAreasDict[m] += areas;
                    else
                        _moduleAndAreasDict[m] = areas;

                    weightingFactor += (float)pair.Value.exposedAreaCount;
                    weighting.Add((float)pair.Value.exposedAreaCount);
                }

                weightingFactor = 1 / weightingFactor;
                for (int j = 0; j < weighting.Count; j++)
                    weighting[j] *= weightingFactor;

                float viscCrossflowDrag = (float)(Math.Sqrt(curArea / Math.PI) * _sectionThickness * 2d);

                //subsonic incompressible viscous drag
                xForceSkinFriction.SetPoint(0, new Vector3d(0, surfaceArea * viscousDragFactor, 0));
                //transonic viscous drag
                xForceSkinFriction.SetPoint(1, new Vector3d(1, surfaceArea * viscousDragFactor, 0));
                //above Mach 1.4, viscous is purely surface drag, no pressure-related components simulated
                xForceSkinFriction.SetPoint(2, new Vector3d(2, (float)surfaceArea, 0));

                currentSection.UpdateAeroSection(potentialFlowNormalForce,
                                                 viscCrossflowDrag,
                                                 viscCrossflowDrag / (float)_sectionThickness,
                                                 (float)flatnessRatio,
                                                 hypersonicMomentForward,
                                                 hypersonicMomentBackward,
                                                 centroid,
                                                 xRefVector,
                                                 nRefVector,
                                                 _localToWorldMatrix,
                                                 _vehicleMainAxis,
                                                 _vehicleSpanAxis,
                                                 includedModules,
                                                 weighting,
                                                 _partWorldToLocalMatrixDict);
                currentSection.SetSlenderBodyNormalForce(slenderBodyNormalForce);
                currentSection.SetSupersonicBodyLoad(supersonicBodyLoads[i]);
                currentSection.SetCrossflowEta(crossflowEta);
                if (i == numSections)
                {
                    currentSection.AddSubsonicBaseDrag(-(float)SubsonicBaseDragArea(BaseArea, vehicleWettedArea),
                                                       (float)CriticalMach, baseRockets);
                    if (FARDebugValues.supersonicBases && BaseArea >= 0.02 * _maxCrossSectionArea)
                        currentSection.AddBaseArea((float)BaseArea, (float)CriticalMach, basePlumes);
                }
                //the bases inside the body at this section, each on the wetted area ahead of it
                foreach ((int baseAt, double area, List<(ModuleEngines engine, float share)> rockets) in _interiorBases)
                    if (baseAt == index)
                    {
                        currentSection.AddSubsonicBaseDrag(-(float)SubsonicBaseDragArea(area, vehicleWettedArea),
                                                           (float)CriticalMach, rockets);
                        if (FARDebugValues.supersonicBases)
                            currentSection.AddBaseArea((float)area, (float)CriticalMach, basePlumes);
                    }
                //the body's Newtonian crossflow (the parts not wings), as width times the section's length (m2) per face
                currentSection.SetNewtonianCrossflow((float)(_vehicleCrossSection[index].newtonWidthXLo * _sectionThickness),
                                                     (float)(_vehicleCrossSection[index].newtonWidthXHi * _sectionThickness),
                                                     (float)(_vehicleCrossSection[index].newtonWidthYLo * _sectionThickness),
                                                     (float)(_vehicleCrossSection[index].newtonWidthYHi * _sectionThickness),
                                                     (float)(_vehicleCrossSection[index].newtonBreadthX * _sectionThickness),
                                                     (float)(_vehicleCrossSection[index].newtonBreadthY * _sectionThickness),
                                                     sxVector,
                                                     syVector,
                                                     _partWorldToLocalMatrixDict);


                if (prevSection != null && prevSection.CanMerge(currentSection))
                {
                    prevSection.MergeAeroSection(currentSection);
                    currentSection.ClearAeroSection();
                }
                else
                {
                    if (aeroSectionIndex < _newAeroSections.Count)
                        _newAeroSections[aeroSectionIndex] = currentSection;
                    else
                        _newAeroSections.Add(currentSection);

                    prevSection = currentSection;
                    ++aeroSectionIndex;
                }

                foreach (FARAeroPartModule a in includedModules)
                    tmpAeroModules.Add(a);

                includedModules.Clear();
                weighting.Clear();
            }

            _planformSections = planform.ToArray();
            ferram4.FARWingInteraction.BumpLookups();

            //deal with sections that are unneeded now: aeroSectionIndex sections are in use, so the one at
            //aeroSectionIndex is left over too (kept, an earlier voxelization's section was summed with the new ones)
            if (_newAeroSections.Count > aeroSectionIndex)
                lock (_commonLocker)
                {
                    for (int i = _newAeroSections.Count - 1; i >= aeroSectionIndex; --i)
                    {
                        FARAeroSection unusedSection = _newAeroSections[i];
                        _newAeroSections.RemoveAt(i);

                        unusedSection.ClearAeroSection();
                        if (currentlyUnusedSections.Count < 64)
                            //if there aren't that many extra ones stored, add them to the stack to be reused
                            currentlyUnusedSections.Push(unusedSection);
                    }
                }

            _wingClaimDict.Clear();
            foreach (KeyValuePair<Part, VoxelCrossSection.SideAreaValues> claim in _voxel.WingClaimAreas)
                if (!(claim.Key is null) && claim.Key.FindModuleImplementingFast<FARAeroPartModule>() is FARAeroPartModule cm)
                    _wingClaimDict[cm] = claim.Value;

            // a stock lifting surface with no voxels of its own is buried when at least 3/4 of its points are in filled
            // voxels (a lift fan's blades inside a hull)
            _stockBuried.Clear();
            foreach (KeyValuePair<FARAeroPartModule, Vector3d[]> c in _stockCandidates)
            {
                int filled = 0;
                foreach (Vector3d p in c.Value)
                    if (_voxel.FilledAt(p))
                        filled++;
                _stockBuried[c.Key] = c.Value.Length > 0 && filled >= 0.75 * c.Value.Length;
            }

            // left with a cleanup to do (the editor gone), no main thread tasks: none may run until another scene
            if (_cleanupRequested)
                return;
            if (_moduleAndAreasDict.Count > 0 || _stockBuried.Count > 0)
                VoxelizationThreadpool.Instance.RunOnMainThread(() =>
                {
                    foreach (KeyValuePair<FARAeroPartModule, FARAeroPartModule.ProjectedArea> pair in
                             _moduleAndAreasDict)
                        pair.Key.SetProjectedArea(pair.Value, _localToWorldMatrix);
                    foreach (KeyValuePair<FARAeroPartModule, bool> pair in _stockBuried)
                        if (pair.Key != null)
                            pair.Key.SetStockSurfaceBuried(FARDebugValues.buriedStockSurfaces && pair.Value);
                });

            int aeroIndex = 0;
            if (_newAeroModules.Capacity < tmpAeroModules.Count)
                _newAeroModules.Capacity = tmpAeroModules.Count;


            foreach (FARAeroPartModule module in tmpAeroModules)
            {
                if (aeroIndex < _newAeroModules.Count)
                    _newAeroModules[aeroIndex] = module;
                else
                    _newAeroModules.Add(module);
                ++aeroIndex;
            }

            //at this point, aeroIndex is what the count of _newAeroModules _should_ be, but due to the possibility of the previous state having more modules, this is not guaranteed
            for (int i = _newAeroModules.Count - 1; i >= aeroIndex; --i)
                _newAeroModules.RemoveAt(i); //steadily remove the modules from the end that shouldn't be there

            _newUnusedAeroModules.Clear();

            if (_cleanupRequested)
                return;
            VoxelizationThreadpool.Instance.RunOnMainThread(() =>
            {
                foreach (GeometryPartModule geoModule in _currentGeoModules)
                {
                    if (!geoModule)
                        continue;

                    var aeroModule = geoModule.GetComponent<FARAeroPartModule>();
                    if (aeroModule != null)
                        aeroModule.SetWingClaimedArea(_wingClaimDict.TryGetValue(aeroModule, out FARAeroPartModule.ProjectedArea claimed)
                                                          ? claimed
                                                          : default,
                                                      _localToWorldMatrix);
                    if (aeroModule != null && !tmpAeroModules.Contains(aeroModule))
                    {
                        _newUnusedAeroModules.Add(aeroModule);
                        // no voxel of its own this time: no exposed area, not the last voxelization's (a wing panel whose
                        // voxels a hinge on it took kept them, and lifted, until the craft was loaded again)
                        if (FARDebugValues.modelFixes)
                            aeroModule.SetProjectedArea(default, _localToWorldMatrix);
                    }
                }
            });
        }

        public void UpdateSonicDragArea()
        {
            var center = new FARCenterQuery();

            Vector3 worldMainAxis = _localToWorldMatrix.MultiplyVector(_vehicleMainAxis);
            worldMainAxis.Normalize();

            foreach (FARAeroSection a in _newAeroSections)
                a.PredictionCalculateAeroForces(2f, 1f, 50000f, 0, 0.005f, worldMainAxis, center);

            SonicDragArea = Vector3.Dot(center.force, worldMainAxis) * -1000;
        }

        private static double CalculateHypersonicMoment(double lowArea, double highArea, double sectionThickness)
        {
            if (lowArea >= highArea)
                return 0;

            double r1 = Math.Sqrt(lowArea / Math.PI);
            double r2 = Math.Sqrt(highArea / Math.PI);

            double moment = r2 * r2 + r1 * r1 + sectionThickness * sectionThickness * 0.5;
            moment *= 2 * Math.PI;

            double radDiffSq = r2 - r1;
            radDiffSq *= radDiffSq;

            moment *= radDiffSq;
            moment /= sectionThickness * sectionThickness + radDiffSq;

            return -moment * sectionThickness;
        }

        private static void CalculateSonicPressure(
            VoxelCrossSection[] vehicleCrossSection,
            int front,
            int back,
            double sectionThickness
        )
        {
            lock (_commonLocker)
            {
                if (vehicleCrossSection.Length > indexSqrt.Length + 1)
                    GenerateIndexSqrtLookup(vehicleCrossSection.Length + 2);
            }

            const double machTest = 1.2;
            double beta = Math.Sqrt(machTest * machTest - 1);

            double cP90 = CalcMaxCp(machTest);

            //with FARDebugValues.nearFieldCp, slender-body theory's near-field pressure (NearFieldCp)
            double[] areas = null, derivs = null;
            if (FARDebugValues.nearFieldCp)
            {
                areas = new double[vehicleCrossSection.Length];
                derivs = new double[vehicleCrossSection.Length];
                for (int i = front; i <= back; i++)
                {
                    areas[i] = vehicleCrossSection[i].area;
                    derivs[i] = vehicleCrossSection[i].secondAreaDeriv;
                }
            }

            for (int i = front; i <= back; i++)
            {
                double cP = areas != null
                                ? NearFieldCp(areas, derivs, i, front, back, 1, beta, sectionThickness)
                                : CalculateCpLinearForward(vehicleCrossSection,
                                                           i,
                                                           front,
                                                           beta,
                                                           sectionThickness,
                                                           double.PositiveInfinity);

                cP *= -0.5;
                cP = AdjustVelForFinitePressure(cP);
                cP *= -2;
                if (cP < 0)
                {
                    double firstDerivArea;
                    if (i == front)
                    {
                        firstDerivArea = vehicleCrossSection[i].area - vehicleCrossSection[i + 1].area;
                        firstDerivArea /= sectionThickness;
                    }
                    else if (i == back)
                    {
                        firstDerivArea = vehicleCrossSection[i - 1].area - vehicleCrossSection[i].area;
                        firstDerivArea /= sectionThickness;
                    }
                    else
                    {
                        firstDerivArea = vehicleCrossSection[i - 1].area - vehicleCrossSection[i + 1].area;
                        firstDerivArea /= sectionThickness;
                        firstDerivArea *= 0.5;
                    }

                    if (!FARDebugValues.bodySonicPressure)
                        cP = AdjustCpForNonlinearEffects(cP, vehicleCrossSection[i].area, firstDerivArea, beta, machTest);
                }

                if (cP > cP90)
                    cP = cP90;

                vehicleCrossSection[i].cpSonicForward = cP;
            }

            for (int i = back; i >= front; i--)
            {
                double cP = areas != null
                                ? NearFieldCp(areas, derivs, i, front, back, -1, beta, sectionThickness)
                                : CalculateCpLinearBackward(vehicleCrossSection,
                                                            i,
                                                            back,
                                                            beta,
                                                            sectionThickness,
                                                            double.PositiveInfinity);

                cP *= -0.5;
                cP = AdjustVelForFinitePressure(cP);
                cP *= -2;
                if (cP < 0)
                {
                    double firstDerivArea;
                    if (i == front)
                    {
                        firstDerivArea = vehicleCrossSection[i].area - vehicleCrossSection[i + 1].area;
                        firstDerivArea /= -sectionThickness;
                    }
                    else if (i == back)
                    {
                        firstDerivArea = vehicleCrossSection[i - 1].area - vehicleCrossSection[i].area;
                        firstDerivArea /= -sectionThickness;
                    }
                    else
                    {
                        firstDerivArea = vehicleCrossSection[i - 1].area - vehicleCrossSection[i + 1].area;
                        firstDerivArea /= -sectionThickness;
                        firstDerivArea *= 0.5;
                    }

                    if (!FARDebugValues.bodySonicPressure)
                        cP = AdjustCpForNonlinearEffects(cP, vehicleCrossSection[i].area, firstDerivArea, beta, machTest);
                }

                if (cP > cP90)
                    cP = cP90;

                vehicleCrossSection[i].cpSonicBackward = cP;
            }
        }

        //Taken from Appendix A of NASA TR R-213
        private static double CalculateCpLinearForward(
            VoxelCrossSection[] vehicleCrossSection,
            int index,
            int front,
            double beta,
            double sectionThickness,
            double maxCrossSection
        )
        {
            double cP = 0;

            double cutoff = maxCrossSection * 2;

            double tmp1 = indexSqrt[index - (front - 2)];
            for (int i = front - 1; i <= index; i++)
            {
                double tmp2 = indexSqrt[index - i];
                double tmp = tmp1 - tmp2;
                tmp1 = tmp2;

                if (i >= 0)
                    tmp *= MathClampAbs(vehicleCrossSection[i].secondAreaDeriv, cutoff);
                else
                    tmp *= 0;

                cP += tmp;
            }

            double avgArea = vehicleCrossSection[index].area;

            cP *= Math.Sqrt(0.5 * sectionThickness / (beta * Math.Sqrt(Math.PI * avgArea)));

            if (cP > 2 || double.IsNaN(cP) || double.IsInfinity(cP))
                cP = 2; //2 is highest cP possible under any circumstances, so we clamp it here if there is an issue

            return cP;
        }

        private static double CalculateCpLinearBackward(
            VoxelCrossSection[] vehicleCrossSection,
            int index,
            int back,
            double beta,
            double sectionThickness,
            double maxCrossSection
        )
        {
            double cP = 0;

            double cutoff = maxCrossSection * 2;

            double tmp1 = indexSqrt[back + 2 - index];
            for (int i = back + 1; i >= index; i--)
            {
                double tmp2 = indexSqrt[i - index];
                double tmp = tmp1 - tmp2;
                tmp1 = tmp2;

                if (i < vehicleCrossSection.Length)
                    tmp *= MathClampAbs(vehicleCrossSection[i].secondAreaDeriv, cutoff);
                else
                    tmp *= 0;

                cP += tmp;
            }

            double avgArea = vehicleCrossSection[index].area;

            cP *= Math.Sqrt(0.5 * sectionThickness / (beta * Math.Sqrt(Math.PI * avgArea)));

            if (cP > 2 || double.IsNaN(cP) || double.IsInfinity(cP))
                cP = 2; //2 is highest cP possible under any circumstances, so we clamp it here if there is an issue

            return cP;
        }

        /// <summary>
        ///     Slender-body theory's surface pressure on the equivalent body of revolution in supersonic flow (Ashley and
        ///     Landahl 6-3, Ward): the perturbation potential near the axis, U / 2 pi (S'(x) ln(beta r / 2) - integral of
        ///     S''(xi) ln(x - xi)), gives Cp = -1 / pi sum of the jumps in S'' ahead times ln(beta R / (2 (x - xi))), less
        ///     (S' / 2 pi R)^2, at the section's equivalent radius R. Its integral over the body is the area rule's wave
        ///     drag (von Karman's); a slender cone's is tau^2 (2 ln(2 / beta tau) - 1). The far-field pressure
        ///     (CalculateCpLinearForward, Whitham's F-function over the square root of beta R) leaves out the log term,
        ///     about half a forebody's wave drag. The log holds only where x - xi is well over beta R: closer, it grows
        ///     without bound, so a slope break (a cone's shoulder) gets a drag that rises as the sections get thinner
        ///     (cone-cylinder of fineness 3 at Mach 2: 0.17 at 25 sections to the nose, 0.38 at 1000; Taylor-Maccoll 0.096).
        ///     The distance is therefore taken as sqrt((x - xi)^2 + (beta R / 4)^2): the fineness-3 tangent ogive's wave
        ///     drag is then 0.112, 0.104 and 0.090 at Mach 1.5, 2 and 3, against the method of characteristics' 0.112,
        ///     0.105 and 0.088 (NACA TR 1386 fig 11b), where the plain log gives 0.127 at all three. S'' is constant over
        ///     each section, so its jumps are at the sections' boundaries. step 1: the flow from the front (sections front
        ///     to index), -1 from the back (back to index).
        /// </summary>
        internal static double NearFieldCp(
            double[] area,
            double[] secondAreaDeriv,
            int index,
            int front,
            int back,
            int step,
            double beta,
            double sectionThickness
        )
        {
            double radius = Math.Max(Math.Sqrt(Math.Max(area[index], 0) / Math.PI), 1e-3);
            double machRadius = beta * radius;
            double nearSqr = 0.0625 * machRadius * machRadius; //(beta R / 4)^2
            double sum = 0, prevDeriv = 0;
            for (int k = step > 0 ? front : back;; k += step)
            {
                double deriv = secondAreaDeriv[k];
                double jump = deriv - prevDeriv;
                prevDeriv = deriv;
                if (jump != 0)
                {
                    double distance = ((index - k) * step + 0.5) * sectionThickness;
                    sum += jump * Math.Log(machRadius / (2 * Math.Sqrt(distance * distance + nearSqr)));
                }
                if (k == index)
                    break;
            }

            double slope;
            if (index == front)
                slope = (area[index + 1] - area[index]) / sectionThickness;
            else if (index == back)
                slope = (area[index] - area[index - 1]) / sectionThickness;
            else
                slope = 0.5 * (area[index + 1] - area[index - 1]) / sectionThickness;
            double radial = slope / (2 * Math.PI * radius);

            double cP = -sum / Math.PI - radial * radial;
            if (cP > 2 || double.IsNaN(cP) || double.IsInfinity(cP))
                cP = 2; //as CalculateCpLinearForward's
            return cP;
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Local
        // private double CalculateCpNoseDiscont(int index, double noseAreaSlope, double sectionThickness)
        // {
        //     double cP_noseDiscont = index * sectionThickness * Math.PI;
        //     cP_noseDiscont = noseAreaSlope / cP_noseDiscont;

        //     return cP_noseDiscont;
        // }

        private static double AdjustVelForFinitePressure(double vel)
        {
            if (vel > 0)
                return vel;

            double newVel = 1.0 - vel;
            newVel *= newVel;
            newVel = 2.0 * newVel / (1.0 + newVel);

            newVel = 1.0 - newVel;

            return newVel;
        }

        private static double CalcMaxCp(double mach)
        {
            double machSqr = mach * mach;
            double cP90 = 7.0 * machSqr - 1.0;
            cP90 = Math.Pow(6.0 / cP90, 2.5);
            cP90 *= Math.Pow(1.2 * machSqr, 3.5);
            cP90--;
            cP90 /= 0.7 * machSqr;

            return cP90;
        }

        private static double AdjustCpForNonlinearEffects(
            double cP,
            double area,
            double firstDerivArea,
            double beta,
            double freestreamMach
        )
        {
            double nuFreestream = PrandtlMeyerExpansionAngle(freestreamMach, freestreamMach);
            double deflectionAngle = CalculateEquivalentDeflectionAngle(cP, area, firstDerivArea, freestreamMach, beta);

            return cPPrandtlMeyerExpansion(freestreamMach, nuFreestream, deflectionAngle);
        }

        private static double CalculateEquivalentDeflectionAngle(
            double linCp,
            double area,
            double firstDerivArea,
            double machNumber,
            double beta
        )
        {
            double turnAngle = area * Math.PI;
            turnAngle = 2.0 * Math.Sqrt(turnAngle);
            turnAngle = firstDerivArea / turnAngle;
            turnAngle = Math.Atan(turnAngle);

            double uI = linCp * -0.5;
            double uO = AdjustVelForFinitePressure(-turnAngle / beta);

            double machI = machNumber * (1.0 + uI);
            double machO = machNumber * (1.0 + uO);

            double nuI = PrandtlMeyerExpansionAngle(machI, machNumber);
            double nuO = PrandtlMeyerExpansionAngle(machO, machNumber);

            double totalTurnAngle = turnAngle + nuO - nuI;
            return totalTurnAngle;
        }

        private static double cPPrandtlMeyerExpansion(double machNumber, double nuFreestream, double deflectionAngle)
        {
            double nu = nuFreestream - deflectionAngle;

            if (nu > 180 / (130.45 * Math.PI))
                nu = 180 / (130.45 * Math.PI);

            double effectiveFactor = nu / 130.45 * 180 / Math.PI;
            if (effectiveFactor < 0)
                effectiveFactor = 0;
            double exp = -0.42 * Math.Sqrt(effectiveFactor);
            exp += 0.313 * effectiveFactor;
            exp += 0.56;

            double effectiveMach = 1 - Math.Pow(effectiveFactor, exp);
            effectiveMach = 1 / effectiveMach;

            double cP = StagPresRatio(effectiveMach, nu) / StagPresRatio(machNumber, nuFreestream);
            cP--;
            cP /= 0.7 * machNumber * machNumber;
            return cP;
        }

        private static double StagPresRatio(double machNumber, double nu)
        {
            double ratio = nu + Math.Acos(1 / machNumber);
            ratio *= 2.0 / Math.Sqrt(6.0);
            ratio = 1 + Math.Cos(ratio);
            ratio /= 2.4;
            ratio = Math.Pow(ratio, 3.5);

            return ratio;
        }

        private static double PrandtlMeyerExpansionAngle(double localMach, double freestreamMach)
        {
            double nu;
            if (localMach < 1.0)
            {
                double freestreamNu = PrandtlMeyerExpansionAngle(freestreamMach, freestreamMach);
                nu = 1.0 - localMach;
                nu *= nu;
                nu *= freestreamNu - Math.PI * 0.5;
            }
            else
            {
                nu = localMach * localMach - 1.0;
                nu /= 6.0;
                nu = Math.Sqrt(nu);
                nu = Math.Atan(nu) * Math.Sqrt(6.0);
                nu -= Math.Acos(1 / localMach);
            }

            return nu;
        }

        private static double CalculateHypersonicDrag(double lowArea, double highArea, double sectionThickness)
        {
            if (lowArea >= highArea)
                return 0;

            double r1 = Math.Sqrt(lowArea / Math.PI);
            double r2 = Math.Sqrt(highArea / Math.PI);

            double radDiff = r2 - r1;
            double radDiffSq = radDiff * radDiff;

            double drag = sectionThickness * sectionThickness + radDiffSq;
            drag = 2d * Math.PI / drag;
            drag *= radDiff * radDiffSq * (r1 + r2);

            return -drag; //force is negative
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Local
        // private double CalcAllTransonicWaveDrag(
        //     VoxelCrossSection[] sections,
        //     int front,
        //     int numSections,
        //     double sectionThickness
        // )
        // {
        //     double drag = 0;

        //     for (int j = 0; j < numSections; j++)
        //     {
        //         double accumulator = 0;

        //         double Lj = (j + 0.5) * Math.Log(j + 0.5);
        //         if (j > 0)
        //             Lj -= (j - 0.5) * Math.Log(j - 0.5);

        //         for (int i = j; i < numSections; i++)
        //             accumulator += sections[front + i].secondAreaDeriv * sections[front + i - j].secondAreaDeriv;

        //         drag += accumulator * Lj;
        //     }

        //     drag *= -sectionThickness * sectionThickness / Math.PI;
        //     return drag;
        // }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Local
        // private double CalculateTransonicWaveDrag(
        //     int i,
        //     int index,
        //     int numSections,
        //     int front,
        //     double sectionThickness,
        //     double cutoff
        // )
        // {
        //     double currentSectAreaCrossSection = MathClampAbs(_vehicleCrossSection[index].secondAreaDeriv, cutoff);

        //     if (currentSectAreaCrossSection.NearlyEqual(0)) //quick escape for 0 cross-section section drag
        //         return 0;

        //     int limDoubleDrag = Math.Min(i, numSections - i);
        //     double sectionThicknessSq = sectionThickness * sectionThickness;

        //     double lj3rdTerm = Math.Log(sectionThickness) - 1;

        //     double lj2ndTerm = 0.5 * Math.Log(0.5);
        //     double drag = currentSectAreaCrossSection * (lj2ndTerm + lj3rdTerm);


        //     for (int j = 1; j <= limDoubleDrag; j++) //section of influence from ahead and behind
        //     {
        //         double thisLj = (j + 0.5) * Math.Log(j + 0.5);
        //         double tmp = thisLj;
        //         thisLj -= lj2ndTerm;
        //         lj2ndTerm = tmp;

        //         tmp = MathClampAbs(_vehicleCrossSection[index + j].secondAreaDeriv, cutoff);
        //         tmp += MathClampAbs(_vehicleCrossSection[index - j].secondAreaDeriv, cutoff);

        //         thisLj += lj3rdTerm;

        //         drag += tmp * thisLj;
        //     }

        //     if (i < numSections - i)
        //         for (int j = 2 * i + 1; j < numSections; j++)
        //         {
        //             double thisLj = (j - i + 0.5) * Math.Log(j - i + 0.5);
        //             double tmp = thisLj;
        //             thisLj -= lj2ndTerm;
        //             lj2ndTerm = tmp;

        //             tmp = MathClampAbs(_vehicleCrossSection[j + front].secondAreaDeriv, cutoff);

        //             thisLj += lj3rdTerm;

        //             drag += tmp * thisLj;
        //         }
        //     else if (i > numSections - i)
        //         for (int j = numSections - 2 * i - 2; j >= 0; j--)
        //         {
        //             double thisLj = (i - j + 0.5) * Math.Log(i - j + 0.5);
        //             double tmp = thisLj;
        //             thisLj -= lj2ndTerm;
        //             lj2ndTerm = tmp;

        //             tmp = MathClampAbs(_vehicleCrossSection[j + front].secondAreaDeriv, cutoff);

        //             thisLj += lj3rdTerm;

        //             drag += tmp * thisLj;
        //         }

        //     drag *= sectionThicknessSq;
        //     drag /= 2 * Math.PI;
        //     drag *= currentSectAreaCrossSection;
        //     return drag;
        // }

        //where the transonic rise's mid point sits (the share of the way from the critical Mach to Mach 1), and the rise's
        //share of its sonic value there and slope: TransonicRise(TransonicRiseMidPoint) and its derivative
        private const double TransonicRiseMidPoint = 0.6;

        /// <summary>
        ///     The pressure drag's rise from the critical Mach (s = 0) to Mach 1 (s = 1), as a share of the way from its
        ///     subsonic to its sonic value: s^4 (5 - 4 s), flat at both ends like the smoothstep it replaces but held back
        ///     until near Mach 1 (a third of the way at s = 0.6, where the smoothstep had two thirds). The wings take their own
        ///     drag divergence below it (FARWingAerodynamicModel.TransonicWaveDrag, Korn's equation) and hand over to it by
        ///     the same share, so a body's rise is its own volume's shocks: they gather close to Mach 1.
        /// </summary>
        public static double TransonicRise(double s)
        {
            if (s <= 0)
                return 0;
            if (s >= 1)
                return 1;
            double s2 = s * s;
            return s2 * s2 * (5 - 4 * s);
        }

        private static double TransonicRiseSlope(double s)
        {
            if (s <= 0 || s >= 1)
                return 0;
            return 20 * s * s * s * (1 - s);
        }

        /// <summary>
        ///     The pressure curve's point between the critical Mach (point 0, set) and Mach 1 (point 2), on TransonicRise: the
        ///     two cubics through it follow s^4 (5 - 4 s) within 0.02 of the sonic value.
        /// </summary>
        /// <summary>
        ///     The subsonic drag area (m2) of a blunt base of the given area (BluntBaseArea: less the plume filling it)
        ///     behind a forebody of the given wetted area: Hoerner's base pressure from the forebody's drag on
        ///     the base area, Cp_b = -K / sqrt(Cf Aw / Ab), with the K of full-scale flight - 0.09 to 0.10 (the X-15, M2-F3
        ///     and Space Shuttle; Hoerner's 0.029 from models, a third of it) - and the forebody's friction coefficient
        ///     there, 0.0023, and the base pressure profile factor 0.92 (Saltzman, Wang and Iliff, J. Spacecraft and
        ///     Rockets 44(2), 2007). The X-15 (31 ft2 of base behind 948 ft2 wetted): Cp_b -0.36, CD +0.05 on 200 ft2 of
        ///     wing, the drag FAR lacked subsonic. Cp_b no more than a disk's 0.5 (a base with next to no forebody).
        /// </summary>
        internal static double SubsonicBaseDragArea(double baseArea, double wettedArea)
        {
            if (baseArea <= 0 || wettedArea <= 0)
                return 0;
            const double k = 0.095, cf = 0.0023, profile = 0.92;
            double cpBase = Math.Min(k / Math.Sqrt(cf * wettedArea / baseArea), 0.5);
            return profile * cpBase * baseArea;
        }

        // ------------------------------------------------------------ steep surfaces by their own slope

        /// <summary>
        ///     FARDebugValues.localInclination's data, per section (null with it off): each knot's (the pressure curves'
        ///     points 2 to 6: Mach 1, from the pressure at 1.2, then 2, 5, 10 and 35) drag area (m2, positive) of the steep
        ///     faces there at their cone pressure, for the flow from the front and from the back, and the growth of the
        ///     area they take over from the smoothed body (m2 per section, smoothed as the area is)
        /// </summary>
        private sealed class LocalInclinationData
        {
            public double[,] Forward, Backward;
            public double[] HandForward, HandBackward;
        }

        private LocalInclinationData _localIncl;

        /// <summary>With FARDebugValues.localInclination, the forward curve's drag area each knot took over (m2, the
        /// smoothed body's share removed) and the steep faces' put in its place, summed over the body: diagnostics</summary>
        public double[] LocalInclinationRemoved { get; } = new double[5];

        public double[] LocalInclinationAdded { get; } = new double[5];

        /// <summary>Diagnostics: each part's steep faces' Mach 2 forward drag area (m2, positive) and their slope range (deg)
        /// with the sections they are in</summary>
        public Dictionary<string, (double drag, double minSlope, double maxSlope, int first, int last)> LocalInclinationByPart { get; } =
            new Dictionary<string, (double drag, double minSlope, double maxSlope, int first, int last)>();

        //the knots' cone surface pressure coefficient against the half-angle, 0 to 90 deg in 5 deg steps: Taylor-Maccoll
        //to the shock's detachment (19.5, 40.7, 54.5, 56.9 and 57.6 deg), then rising in sin^2 to 0.93 of the
        //stagnation pressure behind a normal shock at 90 deg (a flat face's average)
        private static readonly double[,] ConeCpTable =
        {
            {0, 0.047, 0.152, 0.308, 0.585, 0.635, 0.693, 0.757, 0.825, 0.895, 0.965, 1.033, 1.097, 1.154, 1.204, 1.244, 1.274, 1.292, 1.299},
            {0, 0.035, 0.104, 0.202, 0.326, 0.473, 0.645, 0.844, 1.110, 1.250, 1.301, 1.350, 1.396, 1.437, 1.473, 1.502, 1.524, 1.537, 1.541},
            {0, 0.023, 0.075, 0.154, 0.260, 0.391, 0.542, 0.711, 0.892, 1.084, 1.286, 1.550, 1.582, 1.611, 1.635, 1.655, 1.670, 1.679, 1.682},
            {0, 0.019, 0.067, 0.144, 0.249, 0.378, 0.529, 0.696, 0.875, 1.063, 1.256, 1.465, 1.615, 1.640, 1.662, 1.680, 1.693, 1.701, 1.703},
            {0, 0.016, 0.063, 0.140, 0.245, 0.374, 0.524, 0.691, 0.870, 1.057, 1.248, 1.450, 1.626, 1.650, 1.671, 1.688, 1.700, 1.707, 1.710},
        };

        /// <summary>A cone's surface pressure coefficient at a knot (0 to 4: Mach 1.2, 2, 5, 10, 35) and half-angle (deg)</summary>
        internal static double ConeCp(int knot, double halfAngleDeg)
        {
            double x = halfAngleDeg.Clamp(0, 90) / 5;
            int i = Math.Min((int)x, 17);
            double f = x - i;
            return ConeCpTable[knot, i] * (1 - f) + ConeCpTable[knot, i + 1] * f;
        }

        /// <summary>
        ///     A steep face's slope (deg) at a section from a part's exposed voxel faces facing the flow and lying along it
        ///     there and in the two sections either side, as far as the run of facing faces goes: atan(facing / (pi / 4
        ///     lying)), the pi / 4 a circle's staircase perimeter on the grid (a cone's facing faces are its area's growth,
        ///     2 pi r tan(theta) dx, its lying ones 8 r dx)
        /// </summary>
        internal static double LocalSlope(double[] facing, double[] lying, int index, int front, int back)
        {
            double f = facing[index], l = lying[index];
            for (int dir = -1; dir <= 1; dir += 2)
                for (int k = 1; k <= 2; k++)
                {
                    int j = index + dir * k;
                    if (j < front || j > back || facing[j] <= 0)
                        break;
                    f += facing[j];
                    l += lying[j];
                }

            return l > 0 ? Math.Atan(f / (0.25 * Math.PI * l)) * FARMathUtil.rad2deg : 90;
        }

        // the steep faces' weight: none to 10 deg, all from 20 (gentler slopes stay with the smoothed body)
        internal static double SteepWeight(double slopeDeg)
        {
            double t = ((slopeDeg - 10) / 10).Clamp(0, 1);
            return t * t * (3 - 2 * t);
        }

        /// <summary>
        ///     FARDebugValues.localInclination: the smoothed area spreads a steep surface (a capsule's 33 deg cone, an
        ///     interstage flare, an engine fairing beside the body) over metres and its slender-body or Newtonian pressure
        ///     undercharges it past 15 deg or so (the Saturn V's forebody half its flight's). Each part's exposed voxel faces
        ///     facing the flow (wings, intakes, air-breathing engines and landing gear left to their own models) take a cone's
        ///     pressure at their own slope (LocalSlope, ConeCp), weighed in by SteepWeight; the area they take over leaves the
        ///     smoothed body's pressure in proportion (ApplyLocalInclination). Faces facing the front for the forward curve,
        ///     the back for the backward
        /// </summary>
        private void LocalInclination(int front, int back, double stdDev, double stdDevCutoff, int smoothingPasses)
        {
            _localIncl = null;
            Array.Clear(LocalInclinationRemoved, 0, 5);
            Array.Clear(LocalInclinationAdded, 0, 5);
            LocalInclinationByPart.Clear();
            if (!FARDebugValues.localInclination)
                return;
            int n = _vehicleCrossSection.Length;
            //the main axis from the front's section to the back's
            Vector3d axis = _vehicleMainAxis.normalized;
            if (Vector3d.Dot(_vehicleCrossSection[back].centroid - _vehicleCrossSection[front].centroid, axis) < 0)
                axis = -axis;
            var faces = new Dictionary<Part, double[][]>(ObjectReferenceEqualityComparer<Part>.Default);
            for (int j = front; j <= back; j++)
            {
                Dictionary<Part, VoxelCrossSection.SideAreaValues> parts = _vehicleCrossSection[j].partSideAreaValues;
                if (parts == null)
                    continue;
                foreach (KeyValuePair<Part, VoxelCrossSection.SideAreaValues> pair in parts)
                {
                    Part part = pair.Key;
                    //landing gear stays with the smoothed body: a retracted leg left standing out of a craft's body (the F-104
                    //craft's KF gear, its wheels and struts 24-38 deg) took CA 0.022 at Mach 2, half the aircraft's drag
                    if (part == null || IsWing(part) || AirBreathingPart(part) || part.HasModuleImplementingFast<ModuleWheelBase>() ||
                        part.Modules.Contains("KSPWheelBase"))
                        continue;
                    if (!faces.TryGetValue(part, out double[][] a))
                        faces[part] = a = new[] {new double[n], new double[n], new double[n]};
                    VoxelCrossSection.SideAreaValues v = pair.Value;
                    AddFace(a, j, v.iP, axis.x);
                    AddFace(a, j, v.iN, -axis.x);
                    AddFace(a, j, v.jP, axis.y);
                    AddFace(a, j, v.jN, -axis.y);
                    AddFace(a, j, v.kP, axis.z);
                    AddFace(a, j, v.kN, -axis.z);
                }
            }

            var data = new LocalInclinationData
            {
                Forward = new double[n, 5], Backward = new double[n, 5], HandForward = new double[n], HandBackward = new double[n],
            };
            foreach (KeyValuePair<Part, double[][]> pair in faces)
            {
                double[][] a = pair.Value;
                double before = 0;
                for (int j = front; j <= back; j++)
                    before += data.Forward[j, 1];
                SteepFaces(a[0], a[2], front, back, data.Forward, data.HandForward);
                SteepFaces(a[1], a[2], front, back, data.Backward, data.HandBackward);
                double after = 0, minSlope = 90, maxSlope = 0;
                int first = -1, last = -1;
                for (int j = front; j <= back; j++)
                {
                    after += data.Forward[j, 1];
                    if (a[0][j] <= 0)
                        continue;
                    double slope = LocalSlope(a[0], a[2], j, front, back);
                    if (SteepWeight(slope) <= 0)
                        continue;
                    minSlope = Math.Min(minSlope, slope);
                    maxSlope = Math.Max(maxSlope, slope);
                    if (first < 0)
                        first = j - front;
                    last = j - front;
                }

                if (after > before)
                {
                    string key = pair.Key.partInfo != null ? pair.Key.partInfo.name : pair.Key.name;
                    LocalInclinationByPart.TryGetValue(key, out var e);
                    LocalInclinationByPart[key] = (e.drag + after - before, e.drag > 0 ? Math.Min(e.minSlope, minSlope) : minSlope,
                                                   Math.Max(e.maxSlope, maxSlope), e.drag > 0 ? Math.Min(e.first, first) : first,
                                                   Math.Max(e.last, last));
                }
            }

            GaussianSmooth(data.HandForward, front, back, stdDev, stdDevCutoff, _sectionThickness, smoothingPasses);
            GaussianSmooth(data.HandBackward, front, back, stdDev, stdDevCutoff, _sectionThickness, smoothingPasses);
            _localIncl = data;
        }

        // a face's exposed area (m2) to the facing-front, facing-back and lying sums by its normal's component along the
        // axis (front to back)
        private static void AddFace(double[][] a, int j, double area, double alongAxis)
        {
            if (area <= 0)
                return;
            a[0][j] += area * Math.Max(-alongAxis, 0);
            a[1][j] += area * Math.Max(alongAxis, 0);
            a[2][j] += area * (1 - Math.Abs(alongAxis));
        }

        private static void SteepFaces(double[] facing, double[] lying, int front, int back, double[,] local, double[] hand)
        {
            for (int j = front; j <= back; j++)
            {
                if (facing[j] <= 0)
                    continue;
                double slope = LocalSlope(facing, lying, j, front, back);
                double w = SteepWeight(slope);
                if (w <= 0)
                    continue;
                for (int k = 0; k < 5; k++)
                    local[j, k] += w * facing[j] * ConeCp(k, slope);
                hand[j] += w * facing[j];
            }
        }

        // a symmetric Gaussian smoothing of values over [front, back], renormalized at the ends, as the area's
        private static void GaussianSmooth(double[] vals, int front, int back, double stdDev, double cutoff,
                                           double sectionThickness, int passes)
        {
            int numVals = (int)Math.Ceiling(cutoff * stdDev / sectionThickness);
            if (numVals <= 1 || passes <= 0)
                return;
            var w = new double[numVals];
            for (int i = 0; i < numVals; i++)
            {
                double x = i * sectionThickness / stdDev;
                w[i] = Math.Exp(-0.5 * x * x);
            }

            var tmp = new double[back - front + 1];
            for (int pass = 0; pass < passes; pass++)
            {
                for (int i = front; i <= back; i++)
                {
                    double sum = 0, weight = 0;
                    for (int k = -numVals + 1; k < numVals; k++)
                    {
                        int j = i + k;
                        if (j < front || j > back)
                            continue;
                        double g = w[Math.Abs(k)];
                        sum += g * vals[j];
                        weight += g;
                    }

                    tmp[i - front] = weight > 0 ? sum / weight : vals[i];
                }

                for (int i = front; i <= back; i++)
                    vals[i] = tmp[i - front];
            }
        }

        /// <summary>
        ///     A section's pressure curve with the steep faces in (LocalInclination): at each knot the smoothed body's value
        ///     less the share of it the steep faces' handed-over area takes of the growth the curve was computed on (none
        ///     with no growth, all past it), plus the faces' own drag (sign: -1 the forward curve's drag, 1 the backward's);
        ///     the tangents at Mach 2, 5 and 10 from the neighbouring knots, the transonic rise from the new Mach 1 value
        /// </summary>
        private void ApplyLocalInclination(FARFloatCurve curve, int index, double growth, double[,] local, double[] hand,
                                           int sign, bool tally)
        {
            double share = growth > 1e-9 ? (hand[index] / growth).Clamp(0, 1) : 0;
            bool any = share > 0;
            for (int k = 0; k < 5 && !any; k++)
                any = local[index, k] > 0;
            if (!any)
                return;
            var points = new Vector3d[5];
            for (int k = 0; k < 5; k++)
            {
                Vector3d pt = curve.GetPoint(k + 2);
                double removed = pt.y * share;
                pt.y = pt.y - removed + sign * local[index, k];
                points[k] = pt;
                if (tally)
                {
                    LocalInclinationRemoved[k] += removed;
                    LocalInclinationAdded[k] += sign * local[index, k];
                }
            }

            for (int k = 1; k < 4; k++)
                points[k].z = (points[k + 1].y - points[k - 1].y) / (points[k + 1].x - points[k - 1].x);
            points[0].z = 0;
            points[4].z = 0;
            for (int k = 0; k < 5; k++)
                curve.SetPoint(k + 2, points[k]);
            SetTransonicRisePoint(curve, CriticalMach, points[0].y, _transonicRise);
        }

        // an intake or an air-breathing engine (AirBreathingIn's parts)
        private static bool AirBreathingPart(Part p)
        {
            foreach (PartModule m in p.Modules)
                if (m is ModuleResourceIntake || m is ModuleEngines && RocketEngine(p) == null)
                    return true;
            return false;
        }

        private static void SetTransonicRisePoint(FARFloatCurve curve, double criticalMach, double sonicValue, bool on)
        {
            //off (FARDebugValues.transonicRise) the point is left out: the old curve's six points, its one cubic from the
            //critical Mach to Mach 1, to the bit
            curve.SkipPoint(on ? -1 : 1);
            if (!on)
                return;
            double subsonicValue = curve.GetPoint(0).y;
            double span = Math.Max(1 - criticalMach, 1e-3);
            double mach = criticalMach + TransonicRiseMidPoint * span;
            double rise = sonicValue - subsonicValue;
            curve.SetPoint(1, new Vector3d(mach, subsonicValue + rise * TransonicRise(TransonicRiseMidPoint),
                                           rise * TransonicRiseSlope(TransonicRiseMidPoint) / span));
        }

        private static double CalculateCriticalMachNumber(double finenessRatio)
        {
            if (finenessRatio > 10)
                return 0.925;
            if (finenessRatio > 6)
                return 0.00625 * finenessRatio + 0.8625;
            if (finenessRatio > 4)
                return 0.025 * finenessRatio + 0.75;
            if (finenessRatio > 3)
                return 0.07 * finenessRatio + 0.57;
            if (finenessRatio > 1.5)
                return 0.33 * finenessRatio - 0.21;
            return 0.285;
        }

        private double CriticalMachFactorForUnsmoothCrossSection(
            VoxelCrossSection[] crossSections,
            double finenessRatio,
            double sectionThickness
        )
        {
            double maxAbsRateOfChange = 0;
            double maxSecondDeriv = 0;
            double prevArea = 0;
            double invSectionThickness = 1 / sectionThickness;

            for (int i = 0; i < crossSections.Length; i++)
            {
                double currentArea = crossSections[i].area;
                double absRateOfChange = Math.Abs(currentArea - prevArea) * invSectionThickness;
                if (absRateOfChange > maxAbsRateOfChange)
                    maxAbsRateOfChange = absRateOfChange;
                prevArea = currentArea;
                maxSecondDeriv = Math.Max(maxSecondDeriv, Math.Abs(crossSections[i].secondAreaDeriv));
            }

            double maxCritMachAdjustmentFactor =
                2 * _maxCrossSectionArea + 5 * (0.5 * maxAbsRateOfChange + 0.3 * maxSecondDeriv);
            //will vary based on x = maxAbsRateOfChange / _maxCrossSectionArea from 1 @ x = 0 to 0.5 as x -> infinity
            maxCritMachAdjustmentFactor = 0.5 +
                                          (_maxCrossSectionArea -
                                           0.5 * (0.5 * maxAbsRateOfChange + 0.3 * maxSecondDeriv)) /
                                          maxCritMachAdjustmentFactor;

            double critAdjustmentFactor = 4 + finenessRatio;
            critAdjustmentFactor = 3.5 * (1 - maxCritMachAdjustmentFactor) / critAdjustmentFactor;
            critAdjustmentFactor += maxCritMachAdjustmentFactor;

            if (critAdjustmentFactor > 1)
                critAdjustmentFactor = 1;

            return critAdjustmentFactor;
        }

        private static double MathClampAbs(double value, double abs)
        {
            if (value < -abs)
                return -abs;
            return value > abs ? abs : value;
        }
    }
}
