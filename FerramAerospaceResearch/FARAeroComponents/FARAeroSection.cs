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
using FerramAerospaceResearch.FARPartGeometry;
using Unity.Mathematics;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    internal class FARAeroSection
    {
        private static FloatCurve crossFlowDragMachCurve;
        private static FloatCurve crossFlowDragReynoldsCurve;

        // The cross-flow curves as every slot evaluates them: exact copies that any thread can evaluate (a Unity
        // FloatCurve keeps a segment cache and is not safe to evaluate concurrently). See ExactCurve.
        private static volatile ExactCurve crossFlowDragMachExact;
        private static volatile ExactCurve crossFlowDragReynoldsExact;
        private static readonly object crossFlowLock = new object();

        public FARFloatCurve xForcePressureAoA0;
        public FARFloatCurve xForcePressureAoA180;
        public FARFloatCurve xForceSkinFriction;
        private float potentialFlowNormalForce;
        //slender-body theory's normal force (as potentialFlowNormalForce: the area's change, m2) from the body's own
        //cross-section (the wings' taken out), uncapped and negative where the body narrows: with
        //FARDebugValues.slenderBodyLift in place of potentialFlowNormalForce (SetSlenderBodyNormalForce)
        private float slenderBodyNormalForce;
        private bool hasSlenderBody;
        //the subsonic drag of the blunt bases at the section (an axial force, m2 of drag area; negative as the pressure
        //curves' drag): with FARDebugValues.subsonicBaseDrag, faded out from the critical Mach to Mach 1, where the sonic
        //pressure curve holds the base (AddSubsonicBaseDrag; sections merged sum theirs)
        private float subsonicBaseDrag;
        private float baseDragCriticalMach;
        //the rocket engines whose exits are in those bases, with the part of the base drag their exits take (their share
        //of their base times its drag): a running one's plume fills it (null: none)
        private List<(ModuleEngines engine, float drag)> baseRockets;
        //with FARDebugValues.supersonicBases: the blunt bases' area at the section (m2), which drags by the base pressure
        //from the critical Mach on (SupersonicBaseDrag), and the vessel's base plumes (BasePlumes: the rockets behind its
        //bases, which fill and pressurize them all together; null: none)
        private float baseArea;
        private BasePlumes basePlumes;
        //Allen and Perkins' crossflow drag proportionality factor for the vehicle's body fineness (a finite cylinder's
        //crossflow drag over the infinite one's): with FARDebugValues.crossflowFiniteLength the viscous crossflow's in
        //subsonic crossflow (SetCrossflowEta; 1 unset)
        private float crossflowEta = 1;
        private float viscCrossflowDrag;
        private float flatnessRatio;
        private float invFlatnessRatio;
        private float hypersonicMomentForward;
        private float hypersonicMomentBackward;
        private float diameter;

        //the body's Newtonian crossflow (VoxelCrossSection.newtonWidthXLo...): width times length (m2) for a crossflow
        //arriving on the section frame's -x, +x, -y and +y faces; with FARDebugValues.newtonianBodyCrossflow it is the
        //viscous crossflow's area, in place of the equivalent diameter times the flatness factor
        private float newtonXLo, newtonXHi, newtonYLo, newtonYHi;
        //its breadth (projected width) times length (m2) across the frame's x (the y faces') and y (the x faces')
        private float newtonBreadthX, newtonBreadthY;
        private bool hasNewton;

        private float mergeFactor;
        private Vector3 worldNormalVector;

        private List<PartData> partData;
        private Dictionary<FARAeroPartModule, int> handledAeroModulesIndexDict;

        private FARAeroSection()
        {
        }

        public static FARAeroSection CreateNewAeroSection()
        {
            var section = new FARAeroSection
            {
                xForcePressureAoA0 = new FARFloatCurve(7),
                xForcePressureAoA180 = new FARFloatCurve(7),
                xForceSkinFriction = new FARFloatCurve(3),
                partData = new List<PartData>(),
                handledAeroModulesIndexDict =
                    new Dictionary<FARAeroPartModule, int>(ObjectReferenceEqualityComparer<FARAeroPartModule>.Default)
            };


            GenerateCrossFlowDragCurve();

            return section;
        }

        public struct PartData
        {
            public FARAeroPartModule aeroModule;
            public Vector3 centroidPartSpace;
            public Vector3 xRefVectorPartSpace;
            public Vector3 nRefVectorPartSpace;
            //the vehicle's main axis (the section's own, xRefVectorPartSpace, follows its centroid line and tilts up to
            //10 deg with it): the same for every section, so a merge keeps it
            public Vector3 axisPartSpace;
            //the section's axis with its tilt across the craft's plane of symmetry taken out (the vehicle's axis for a
            //craft without one): the tilt in that plane can be the body's camber, the tilt across it only the voxels'
            public Vector3 slenderAxisPartSpace;
            public float dragFactor; //sum of these should add up to 1
            //the section frame's in-plane axes the Newtonian widths are along
            public Vector3 sxPartSpace, syPartSpace;
        }

        /// <summary>
        ///     The body's Newtonian crossflow areas (m2: width times the section's length) for a crossflow arriving on the
        ///     section frame's -x, +x, -y and +y faces, and that frame's x and y axes (world): after UpdateAeroSection
        /// </summary>
        public void SetNewtonianCrossflow(
            float xLo,
            float xHi,
            float yLo,
            float yHi,
            float breadthX,
            float breadthY,
            Vector3 sxWorldSpace,
            Vector3 syWorldSpace,
            Dictionary<Part, PartTransformInfo> partWorldToLocalMatrixDict
        )
        {
            newtonXLo = xLo;
            newtonXHi = xHi;
            newtonYLo = yLo;
            newtonYHi = yHi;
            newtonBreadthX = breadthX;
            newtonBreadthY = breadthY;
            hasNewton = true;
            for (int i = 0; i < partData.Count; i++)
            {
                PartData data = partData[i];
                if (data.aeroModule is null ||
                    !partWorldToLocalMatrixDict.TryGetValue(data.aeroModule.part, out PartTransformInfo info))
                    continue;
                data.sxPartSpace = info.worldToLocalMatrix.MultiplyVector(sxWorldSpace);
                data.syPartSpace = info.worldToLocalMatrix.MultiplyVector(syWorldSpace);
                partData[i] = data;
            }
        }

        // ReSharper disable ParameterHidesMember -> updating member values
        public void UpdateAeroSection(
            float potentialFlowNormalForce,
            float viscCrossflowDrag,
            float diameter,
            float flatnessRatio,
            float hypersonicMomentForward,
            float hypersonicMomentBackward,
            Vector3 centroidWorldSpace,
            Vector3 xRefVectorWorldSpace,
            Vector3 nRefVectorWorldSpace,
            Matrix4x4 vesselToWorldMatrix,
            Vector3 vehicleMainAxis,
            Vector3 vehicleSpanAxis,
            List<FARAeroPartModule> moduleList,
            List<float> dragFactor,
            Dictionary<Part, PartTransformInfo> partWorldToLocalMatrixDict
        )
        {
            mergeFactor = 0;
            hasNewton = false; //SetNewtonianCrossflow sets it
            hasSlenderBody = false; //SetSlenderBodyNormalForce sets it
            hasSupersonicBody = false; //SetSupersonicBodyLoad sets it
            subsonicBaseDrag = 0; //AddSubsonicBaseDrag adds to it
            baseRockets = null;
            baseArea = 0;
            basePlumes = null;
            crossflowEta = 1; //SetCrossflowEta sets it

            this.potentialFlowNormalForce = potentialFlowNormalForce; //copy lifting body info over
            this.viscCrossflowDrag = viscCrossflowDrag;
            this.flatnessRatio = flatnessRatio;
            invFlatnessRatio = 1 / flatnessRatio;
            this.hypersonicMomentForward = hypersonicMomentForward;
            this.hypersonicMomentBackward = hypersonicMomentBackward;
            this.diameter = diameter;

            partData.Clear();
            handledAeroModulesIndexDict.Clear();
            if (partData.Capacity < moduleList.Capacity)
                partData.Capacity = moduleList.Capacity;

            Vector3 worldVehicleAxis = vesselToWorldMatrix.MultiplyVector(vehicleMainAxis);
            //VehicleAerodynamics' span axis: zero for a craft without a plane of symmetry
            Vector3 worldSlenderAxis = worldVehicleAxis;
            if (vehicleSpanAxis != Vector3.zero)
            {
                Vector3 inPlane = Vector3.ProjectOnPlane(xRefVectorWorldSpace,
                                                         vesselToWorldMatrix.MultiplyVector(vehicleSpanAxis));
                if (inPlane.sqrMagnitude > 0)
                    worldSlenderAxis = inPlane;
            }

            Vector3 centroidLocationAlongxRef = Vector3.Project(centroidWorldSpace, worldVehicleAxis);
            Vector3 centroidSansxRef = Vector3.ProjectOnPlane(centroidWorldSpace, worldVehicleAxis);

            Vector3 worldSpaceAvgPos = Vector3.zero;
            float totalDragFactor = 0;
            PartTransformInfo partTransformInfo;
            for (int i = 0; i < moduleList.Count; i++)
            {
                Part p = moduleList[i].part;
                if (!partWorldToLocalMatrixDict.TryGetValue(p, out partTransformInfo))
                    continue;
                worldSpaceAvgPos += partTransformInfo.worldPosition * dragFactor[i];
                totalDragFactor += dragFactor[i];
            }

            worldSpaceAvgPos /= totalDragFactor;

            worldSpaceAvgPos = Vector3.ProjectOnPlane(worldSpaceAvgPos, worldVehicleAxis);

            Vector3 avgPosDiffFromCentroid = centroidSansxRef - worldSpaceAvgPos;

            for (int i = 0; i < moduleList.Count; i++)
            {
                var data = new PartData { aeroModule = moduleList[i] };
                if (!partWorldToLocalMatrixDict.TryGetValue(data.aeroModule.part, out partTransformInfo))
                    continue;
                Matrix4x4 transformMatrix = partTransformInfo.worldToLocalMatrix;

                Vector3 forceCenterWorldSpace = centroidLocationAlongxRef +
                                                Vector3.ProjectOnPlane(partWorldToLocalMatrixDict[data.aeroModule.part]
                                                                           .worldPosition,
                                                                       worldVehicleAxis) +
                                                avgPosDiffFromCentroid;

                data.centroidPartSpace = transformMatrix.MultiplyPoint3x4(forceCenterWorldSpace);
                data.xRefVectorPartSpace = transformMatrix.MultiplyVector(xRefVectorWorldSpace);
                data.nRefVectorPartSpace = transformMatrix.MultiplyVector(nRefVectorWorldSpace);
                data.axisPartSpace = transformMatrix.MultiplyVector(worldVehicleAxis).normalized;
                data.slenderAxisPartSpace = transformMatrix.MultiplyVector(worldSlenderAxis).normalized;
                data.dragFactor = dragFactor[i];

                if (i < partData.Count)
                    partData[i] = data;
                else
                    partData.Add(data);

                handledAeroModulesIndexDict.Add(data.aeroModule, i);
            }

            xForcePressureAoA0.BakeCurve();
            xForcePressureAoA180.BakeCurve();
            xForceSkinFriction.BakeCurve();

            worldNormalVector = nRefVectorWorldSpace;
            // ReSharper restore ParameterHidesMember
        }

        public bool CanMerge(FARAeroSection otherSection)
        {
            if (mergeFactor >= 10)
                return false; //only merge up to 10 sections

            float flatnessRelDiff = flatnessRatio - otherSection.flatnessRatio;
            flatnessRelDiff *= invFlatnessRatio;

            if (flatnessRelDiff < 0.05)    //allow for 5% rel difference for merging
                if (flatnessRatio >= 1.05) //if it's within 5% of 1, it's good
                    //allow 5 degrees error for flatnessRatio
                    if (Math.Abs(Vector3.Dot(worldNormalVector, otherSection.worldNormalVector)) <= 0.999)
                        return false; //too different in out-of-roundness, don't merge

            float diameterRelDiff = diameter - otherSection.diameter;
            diameterRelDiff /= diameter;

            return diameterRelDiff < 0.05;
        }

        public void MergeAeroSection(FARAeroSection otherSection)
        {
            //increase merge factor each time we merge to maintain relative strength of sections
            mergeFactor += 1;

            float invMergeFactorP1 = 1 / (mergeFactor + 1);

            //add simple factors
            potentialFlowNormalForce += otherSection.potentialFlowNormalForce;
            slenderBodyNormalForce += otherSection.slenderBodyNormalForce;
            hasSlenderBody &= otherSection.hasSlenderBody;
            for (int k = 0; k < supersonicBodyLoad.Length; k++)
                supersonicBodyLoad[k] += otherSection.supersonicBodyLoad[k];
            hasSupersonicBody &= otherSection.hasSupersonicBody;
            if (otherSection.subsonicBaseDrag != 0 || otherSection.baseArea > 0)
                baseDragCriticalMach = otherSection.baseDragCriticalMach;
            if (otherSection.baseRockets != null)
                (baseRockets ??= new List<(ModuleEngines engine, float drag)>()).AddRange(otherSection.baseRockets);
            subsonicBaseDrag += otherSection.subsonicBaseDrag;
            baseArea += otherSection.baseArea;
            basePlumes ??= otherSection.basePlumes;
            viscCrossflowDrag += otherSection.viscCrossflowDrag;
            hypersonicMomentForward += otherSection.hypersonicMomentForward;
            hypersonicMomentBackward += otherSection.hypersonicMomentBackward;
            newtonXLo += otherSection.newtonXLo;
            newtonXHi += otherSection.newtonXHi;
            newtonYLo += otherSection.newtonYLo;
            newtonYHi += otherSection.newtonYHi;
            newtonBreadthX += otherSection.newtonBreadthX;
            newtonBreadthY += otherSection.newtonBreadthY;
            hasNewton &= otherSection.hasNewton;

            flatnessRatio = invMergeFactorP1 * (flatnessRatio * mergeFactor + otherSection.flatnessRatio);
            invFlatnessRatio = invMergeFactorP1 * (invFlatnessRatio * mergeFactor + otherSection.invFlatnessRatio);
            diameter = invMergeFactorP1 * (diameter * mergeFactor + otherSection.diameter);

            //merge the curves; don't scale because these are actual drag values
            xForcePressureAoA0.AddCurve(otherSection.xForcePressureAoA0);
            xForcePressureAoA180.AddCurve(otherSection.xForcePressureAoA180);
            xForceSkinFriction.AddCurve(otherSection.xForceSkinFriction);

            //prep old part data for merging
            for (int i = 0; i < partData.Count; ++i)
            {
                PartData oldData = partData[i];
                oldData.dragFactor *= mergeFactor; //scale all of these up for the incoming data
                oldData.centroidPartSpace *= mergeFactor;
                oldData.xRefVectorPartSpace *= mergeFactor;
                oldData.slenderAxisPartSpace *= mergeFactor;
                oldData.nRefVectorPartSpace *= mergeFactor;
                oldData.sxPartSpace *= mergeFactor;
                oldData.syPartSpace *= mergeFactor;
                partData[i] = oldData;
            }

            //merge PartData
            float mergeFactorP1 = mergeFactor + 1;
            for (int i = 0; i < otherSection.partData.Count; ++i)
            {
                PartData tmpOtherData = otherSection.partData[i];
                if (handledAeroModulesIndexDict.TryGetValue(tmpOtherData.aeroModule, out int index))
                {
                    PartData tmpData = partData[index];
                    tmpData.centroidPartSpace += tmpOtherData.centroidPartSpace; //prep'd for averaging
                    tmpData.xRefVectorPartSpace += tmpOtherData.xRefVectorPartSpace;
                    tmpData.slenderAxisPartSpace += tmpOtherData.slenderAxisPartSpace;
                    tmpData.nRefVectorPartSpace += tmpOtherData.nRefVectorPartSpace;
                    tmpData.sxPartSpace += tmpOtherData.sxPartSpace;
                    tmpData.syPartSpace += tmpOtherData.syPartSpace;
                    tmpData.dragFactor += tmpOtherData.dragFactor;

                    partData[index] = tmpData;
                }
                else
                {
                    //needs to be scaled this way to place the centroid in the correct location
                    tmpOtherData.centroidPartSpace *= mergeFactorP1;
                    partData.Add(tmpOtherData);

                    handledAeroModulesIndexDict.Add(tmpOtherData.aeroModule, partData.Count - 1);
                }
            }

            for (int i = 0; i < partData.Count; ++i)
            {
                PartData newData = partData[i];
                newData.dragFactor *= invMergeFactorP1; //now scale everything back down to sane levels
                newData.centroidPartSpace *= invMergeFactorP1;
                newData.xRefVectorPartSpace.Normalize();
                newData.slenderAxisPartSpace.Normalize();
                newData.nRefVectorPartSpace.Normalize();
                newData.sxPartSpace.Normalize();
                newData.syPartSpace.Normalize();
                partData[i] = newData;
            }
        }

        /// <summary>The section's centre (world): its parts' centroids by their shares; for diagnostics, main thread</summary>
        internal Vector3 CentroidWorld()
        {
            Vector3 c = Vector3.zero;
            float w = 0;
            foreach (PartData d in partData)
            {
                if (d.aeroModule == null)
                    continue;
                c += d.dragFactor * d.aeroModule.part.partTransform.TransformPoint(d.centroidPartSpace);
                w += d.dragFactor;
            }

            return w > 0 ? c / w : new Vector3(float.NaN, float.NaN, float.NaN);
        }

        /// <summary>The section's axis (world): its parts' axes by their shares; for diagnostics, main thread</summary>
        internal Vector3 XRefWorld()
        {
            Vector3 x = Vector3.zero;
            foreach (PartData d in partData)
                if (d.aeroModule != null)
                    x += d.dragFactor * d.aeroModule.part.partTransform.TransformDirection(d.xRefVectorPartSpace);
            return x.normalized;
        }

        /// <summary>The potential-flow normal forces (area changes, m2), FAR's and slender-body theory's; for diagnostics</summary>
        internal float PotentialFlowNormalForce => potentialFlowNormalForce;

        internal float SlenderBodyNormalForce => slenderBodyNormalForce;

        /// <summary>
        ///     Slender-body theory's normal force for the section (its body's area change, m2): see slenderBodyNormalForce
        /// </summary>
        public void SetSlenderBodyNormalForce(float areaChange)
        {
            slenderBodyNormalForce = areaChange;
            hasSlenderBody = true;
        }

        /// <summary>
        ///     The Machs SupersonicBodyLoad is tabulated at: from 1, where it is slender-body theory's, to 10
        /// </summary>
        internal static readonly float[] SupersonicBodyMachs = { 1f, 1.1f, 1.2f, 1.4f, 1.6f, 2f, 2.5f, 3f, 4f, 5f, 7f, 10f };

        //the supersonic body's normal force (as slenderBodyNormalForce, m2) at SupersonicBodyMachs
        //(FARDebugValues.supersonicBodyLift; see VehicleAerodynamics.SupersonicBodyLoads)
        private readonly float[] supersonicBodyLoad = new float[SupersonicBodyMachs.Length];
        private bool hasSupersonicBody;

        /// <summary>The section's supersonic body normal force at SupersonicBodyMachs (m2), copied</summary>
        public void SetSupersonicBodyLoad(float[] loads)
        {
            Array.Copy(loads, supersonicBodyLoad, supersonicBodyLoad.Length);
            hasSupersonicBody = true;
        }

        private double SupersonicBodyLoadAt(double mach)
        {
            float[] ms = SupersonicBodyMachs;
            if (mach >= ms[ms.Length - 1])
                return supersonicBodyLoad[ms.Length - 1];
            int i = 1;
            while (mach > ms[i])
                i++;
            double t = (mach - ms[i - 1]) / (ms[i] - ms[i - 1]);
            return supersonicBodyLoad[i - 1] + t * (supersonicBodyLoad[i] - supersonicBodyLoad[i - 1]);
        }

        /// <summary>
        ///     A blunt base at the section: its subsonic drag (see subsonicBaseDrag) added to the section's, and its rocket
        ///     engines with their exits' shares of it
        /// </summary>
        public void AddSubsonicBaseDrag(float drag, float criticalMach, List<(ModuleEngines engine, float share)> rockets = null)
        {
            subsonicBaseDrag += drag;
            baseDragCriticalMach = criticalMach;
            if (rockets == null)
                return;
            foreach ((ModuleEngines engine, float share) in rockets)
                (baseRockets ??= new List<(ModuleEngines engine, float drag)>()).Add((engine, share * drag));
        }

        /// <summary>
        ///     A blunt base's area at the section (see baseArea), and the vessel's base plumes (null: no rockets behind
        ///     its bases)
        /// </summary>
        public void AddBaseArea(float area, float criticalMach, BasePlumes plumes = null)
        {
            baseArea += area;
            baseDragCriticalMach = criticalMach;
            basePlumes ??= plumes;
        }

        internal float BaseArea => baseArea;

        /// <summary>
        ///     A vessel's base plumes (FARDebugValues.supersonicBases): the rocket engines with their nozzles' exits (m2) at
        ///     or behind its first blunt base, and all its bases' area. A launch stack's bases sit together at its back (the
        ///     Space Shuttle stack's tank dome, booster skirts and orbiter base within 2.5 m), and the plumes behind them
        ///     fill and pressurize them as one: the main engines' nozzles reach on past the orbiter's base, so no base
        ///     counted them as its own.
        /// </summary>
        internal sealed class BasePlumes
        {
            public readonly List<(ModuleEngines engine, float exit)> Rockets = new List<(ModuleEngines engine, float exit)>();
            public float BaseArea;

            /// <summary>
            ///     Whether a rocket is running, the share of the bases its plumes fill (each exit grown by PlumeExpansion,
            ///     no more than all of it) and the air's pressure there (atm)
            /// </summary>
            public bool Running(out double fill, out double staticPressureAtm)
            {
                fill = 0;
                staticPressureAtm = 0;
                bool running = false;
                double filled = 0;
                foreach ((ModuleEngines engine, float exit) in Rockets)
                {
                    if (engine == null || !engine.EngineIgnited || !(engine.finalThrust > 0))
                        continue;
                    running = true;
                    staticPressureAtm = engine.part.staticPressureAtm;
                    filled += exit * PlumeExpansion(staticPressureAtm);
                }

                if (BaseArea > 0)
                    fill = Math.Min(filled / BaseArea, 1);
                return running;
            }
        }

        /// <summary>
        ///     A turbulent base's pressure drag coefficient past Mach 1 (on its area): 1 / M^2 - 0.57 / M^4, the empirical
        ///     fit to cylinder bases (Hoerner's Fluid-Dynamic Drag 16-4, Moore's missile prediction methods): 0.43 at Mach 1,
        ///     0.21 at 2, 0.10 at 3, the vacuum's 1.43 / M^2 a third of the way down by Mach 5
        /// </summary>
        internal static double SupersonicBaseCp(double machNumber)
        {
            double invMachSqr = 1 / Math.Max(machNumber * machNumber, 1);
            return Math.Max(invMachSqr - 0.57 * invMachSqr * invMachSqr, 0);
        }

        /// <summary>
        ///     The part of a running rocket's exit share a plume fills: its exit, grown as the plume expands into lower
        ///     pressure, (pe / p)^0.77 with an exit pressure pe of 0.3 atm (an F-1's 0.4, an SSME's 0.16, a solid booster's
        ///     0.5-0.7; the power 0.77 the isentropic area growth of a Mach 3.5 exhaust at gamma 1.2), never below the exit
        /// </summary>
        internal static double PlumeExpansion(double staticPressureAtm)
        {
            const double exitPressureAtm = 0.3;
            if (!(staticPressureAtm > 0))
                return 1e3;
            return Math.Pow(Math.Max(exitPressureAtm / staticPressureAtm, 1), 0.77);
        }

        /// <summary>
        ///     The base pressure coefficient the running rockets' plumes add once the air's pressure p (atm) is below their
        ///     exits' (0.3 atm): the underexpanded plumes meet behind the base and push gas back into it, base over ambient
        ///     (pe / p)^0.17, over q = 0.7 p M^2. The power is fitted to the Saturn V's flight base pressure (AS-503,
        ///     D5-15796-1 fig 2-7: +0.19 to +0.40 N/cm2 from 11 to 27 km, 1.4 times the ambient at 16 km and 2.5 above
        ///     30 km) with the plumes' fill (PoweredBaseCp)
        /// </summary>
        internal static double PlumePressureCp(double machNumber, double staticPressureAtm)
        {
            const double exitPressureAtm = 0.3;
            if (!(staticPressureAtm > 0) || staticPressureAtm >= exitPressureAtm)
                return 0;
            return (Math.Pow(exitPressureAtm / staticPressureAtm, 0.17) - 1) / (0.7 * Math.Max(machNumber * machNumber, 1));
        }

        /// <summary>
        ///     The bases' supersonic pressure coefficient: the supersonic base pressure (SupersonicBaseCp) on the share the
        ///     plumes leave, cubed (the jets pump the gaps between them: the Saturn V's base, 47 % left open by its five
        ///     F-1s at Mach 1.15, took Cp -0.05 in flight, not the open share's -0.20), and the plumes' pressure
        ///     (PlumePressureCp) when a rocket is running. Fitted on the Saturn V (base CA within 0.03 of flight from
        ///     Mach 1.15 to 5.6), it gives the Space Shuttle stack's STS-2 base CA within 0.02 to Mach 2.8 with its real
        ///     exits (35 m2 of its 107 m2 of bases)
        /// </summary>
        internal static double PoweredBaseCp(double machNumber, double unfilledShare, double plumePressureCp)
        {
            double share = unfilledShare.Clamp(0, 1);
            return -SupersonicBaseCp(machNumber) * share * share * share + plumePressureCp;
        }

        /// <summary>
        ///     The bases' drag (m2, negative as the pressure curves' drag) with FARDebugValues.supersonicBases: from the
        ///     critical Mach their pressure (PoweredBaseCp) on their area, rising in as the subsonic base drag fades out
        ///     (fade: 0 at the critical Mach, 1 at Mach 1)
        /// </summary>
        private double SupersonicBaseDrag(double machNumber, double fade)
        {
            if (baseArea <= 0)
                return 0;
            double unfilled = 1, pressure = 0;
            if (basePlumes != null && basePlumes.Running(out double fill, out double staticPressureAtm))
            {
                unfilled = 1 - fill;
                pressure = PlumePressureCp(machNumber, staticPressureAtm);
            }

            return PoweredBaseCp(machNumber, unfilled, pressure) * baseArea * fade;
        }

        /// <summary>
        ///     The base drag the rockets' plumes leave: the section's less the parts of it the exits of the engines making
        ///     thrust take (a stage under power has its base filled by them; TN D-1056: the X-15's power-on base drag 25-35 %
        ///     below its power-off)
        /// </summary>
        private double PowerOffBaseDrag()
        {
            double drag = subsonicBaseDrag;
            if (baseRockets != null)
                foreach ((ModuleEngines engine, float rocketDrag) in baseRockets)
                    if (engine != null && engine.EngineIgnited && engine.finalThrust > 0)
                        drag -= rocketDrag;
            return subsonicBaseDrag < 0 ? Math.Min(drag, 0) : Math.Max(drag, 0);
        }

        internal float SubsonicBaseDrag => subsonicBaseDrag;

        /// <summary>The rocket engines in the section's bases and the base drag (m2, negative) each one's exit takes</summary>
        internal BasePlumes Plumes => basePlumes;

        internal IReadOnlyList<(ModuleEngines engine, float drag)> BaseRocketDrags =>
            (IReadOnlyList<(ModuleEngines engine, float drag)>)baseRockets ?? Array.Empty<(ModuleEngines engine, float drag)>();

        /// <summary>The vehicle body's crossflow drag proportionality factor: see crossflowEta</summary>
        public void SetCrossflowEta(float eta)
        {
            crossflowEta = eta;
        }

        internal float CrossflowEta => crossflowEta;

        /// <summary>
        ///     Allen and Perkins' crossflow drag proportionality factor eta for a body of the given fineness (length over
        ///     diameter): a finite circular cylinder's crossflow drag over the infinite one's, as Jorgensen tabulates it
        ///     (NASA TR R-474, 1977) - 0.53 at fineness 1, 0.66 at 8, 0.74 at 20, 0.83 at 40, to 1 for an infinite one
        /// </summary>
        internal static double CrossflowEtaForFineness(double fineness)
        {
            double[] f = { 1, 2, 4, 8, 12, 16, 20, 28, 40 };
            double[] e = { 0.53, 0.57, 0.61, 0.66, 0.69, 0.72, 0.74, 0.79, 0.83 };
            if (double.IsNaN(fineness) || fineness <= f[0])
                return e[0];
            for (int i = 1; i < f.Length; i++)
                if (fineness <= f[i])
                    return e[i - 1] + (e[i] - e[i - 1]) * (fineness - f[i - 1]) / (f[i] - f[i - 1]);
            // past 40, toward 1 as fineness grows: 1 - 0.17 * 40 / fineness
            return 1 - 0.17 * f[f.Length - 1] / fineness;
        }

        /// <summary>
        ///     The crossflow's finite-length factor at a crossflow Mach: eta (crossflowEta) while the crossflow is
        ///     subsonic, 1 once it is supersonic (Jorgensen's: the tip's relief cannot reach upstream), faded over crossflow
        ///     Mach 0.8 to 1.2; 1 without FARDebugValues.crossflowFiniteLength
        /// </summary>
        private double CrossflowFiniteLength(double crossflowMach)
        {
            if (!FARDebugValues.crossflowFiniteLength || crossflowEta >= 1)
                return 1;
            double supersonic = ((crossflowMach - 0.8) / 0.4).Clamp(0, 1);
            supersonic *= supersonic * (3 - 2 * supersonic);
            return crossflowEta + (1 - crossflowEta) * supersonic;
        }

        public void ClearAeroSection()
        {
            partData.Clear();
            handledAeroModulesIndexDict.Clear();
            hasNewton = false;
            hasSlenderBody = false;
            hasSupersonicBody = false;
            subsonicBaseDrag = 0;
            baseRockets = null;
            baseArea = 0;
            basePlumes = null;
        }

        internal interface IForceContext
        {
            /// <summary>
            ///     The part-relative velocity of the part whose force is being computed
            /// </summary>
            /// <param name="pd">The part data for which to compute the local velocity</param>
            Vector3 LocalVelocity(PartData pd);

            /// <summary>
            ///     Apply a calculated force to a part.
            /// </summary>
            /// <param name="pd">The part data of the part that the force should be applied to</param>
            /// <param name="localVel">The local velocity of the part</param>
            /// <param name="forceVector">The calculated force vector to be applied to the part</param>
            /// <param name="torqueVector">The calculated torque vector to be applied to the part</param>
            void ApplyForce(PartData pd, Vector3 localVel, Vector3 forceVector, Vector3 torqueVector);
        }

        private void CalculateAeroForces(
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            float skinFrictionDrag,
            IForceContext forceContext
        )
        {
            //this will be the same for each part, so why recalc it multiple times?
            double skinFrictionForce = skinFrictionDrag * xForceSkinFriction.Evaluate(machNumber);
            double xForceAoA0 = xForcePressureAoA0.Evaluate(machNumber);
            double xForceAoA180 = xForcePressureAoA180.Evaluate(machNumber);

            foreach (PartData data in partData)
            {
                FARAeroPartModule aeroModule = data.aeroModule;
                if (aeroModule is null)
                    continue;

                Vector3 xRefVector = data.xRefVectorPartSpace;
                Vector3 nRefVector = data.nRefVectorPartSpace;

                Vector3 velLocal = forceContext.LocalVelocity(data);
                // Rejects both negligible speed and invalid simulation cases
                if (velLocal.sqrMagnitude.NearlyEqual(0.0f))
                    continue;

                Vector3 angVelLocal = aeroModule.SolveAngularVelocity;

                //some transform issue here, needs investigation
                velLocal += Vector3.Cross(data.centroidPartSpace, angVelLocal);
                Vector3 velLocalNorm = velLocal.normalized;

                Vector3 localNormalForceVec = Vector3.ProjectOnPlane(-velLocalNorm, xRefVector).normalized;

                double cosAoA = Vector3.Dot(xRefVector, velLocalNorm);
                double cosSqrAoA = cosAoA * cosAoA;
                double sinSqrAoA = Math.Max(1 - cosSqrAoA, 0);
                double sinAoA = Math.Sqrt(sinSqrAoA);
                double sin2AoA = 2 * sinAoA * Math.Abs(cosAoA);
                double cosHalfAoA = Math.Sqrt(0.5 + 0.5 * Math.Abs(cosAoA));


                //slender-body theory's normal force (FARDebugValues.slenderBodyLift), apart from nForce's: about the
                //section's axis in the craft's plane of symmetry
                Vector3 slenderForce = Vector3.zero;
                //the bases' drag (FARDebugValues.subsonicBaseDrag, supersonicBases), apart from xForce's: along the
                //vehicle's axis
                double baseForce = 0;

                //potential flow normal force
                double nForce = potentialFlowNormalForce * Math.Sign(cosAoA) * cosHalfAoA * sin2AoA;
                //potential flow is not significant over the rear face of things
                if (nForce < 0)
                    nForce = 0;
                if (hasSlenderBody && FARDebugValues.slenderBodyLift)
                {
                    //slender-body theory's, the narrowing afterbody's download too: with the nose's lift a couple, the
                    //body's destabilizing (Munk) moment. It is the potential flow of a subsonic crossflow round the
                    //body: once the crossflow is supersonic (crossflow Mach 1 to 2, as the wing's Newtonian blend) the
                    //windward face of a closing afterbody is in the body's shadow and the lee side near vacuum, the
                    //nose's lift the impact pressure the crossflow term below holds - FAR's own past it (the orbiter at
                    //Mach 20 and 40 deg: its voxelized base took the body's centre 4 m forward, the nose's lift 1.5 m)
                    //supersonic, the body past its nose lifts on (FARDebugValues.supersonicBodyLift, SupersonicBodyLoad)
                    //(its data are slopes at a few degrees: faded out over crossflow Mach 0.5 to 1, where the crossflow term
                    //below holds the body's lift past slender theory's, ahead of the hypersonic blend's)
                    //about the section's axis with its tilt across the craft's plane of symmetry taken out (the
                    //vehicle's axis for a craft without one): a section's axis follows its centroid line, which tilts
                    //up to 10 deg at a tail where the voxels' centroids wander, and the tilt across the plane turned
                    //the theory's large tail coefficients into side force (the Aeris 4A's yawing moment 2.7 % apart
                    //either side in sideslip, its tail sections tilted 2-4 deg). The tilt in the plane stays: it can be
                    //the body's camber (the XB-70's and F-104's supersonic lift and drag lost it on the vehicle's axis)
                    Vector3 axis = data.slenderAxisPartSpace;
                    double cosBody = Vector3.Dot(axis, velLocalNorm);
                    //from the cross product: 1 - cos^2 in float loses a small angle
                    double sinBody = Math.Min(Vector3.Cross(axis, velLocalNorm).magnitude, 1);
                    //the crossflow's Mach number (the blends below) about that axis too: about the section's own, a
                    //tail section tilted 10 deg aside brought the potential-flow force back sideways past Mach 6 at zero
                    //AoA and sideslip
                    double slenderArea = slenderBodyNormalForce;
                    if (FARDebugValues.supersonicBodyLift && hasSupersonicBody && machNumber > 1)
                    {
                        double past = ((machNumber * sinBody - 0.5) / 0.5).Clamp(0, 1);
                        past *= past * (3 - 2 * past);
                        slenderArea += (1 - past) * (SupersonicBodyLoadAt(machNumber) - slenderBodyNormalForce);
                    }
                    double slender = slenderArea * Math.Sign(cosBody) * Math.Sqrt(0.5 + 0.5 * Math.Abs(cosBody)) *
                                     2 * sinBody * Math.Abs(cosBody);
                    double hypersonic = (machNumber * sinBody - 1).Clamp(0, 1);
                    hypersonic *= hypersonic * (3 - 2 * hypersonic);
                    Vector3 slenderDir = Vector3.ProjectOnPlane(-velLocalNorm, axis).normalized;
                    //the flatness factor below by the slender force's own direction, not the section's crossflow (with
                    //the section's axis tilted aside that turns from sideways at zero AoA to up at 8 deg)
                    float slenderFactor = Vector3.Dot(slenderDir, nRefVector);
                    slenderFactor *= slenderFactor;
                    slenderFactor = invFlatnessRatio * (1 - slenderFactor) + flatnessRatio * slenderFactor;
                    slenderForce = (float)((1 - hypersonic) * slender * slenderFactor) * slenderDir;
                    nForce *= hypersonic;
                }

                float normalForceFactor = Math.Abs(Vector3.Dot(localNormalForceVec, nRefVector));
                normalForceFactor *= normalForceFactor;

                //accounts for changes in relative flatness of shape
                normalForceFactor = invFlatnessRatio * (1 - normalForceFactor) + flatnessRatio * normalForceFactor;


                float crossFlowMach = machNumber * (float)sinAoA;
                //the crossflow's force on flat faces along their normals (FARDebugValues.crossflowFaceNormal), apart
                //from nForce's along the crossflow
                Vector3 faceForce = Vector3.zero;
                float crossFlowReynolds = reynoldsPerUnitLength * diameter * (float)sinAoA / normalForceFactor;

                if (hasNewton && FARDebugValues.newtonianBodyCrossflow)
                {
                    //viscous crossflow normal force on the face the crossflow meets (the air moves along
                    //localNormalForceVec, onto the face on the other side), blended by how flat the body's own outline
                    //is there (the wings left to the wing model): where it is flat (all of it, its Newtonian width its
                    //breadth) a flat plate's coefficient on its breadth, the orbiter's belly; where it is round (its
                    //Newtonian width 2/3 of its breadth) the cylinder's on the equivalent diameter with the flatness
                    //factor along the face's axis, as before. The round share on the breadth instead took a fuselage's
                    //side fairings (the X-15's, where its wings join) as crossflow area the wings already carry: the
                    //X-15's body lift 30 % over flight at Mach 5.3-5.7 and 20-25 deg
                    float cx = Vector3.Dot(localNormalForceVec, data.sxPartSpace);
                    float cy = Vector3.Dot(localNormalForceVec, data.syPartSpace);
                    float nx = Vector3.Dot(data.sxPartSpace, nRefVector), ny = Vector3.Dot(data.syPartSpace, nRefVector);
                    double roundAreaX = viscCrossflowDrag * (invFlatnessRatio * (1 - nx * nx) + flatnessRatio * nx * nx);
                    double roundAreaY = viscCrossflowDrag * (invFlatnessRatio * (1 - ny * ny) + flatnessRatio * ny * ny);
                    double cyl = CalculateCrossFlowDrag(crossFlowMach, crossFlowReynolds);
                    double plate = ferram4.FARWingAerodynamicModel.CdMaxFlatPlate(
                        crossFlowMach, Math.Sqrt(Math.Max(crossFlowMach * crossFlowMach - 1, 0.44)));
                    double eta = CrossflowFiniteLength(crossFlowMach);
                    nForce *= normalForceFactor;
                    if (FARDebugValues.crossflowFaceNormal)
                    {
                        //the flat share of each face along the face's normal once the crossflow is supersonic (its impact
                        //pressure square to the face, Newtonian), the round share and a subsonic crossflow's along the
                        //crossflow as a cylinder's (it separates round the edges as a bluff body's), faded over crossflow
                        //Mach 0.8 to 1.2 as the finite length is: a flat belly met from below in sideslip pushes up, not
                        //across
                        CrossflowOnFaceSplit(cx > 0 ? newtonXLo : newtonXHi, newtonBreadthY, cyl, plate,
                                             out double roundX, out double flatX, roundAreaX);
                        CrossflowOnFaceSplit(cy > 0 ? newtonYLo : newtonYHi, newtonBreadthX, cyl, plate,
                                             out double roundY, out double flatY, roundAreaY);
                        double normal = ((crossFlowMach - 0.8) / 0.4).Clamp(0, 1);
                        normal *= normal * (3 - 2 * normal);
                        nForce += (cx * cx * (roundX + (1 - normal) * flatX) + cy * cy * (roundY + (1 - normal) * flatY)) *
                                  sinSqrAoA * eta;
                        faceForce = (float)(normal * cx * Math.Abs(cx) * flatX * sinSqrAoA * eta) * data.sxPartSpace +
                                    (float)(normal * cy * Math.Abs(cy) * flatY * sinSqrAoA * eta) * data.syPartSpace;
                    }
                    else
                    {
                        double faceX = CrossflowOnFace(cx > 0 ? newtonXLo : newtonXHi, newtonBreadthY, cyl, plate, roundAreaX);
                        double faceY = CrossflowOnFace(cy > 0 ? newtonYLo : newtonYHi, newtonBreadthX, cyl, plate, roundAreaY);
                        nForce += (cx * cx * faceX + cy * cy * faceY) * sinSqrAoA * eta;
                    }
                }
                else
                {
                    //viscous crossflow normal force
                    nForce += viscCrossflowDrag * sinSqrAoA * CalculateCrossFlowDrag(crossFlowMach, crossFlowReynolds) *
                              CrossflowFiniteLength(crossFlowMach);

                    nForce *= normalForceFactor;
                }

                double xForce = -skinFrictionForce * Math.Sign(cosAoA) * cosSqrAoA;
                double localVelForce = xForce * pseudoKnudsenNumber;
                xForce -= localVelForce;

                localVelForce = Math.Abs(localVelForce);

                float moment = (float)(cosAoA * sinAoA);
                float dampingMoment = 4f * moment;

                if (cosAoA > 0)
                {
                    xForce += cosSqrAoA * xForceAoA0;
                    //a base faces back along the vehicle's axis: its drag along it, by the flow's angle to it (a
                    //section's own axis tilts up to 10 deg at a tail, with the voxels' centroids: the Kerbal 1's
                    //engine base 10 deg off to one side, its side force 23 % apart either side in sideslip)
                    double cosBase = Vector3.Dot(data.axisPartSpace, velLocalNorm);
                    double cosSqrBase = cosBase > 0 ? cosBase * cosBase : 0;
                    if (subsonicBaseDrag != 0 && FARDebugValues.subsonicBaseDrag && machNumber < 1)
                    {
                        double fade = ((machNumber - baseDragCriticalMach) / Math.Max(1 - baseDragCriticalMach, 1e-3)).Clamp(0, 1);
                        baseForce += cosSqrBase * PowerOffBaseDrag() * (1 - fade * fade * (3 - 2 * fade));
                    }
                    if (baseArea > 0 && FARDebugValues.supersonicBases && machNumber > baseDragCriticalMach)
                    {
                        double fade = ((machNumber - baseDragCriticalMach) / Math.Max(1 - baseDragCriticalMach, 1e-3)).Clamp(0, 1);
                        baseForce += cosSqrBase * SupersonicBaseDrag(machNumber, fade * fade * (3 - 2 * fade));
                    }
                    float momentFactor;
                    if (machNumber > 6)
                    {
                        momentFactor = hypersonicMomentForward;
                    }
                    else if (machNumber < 0.6)
                    {
                        momentFactor = 0.6f * hypersonicMomentBackward;
                    }
                    else
                    {
                        float tmp = -0.185185185f * machNumber + 1.11111111111f;
                        momentFactor = tmp * hypersonicMomentBackward * 0.6f + (1 - tmp) * hypersonicMomentForward;
                    }

                    moment *= momentFactor;
                    dampingMoment *= momentFactor;
                }
                else
                {
                    xForce += cosSqrAoA * xForceAoA180;
                    //negative to deal with the ref vector facing the opposite direction, causing the moment vector to point in the opposite direction
                    float momentFactor;
                    if (machNumber > 6)
                    {
                        momentFactor = hypersonicMomentBackward;
                    }
                    else if (machNumber < 0.6)
                    {
                        momentFactor = 0.6f * hypersonicMomentForward;
                    }
                    else
                    {
                        float tmp = -0.185185185f * machNumber + 1.11111111111f;
                        momentFactor = tmp * hypersonicMomentForward * 0.6f + (1 - tmp) * hypersonicMomentBackward;
                    }

                    moment *= momentFactor;
                    dampingMoment *= momentFactor;
                }

                moment /= normalForceFactor;
                dampingMoment = Math.Abs(dampingMoment) * 0.1f;
                //skin friction force times avg moment arm for vehicle
                float rollDampingMoment = (float)(skinFrictionForce * 0.5 * diameter);
                //this is just an approximation for now
                rollDampingMoment *= 0.75f + flatnessRatio * 0.25f;

                Vector3 forceVector = (float)xForce * xRefVector + (float)nForce * localNormalForceVec + faceForce +
                                      slenderForce + (float)baseForce * data.axisPartSpace;
                forceVector -= (float)localVelForce * velLocalNorm;

                Vector3 torqueVector = Vector3.Cross(xRefVector, localNormalForceVec) * moment;

                Vector3 axialAngLocalVel = Vector3.Dot(xRefVector, angVelLocal) * xRefVector;
                Vector3 nonAxialAngLocalVel = angVelLocal - axialAngLocalVel;

                if (velLocal.sqrMagnitude > 0.001f)
                    torqueVector -= dampingMoment * nonAxialAngLocalVel +
                                    axialAngLocalVel *
                                    (rollDampingMoment * axialAngLocalVel.magnitude) /
                                    velLocal.sqrMagnitude;
                else
                    torqueVector -= dampingMoment * nonAxialAngLocalVel +
                                    axialAngLocalVel * (rollDampingMoment * axialAngLocalVel.magnitude) / 0.001f;

                // Another mod's delegate, called with the live part. A snapshot prediction takes the one the part had
                // at capture (a snapshot with one predicts on the main thread only); a sweep worker none
                // (BeginParallelSweep refuses a vessel that has one; this covers one set while the sweep runs).
                Func<Part, Vector3, Vector3> forceModifier = aeroModule.AeroForceModifier;
                if (SimThreadContext.SnapshotStamp != 0)
                    forceModifier = aeroModule.TryGetSnapshotState(out FARAeroPartModule.SnapshotState captured)
                                        ? captured.ForceModifier
                                        : null;
                else if (SimThreadContext.InSweep)
                    forceModifier = null;
                if (forceModifier is not null)
                {
                    float velLocalForceMagnitude = Vector3.Dot(forceVector, velLocalNorm);
                    Vector3 velParallelForce = velLocalForceMagnitude * velLocalNorm; // anti-drag
                    Vector3 velNormalForce = forceVector - velParallelForce; // lift + side force
                    var localForce = new Vector3
                    {
                        x = -velLocalForceMagnitude,
                        y = velNormalForce.magnitude,
                        z = torqueVector.magnitude,
                    };
                    Vector3 newLocalForce = forceModifier(aeroModule.part, localForce);

                    // a component that is zero has nothing to scale (and 0 / 0 would make the section's force NaN,
                    // which drops it)
                    forceVector = velParallelForce * ModifierRatio(newLocalForce.x, localForce.x) +
                                  velNormalForce * ModifierRatio(newLocalForce.y, localForce.y);
                    torqueVector *= ModifierRatio(newLocalForce.z, localForce.z);
                }

                forceVector *= data.dragFactor;
                torqueVector *= data.dragFactor;

                forceContext.ApplyForce(data, velLocal, forceVector, torqueVector);
            }
        }

        /// <summary>
        ///     A face's crossflow normal force over the crossflow's dynamic pressure (m2): the cylinder's coefficient on its
        ///     round area blended to the plate's on its breadth b by how flat it is, (3 w / b - 2) from 0 (round: Newtonian
        ///     width w 2/3 of b) to 1 (flat). roundArea: the area the round share takes (the section's equivalent diameter
        ///     with its flatness factor); left out, the breadth
        /// </summary>
        internal static double CrossflowOnFace(double newtonWidth, double breadth, double cylinder, double plate,
                                               double roundArea = -1)
        {
            CrossflowOnFaceSplit(newtonWidth, breadth, cylinder, plate, out double round, out double flat, roundArea);
            return round + flat;
        }

        // how flat a face is, from its Newtonian width w over its breadth b: (3 w / b - 2), 0 round to 1 flat
        private static double FaceFlatness(double newtonWidth, double breadth)
        {
            double flat = 3 * newtonWidth / breadth - 2;
            return flat < 0 ? 0 : flat > 1 ? 1 : flat;
        }

        /// <summary>
        ///     A face's crossflow normal force over the crossflow's dynamic pressure (m2), split as CrossflowOnFace blends
        ///     it: the round share (the cylinder's coefficient on the face's breadth) and the flat share (the plate's)
        /// </summary>
        internal static void CrossflowOnFaceSplit(
            double newtonWidth,
            double breadth,
            double cylinder,
            double plate,
            out double round,
            out double flat,
            double roundArea = -1
        )
        {
            if (breadth <= 0)
            {
                round = flat = 0;
                return;
            }
            double f = FaceFlatness(newtonWidth, breadth);
            round = (roundArea < 0 ? breadth : roundArea) * cylinder * (1 - f);
            flat = breadth * plate * f;
        }

        private static float ModifierRatio(float modified, float original)
        {
            return original != 0 ? modified / original : 1;
        }

        // One force context per thread slot (see SimThreadContext); an array index is much cheaper
        // than ThreadLocal.Value under Mono. Each slot is single-threaded, so lazy create is safe.
        private readonly SimulatedForceContext[] simContextSlots =
            new SimulatedForceContext[SimThreadContext.MaxSlots];

        private SimulatedForceContext SimContext
        {
            get
            {
                int s = SimThreadContext.Slot;
                SimulatedForceContext c = simContextSlots[s];
                if (c == null)
                {
                    c = new SimulatedForceContext(Vector3.zero, new FARCenterQuery(), 0.0f);
                    simContextSlots[s] = c;
                }

                return c;
            }
        }

        /// <summary>The part modules this section applies force to (for a vessel snapshot). Main thread.</summary>
        internal void CollectAeroModules(ICollection<FARAeroPartModule> into)
        {
            foreach (PartData data in partData)
                if (!(data.aeroModule is null) && !into.Contains(data.aeroModule))
                    into.Add(data.aeroModule);
        }

        public void PredictionCalculateAeroForces(
            float atmDensity,
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            float skinFrictionDrag,
            Vector3 vel,
            FARCenterQuery center
        )
        {
            SimulatedForceContext simContext = SimContext;
            simContext.UpdateSimulationContext(vel, center, atmDensity);
            CalculateAeroForces(machNumber, reynoldsPerUnitLength, pseudoKnudsenNumber, skinFrictionDrag, simContext);
        }

        /// <summary>
        ///     As PredictionCalculateAeroForces, and each part's share of the section's forces gathered in perPart too
        /// </summary>
        public void PredictionCalculateAeroForces(
            float atmDensity,
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            float skinFrictionDrag,
            Vector3 vel,
            FARCenterQuery center,
            Dictionary<Part, FARCenterQuery> perPart
        )
        {
            SimulatedForceContext simContext = SimContext; // this slot's, the one the call below uses
            simContext.PerPart = perPart;
            try
            {
                PredictionCalculateAeroForces(atmDensity, machNumber, reynoldsPerUnitLength, pseudoKnudsenNumber,
                                              skinFrictionDrag, vel, center);
            }
            finally
            {
                simContext.PerPart = null;
            }
        }

        private readonly FlightForceContext flightContext = new FlightForceContext();

        public void FlightCalculateAeroForces(
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            float skinFrictionDrag
        )
        {
            CalculateAeroForces(machNumber,
                                reynoldsPerUnitLength,
                                pseudoKnudsenNumber,
                                skinFrictionDrag,
                                flightContext);
        }

        public static void GenerateCrossFlowDragCurve()
        {
            if (crossFlowDragReynoldsExact != null)
                return;
            lock (crossFlowLock)
            {
                if (crossFlowDragReynoldsExact == null)
                    BuildCrossFlowDragCurves();
            }
        }

        private static void BuildCrossFlowDragCurves()
        {
            crossFlowDragMachCurve = new FloatCurve();
            crossFlowDragMachCurve.Add(0, 1.2f, 0, 0);
            crossFlowDragMachCurve.Add(0.3f, 1.2f, 0, 0);
            crossFlowDragMachCurve.Add(0.7f, 1.5f, 0, 0);
            crossFlowDragMachCurve.Add(0.85f, 1.41f, 0, 0);
            crossFlowDragMachCurve.Add(0.95f, 2.1f, 0, 0);
            crossFlowDragMachCurve.Add(1f, 2f, -2f, -2f);
            crossFlowDragMachCurve.Add(1.3f, 1.6f, -0.5f, -0.5f);
            crossFlowDragMachCurve.Add(2f, 1.4f, -0.1f, -0.1f);
            crossFlowDragMachCurve.Add(5f, 1.25f, -0.02f, -0.02f);
            crossFlowDragMachCurve.Add(10f, 1.2f, 0, 0);

            crossFlowDragReynoldsCurve = new FloatCurve();
            crossFlowDragReynoldsCurve.Add(10000, 1f, 0, 0);
            crossFlowDragReynoldsCurve.Add(100000, 1.0083333333333333333333333333333f, 0, 0);
            crossFlowDragReynoldsCurve.Add(180000, 1.0083333333333333333333333333333f, 0, 0);
            crossFlowDragReynoldsCurve.Add(250000, 0.66666666666666666666666666666667f);
            crossFlowDragReynoldsCurve.Add(300000, 0.25f, -5E-07f, -5E-07f);
            crossFlowDragReynoldsCurve.Add(500000, 0.20833333333333333333333333333333f, 0, 0);
            crossFlowDragReynoldsCurve.Add(1000000, 0.33333333333333333333333333333333f, 7E-8f, 7E-8f);
            crossFlowDragReynoldsCurve.Add(10000000, 0.58333333333333333333333333333333f, 0, 0);

            crossFlowDragMachExact = new ExactCurve(crossFlowDragMachCurve);
            crossFlowDragReynoldsExact = new ExactCurve(crossFlowDragReynoldsCurve);
        }

        private static float CalculateCrossFlowDrag(float crossFlowMach, float crossFlowReynolds)
        {
            if (crossFlowMach > 0.5f)
                return crossFlowDragMachExact.Evaluate(crossFlowMach);
            float reynoldsInfluenceFactor = 1;
            if (crossFlowMach > 0.4f)
                reynoldsInfluenceFactor -= (crossFlowMach - 0.4f) * 10;

            float crossFlowDrag = crossFlowDragReynoldsExact.Evaluate(crossFlowReynolds);
            crossFlowDrag = (crossFlowDrag - 1) * reynoldsInfluenceFactor + 1;
            crossFlowDrag *= crossFlowDragMachExact.Evaluate(crossFlowMach);

            return crossFlowDrag;
        }
    }
}
