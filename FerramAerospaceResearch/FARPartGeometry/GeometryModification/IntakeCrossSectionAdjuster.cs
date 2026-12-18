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
using UnityEngine;

namespace FerramAerospaceResearch.FARPartGeometry.GeometryModification
{
    internal class IntakeCrossSectionAdjuster : ICrossSectionAdjuster
    {
        internal const double INTAKE_AREA_SCALAR = 100;

        private Vector3 vehicleBasisForwardVector;
        //the axis as a direction with FARDebugValues.modelFixes (the matrices carry the model's scale: an intake scaled
        //0.5 along its axis gave half a vector, never past the 0.9 the axis test asks, and took no area off); read
        //where it is used, the option as it is then
        private Vector3 Direction => FARDebugValues.modelFixes ? vehicleBasisForwardVector.normalized : vehicleBasisForwardVector;
        //the stock module's area and AJE's capture area (IntakeCrossSectionAdjuster.CaptureArea): the one
        //FARDebugValues.airBreathingFlow picks where it is used
        private double stockIntakeArea, captureIntakeArea;
        private double intakeArea => FARDebugValues.airBreathingFlow ? captureIntakeArea : stockIntakeArea;
        private int sign = 1;

        private Matrix4x4 thisToVesselMatrix;
        private Matrix4x4 meshLocalToWorld;
        private Transform intakeTrans;
        private ModuleResourceIntake intakeModule;
        private AttachNode node;

        private double nodeOffsetArea; //used to handle intakes being on the side of fuselage parts

        private Part part;

        private IntakeCrossSectionAdjuster()
        {
        }

        public Part GetPart()
        {
            return part;
        }

        public bool IntegratedCrossSectionIncreaseDecrease()
        {
            return false;
        }

        public double AreaRemovedFromCrossSection(Vector3 vehicleAxis)
        {
            double dot = Vector3.Dot(vehicleAxis, Direction);
            if (dot > 0.9)
                return intakeArea;
            return 0;
        }

        public double AreaRemovedFromCrossSection()
        {
            if (node == null || node.attachedPart == null)
                return intakeArea * sign;
            return 0;
        }


        public double AreaThreshold()
        {
            return nodeOffsetArea;
        }

        public void SetForwardBackwardNoFlowDirection(int direction)
        {
            sign = direction;
        }

        public int GetForwardBackwardNoFlowSign()
        {
            return sign;
        }

        public void TransformBasis(Matrix4x4 matrix)
        {
            Matrix4x4 tempMatrix = thisToVesselMatrix.inverse;
            thisToVesselMatrix = matrix * meshLocalToWorld;

            tempMatrix = thisToVesselMatrix * tempMatrix;

            vehicleBasisForwardVector = tempMatrix.MultiplyVector(vehicleBasisForwardVector);
        }

        public void SetThisToVesselMatrixForTransform()
        {
            meshLocalToWorld = intakeTrans.localToWorldMatrix;
        }

        public void UpdateArea()
        {
        }

        // Unused: GeometryPartModule makes adjusters only for a ModuleResourceIntake (AJE's AJEInlet derives from it). For any
        // other module this left the adjuster without an intake, an error logged and its transform never set. Commented out
        // after the test suite's coverage run.
        // public static IntakeCrossSectionAdjuster CreateAdjuster(PartModule intake, Matrix4x4 worldToVesselMatrix)
        // {
        //     var adjuster = new IntakeCrossSectionAdjuster();
        //     adjuster.SetupAdjuster(intake, worldToVesselMatrix);
        //
        //     return adjuster;
        // }

        /// <summary>
        ///     The intake's capture area (m2): AJE's (its AJEInlet's Area, the real intake's), or the stock module's area
        ///     by INTAKE_AREA_SCALAR (FAR takes the stock areas as hundredths of a m2). AJE leaves the stock module's
        ///     area as the part had it (0.001 on the stock radial intakes: 0.1 m2 for Concorde's 1.3 m2 intakes).
        /// </summary>
        internal static double CaptureArea(ModuleResourceIntake intake)
        {
            BaseField ajeArea = intake.ClassName == "AJEInlet" ? intake.Fields["Area"] : null;
            if (ajeArea != null)
            {
                object value = ajeArea.GetValue(intake);
                double area = value is float f ? f : value is double dbl ? dbl : 0;
                if (area > 0)
                    return area;
            }

            return INTAKE_AREA_SCALAR * intake.area;
        }

        public static IntakeCrossSectionAdjuster CreateAdjuster(
            ModuleResourceIntake intake,
            Matrix4x4 worldToVesselMatrix
        )
        {
            var adjuster = new IntakeCrossSectionAdjuster();
            adjuster.SetupAdjuster(intake, worldToVesselMatrix);

            return adjuster;
        }

        // Unused: GeometryPartModule makes adjusters only for a ModuleResourceIntake (AJE's AJEInlet derives from it). For any
        // other module this left the adjuster without an intake, an error logged and its transform never set. Commented out
        // after the test suite's coverage run.
        // public void SetupAdjuster(PartModule intake, Matrix4x4 worldToVesselMatrix)
        // {
        //     if (intake is ModuleResourceIntake module)
        //         SetupAdjuster(module, worldToVesselMatrix);
        //     else
        //         FARLogger.Error($"{intake} is not typeof ModuleResourceIntake");
        // }

        public void SetupAdjuster(ModuleResourceIntake intake, Matrix4x4 worldToVesselMatrix)
        {
            part = intake.part;
            intakeModule = intake;
            intakeTrans = intakeModule.intakeTransform;
            if (intakeTrans == null)
                intakeTrans = intake.part.partTransform;

            if (!string.IsNullOrEmpty(intakeModule.occludeNode))
                node = intakeModule.node;

            foreach (AttachNode candidateNode in part.attachNodes)
                if (candidateNode.nodeType == AttachNode.NodeType.Stack &&
                    Vector3.Dot(candidateNode.position,
                                (part.transform.worldToLocalMatrix * intakeTrans.localToWorldMatrix)
                                .MultiplyVector(Vector3.forward)) >
                    0)
                {
                    if (candidateNode == node)
                        continue;

                    nodeOffsetArea = candidateNode.size;
                    if (nodeOffsetArea.NearlyEqual(0))
                        nodeOffsetArea = 0.5;

                    nodeOffsetArea *= 0.625; //scale it up as needed
                    nodeOffsetArea *= nodeOffsetArea;
                    nodeOffsetArea *= Math.PI; //calc area;

                    nodeOffsetArea *= -1; //and the adjustment area
                    break;
                }

            thisToVesselMatrix = worldToVesselMatrix * intakeTrans.localToWorldMatrix;

            vehicleBasisForwardVector = Vector3.forward;
            //a direction: the matrices carry the model's scale (an intake scaled 0.5 along its axis gave half a vector,
            //never past the 0.9 the axis test asks, and took no area off)
            vehicleBasisForwardVector = thisToVesselMatrix.MultiplyVector(vehicleBasisForwardVector);

            stockIntakeArea = IntakeCrossSectionAdjuster.INTAKE_AREA_SCALAR * intake.area;
            captureIntakeArea = IntakeCrossSectionAdjuster.CaptureArea(intake);
        }
    }
}
