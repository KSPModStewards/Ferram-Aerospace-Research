/*
Ferram Aerospace Research
=========================
The craft's aerodynamic coefficients over a grid of flight conditions and control inputs, written to a CSV file.

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.
 */

using System;
using System.Collections;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;

namespace FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation
{
    /// <summary>Evenly spaced values from Min to Max, both included.</summary>
    internal readonly struct ExportRange
    {
        public readonly double Min;
        public readonly double Max;
        public readonly int Count;

        public ExportRange(double min, double max, int count)
        {
            Min = min;
            Max = max;
            Count = count;
        }

        public double this[int index] => Count == 1 ? Min : Min + index * (Max - Min) / (Count - 1);
    }

    /// <summary>What a row is computed for.</summary>
    internal class ExportPoint
    {
        public double? Altitude; // m
        public InstantConditionSimInput Input;
    }

    /// <summary>Every combination of the ranges, at one flap and spoiler setting.</summary>
    internal class ExportGrid
    {
        public ExportRange? Altitude; // m, for the real skin friction there; null for FAR's fixed value
        public ExportRange Mach;
        public ExportRange Alpha;
        public ExportRange Beta;
        public ExportRange Pitch;
        public ExportRange Yaw;
        public ExportRange Roll;
        public int Flaps;
        public bool Spoilers;

        public long RowCount => (long)(Altitude?.Count ?? 1) *
                                Mach.Count * Alpha.Count * Beta.Count * Pitch.Count * Yaw.Count * Roll.Count;

        /// <summary>The inputs of a row. Roll changes at every row, then yaw, and so on up to altitude.</summary>
        public ExportPoint Point(long row)
        {
            var input = new InstantConditionSimInput {flaps = Flaps, spoilers = Spoilers};
            input.rollValue = TakeValue(Roll, ref row);
            input.yawValue = TakeValue(Yaw, ref row);
            input.pitchValue = TakeValue(Pitch, ref row);
            input.beta = TakeValue(Beta, ref row);
            input.alpha = TakeValue(Alpha, ref row);
            input.machNumber = TakeValue(Mach, ref row);
            if (input.machNumber.NearlyEqual(0))
                input.machNumber = 0.001;
            var point = new ExportPoint {Input = input};
            if (Altitude.HasValue)
                point.Altitude = TakeValue(Altitude.Value, ref row);
            return point;
        }

        private static double TakeValue(ExportRange range, ref long row)
        {
            double value = range[(int)(row % range.Count)];
            row /= range.Count;
            return value;
        }
    }

    /// <summary>
    /// Solves the points of an <see cref="ExportGrid" /> a few at a time, so that the editor keeps responding, and
    /// writes one CSV row for each. Forces and moments are along the body axes (x forward, y right, z down), the
    /// moments about the center of mass.
    /// </summary>
    internal class CoefficientExportSim
    {
        internal const string Header = "altitude_m,mach,alpha_deg,beta_deg,pitch,yaw,roll,flaps,spoilers," +
                                       "CX,CY,CZ,CMX,CMY,CMZ,Sref_m2,cref_m,bref_m,xCoM_m,yCoM_m,zCoM_m";

        private const double SecondsPerFrame = 0.03;

        private const int MaxPasses = 8; // as FARVesselAero's predictions

        private readonly InstantConditionSim instantCondition;
        private StreamWriter writer;

        public CoefficientExportSim(InstantConditionSim instantConditionSim)
        {
            instantCondition = instantConditionSim;
        }

        public bool IsReady => instantCondition.Ready;
        public bool IsRunning => writer != null;
        public long RowsDone { get; private set; }

        /// <summary>Coroutine writing the whole grid to a new file.</summary>
        public IEnumerator Export(ExportGrid grid, CelestialBody body, string path)
        {
            FARAeroUtil.ResetEditorParts();
            Vector3d centerOfMass = CenterOfMassFromRoot();
            RowsDone = 0;
            writer = new StreamWriter(path);
            try
            {
                writer.WriteLine(Header);
                while (IsRunning && RowsDone < grid.RowCount)
                {
                    WriteRowsOfOneFrame(grid, body, centerOfMass);
                    yield return null;

                    // the craft edited: the next rows would be of another one
                    if (EditorGUI.Instance.VoxelizationUpdateQueued ||
                        EditorLogic.RootPart == null ||
                        CenterOfMassFromRoot() != centerOfMass)
                        Stop();
                }

                // solving a point moves the craft's own control surfaces
                if (IsRunning)
                    Solve(new InstantConditionSimInput {machNumber = grid.Point(0).Input.machNumber});
            }
            finally
            {
                Stop();
            }
        }

        /// <summary>Ends the export and closes the file, which keeps the rows written so far.</summary>
        public void Stop()
        {
            writer?.Dispose();
            writer = null;
        }

        private void WriteRowsOfOneFrame(ExportGrid grid, CelestialBody body, Vector3d centerOfMass)
        {
            // at every frame: the other tabs change the current body too
            FARAeroUtil.UpdateCurrentActiveBody(body);
            var timer = Stopwatch.StartNew();
            try
            {
                while (RowsDone < grid.RowCount && timer.Elapsed.TotalSeconds < SecondsPerFrame)
                {
                    ExportPoint point = grid.Point(RowsDone);
                    if (point.Altitude.HasValue)
                        instantCondition.AeroCondition =
                            SimAeroCondition.ForFlightPoint(body,
                                                            point.Altitude.Value,
                                                            point.Input.machNumber,
                                                            instantCondition._bodyLength);
                    writer.WriteLine(Row(point, Solve(point.Input), centerOfMass));
                    RowsDone++;
                }
            }
            finally
            {
                instantCondition.AeroCondition = null;
            }
        }

        /// <summary>
        /// The point solved until it no longer changes. A wing reads its neighbours as the solve before left them, so a
        /// single solve would depend on the row before.
        /// </summary>
        private InstantConditionSimOutput Solve(InstantConditionSimInput input)
        {
            instantCondition.GetClCdCmSteady(input, out InstantConditionSimOutput output, true, true);
            for (int pass = 1; pass < MaxPasses; pass++)
            {
                InstantConditionSimOutput last = output;
                instantCondition.GetClCdCmSteady(input, out output, true, true);
                if (output.Equals(last))
                    break;
            }

            return output;
        }

        internal static string Row(ExportPoint point, InstantConditionSimOutput output, Vector3d centerOfMass)
        {
            InstantConditionSimInput input = point.Input;
            ToBodyAxes(input.alpha, input.beta, output, out Vector3d force, out Vector3d moment);
            double?[] values =
            {
                point.Altitude,
                input.machNumber, input.alpha, input.beta, input.pitchValue, input.yawValue, input.rollValue,
                input.flaps, input.spoilers ? 1 : 0,
                force.x, force.y, force.z, moment.x, moment.y, moment.z,
                output.Area, output.MAC, output.Span,
                centerOfMass.x, centerOfMass.y, centerOfMass.z
            };
            return string.Join(",", values.Select(value => value?.ToString("G7", CultureInfo.InvariantCulture)));
        }

        /// <summary>The solver's coefficients, along the wind axes, turned to the body axes.</summary>
        internal static void ToBodyAxes(
            double alpha,
            double beta,
            InstantConditionSimOutput wind,
            out Vector3d force,
            out Vector3d moment
        )
        {
            double cosAlpha = Math.Cos(alpha * FARMathUtil.deg2rad);
            double sinAlpha = Math.Sin(alpha * FARMathUtil.deg2rad);
            double cosBeta = Math.Cos(beta * FARMathUtil.deg2rad);
            double sinBeta = Math.Sin(beta * FARMathUtil.deg2rad);

            // The wind axes in the body axes, the columns of the matrix R(alpha) * R(beta): sideslip applied first, then
            // angle of attack, as GetClCdCmSteady does.
            var windX = new Vector3d(cosAlpha * cosBeta, sinBeta, sinAlpha * cosBeta);
            var windY = new Vector3d(-cosAlpha * sinBeta, cosBeta, -sinAlpha * sinBeta);
            var windZ = new Vector3d(-sinAlpha, 0, cosAlpha);

            force = windX * -wind.Cd + windY * wind.Cy + windZ * -wind.Cl;

            // only moments of the same reference length add up: multiplied by theirs, turned, divided again
            moment = windX * (wind.C_roll * wind.Span) + windY * (wind.Cm * wind.MAC) + windZ * (wind.Cn * wind.Span);
            moment = new Vector3d(moment.x / wind.Span, moment.y / wind.MAC, moment.z / wind.Span);
        }

        private static Vector3d CenterOfMassFromRoot()
        {
            FARAeroUtil.EditorMassAndCoM(EditorLogic.SortedShipList, out Vector3d centerOfMass);
            return FromRoot(centerOfMass);
        }

        /// <summary>A position in the editor, from the root part's origin along the body axes.</summary>
        private static Vector3d FromRoot(Vector3d position)
        {
            return EditorToBody(position - (Vector3d)EditorLogic.RootPart.partTransform.position);
        }

        private static Vector3d EditorToBody(Vector3d vector)
        {
            return EditorDriver.editorFacility == EditorFacility.VAB
                       ? new Vector3d(vector.y, vector.x, vector.z)
                       : new Vector3d(vector.z, vector.x, -vector.y);
        }
    }
}
