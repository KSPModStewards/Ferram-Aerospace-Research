/*
Ferram Aerospace Research v0.17.0.0 "Maxwell"
=========================
Aerodynamics model for Kerbal Space Program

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
 */

using System;
using System.Collections.Generic;
using UnityEngine;

namespace FerramAerospaceResearch.FARPartGeometry
{
    /// <summary>
    ///     A cross-section's body outline for the body model's crossflow, from the voxels the section's sweep visits: the
    ///     parts that are not wings (the wing model carries those), their windward profile seen from each way across the
    ///     section (its local +x, -x, +y and -y), and from it the section's Newtonian width each way:
    ///     sum over the profile of dw cos^2(slope), the crossflow normal force per unit length over Cp_max. A circle's is
    ///     2/3 of its diameter, a flat face's its width. Each column keeps the face nearest each side (its first cell's
    ///     fill taken off the cell from that side) and its fullest cell's fill as its share of the width. The profile is
    ///     straight between columns, unsmoothed: a running mean read a round section's steep sides as flat. Voxels make a
    ///     round section look a little flatter (1 + 0.6 / cells across, circles at random offsets), divided out.
    /// </summary>
    internal sealed class SectionShape
    {
        private readonly Func<Part, bool> exclude;
        private readonly Dictionary<Part, bool> excluded = new Dictionary<Part, bool>();
        private readonly int offset;
        // per column along x: the lowest and highest y face and the fullest fill; per column along y, the same in x
        private readonly float[] xLo, xHi, xFill, yLo, yHi, yFill;
        private readonly List<int> touchedX = new List<int>(), touchedY = new List<int>();

        /// <summary>the body's cells (fill summed), in this section</summary>
        public double Cells { get; private set; }

        // the body's cells' positions (section frame, voxel units) times their fill, summed
        private Vector3d sumLocation;

        /// <summary>the body's centroid in the section's frame (voxel units); zero when it has no cells</summary>
        public Vector3d MeanLocation => Cells > 0 ? sumLocation / Cells : Vector3d.zero;

        /// <param name="exclude">the parts left out (wings); null: none</param>
        /// <param name="halfRange">the largest |coordinate| in voxel units a section's points can have</param>
        public SectionShape(Func<Part, bool> exclude, int halfRange)
        {
            this.exclude = exclude;
            offset = halfRange + 2;
            int n = 2 * offset + 1;
            xLo = new float[n];
            xHi = new float[n];
            xFill = new float[n];
            yLo = new float[n];
            yHi = new float[n];
            yFill = new float[n];
            for (int i = 0; i < n; i++)
                Clear(i);
        }

        private void Clear(int i)
        {
            xLo[i] = yLo[i] = float.PositiveInfinity;
            xHi[i] = yHi[i] = float.NegativeInfinity;
            xFill[i] = yFill[i] = 0;
        }

        public void Reset()
        {
            foreach (int i in touchedX)
            {
                xLo[i] = float.PositiveInfinity;
                xHi[i] = float.NegativeInfinity;
                xFill[i] = 0;
            }

            foreach (int i in touchedY)
            {
                yLo[i] = float.PositiveInfinity;
                yHi[i] = float.NegativeInfinity;
                yFill[i] = 0;
            }

            touchedX.Clear();
            touchedY.Clear();
            Cells = 0;
            sumLocation = Vector3d.zero;
        }

        /// <summary>A voxel of the section: its part, its position in the section's frame (voxel units) and its fill</summary>
        public void Add(Part p, Vector3 location, double size)
        {
            if (exclude != null)
            {
                if (!excluded.TryGetValue(p, out bool skip))
                    excluded[p] = skip = exclude(p);
                if (skip)
                    return;
            }

            float fill = (float)Math.Min(size, 1.0);
            if (fill <= 0)
                return;
            Cells += fill;
            sumLocation += (Vector3d)location * fill;
            int cx = (int)Math.Round(location.x) + offset, cy = (int)Math.Round(location.y) + offset;
            if (cx < 0 || cx >= xLo.Length || cy < 0 || cy >= yLo.Length)
                return;
            float gap = 1 - fill;
            float lo = location.y - 0.5f + gap, hi = location.y + 0.5f - gap;
            if (xFill[cx] <= 0)
                touchedX.Add(cx);
            if (lo < xLo[cx]) xLo[cx] = lo;
            if (hi > xHi[cx]) xHi[cx] = hi;
            if (fill > xFill[cx]) xFill[cx] = fill;
            lo = location.x - 0.5f + gap;
            hi = location.x + 0.5f - gap;
            if (yFill[cy] <= 0)
                touchedY.Add(cy);
            if (lo < yLo[cy]) yLo[cy] = lo;
            if (hi > yHi[cy]) yHi[cy] = hi;
            if (fill > yFill[cy]) yFill[cy] = fill;
        }

        /// <summary>
        ///     The section's Newtonian widths (m) for the crossflow arriving on each face: the face at -x (the flow moving
        ///     +x), +x, -y and +y; its breadths (m) across x (the y faces') and across y (the x faces'): the windward face's
        ///     projected width, whose Newtonian width is 2/3 of it on a circle and all of it on a flat face; and the body's area
        ///     (m2, the cells' fill times the element area)
        /// </summary>
        public void Finish(double elementSize, double elementArea, out double wXLo, out double wXHi, out double wYLo,
                           out double wYHi, out double breadthX, out double breadthY, out double area)
        {
            area = Cells * elementArea;
            breadthX = Breadth(xFill, touchedX) * elementSize;
            breadthY = Breadth(yFill, touchedY) * elementSize;
            // across x the profile is the y faces: the -y face meets a flow moving +y
            wYLo = Width(xLo, xFill, touchedX) * elementSize;
            wYHi = Width(xHi, xFill, touchedX) * elementSize;
            wXLo = Width(yLo, yFill, touchedY) * elementSize;
            wXHi = Width(yHi, yFill, touchedY) * elementSize;
            double across = 2 * Math.Sqrt(Cells / Math.PI);
            double bias = 1 + 0.6 / Math.Max(across, 1.0);
            wXLo /= bias;
            wXHi /= bias;
            wYLo /= bias;
            wYHi /= bias;
        }

        private static double Breadth(float[] share, List<int> columns)
        {
            double b = 0;
            foreach (int c in columns)
                b += share[c];
            return b;
        }

        /// <summary>
        ///     The Newtonian width (in cells) of a profile: face[c] the face's position at column c, share[c] the column's
        ///     share of its width; runs of adjacent columns each straight between their centres (each segment dw cos^2 of
        ///     its slope, weighted by its columns' mean share), the outer half columns at their end segment's slope
        /// </summary>
        internal static double Width(float[] face, float[] share, List<int> columns)
        {
            if (columns.Count == 0)
                return 0;
            columns.Sort();
            double w = 0;
            int start = 0;
            for (int k = 1; k <= columns.Count; k++)
            {
                if (k < columns.Count && columns[k] == columns[k - 1] + 1)
                    continue;
                // a run from start to k - 1
                if (k - start == 1)
                {
                    w += share[columns[start]];
                }
                else
                {
                    double first = 0, last = 0;
                    for (int c = start; c < k - 1; c++)
                    {
                        int a = columns[c], b = columns[c + 1];
                        double dz = face[b] - face[a];
                        double c2 = 1 / (1 + dz * dz);
                        w += c2 * 0.5 * (share[a] + share[b]);
                        if (c == start)
                            first = c2;
                        last = c2;
                    }

                    w += 0.5 * (first * share[columns[start]] + last * share[columns[k - 1]]);
                }

                start = k;
            }

            return w;
        }
    }
}
