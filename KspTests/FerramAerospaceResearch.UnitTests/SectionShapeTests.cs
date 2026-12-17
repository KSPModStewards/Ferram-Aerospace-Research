using System;
using FerramAerospaceResearch.FARPartGeometry;
using UnityEngine;
using Xunit;

namespace FerramAerospaceResearch.UnitTests
{
    /// <summary>
    /// SectionShape's Newtonian crossflow widths on voxelized sections (each cell's fill from 6 x 6 samples, as FAR's
    /// partial voxels): a circle's 1.5 W is its diameter (the cylinder's crossflow, FAR's term for a round body), a
    /// square's W its width broadside, a flat belly's wider than its round top.
    /// </summary>
    public class SectionShapeTests
    {
        private static SectionShape Voxelize(Func<double, double, bool> inside, double half, double h, double ox = 0.3, double oy = 0.2)
        {
            int n = (int)Math.Ceiling(half / h) + 2;
            var shape = new SectionShape(null, 2 * n + 4);
            for (int a = -n; a <= n; a++)
                for (int b = -n; b <= n; b++)
                {
                    int hits = 0;
                    for (int sa = 0; sa < 6; sa++)
                        for (int sb = 0; sb < 6; sb++)
                            if (inside((a + (sa + 0.5) / 6 - 0.5 + ox) * h, (b + (sb + 0.5) / 6 - 0.5 + oy) * h))
                                hits++;
                    if (hits > 0)
                        shape.Add(null, new Vector3(a, b, 0), hits / 36.0);
                }
            return shape;
        }

        [Theory]
        [InlineData(8)]
        [InlineData(16)]
        [InlineData(32)]
        public void CircleGivesTheCylindersCrossflow(int cellsAcross)
        {
            double h = 1.0 / cellsAcross;
            SectionShape s = Voxelize((x, y) => x * x + y * y <= 0.25, 0.5, h);
            s.Finish(h, h * h, out double xLo, out double xHi, out double yLo, out double yHi, out double bx, out double by,
                     out double area);
            Assert.InRange(area, 0.75, 0.82);
            foreach (double w in new[] { xLo, xHi, yLo, yHi })
                Assert.InRange(1.5 * w, 0.93, 1.07);   // the diameter, 1
            Assert.InRange(bx, 0.97, 1.03);
            Assert.InRange(by, 0.97, 1.03);
            // round: the cylinder's crossflow on its diameter, whatever the plate's
            Assert.InRange(FARAeroComponents.FARAeroSection.CrossflowOnFace(yLo, bx, 1.2, 1.75), 1.2 * 0.9, 1.2 * 1.1);
        }

        [Fact]
        public void SquareBroadsideIsItsWidth()
        {
            double h = 1.0 / 24;
            SectionShape s = Voxelize((x, y) => Math.Abs(x) <= 0.5 && Math.Abs(y) <= 0.5, 0.5, h);
            s.Finish(h, h * h, out double xLo, out _, out double yLo, out _, out double bx, out _, out _);
            Assert.InRange(yLo, 0.95, 1.05);
            Assert.InRange(xLo, 0.95, 1.05);
            // flat: the plate's on its breadth
            Assert.InRange(FARAeroComponents.FARAeroSection.CrossflowOnFace(yLo, bx, 1.2, 1.75), 1.75 * 0.95, 1.75 * 1.05);
        }

        [Fact]
        public void FlatBellyWiderThanRoundTop()
        {
            double h = 1.0 / 24;
            // flat bottom at y = -0.35, a half-round top of radius 0.5
            SectionShape s = Voxelize((x, y) => Math.Abs(x) <= 0.5 && y >= -0.35 && (y <= 0 || x * x + y * y <= 0.25), 0.5, h);
            s.Finish(h, h * h, out _, out _, out double belly, out double top, out _, out _, out _);
            Assert.InRange(belly, 0.93, 1.05);         // the flat face: its width
            Assert.InRange(top, 0.62, 0.75);           // the half-round: 2/3 of it
        }

        [Fact]
        public void ExcludedPartsLeftOut()
        {
            var shape = new SectionShape(p => true, 10);
            Assert.Equal(0, shape.Cells);
        }
    }
}
