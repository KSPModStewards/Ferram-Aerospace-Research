using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using Xunit;

namespace FerramAerospaceResearch.UnitTests
{
    /// <summary>
    /// The coefficient export's number-only parts (CoefficientExportSim): the order and ends of the grid, the turn from
    /// the solver's wind axes to the body axes, and the CSV row.
    /// </summary>
    public class CoefficientExportTests
    {
        private static ExportGrid Grid() => new ExportGrid
        {
            Mach = new ExportRange(0, 2, 2),
            Alpha = new ExportRange(-5, 25, 16),
            Beta = new ExportRange(-5, 5, 11),
            Pitch = new ExportRange(-1, 1, 5),
            Yaw = new ExportRange(0, 0, 1),
            Roll = new ExportRange(-1, 1, 3),
            Flaps = 2,
            Spoilers = true
        };

        [Fact]
        public void RangeIncludesBothEnds()
        {
            var range = new ExportRange(-5, 25, 16);
            Assert.Equal(-5, range[0], 12);
            Assert.Equal(-3, range[1], 12);
            Assert.Equal(25, range[15], 12);
            Assert.Equal(3, new ExportRange(3, 8, 1)[0]);
        }

        [Fact]
        public void EveryCombinationOnceRollFastest()
        {
            ExportGrid grid = Grid();
            Assert.Equal(2L * 16 * 11 * 5 * 1 * 3, grid.RowCount);

            InstantConditionSimInput first = Point(grid, 0), second = Point(grid, 1), last = Point(grid, grid.RowCount - 1);
            Assert.Equal(0.001, first.machNumber);   // the solver has no Mach 0
            Assert.Equal(new[] { -5d, -5, -1, 0, -1 }, Values(first));
            Assert.Equal(new[] { -5d, -5, -1, 0, 0 }, Values(second));
            Assert.Equal(2, last.machNumber, 12);
            Assert.Equal(new[] { 25d, 5, 1, 0, 1 }, Values(last));
            Assert.Equal(2, last.flaps);
            Assert.True(last.spoilers);

            var rows = Enumerable.Range(0, (int)grid.RowCount).Select(i => Point(grid, i));
            Assert.Equal(grid.RowCount, rows.Select(p => (p.machNumber, string.Join(" ", Values(p)))).Distinct().Count());
        }

        /// <summary>The whole grid again at each altitude, in order; without altitudes a point has none.</summary>
        [Fact]
        public void AltitudeChangesTheLeastOften()
        {
            ExportGrid grid = Grid();
            long rowsOfOneAltitude = grid.RowCount;
            Assert.Null(grid.Point(0).Altitude);

            grid.Altitude = new ExportRange(0, 20000, 3);
            Assert.Equal(3 * rowsOfOneAltitude, grid.RowCount);
            foreach (long row in new[] { 0, 1, rowsOfOneAltitude - 1 })
                for (int i = 0; i < 3; i++)
                {
                    ExportPoint point = grid.Point(i * rowsOfOneAltitude + row);
                    Assert.Equal(i * 10000d, point.Altitude);
                    Assert.Equal(grid.Point(row).Input.machNumber, point.Input.machNumber);
                    Assert.Equal(Values(grid.Point(row).Input), Values(point.Input));
                }
        }

        /// <summary>With surfaces, every point once for each deflection of each surface, deflections fastest.</summary>
        [Fact]
        public void EachSurfaceDeflectedAloneAtEveryPoint()
        {
            ExportGrid grid = Grid();
            long points = grid.RowCount;
            Assert.Null(grid.Point(0).Surface);

            grid.Surfaces = new List<ExportSurface>
            {
                new ExportSurface { Number = 2, MaxDeflection = 20 },
                new ExportSurface { Number = 3, MaxDeflection = 40 },
                new ExportSurface { Number = 7, MaxDeflection = 15 }
            };
            grid.Deflection = new ExportRange(-1, 1, 5);
            Assert.Equal(points * 3 * 5, grid.RowCount);
            var rows = new HashSet<(double, string, int, double)>();
            for (long i = 0; i < grid.RowCount; i++)
            {
                ExportPoint p = grid.Point(i);
                Assert.Same(grid.Surfaces[(int)(i / 5 % 3)], p.Surface);
                Assert.Equal((-1 + 0.5 * (i % 5)) * p.Surface.MaxDeflection, p.Deflection, 12);
                rows.Add((p.Input.machNumber, string.Join(" ", Values(p.Input)), p.Surface.Number, p.Deflection));
            }

            Assert.Equal(grid.RowCount, rows.Count);
        }

        /// <summary>
        /// Positive for a trailing edge down or left, whichever way the part faces: its normal along the body axes (x
        /// forward, y right, z down), which more incidence pushes it away from.
        /// </summary>
        [SkippableTheory]
        [InlineData(0, 1, 1)]        // a wing's surface, normal down: pushed up
        [InlineData(0, -1, -1)]      // the same one turned over
        [InlineData(-1, 0, 1)]       // a rudder, normal left: pushed right
        [InlineData(1, 0, -1)]
        [InlineData(0.5, 0.8, 1)]    // the two sides of a V tail
        [InlineData(-0.5, 0.8, 1)]
        public void DeflectionIsPositiveTrailingEdgeDownOrLeft(double right, double down, int sign)
        {
            UnityRuntime.Require();   // Vector3d
            Assert.Equal(sign, CoefficientExportSim.DeflectionSign(new Vector3d(0, right, down)));
        }

        private static InstantConditionSimInput Point(ExportGrid grid, long row) => grid.Point(row).Input;

        private static double[] Values(InstantConditionSimInput p) =>
            new[] { p.alpha, p.beta, p.pitchValue, p.yawValue, p.rollValue };

        /// <summary>
        /// A known force and moment, taken along the axes GetClCdCmSteady takes them along (its own expressions, in the
        /// editor's axes for each building), come back as they were.
        /// </summary>
        [SkippableTheory]
        [InlineData(0, 0, false)]
        [InlineData(10, 5, false)]
        [InlineData(10, 5, true)]
        [InlineData(-30, 12, false)]
        [InlineData(70, -40, true)]
        public void WindAxesTurnToBodyAxes(double alpha, double beta, bool vab)
        {
            UnityRuntime.Require();   // Vector3d
            const double mac = 2.5, span = 7;
            Vector3d forward = vab ? Vector3d.up : Vector3d.forward;
            Vector3d up = vab ? -Vector3d.forward : Vector3d.up;
            Vector3d right = Vector3d.right;
            Vector3d force = forward * -0.3 + right * 0.7 - up * -1.9, moment = forward * 0.11 + right * -0.23 - up * 0.37;

            double sinAlpha = System.Math.Sin(alpha * FARMathUtil.deg2rad), cosAlpha = System.Math.Cos(alpha * FARMathUtil.deg2rad);
            double sinBeta = System.Math.Sin(beta * FARMathUtil.deg2rad), cosBeta = System.Math.Cos(beta * FARMathUtil.deg2rad);
            Vector3d velocity = forward * cosAlpha * cosBeta + right * sinBeta - up * sinAlpha * cosBeta;
            Vector3d liftDown = -forward * sinAlpha - up * cosAlpha;
            Vector3d sideways = Vector3d.Cross(velocity, liftDown);
            var wind = new InstantConditionSimOutput
            {
                Cl = -Vector3d.Dot(force, liftDown),
                Cd = -Vector3d.Dot(force, velocity),
                Cy = Vector3d.Dot(force, sideways),
                C_roll = Vector3d.Dot(moment, velocity) / span,
                Cm = Vector3d.Dot(moment, sideways) / mac,
                Cn = Vector3d.Dot(moment, liftDown) / span,
                MAC = mac,
                Span = span
            };

            CoefficientExportSim.ToBodyAxes(alpha, beta, wind, out Vector3d bodyForce, out Vector3d bodyMoment);
            Assert.Equal(-0.3, bodyForce.x, 12);
            Assert.Equal(0.7, bodyForce.y, 12);
            Assert.Equal(-1.9, bodyForce.z, 12);
            Assert.Equal(0.11 / span, bodyMoment.x, 12);
            Assert.Equal(-0.23 / mac, bodyMoment.y, 12);
            Assert.Equal(0.37 / span, bodyMoment.z, 12);
        }

        [SkippableFact]
        public void RowMatchesTheHeaderInAnyCulture()
        {
            UnityRuntime.Require();   // Vector3d
            var point = new ExportPoint { Input = new InstantConditionSimInput { machNumber = 0.5, pitchValue = -0.25, flaps = 3 } };
            var output = new InstantConditionSimOutput { Cd = 0.125, Cl = -0.75, Area = 10.5, MAC = 2, Span = 4 };
            CultureInfo before = CultureInfo.CurrentCulture;
            try
            {
                CultureInfo.CurrentCulture = new CultureInfo("fr-FR");   // a decimal comma
                string row = CoefficientExportSim.Row(point, output, new Vector3d(-1.5, 0, 0.5));
                Assert.Equal(",0.5,0,0,-0.25,0,0,,,3,0,-0.125,0,0.75,0,0,0,10.5,2,4,-1.5,0,0.5", row);
                Assert.Equal(CoefficientExportSim.Header.Split(',').Length, row.Split(',').Length);
                point.Surface = new ExportSurface { Number = 2 };
                point.Deflection = -7.5;
                point.Altitude = 2000;
                string[] fields = CoefficientExportSim.Row(point, output, Vector3d.zero).Split(',');
                Assert.Equal("2000", fields[0]);
                Assert.Equal(new[] { "2", "-7.5", "3", "0" }, fields.Skip(7).Take(4));
            }
            finally
            {
                CultureInfo.CurrentCulture = before;
            }
        }
    }
}
