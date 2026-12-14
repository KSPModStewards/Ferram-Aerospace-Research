using System;
using System.Linq;
using System.Reflection;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.FARPartGeometry;
using Xunit;

namespace FerramAerospaceResearch.UnitTests
{
    /// <summary>
    /// The private helpers of the body model that take numbers only: VehicleAerodynamics' critical Mach number
    /// table, its clamp and its Gaussian smoothing of the cross-sections.
    /// </summary>
    public class SectionMathTests
    {
        private const BindingFlags Private = BindingFlags.NonPublic | BindingFlags.Static;

        private static MethodInfo Method(Type t, string name) =>
            t.GetMethod(name, Private) ?? throw new MissingMethodException(t.Name, name);

        private static double CriticalMach(double fineness) =>
            (double)Method(typeof(VehicleAerodynamics), "CalculateCriticalMachNumber").Invoke(null, new object[] { fineness });

        private static double ClampAbs(double value, double abs) =>
            (double)Method(typeof(VehicleAerodynamics), "MathClampAbs").Invoke(null, new object[] { value, abs });

        private static void Smooth(VoxelCrossSection[] sections, double lengthPercentFactor, double sectionThickness, int areaIterations,
                                   int derivIterations) =>
            Method(typeof(VehicleAerodynamics), "GaussianSmoothCrossSections")
                .Invoke(null, new object[]
                {
                    sections, 2.0, lengthPercentFactor, sectionThickness, sections.Length * sectionThickness, 0, sections.Length - 1,
                    areaIterations, derivIterations, 0.0, 0.0   // no exhaust plume past either end
                });

        /// <summary>
        /// The transonic drag onset against the body's fineness ratio: FAR's piecewise table (0.285 for a blunt body up
        /// to 0.925 for a slender one), continuous where its pieces meet, and never falling as the body gets slenderer.
        /// </summary>
        [Theory]
        [InlineData(1.0, 0.285)]
        [InlineData(2.0, 0.45)]
        [InlineData(3.5, 0.815)]
        [InlineData(5.0, 0.875)]
        [InlineData(8.0, 0.9125)]
        [InlineData(12.0, 0.925)]
        public void CriticalMachFollowsTheFinenessTable(double fineness, double mach) => Assert.Equal(mach, CriticalMach(fineness), 9);

        [Fact]
        public void CrossflowEtaFollowsAllenAndPerkins()
        {
            // Jorgensen's table (NASA TR R-474): 0.53 at fineness 1 and below, 0.66 at 8, 0.83 at 40, between in proportion,
            // past 40 rising toward 1
            Assert.Equal(0.53, FARAeroSection.CrossflowEtaForFineness(0.5), 9);
            Assert.Equal(0.66, FARAeroSection.CrossflowEtaForFineness(8), 9);
            Assert.Equal(0.675, FARAeroSection.CrossflowEtaForFineness(10), 9);
            Assert.Equal(0.83, FARAeroSection.CrossflowEtaForFineness(40), 9);
            Assert.InRange(FARAeroSection.CrossflowEtaForFineness(400), 0.98, 1);
            for (double f = 0.5; f < 100; f += 0.5)
                Assert.True(FARAeroSection.CrossflowEtaForFineness(f + 0.5) >= FARAeroSection.CrossflowEtaForFineness(f), $"eta fell at {f}");
        }

        /// <summary>
        /// A face's crossflow split into its round share (the cylinder's) and flat share (the plate's) sums to the blended
        /// whole: all round where the Newtonian width is 2/3 of the breadth, all flat where it is the breadth, half each
        /// between; nothing on a face of no breadth.
        /// </summary>
        [Theory]
        [InlineData(2.0 / 3, 3.6, 0)]
        [InlineData(1.0, 0, 5.1)]
        [InlineData(5.0 / 6, 1.8, 2.55)]
        public void CrossflowOnFaceSplitSumsToTheBlend(double widthOverBreadth, double round, double flat)
        {
            const double breadth = 3, cylinder = 1.2, plate = 1.7;
            FARAeroSection.CrossflowOnFaceSplit(widthOverBreadth * breadth, breadth, cylinder, plate, out double r, out double f);
            Assert.Equal(round, r, 9);
            Assert.Equal(flat, f, 9);
            Assert.Equal(FARAeroSection.CrossflowOnFace(widthOverBreadth * breadth, breadth, cylinder, plate), r + f, 9);
            FARAeroSection.CrossflowOnFaceSplit(1, 0, cylinder, plate, out r, out f);
            Assert.Equal(0, r + f);
        }

        /// <summary>
        /// Given the round share's own area (the equivalent diameter with the flatness factor, 2 m2 here on a 3 m2
        /// breadth: a fuselage with side fairings), the round share takes the cylinder's coefficient on it and the flat
        /// share keeps the plate's on the breadth: all round 2.4, all flat 5.1, half each 1.2 + 2.55.
        /// </summary>
        [Theory]
        [InlineData(2.0 / 3, 2.4, 0)]
        [InlineData(1.0, 0, 5.1)]
        [InlineData(5.0 / 6, 1.2, 2.55)]
        public void CrossflowOnFaceRoundShareOnItsOwnArea(double widthOverBreadth, double round, double flat)
        {
            const double breadth = 3, roundArea = 2, cylinder = 1.2, plate = 1.7;
            FARAeroSection.CrossflowOnFaceSplit(widthOverBreadth * breadth, breadth, cylinder, plate, out double r, out double f,
                                                roundArea);
            Assert.Equal(round, r, 9);
            Assert.Equal(flat, f, 9);
            Assert.Equal(FARAeroSection.CrossflowOnFace(widthOverBreadth * breadth, breadth, cylinder, plate, roundArea), r + f, 9);
        }

        /// <summary>
        /// The blunt base's subsonic drag: the X-15's (31 ft2 of base behind 948.4 ft2 wetted; Saltzman, Wang and Iliff
        /// 2007) a base pressure coefficient of -0.36, a drag area 0.95 m2 (CD 0.051 on its 200 ft2 of wing); a base with
        /// next to no forebody held at a disk's 0.5; none without a base.
        /// </summary>
        [Fact]
        public void SubsonicBaseDragArea()
        {
            const double ft2 = 0.09290304;
            double x15 = VehicleAerodynamics.SubsonicBaseDragArea(31 * ft2, 948.4 * ft2);
            Assert.InRange(x15 / (0.92 * 31 * ft2), 0.35, 0.37);
            Assert.InRange(x15 / (200 * ft2), 0.050, 0.052);
            Assert.Equal(0.92 * 0.5 * 4, VehicleAerodynamics.SubsonicBaseDragArea(4, 1), 9);
            Assert.Equal(0, VehicleAerodynamics.SubsonicBaseDragArea(0, 100));
            Assert.Equal(0, VehicleAerodynamics.SubsonicBaseDragArea(-1, 100));
        }

        /// <summary>
        ///     A nozzle's exit, from the engine part's cross-sections front to back: its last one, past trailing empty
        ///     sections, not a wider mount ahead (a bell behind its throat, or a shroud tapering to the exit as the stock
        ///     Rhino's); the one ahead when the last is a sliver under half of it.
        /// </summary>
        [Fact]
        public void NozzleExitArea()
        {
            Assert.Equal(10, VehicleAerodynamics.NozzleExitArea(new double[] { 22, 22, 2, 4, 7, 10, 0, 0 }));
            Assert.Equal(10, VehicleAerodynamics.NozzleExitArea(new double[] { 20, 17, 14, 12, 10 }));
            Assert.Equal(10, VehicleAerodynamics.NozzleExitArea(new double[] { 22, 22, 2, 4, 7, 10, 3 }));
            Assert.Equal(6, VehicleAerodynamics.NozzleExitArea(new double[] { 22, 7, 10, 6 }));
            Assert.Equal(5, VehicleAerodynamics.NozzleExitArea(new double[] { 5 }));
            Assert.Equal(0, VehicleAerodynamics.NozzleExitArea(new double[] { 0, 0 }));
        }

        /// <summary>
        /// The near-field pressure on a cone: S'' is constant from the tip, so its one jump is there, at x from the
        /// section, and with the distance taken as sqrt(x^2 + (beta R / 4)^2) (R = tau x) the pressure is
        /// tau^2 (2 ln(2 / beta tau) + ln(1 + (beta tau / 4)^2) - 1), exact on the sections.
        /// </summary>
        [Theory]
        [InlineData(0.1, 1.0)]
        [InlineData(0.05, 0.66)]
        [InlineData(0.2, 2.0)]
        public void NearFieldCpOnACone(double tau, double beta)
        {
            const int n = 400;
            const double dx = 0.01;
            var area = new double[n];
            var deriv = new double[n];
            for (int i = 0; i < n; i++)
            {
                double x = (i + 0.5) * dx;
                area[i] = Math.PI * tau * tau * x * x;
                deriv[i] = 2 * Math.PI * tau * tau;
            }

            double quarter = beta * tau / 4;
            double expected = tau * tau * (2 * Math.Log(2 / (beta * tau)) + Math.Log(1 + quarter * quarter) - 1);
            Assert.Equal(expected, VehicleAerodynamics.NearFieldCp(area, deriv, 200, 0, n - 1, 1, beta, dx), 9);
            // the flow from the back: the same cone turned round
            Array.Reverse(area);
            Array.Reverse(deriv);
            Assert.Equal(expected, VehicleAerodynamics.NearFieldCp(area, deriv, n - 1 - 200, 0, n - 1, -1, beta, dx), 9);
        }

        /// <summary>
        /// The wave drag of a fineness-3 tangent ogive on a cylinder from the near-field pressure, against the method
        /// of characteristics' (NACA TR 1386 fig 11b, the L-V ogive): 0.112, 0.105 and 0.088 at Mach 1.5, 2 and 3, on
        /// the base area, within 5%.
        /// </summary>
        [Theory]
        [InlineData(1.5, 0.112)]
        [InlineData(2.0, 0.105)]
        [InlineData(3.0, 0.088)]
        public void NearFieldCpTangentOgiveWaveDrag(double mach, double characteristics)
        {
            const double length = 6;
            const int nose = 300;
            const int n = 900;
            const double dx = length / nose;
            const double rho = (1 + length * length) / 2; //the ogive's arc radius, base radius 1
            var area = new double[n];
            var deriv = new double[n];
            for (int i = 0; i < n; i++)
            {
                double x = (i + 0.5) * dx;
                double r = x >= length ? 1 : Math.Sqrt(rho * rho - (length - x) * (length - x)) + 1 - rho;
                area[i] = Math.PI * r * r;
            }

            for (int i = 1; i < n - 1; i++)
                deriv[i] = (area[i + 1] - 2 * area[i] + area[i - 1]) / (dx * dx);

            double beta = Math.Sqrt(mach * mach - 1);
            double drag = 0;
            for (int i = 1; i < n - 1; i++)
                drag += VehicleAerodynamics.NearFieldCp(area, deriv, i, 0, n - 1, 1, beta, dx) * 0.5 * (area[i + 1] - area[i - 1]);

            Assert.InRange(drag / Math.PI / characteristics, 0.95, 1.05);
        }

        /// <summary>
        /// The turbulent base pressure past Mach 1 (FARAeroSection.SupersonicBaseCp, 1 / M^2 - 0.57 / M^4) and a running
        /// rocket's plume growing as the air's pressure falls below its exit's 0.3 atm (FARAeroSection.PlumeExpansion).
        /// </summary>
        [Fact]
        public void SupersonicBaseCpAndPlumeExpansion()
        {
            Assert.Equal(0.43, FARAeroSection.SupersonicBaseCp(1), 6);
            Assert.Equal(0.43, FARAeroSection.SupersonicBaseCp(0.8), 6);
            Assert.Equal(0.25 - 0.57 / 16, FARAeroSection.SupersonicBaseCp(2), 6);
            Assert.InRange(FARAeroSection.SupersonicBaseCp(3), 0.10, 0.11);
            Assert.Equal(1, FARAeroSection.PlumeExpansion(1), 6);
            Assert.Equal(1, FARAeroSection.PlumeExpansion(0.3), 6);
            Assert.Equal(Math.Pow(3, 0.77), FARAeroSection.PlumeExpansion(0.1), 6);
            Assert.True(FARAeroSection.PlumeExpansion(0) > 100);
        }

        /// <summary>
        /// The cone pressure table (VehicleAerodynamics.ConeCp) against Taylor-Maccoll: within 3 % where attached
        /// (Mach 2 at 20.8, 25.4 and 30 deg 0.348, 0.486, 0.645; Mach 5 at 30 deg 0.542; Mach 1.2 at 15 deg 0.308),
        /// rising with the angle, and 0.93 of the stagnation pressure at 90 deg (Mach 2: 0.93 x 1.657).
        /// </summary>
        [Theory]
        [InlineData(1, 20.8, 0.348)]
        [InlineData(1, 25.4, 0.486)]
        [InlineData(1, 30.0, 0.645)]
        [InlineData(2, 30.0, 0.542)]
        [InlineData(0, 15.0, 0.308)]
        public void ConeCpAgainstTaylorMaccoll(int knot, double deg, double taylorMaccoll)
        {
            Assert.InRange(VehicleAerodynamics.ConeCp(knot, deg) / taylorMaccoll, 0.97, 1.03);
        }

        [Fact]
        public void ConeCpRisesToTheStagnationPressure()
        {
            for (int knot = 0; knot < 5; knot++)
                for (double deg = 1; deg <= 90; deg += 1)
                    Assert.True(VehicleAerodynamics.ConeCp(knot, deg) >= VehicleAerodynamics.ConeCp(knot, deg - 1));
            Assert.InRange(VehicleAerodynamics.ConeCp(1, 90), 0.93 * 1.657 - 0.01, 0.93 * 1.657 + 0.01);
            Assert.Equal(0, VehicleAerodynamics.ConeCp(3, 0), 9);
        }

        /// <summary>
        /// The slope from a cone's staircase faces (VehicleAerodynamics.LocalSlope): facing faces its area's growth
        /// 2 pi r tan(theta) dx, lying ones its staircase perimeter 8 r dx, gives theta back; the weight (SteepWeight) none
        /// to 10 deg, all from 20.
        /// </summary>
        [Theory]
        [InlineData(15.0)]
        [InlineData(33.0)]
        [InlineData(60.0)]
        public void LocalSlopeOfACone(double deg)
        {
            const int n = 40;
            const double dx = 0.1;
            var facing = new double[n];
            var lying = new double[n];
            double tan = Math.Tan(deg * Math.PI / 180);
            for (int i = 5; i < 30; i++)
            {
                double r = 0.2 + (i - 5) * dx * tan;
                facing[i] = 2 * Math.PI * r * tan * dx;
                lying[i] = 8 * r * dx;
            }

            Assert.InRange(VehicleAerodynamics.LocalSlope(facing, lying, 15, 0, n - 1), deg - 0.5, deg + 0.5);
            Assert.InRange(VehicleAerodynamics.LocalSlope(facing, lying, 5, 0, n - 1), deg - 1, deg + 1); //the run's end
            Assert.Equal(0, VehicleAerodynamics.SteepWeight(10), 9);
            Assert.Equal(0.5, VehicleAerodynamics.SteepWeight(15), 9);
            Assert.Equal(1, VehicleAerodynamics.SteepWeight(20), 9);
        }

        /// <summary>
        /// The powered base (FARAeroSection.PoweredBaseCp, PlumePressureCp) on the Saturn V's 122 m2 base (Sref 79.5 m2,
        /// its five F-1s' exits 64.6 m2 in FAR) against the AS-503 flight base CA: +0.070 at Mach 1.15 and 36 kPa (no
        /// pressurization above the exits' 0.3 atm, 47 % of the base open), -0.150 at Mach 3.32 and 1.9 kPa (the base
        /// filled), -0.112 at Mach 5.6 and 0.10 kPa; within 0.035.
        /// </summary>
        [Theory]
        [InlineData(1.147, 36.20, 0.070)]
        [InlineData(2.118, 10.47, -0.098)]
        [InlineData(3.317, 1.880, -0.150)]
        [InlineData(5.606, 0.098, -0.112)]
        public void PoweredBaseCpOnTheSaturnV(double mach, double pressureKPa, double flightBaseCA)
        {
            const double baseArea = 121.96, exits = 64.6, sref = 79.49;
            double atm = pressureKPa / 101.325;
            double unfilled = Math.Max(1 - exits * FARAeroSection.PlumeExpansion(atm) / baseArea, 0);
            double cp = FARAeroSection.PoweredBaseCp(mach, unfilled, FARAeroSection.PlumePressureCp(mach, atm));
            Assert.InRange(-cp * baseArea / sref - flightBaseCA, -0.035, 0.035);
            Assert.Equal(0, FARAeroSection.PlumePressureCp(mach, 0.3), 9);
        }

        [Theory]
        [InlineData(1.5)]
        [InlineData(3.0)]
        [InlineData(4.0)]
        [InlineData(6.0)]
        [InlineData(10.0)]
        public void CriticalMachIsContinuousAtTheTableJoins(double fineness) =>
            Assert.Equal(CriticalMach(fineness - 1e-9), CriticalMach(fineness + 1e-9), 6);

        [Fact]
        public void CriticalMachNeverFallsWithFineness()
        {
            double last = 0;
            for (double f = 0.5; f < 15; f += 0.05)
            {
                double m = CriticalMach(f);
                Assert.True(m >= last - 1e-12, $"critical Mach {m} at fineness {f} below {last} just before");
                last = m;
            }
        }

        [Theory]
        [InlineData(5.0, 2.0, 2.0)]
        [InlineData(-5.0, 2.0, -2.0)]
        [InlineData(1.5, 2.0, 1.5)]
        [InlineData(-1.5, 2.0, -1.5)]
        public void ClampAbsKeepsTheValueWithinTheMagnitude(double value, double abs, double clamped) =>
            Assert.Equal(clamped, ClampAbs(value, abs));

        private static VoxelCrossSection[] Profile(params double[] areas) =>
            areas.Select(a => new VoxelCrossSection { area = a }).ToArray();

        /// <summary>A body of constant section smoothed: the area stays what it was, and its second derivative is nil.</summary>
        [SkippableFact]
        public void SmoothingKeepsAConstantSection()
        {
            UnityRuntime.Require();   // Vector3d in the sections
            VoxelCrossSection[] s = Profile(Enumerable.Repeat(2.0, 40).ToArray());
            Smooth(s, 0.1, 0.1, 2, 2);
            foreach (VoxelCrossSection x in s)
            {
                Assert.Equal(2.0, x.area, 9);
                Assert.Equal(0.0, x.secondAreaDeriv, 9);
            }
        }

        /// <summary>
        /// Empty sections at the ends (the space before the nose and after the tail) are left out of the average: the
        /// body's sections next to them keep their area instead of being pulled toward zero, and the empty ones take
        /// the body's.
        /// </summary>
        [SkippableFact]
        public void SmoothingLeavesOutTheEmptyEnds()
        {
            UnityRuntime.Require();
            double[] areas = Enumerable.Repeat(0.0, 5).Concat(Enumerable.Repeat(3.0, 30)).Concat(Enumerable.Repeat(0.0, 5)).ToArray();
            VoxelCrossSection[] s = Profile(areas);
            Smooth(s, 0.05, 0.1, 1, 1);
            for (int i = 5; i < 35; i++)
                Assert.Equal(3.0, s[i].area, 9);
            Assert.True(s[4].area > 0 && s[35].area > 0, $"the empty sections next to the body take some of its area ({s[4].area}, {s[35].area})");
            Assert.All(s, x => Assert.False(double.IsNaN(x.secondAreaDeriv) || double.IsInfinity(x.secondAreaDeriv)));
        }

        /// <summary>A filter narrower than two sections does nothing: a noisy profile comes back as it went in.</summary>
        [SkippableFact]
        public void SmoothingNarrowerThanASectionChangesNothing()
        {
            UnityRuntime.Require();
            double[] areas = { 1, 5, 2, 7, 3, 9, 4 };
            VoxelCrossSection[] s = Profile(areas);
            for (int i = 0; i < s.Length; i++)
                s[i].secondAreaDeriv = 10 * i;
            // 2 standard deviations of 0.7 * 0.001 m against 0.1 m sections: one value
            Smooth(s, 0.001, 0.1, 3, 3);
            Assert.Equal(areas, s.Select(x => x.area).ToArray());
            Assert.Equal(Enumerable.Range(0, s.Length).Select(i => 10.0 * i).ToArray(), s.Select(x => x.secondAreaDeriv).ToArray());
        }
    }
}
