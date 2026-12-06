using System;
using ferram4;
using Xunit;

namespace FerramAerospaceResearch.UnitTests
{
    /// <summary>
    /// WingAerodynamicCenter: DATCOM's wing-alone aerodynamic centre (Figures 4.1.4.2-26 and -30), a fraction of the MAC
    /// behind its leading edge.
    /// </summary>
    public class WingAerodynamicCenterTests
    {
        private static double Tan(double deg) => Math.Tan(deg * Math.PI / 180);

        /// <summary>
        /// A delta's supersonic centre is its area's centroid, 2/3 of the root chord, half the MAC: linear theory's
        /// conical flow, at any Mach and sweep (DATCOM 0.67 c_r).
        /// </summary>
        [Theory]
        [InlineData(45, 1.5)]
        [InlineData(60, 2.0)]
        [InlineData(60, 3.0)]
        [InlineData(70, 2.5)]
        public void DeltaSupersonicAtHalfTheMac(double sweepDeg, double mach) =>
            Assert.InRange(WingAerodynamicCenter.FractionOfMac(mach, 4 / Tan(sweepDeg), Tan(sweepDeg), 0, 0.03), 0.50, 0.51);

        /// <summary>
        /// An F-104-like wing (A 2.46, leading edge 26.5 deg, taper 0.38): near the quarter chord subsonic, aft of 0.44
        /// supersonic, moving aft through Mach 1 (the charts' values, as read from Digital DATCOM's tables)
        /// </summary>
        [Theory]
        [InlineData(0.6, 0.233)]
        [InlineData(1.0, 0.285)]
        [InlineData(1.3, 0.419)]   // DATCOM's fairing to M1.4 (the supersonic chart alone 0.441)
        [InlineData(2.0, 0.478)]
        [InlineData(3.0, 0.488)]
        public void TrapezoidalWing(double mach, double fraction) =>
            Assert.InRange(WingAerodynamicCenter.FractionOfMac(mach, 2.46, Tan(26.5), 0.38, 0.035), fraction - 0.005, fraction + 0.005);

        /// <summary>Through Mach 1 the centre moves aft and never forward, for slender deltas and moderate sweeps alike</summary>
        [Theory]
        [InlineData(1.7, 65, 0.0)]
        [InlineData(2.0, 60, 0.1)]
        [InlineData(2.46, 26.5, 0.38)]
        [InlineData(3.5, 45, 0.3)]
        public void MovesAftThroughMachOne(double ar, double sweepDeg, double taper)
        {
            double last = double.NegativeInfinity;
            for (double m = 0.6; m <= 1.4; m += 0.02)
            {
                double x = WingAerodynamicCenter.FractionOfMac(m, ar, Tan(sweepDeg), taper, 0.035);
                Assert.True(x >= last - 1e-9, $"M{m:F2}: {x:F3} ahead of {last:F3}");
                last = x;
            }
        }

        /// <summary>
        /// A straight wing: the quarter chord subsonic, a rectangular wing's (3 beta A - 2) / (6 beta A - 3) supersonic
        /// (its tips' Mach cones carry half the two-dimensional loading)
        /// </summary>
        [Fact]
        public void StraightWing()
        {
            Assert.Equal(0.25, WingAerodynamicCenter.FractionOfMac(0.3, 4, 0, 1, 0.05), 3);
            double ba = Math.Sqrt(2.0 * 2.0 - 1) * 3;
            Assert.Equal((3 * ba - 2) / (6 * ba - 3), WingAerodynamicCenter.FractionOfMac(2.0, 3, 0, 1, 0.05), 3);
        }

        /// <summary>
        /// The trapezoid with a wing's MAC over its mean chord: a rectangle's 1, a triangle's 4/3, and a trapezoid's own
        /// taper back from its ratio; beyond either end the end's
        /// </summary>
        [Theory]
        [InlineData(1.0)]
        [InlineData(0.0)]
        [InlineData(0.38)]
        [InlineData(0.1)]
        [InlineData(0.6)]
        public void TaperForMacRatioRoundTrips(double taper)
        {
            double ratio = 4.0 / 3 * (1 + taper + taper * taper) / ((1 + taper) * (1 + taper));
            Assert.Equal(taper, WingAerodynamicCenter.TaperForMacRatio(ratio), 4);
        }

        /// <summary>
        ///     DATCOM Figure 4.3.2.2-37A, the supersonic carry-over centre behind the exposed root's leading edge over its
        ///     chord: mid-chord for a slender body, past the trailing edge for a wide one; the chart's points read back
        /// </summary>
        [Theory]
        [InlineData(0.0, 0.5, 0.5)]
        [InlineData(0.8, 0.1, 0.90)]
        [InlineData(0.8, 1.0, 0.91)]
        [InlineData(1.2, 0.55, 1.085)]
        [InlineData(2.8, 3.0, 1.72)]
        public void CarryoverCenter(double betaWidthOverChord, double betaOverTanLE, double fraction) =>
            Assert.Equal(fraction, WingAerodynamicCenter.CarryoverCenterFraction(betaWidthOverChord, betaOverTanLE), 3);

        [Fact]
        public void TaperForMacRatioEnds()
        {
            Assert.Equal(1, WingAerodynamicCenter.TaperForMacRatio(0.9));
            Assert.Equal(0, WingAerodynamicCenter.TaperForMacRatio(1.5));
        }
    }
}
