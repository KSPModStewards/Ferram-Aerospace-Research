using System;
using ferram4;
using Xunit;

namespace FerramAerospaceResearch.UnitTests
{
    /// <summary>WingDownwash: DATCOM 4.4.1's downwash gradient behind a wing, and the lift slope it scales with Mach by</summary>
    public class WingDownwashTests
    {
        // an F-104-like wing (A 2.46, taper 0.38, quarter chord 17.6 deg) and T-tail (0.36 b up, 0.82 b behind)
        private static double F104(double h = 0.36, double l = 0.82, double a = 2.46) =>
            WingDownwash.LowSpeedGradient(a, 0.38, WingDownwash.QuarterChordTan(0.134, a, 0.38), h, l);

        /// <summary>4.44 (K_A K_lambda K_H cos^0.5)^1.19: 0.229, 1.27, 0.54, 0.975 make 0.47</summary>
        [Fact]
        public void F104TailAboutHalf() => Assert.InRange(F104(), 0.44, 0.50);

        [Fact]
        public void LessHigherAndFartherAndForMoreAspectRatio()
        {
            Assert.True(F104(h: 0.1) > F104());
            Assert.True(F104(l: 1.5) < F104());
            Assert.True(F104(a: 6) < F104());
        }

        [Fact]
        public void NoneWithoutArm() => Assert.Equal(0, F104(l: 0));

        [Fact]
        public void QuarterChordSweepOfATrapezoid()
        {
            // a delta (taper 0) of A 2: leading edge tan 2, half chord tan 1, quarter chord tan 1.5
            Assert.Equal(1.5, WingDownwash.QuarterChordTan(1, 2, 0), 9);
            Assert.Equal(0.3, WingDownwash.QuarterChordTan(0.3, 4, 1), 9);
        }

        /// <summary>The lift slope: Helmbold's 2 pi A / (2 + sqrt(A^2 + 4)) at Mach 0; through Mach 1 continuous; 4 / beta far past it</summary>
        [Fact]
        public void LiftSlopeThroughMachOne()
        {
            Assert.Equal(2 * Math.PI * 4 / (2 + Math.Sqrt(16 + 4)), WingDownwash.LiftSlope(0, 4, 0), 9);
            Assert.Equal(WingDownwash.LiftSlope(1, 2.46, 0.134), WingDownwash.LiftSlope(1.0001, 2.46, 0.134), 2);
            Assert.True(WingDownwash.LiftSlope(1.4, 2.46, 0.134) < WingDownwash.LiftSlope(1.1, 2.46, 0.134));
            double beta = Math.Sqrt(3 * 3 - 1);
            Assert.Equal(4 / beta * (1 - 1 / (2 * beta * 3)), WingDownwash.LiftSlope(3, 3, 0), 9);
        }

        [Fact]
        public void GradientScalesWithLiftSlopeAndStaysBelowOne()
        {
            double low = F104();
            WingDownwash.Planform p = F104Planform();
            Assert.Equal(low * WingDownwash.LiftSlope(0.9, 2.46, 0.134) / WingDownwash.LiftSlope(0, 2.46, 0.134),
                         WingDownwash.Gradient(low, 0.9, p), 9);
            Assert.True(WingDownwash.Gradient(0.9, 0.95, new WingDownwash.Planform { AspectRatio = 6, Taper = 1, SemiSpan = 1 }) <= 0.95);
        }

        // the F-104's wing (semispan 3.29 m) and T-tail (leading edge 6.6 m behind the wing's apex at the root, sweep
        // tan 0.27, semispan 1.83 m, 2.2 m up)
        private static WingDownwash.Planform F104Planform() => new WingDownwash.Planform
        {
            AspectRatio = 2.46, Taper = 0.38, TanHalfChord = 0.134, SemiSpan = 3.285, TailRootX = 6.6,
            TailTipX = 6.6 + 0.27 * 1.83, TailSpanRatio = 1.83 / 3.285, HeightRatio = 2.2 / 3.285
        };

        /// <summary>
        ///     A chart point read off directly: an untapered unswept wing (Figure 4.4.1-76B), A beta 4, the tail 1.5 beta
        ///     semispans behind the apex in the wing's plane at the root: 76B1 1.39, 76B2 1.39, 76B3 1.39 / 5
        /// </summary>
        [Fact]
        public void ChartPoint()
        {
            var p = new WingDownwash.Planform
            {
                AspectRatio = 4, Taper = 1, TanHalfChord = 0, SemiSpan = 1, TailRootX = 1.5, TailTipX = 1.5,
                TailSpanRatio = 0, HeightRatio = 0
            };
            Assert.Equal(1.39 / 5, WingDownwash.SupersonicGradient(Math.Sqrt(2), p), 3);
        }

        /// <summary>
        ///     The F-104's high T-tail at Mach 1.4: by hand through 76A, 76C, 76D and 76B (its trailing edge swept forward,
        ///     its mid-chord back), about 0.13, far below the far wake's 1.62 CL_alpha / (pi A) of 0.6
        /// </summary>
        [Fact]
        public void F104SupersonicFromTheCharts()
        {
            WingDownwash.Planform p = F104Planform();
            Assert.True(p.TanTrailingEdge < 0 && p.TanHalfChord > 0);
            Assert.InRange(WingDownwash.SupersonicGradient(1.4, p), 0.08, 0.2);
        }

        /// <summary>
        ///     Above the charts (2h/b past 0.5) and ahead of them the downwash keeps falling, never turns up again as
        ///     INTERX's parabolas did (the F-104's tail at Mach 3 read 0.40 where Mach 1.8 read 0.02)
        /// </summary>
        [Fact]
        public void NoMoreAboveOrAheadOfTheCharts()
        {
            WingDownwash.Planform p = F104Planform();
            double last = double.PositiveInfinity;
            foreach (double h in new[] { 0.4, 0.5, 0.67, 0.9 })
            {
                p.HeightRatio = h;
                double g = WingDownwash.SupersonicGradient(1.4, p);
                Assert.True(g <= last + 1e-9, $"2h/b {h}: {g:F3} above {last:F3}");
                last = g;
            }

            p = F104Planform();
            Assert.True(WingDownwash.SupersonicGradient(3, p) <= WingDownwash.SupersonicGradient(1.8, p) + 0.05);
        }

        /// <summary>A supersonic leading edge: the far wake's 1.62 CL_alpha / (pi A), DATCOM's with an edge past the Mach cone</summary>
        [Fact]
        public void SupersonicEdgeFarWake()
        {
            // a delta of A 2 (leading edge tan 2) at Mach 1.4 (beta 0.98)
            var p = new WingDownwash.Planform { AspectRatio = 2, Taper = 0, TanHalfChord = 1, SemiSpan = 1, TailRootX = 3, TailTipX = 3 };
            Assert.Equal(1.62 * WingDownwash.LiftSlope(1.4, 2, 1) / (Math.PI * 2), WingDownwash.SupersonicGradient(1.4, p), 9);
        }

        /// <summary>
        ///     FARDebugValues.supersonicWakeDownwash: the F-104's T-tail takes the far wake's at its height, 0.25 at Mach 1.8
        ///     (its tunnel model's wing about 0.45 at 2.01, the charts 0.02); a tail in the wing's plane no more than the
        ///     far wake's own
        /// </summary>
        [Fact]
        public void WakeFloorForAHighTail()
        {
            WingDownwash.Planform p = F104Planform();
            double chart = WingDownwash.SupersonicGradient(1.8, p);
            double far = 1.62 * WingDownwash.LiftSlope(1.8, 2.46, 0.134) / (Math.PI * 2.46);
            bool saved = FARDebugValues.supersonicWakeDownwash;
            try
            {
                FARDebugValues.supersonicWakeDownwash = true;
                Assert.InRange(WingDownwash.SupersonicGradient(1.8, p), 0.22, 0.28);
                Assert.True(WingDownwash.SupersonicGradient(1.8, p) > chart + 0.1);
                p.HeightRatio = 0;
                Assert.True(WingDownwash.SupersonicGradient(1.8, p) <= Math.Max(far, chart) + 1e-9);
            }
            finally
            {
                FARDebugValues.supersonicWakeDownwash = saved;
            }

            Assert.Equal(chart, WingDownwash.SupersonicGradient(1.8, F104Planform()), 12);
        }

        /// <summary>Continuous through Mach 1 and the end of the transonic fairing at 1.2</summary>
        [Fact]
        public void ContinuousThroughTheFairing()
        {
            WingDownwash.Planform p = F104Planform();
            double low = F104();
            Assert.Equal(WingDownwash.Gradient(low, 1.0, p), WingDownwash.Gradient(low, 1.0001, p), 2);
            Assert.Equal(WingDownwash.Gradient(low, 1.2, p), WingDownwash.Gradient(low, 1.2001, p), 3);
        }
    }
}
