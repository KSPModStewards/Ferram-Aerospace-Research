using System;
using FerramAerospaceResearch;

namespace ferram4
{
    /// <summary>
    ///     The downwash a wing makes at a tail behind it, from the USAF Stability and Control DATCOM (Hoak et al. 1978)
    ///     section 4.4.1. Subsonic the gradient d(eps)/d(alpha) at the tail's quarter-chord MAC point from the wing's
    ///     aspect ratio, taper and quarter-chord sweep and the tail's height above the wing's plane and its arm behind
    ///     the wing's quarter-chord MAC point (equation 4.4.1-a), scaled with Mach by the wing's lift slope (DATCOM's
    ///     CL_alpha ratio). Supersonic, for a wing whose leading and trailing edges are both subsonic, the average over
    ///     the tail's span of the gradient linear theory gives behind a wing of its taper and trailing-edge sweep
    ///     (Figure 4.4.1-76, as Digital DATCOM's SDWASH tabulates it, AFFDL-TR-79-3032, public domain; past the charts'
    ///     A beta held at their ends, and ahead of them and above them the downwash kept between 0 and the edge's,
    ///     where Digital DATCOM carries their curves on, and they turned up again); with a supersonic
    ///     edge the far wake's 1.62 CL_alpha / (pi A), as Digital DATCOM takes then. Between Mach 1 and 1.2, and where an
    ///     edge turns sonic, faired here (DATCOM leaves a step).
    /// </summary>
    internal static class WingDownwash
    {
        // past this the formula's tail is in the wing's own flow, not behind it
        private const double MaxGradient = 0.95;

        // the transonic fairing: the subsonic gradient at Mach 1 to the supersonic one at this Mach
        private const double SupersonicFrom = 1.2;

        // where the charts give way to the far wake's: an edge's tangent over beta from Lo to Hi
        private const double SonicEdgeLo = 0.9, SonicEdgeHi = 1.1;

        /// <summary>
        ///     d(eps)/d(alpha) at low speed (DATCOM 4.4.1-a with the Mach ratio 1)
        /// </summary>
        /// <param name="aspectRatio">The wing's, tip to tip</param>
        /// <param name="taper">The wing's tip over root chord</param>
        /// <param name="tanQuarterChord">The tangent of the wing's quarter-chord sweep</param>
        /// <param name="heightOverSpan">The tail's height above the wing's plane over the wing's span</param>
        /// <param name="armOverSpan">The tail's arm behind the wing (quarter-chord MAC points) over the wing's span</param>
        internal static double LowSpeedGradient(double aspectRatio, double taper, double tanQuarterChord, double heightOverSpan,
                                                double armOverSpan)
        {
            if (!(aspectRatio > 0) || !(armOverSpan > 0))
                return 0;
            double kA = 1 / aspectRatio - 1 / (1 + Math.Pow(aspectRatio, 1.7));
            double kL = (10 - 3 * taper.Clamp(0.0, 1.0)) / 7;
            double kH = (1 - Math.Abs(heightOverSpan)) / Math.Pow(2 * armOverSpan, 1.0 / 3);
            double cosQuarter = 1 / Math.Sqrt(1 + tanQuarterChord * tanQuarterChord);
            double k = kA * kL * kH * Math.Sqrt(cosQuarter);
            if (!(k > 0))
                return 0;
            return Math.Min(4.44 * Math.Pow(k, 1.19), MaxGradient);
        }

        /// <summary>
        ///     The wing's lift slope per radian at a Mach: DATCOM 4.1.3.2-a (Helmbold-Diederich, the section's slope 2 pi)
        ///     subsonic up to Mach 1, linear theory's 4 / beta (1 - 1 / (2 beta A)) past it, no more than the slope at
        ///     Mach 1 (a slender wing's pi A / 2 the low-aspect-ratio limit both meet)
        /// </summary>
        internal static double LiftSlope(double mach, double aspectRatio, double tanHalfChord)
        {
            double a = aspectRatio, t2 = tanHalfChord * tanHalfChord;
            double sub = 2 * Math.PI * a / (2 + Math.Sqrt(a * a * (Math.Max(1 - mach * mach, 0) + t2) + 4));
            if (mach <= 1)
                return sub;
            double beta = Math.Sqrt(mach * mach - 1);
            double sup = 4 / beta * (1 - 1 / (2 * beta * a));
            return sup > 0 ? Math.Min(sup, sub) : sub;
        }

        /// <summary>
        ///     The wing and tail as the supersonic charts read them: the whole wing as the trapezoid of its aspect ratio,
        ///     taper and half-chord sweep, and the tail's leading edge behind the wing's apex at the tail's root and tip
        /// </summary>
        internal struct Planform
        {
            // the wing's aspect ratio, taper, and tangent of its half-chord sweep
            public double AspectRatio, Taper, TanHalfChord;
            // the wing's semispan (m)
            public double SemiSpan;
            // the tail's leading edge behind the wing's apex at the tail's root and tip, along the flow (m)
            public double TailRootX, TailTipX;
            // the tail's semispan over the wing's, and its height above the wing's plane over the wing's semispan
            public double TailSpanRatio, HeightRatio;

            // the trapezoid's edges: (root chord - tip chord) / span
            private double EdgeSpread => (1 - Taper) / (1 + Taper) * 2 / AspectRatio;
            public double TanLeadingEdge => TanHalfChord + EdgeSpread;
            public double TanTrailingEdge => TanHalfChord - EdgeSpread;
        }

        /// <summary>
        ///     d(eps)/d(alpha) at a Mach: subsonic the low-speed gradient times the wing's lift slope at the Mach over at
        ///     Mach 0; supersonic DATCOM's charts (SupersonicGradient); between Mach 1 and 1.2 faired from one to the other
        /// </summary>
        internal static double Gradient(double lowSpeedGradient, double mach, in Planform p)
        {
            if (!(lowSpeedGradient > 0))
                return 0;
            double subsonic = Math.Min(lowSpeedGradient * LiftSlope(Math.Min(mach, 1), p.AspectRatio, p.TanHalfChord) /
                                       LiftSlope(0, p.AspectRatio, p.TanHalfChord), MaxGradient);
            if (mach <= 1)
                return subsonic;
            double supersonic = SupersonicGradient(Math.Max(mach, 1.0001), p);
            if (mach >= SupersonicFrom)
                return supersonic;
            double w = (mach - 1) / (SupersonicFrom - 1);
            return subsonic + w * (supersonic - subsonic);
        }

        /// <summary>
        ///     The supersonic d(eps)/d(alpha) averaged over the tail's span: Figure 4.4.1-76 for a wing with subsonic
        ///     edges (each edge's tangent less than beta), the far wake's 1.62 CL_alpha / (pi A) with a supersonic one,
        ///     faired across tangents of 0.9 to 1.1 beta
        /// </summary>
        internal static double SupersonicGradient(double mach, in Planform p)
        {
            if (!(p.AspectRatio > 0) || !(p.SemiSpan > 0))
                return 0;
            double beta = Math.Sqrt(mach * mach - 1);
            double far = 1.62 * LiftSlope(mach, p.AspectRatio, p.TanHalfChord) / (Math.PI * p.AspectRatio);
            double edge = Math.Max(p.TanLeadingEdge, p.TanTrailingEdge) / beta;
            if (edge >= SonicEdgeHi)
                return Math.Min(far, MaxGradient);
            double chart = Charted(beta, p);
            if (edge > SonicEdgeLo)
                chart += (edge - SonicEdgeLo) / (SonicEdgeHi - SonicEdgeLo) * (far - chart);
            if (FARDebugValues.supersonicWakeDownwash)
                chart = Math.Max(chart, far * WakeAtTail(p));
            return chart.Clamp(0, MaxGradient);
        }

        // FARDebugValues.supersonicWakeDownwash: the far wake's gradient at the tail's height, as a share of its own on the
        // wing's centre line, from the wing's trailing vortex pair (at pi / 4 of its semispan each side, in its plane; a
        // core of 0.1 of that), averaged over the tail's root and tip as the charts are, no more than the centre line's (a
        // low tail's tip near a vortex would take up to 1.3 times it). The charts give a tail high above a wing with
        // subsonic edges almost none: the F-104's T-tail (2h/b 0.67) 0.02 at Mach 1.8 and 2, where its tunnel model's
        // wing took about 0.45 of the tail's slope off at Mach 2.01 (NACA RM L56H06 figs 5-6); this gives it 0.25 at
        // Mach 1.8, 0.22 at 2
        private static double WakeAtTail(in Planform p)
        {
            const double s = Math.PI / 4, core2 = 0.01 * s * s;
            double z2 = p.HeightRatio * p.HeightRatio;
            double At(double y) => 0.5 * s * ((s - y) / ((s - y) * (s - y) + z2 + core2) +
                                              (s + y) / ((s + y) * (s + y) + z2 + core2)) * (s * s + core2) / (s * s);
            return (0.5 * (At(0) + At(Math.Abs(p.TailSpanRatio)))).Clamp(0.0, 1.0);
        }

        // Figure 4.4.1-76: the gradient at the tail's root and tip, averaged (Digital DATCOM's SDWASH at zero lift, the
        // vortex core undisplaced)
        private static double Charted(double beta, in Planform p)
        {
            double ab = p.AspectRatio * beta, s = p.SemiSpan * beta, taper = p.Taper.Clamp(0.0, 1.0);
            double z = Math.Abs(p.HeightRatio);
            double root = Station(p.TailRootX / s, 0, z, ab, taper, p);
            double tip = Station(p.TailTipX / s, p.TailSpanRatio, z, ab, taper, p);
            return 0.5 * (root + tip);
        }

        // the gradient at one station of the tail: x its leading edge behind the wing's apex over beta times the wing's
        // semispan, y its span station over the wing's semispan, z its height over the wing's semispan
        private static double Station(double x, double y, double z, double ab, double taper, in Planform p)
        {
            double tanTE = p.TanTrailingEdge, tanHalf = p.TanHalfChord;
            const double straight = 1e-3;
            if (tanTE > straight)
                return SweptBackTrailingEdge(x, y, z, ab, taper);
            // the charts for a straight trailing edge (76A, 76C, 76B) and for a straight mid-chord line with the trailing
            // edge swept forward (76D, 76B); between, by the mid-chord's sweep as a share of the straight-trailing-edge
            // wing's (Digital DATCOM's case 3)
            double straightTE = ByTaper(taper, A(x, y, z, ab), C(x, y, z, ab, 0.25), C(x, y, z, ab, 0.5), B(x, y, z, ab));
            if (tanTE >= -straight)
                return straightTE;
            double forward = ByTaper(taper, D(x, y, z, ab, 0), D(x, y, z, ab, 1), D(x, y, z, ab, 2), B(x, y, z, ab));
            if (tanHalf <= 0)
                return forward;
            double sweepR = Math.Atan(p.TanLeadingEdge - p.TanHalfChord), sweepHalf = Math.Atan(tanHalf);
            return forward + sweepHalf / sweepR * (straightTE - forward);
        }

        // linear in taper between the charts' tapers 0, 0.25, 0.5 and 1
        private static double ByTaper(double taper, double t0, double t25, double t50, double t100)
        {
            if (taper <= 0.25)
                return t0 + taper / 0.25 * (t25 - t0);
            if (taper <= 0.5)
                return t25 + (taper - 0.25) / 0.25 * (t50 - t25);
            return t50 + (taper - 0.5) / 0.5 * (t100 - t50);
        }

        // ----- Figure 4.4.1-76A, taper 0 (SDWA)
        private static readonly Table A1 = new Table(new[] { .9, 1.0, 1.2, 1.4, 1.6, 2.4 }, new[] { 0, .1, .3, .5 },
                                                     new[]
                                                     {
                                                         new[] { .90, 1.18, 1.65, 1.95, 2.10, 2.34 },
                                                         new[] { .55, 0.84, 1.30, 1.60, 1.74, 2.00 },
                                                         new[] { 0.0, 0.00, 0.50, 0.87, 1.10, 1.50 },
                                                         new[] { 0.0, 0.00, 0.00, 0.30, 0.61, 1.00 }
                                                     }, 2, 0, 1, 2, true);

        private static readonly Table A2 = new Table(new[] { 0, 3.0 }, new[] { 4, 8, 12.0 },
                                                     new[] { new[] { 0, 4.45 }, new[] { 0, 3.00 }, new[] { 0, 2.50 } },
                                                     0, 0, 1, 0);

        private static readonly Table A3 = new Table(new[] { 0, 3.0 }, new[] { 0, .3, .4, .6, .8 },
                                                     new[]
                                                     {
                                                         new[] { 0.00, 0.60 }, new[] { -.04, 0.54 }, new[] { -.09, 0.44 },
                                                         new[] { -.17, 0.35 }, new[] { -.28, 0.26 }
                                                     }, 0, 0, 1, 2);

        private static double A(double x, double y, double z, double ab) =>
            A3.At(A2.At(A1.At(x, z), ab), y);

        // ----- Figure 4.4.1-76B, taper 1 (SDWB)
        private static readonly Table B1 = new Table(new[] { 1.0, 1.2, 1.4, 1.5, 1.6, 2.0, 2.2, 2.4 }, new[] { 0, .1, .3, .5 },
                                                     new[]
                                                     {
                                                         new[] { 0.32, 0.74, 1.21, 1.39, 1.44, 1.56, 1.62, 1.77 },
                                                         new[] { 0.11, 0.60, 1.10, 1.25, 1.30, 1.42, 1.50, 1.62 },
                                                         new[] { 0.00, 0.20, 0.76, 1.00, 1.10, 1.34, 1.42, 1.47 },
                                                         new[] { 0.00, 0.00, 0.00, 0.50, 0.75, 1.06, 1.12, 1.20 }
                                                     }, 2, 0, 1, 2, true);

        private static readonly Table B2 = new Table(new[] { 0, .8, 1.7, 3.0 }, new[] { 2, 4, 8, 12.0 },
                                                     new[]
                                                     {
                                                         new[] { 0.00, .60, 4.43, 12.7 }, new[] { 0.00, .80, 1.70, 3.00 },
                                                         new[] { 0.00, .40, 0.80, 1.40 }, new[] { 0.00, .27, 0.50, 0.94 }
                                                     }, 0, 0, 1, 0);

        private static readonly Table B3 = new Table(new[] { 0, 5.0 }, new[] { 0, .15, .30 },
                                                     new[] { new[] { 0, 1.00 }, new[] { 0, 1.10 }, new[] { 0, 1.20 } },
                                                     0, 0, 1, 2);

        private static double B(double x, double y, double z, double ab) =>
            B3.At(B2.At(B1.At(x, z), ab), y);

        // ----- Figure 4.4.1-76C, tapers 0.25 and 0.5, the trailing edge straight (SDWC)
        private static readonly Table C1 = new Table(new[] { .900, .950, 1.12, 1.40, 1.80, 2.20, 2.40 }, new[] { 0, .1, .3, .5 },
                                                     new[]
                                                     {
                                                         new[] { 0.80, 1.00, 1.30, 1.63, 1.96, 2.08, 2.10 },
                                                         new[] { 0.00, 0.70, 1.00, 1.39, 1.70, 1.81, 1.80 },
                                                         new[] { 0.00, 0.00, 0.33, 0.85, 1.20, 1.40, 1.40 },
                                                         new[] { 0.00, 0.00, 0.00, 0.38, 0.79, 0.99, 1.00 }
                                                     }, 2, 0, 1, 2, true);

        private static readonly Table C2 = new Table(new[] { 0, 2.5 }, new[] { 2.70, 3.20, 5.40, 6.40, 10.7, 12.8 },
                                                     new[]
                                                     {
                                                         new[] { 0, 4.60 }, new[] { 0, 3.55 }, new[] { 0, 2.90 },
                                                         new[] { 0, 2.50 }, new[] { 0, 1.84 }, new[] { 0, 1.59 }
                                                     }, 0, 0, 1, 0);

        private static readonly double[] C3X = { 0.0, 3.00, 3.50, 3.75, 4.00 };
        private static readonly double[] C3Quarter = { 0.0, 3.00, 3.50, 3.75, 4.00 };
        private static readonly double[] C3Half = { 0.0, 2.35, 3.00, 3.50, 3.50 };

        private static readonly Table C4 = new Table(new[] { 0, 4.0 }, new[] { 0, .3 },
                                                     new[] { new[] { 0, .780 }, new[] { 0, .820 } }, 0, 1, 1, 1);

        private static double C(double x, double y, double z, double ab, double taper)
        {
            double p2 = C2.At(C1.At(x, z), ab);
            double p3 = Interp(C3X, taper < 0.375 ? C3Quarter : C3Half, p2, 0, 1);
            return C4.At(p3, y);
        }

        // ----- Figure 4.4.1-76D, tapers 0, 0.25 and 0.5, the mid-chord line straight (SDWD)
        private static readonly Table D1 = new Table(new[] { 1.0, 1.4, 1.8, 2.2, 2.4 }, new[] { 0, .1, .3, .5 },
                                                     new[]
                                                     {
                                                         new[] { 1.68, 2.77, 3.38, 3.60, 3.62 },
                                                         new[] { 1.05, 2.11, 2.78, 3.00, 3.00 },
                                                         new[] { 0.00, 1.20, 1.91, 2.23, 2.30 },
                                                         new[] { 0.00, 0.20, 1.10, 1.45, 1.51 }
                                                     }, 2, 0, 1, 2, true);

        private static readonly Table D2 = new Table(new[] { 0, .2, .3, 1.0, 4.0 }, new[] { 2, 4, 8, 12.0 },
                                                     new[]
                                                     {
                                                         new[] { 0.00, .100, .200, 1.00, 7.00 },
                                                         new[] { 0.00, .200, .300, 1.00, 4.00 },
                                                         new[] { 0.00, .600, .800, 1.20, 2.40 },
                                                         new[] { 0.00, .400, .600, 1.00, 1.60 }
                                                     }, 0, 0, 1, 0);

        // Figure 76D3: a factor on 76D2's for tapers 0, 0.25, 0.5
        private static readonly double[] D3 = { 6.3 / 5.5, 1.0, 5.0 / 5.5 };

        private static readonly Table D4 = new Table(new[] { 0, .6, 1.0, 1.5, 6.0 }, new[] { 0, .15, .30 },
                                                     new[]
                                                     {
                                                         new[] { 0.00, .120, .200, .300, 1.20 },
                                                         new[] { .040, .040, .180, .280, 1.14 },
                                                         new[] { .040, .040, .120, .260, .960 }
                                                     }, 0, 1, 1, 1);

        private static double D(double x, double y, double z, double ab, int taperIndex) =>
            D4.At(D3[taperIndex] * D2.At(D1.At(x, z), ab), y);

        // ----- Figure 4.4.1-76E, the trailing edge swept back (SDWE; 76E1 and 76E4 are 76D1 and 76D4)
        private static readonly Table E2 = new Table(new[] { 0, 1.0, 2.0, 3.0, 4.0 }, new[] { 4, 5.0 },
                                                     new[] { new[] { 0.00, 0.92, 1.97, 3.00, 4.10 }, new[] { 0.00, 1.63, 3.36, 5.20, 7.30 } },
                                                     0, 0, 1, 0);

        private static readonly Table E3 = new Table(new[] { 0, 5.5 }, new[] { 0.25, 0.50 },
                                                     new[] { new[] { 0, 5.5 }, new[] { 0, 5.0 } }, 0, 0, 1, 0);

        private static double SweptBackTrailingEdge(double x, double y, double z, double ab, double taper) =>
            D4.At(E3.At(E2.At(D1.At(x, z), ab), taper), y);

        /// <summary>
        ///     A chart of two variables as Digital DATCOM's INTERX reads it: linear between the points, and past either
        ///     end of each variable held (0), carried on straight (1), or along the parabola through the last three points
        ///     (2)
        /// </summary>
        private sealed class Table
        {
            private readonly double[] x, z;
            private readonly double[][] rows;
            private readonly int xLo, zLo, xHi, zHi;
            private readonly bool cap;

            // rows: one for each z, its values at the x's; the ends' rules in INTERX's order (x below, z below, x above,
            // z above). cap: carried past the low x and the high z, the value stays between 0 and the chart's edge's
            // (the downwash falls off ahead of the charts and above them: a parabola through the last three points,
            // INTERX's, climbed again there)
            public Table(double[] x, double[] z, double[][] rows, int xLo, int zLo, int xHi, int zHi, bool cap = false)
            {
                this.cap = cap;
                this.x = x;
                this.z = z;
                this.rows = rows;
                this.xLo = xLo;
                this.zLo = zLo;
                this.xHi = xHi;
                this.zHi = zHi;
            }

            public double At(double atX, double atZ)
            {
                var col = new double[z.Length];
                for (int k = 0; k < z.Length; k++)
                {
                    col[k] = Interp(x, rows[k], atX, xLo, xHi);
                    if (cap && atX < x[0])
                        col[k] = col[k].Clamp(0, Math.Max(rows[k][0], 0));
                }

                double v = Interp(z, col, atZ, zLo, zHi);
                if (cap && atZ > z[z.Length - 1])
                    v = v.Clamp(0, Math.Max(col[z.Length - 1], 0));
                return v;
            }
        }

        private static double Interp(double[] xs, double[] ys, double at, int lo, int hi)
        {
            int n = xs.Length;
            if (at < xs[0])
            {
                if (lo == 0)
                    return ys[0];
                if (lo > 1 && n > 2)
                    return Parabola(xs[0], xs[1], xs[2], ys[0], ys[1], ys[2], at);
                return ys[0] + (at - xs[0]) / (xs[1] - xs[0]) * (ys[1] - ys[0]);
            }

            if (at > xs[n - 1])
            {
                if (hi == 0)
                    return ys[n - 1];
                if (hi > 1 && n > 2)
                    return Parabola(xs[n - 3], xs[n - 2], xs[n - 1], ys[n - 3], ys[n - 2], ys[n - 1], at);
                return ys[n - 1] + (at - xs[n - 1]) / (xs[n - 1] - xs[n - 2]) * (ys[n - 1] - ys[n - 2]);
            }

            int i = 0;
            while (i < n - 2 && at > xs[i + 1])
                i++;
            double span = xs[i + 1] - xs[i];
            return span > 0 ? ys[i] + (at - xs[i]) / span * (ys[i + 1] - ys[i]) : ys[i];
        }

        private static double Parabola(double x0, double x1, double x2, double y0, double y1, double y2, double at) =>
            y0 * (at - x1) * (at - x2) / ((x0 - x1) * (x0 - x2)) + y1 * (at - x0) * (at - x2) / ((x1 - x0) * (x1 - x2)) +
            y2 * (at - x0) * (at - x1) / ((x2 - x0) * (x2 - x1));

        /// <summary>The tangent of the quarter-chord sweep from the half-chord's (straight taper)</summary>
        internal static double QuarterChordTan(double tanHalfChord, double aspectRatio, double taper) =>
            aspectRatio > 0 ? tanHalfChord + (1 - taper) / (aspectRatio * (1 + taper)) : tanHalfChord;
    }
}
