using System;
using FerramAerospaceResearch;

namespace ferram4
{
    /// <summary>
    ///     The aerodynamic centre of a straight-tapered wing alone, from the USAF Stability and Control DATCOM (Hoak et al.
    ///     1978) section 4.1.4.2: Figure 4.1.4.2-26 subsonic (M 0.6 and below) and supersonic (M 1.4 and above), from
    ///     linear theory and tests, and Figure 4.1.4.2-30 for thin wings through Mach 1 (transonic similarity), faired
    ///     between them as DATCOM does. The charts' data as Digital DATCOM (AFFDL-TR-79-3032, public domain) tabulates
    ///     them. Supersonic every planform's centre lies near mid-chord (a delta's at 2/3 of its root chord, its area's
    ///     centroid, at any Mach), subsonic a slender delta's well behind the quarter chord; through Mach 1 it moves aft.
    /// </summary>
    internal static class WingAerodynamicCenter
    {
        // Figure 4.1.4.2-26: x'_ac / c_r from the apex against v1 (fastest; subsonic tanLE / sqrt(1 - M^2), supersonic
        // sqrt(M^2 - 1) / tanLE, table 1 to 1 and table 2 the inverse beyond), A tanLE, taper
        private static readonly double[] V1 = { 0, .2, .4, .6, .8, 1 };
        private static readonly double[] V2 = { 1, 2, 3, 4, 5, 6 };
        private static readonly double[] V3 = { 0, .2, .25, .33, .5, 1 };

        // Figure 4.1.4.2-30: x_ac / c_r against A (t/c)^(1/3) (fastest), A tanLE, (M^2 - 1) / (t/c)^(2/3), taper
        private static readonly double[] W1 = { 0, .75, 1, 1.25, 2, 3, 6 };
        private static readonly double[] W2 = { 0, 1, 2, 3, 4, 5, 6, 10, 15 };
        private static readonly double[] W3 = { -2, -1, 0, 1 };
        private static readonly double[] W4 = { 0, .2, .5 };

        private const double SubsonicEnd = 0.6, SupersonicStart = 1.4;

        /// <summary>
        ///     The taper of the straight-tapered wing whose MAC is the given multiple of its mean chord (area over span): 1
        ///     for a rectangle, 4/3 for a triangle. A wing of another shape (an ogee, a cranked or a curved edge) charted
        ///     as the trapezoid with its own area, span and MAC: its chord spread as the wing's, where the trapezoid through
        ///     its end chords takes a curved edge's root and tip for all of it.
        /// </summary>
        // Figure 4.3.2.2-37A (a body going on behind the wing), as Digital DATCOM tabulates it: the supersonic centre of
        // the wing's lift carried over onto the body, behind the exposed root chord's leading edge over that chord,
        // against beta d / c_r (d the body's width at the wing; fastest) and beta / tanLE 0.1, 1 (and on: the last row)
        private static readonly double[] CarryX = { 0.0, .4, .8, 1.2, 1.6, 2.0, 2.4, 2.8 };
        private static readonly double[][] CarryRows =
        {
            new[] { .5, .72, .900, 1.08, 1.24, 1.39, 1.53, 1.68 },
            new[] { .5, .72, .910, 1.09, 1.25, 1.41, 1.57, 1.72 },
            new[] { .5, .73, .920, 1.11, 1.27, 1.43, 1.59, 1.74 }
        };

        /// <summary>
        ///     The supersonic centre of the lift a wing carries over onto the body between its roots, behind the exposed
        ///     root chord's leading edge over that chord (DATCOM Figure 4.3.2.2-37A: within the Mach cones from the
        ///     root, on the body behind the wing, past its trailing edge where the body is wide against the chord)
        /// </summary>
        /// <param name="betaWidthOverChord">beta times the body's width at the wing over the exposed root chord</param>
        /// <param name="betaOverTanLE">beta over the tangent of the leading edge's sweep</param>
        internal static double CarryoverCenterFraction(double betaWidthOverChord, double betaOverTanLE)
        {
            double Row(double[] y)
            {
                double x = Math.Max(betaWidthOverChord, 0);
                int n = CarryX.Length;
                if (x >= CarryX[n - 1])
                    return y[n - 1] + (x - CarryX[n - 1]) / (CarryX[n - 1] - CarryX[n - 2]) * (y[n - 1] - y[n - 2]);
                int i = 0;
                while (x > CarryX[i + 1])
                    i++;
                return y[i] + (x - CarryX[i]) / (CarryX[i + 1] - CarryX[i]) * (y[i + 1] - y[i]);
            }

            double v = betaOverTanLE;
            if (!(v > 0.1))
                return Row(CarryRows[0]);
            if (v <= 1)
                return Row(CarryRows[0]) + (v - 0.1) / 0.9 * (Row(CarryRows[1]) - Row(CarryRows[0]));
            return Row(CarryRows[1]);
        }

        internal static double TaperForMacRatio(double macOverMeanChord)
        {
            // MAC / mean chord = 4/3 (1 + l + l^2) / (1 + l)^2, solved for l
            double r = macOverMeanChord;
            if (!(r > 1))
                return 1;
            if (r >= 4.0 / 3)
                return 0;
            double a2 = r - 4.0 / 3, a1 = 2 * r - 4.0 / 3;
            double l = (-a1 + Math.Sqrt(Math.Max(a1 * a1 - 4 * a2 * a2, 0))) / (2 * a2);
            return l.Clamp(0.0, 1.0);
        }

        /// <summary>
        ///     The wing's aerodynamic centre behind its MAC's leading edge, a fraction of the MAC
        /// </summary>
        /// <param name="mach">Mach number</param>
        /// <param name="aspectRatio">The whole wing's aspect ratio</param>
        /// <param name="tanLE">The tangent of its leading-edge sweep</param>
        /// <param name="taper">Tip chord over root chord</param>
        /// <param name="thicknessRatio">Its thickness ratio (the transonic chart's; 0.02 to 0.07)</param>
        internal static double FractionOfMac(double mach, double aspectRatio, double tanLE, double taper, double thicknessRatio)
        {
            double a = aspectRatio.Clamp(0.25, 30);
            double t = Math.Max(tanLE, 0);
            double l = taper.Clamp(0, 1);
            double tc = thicknessRatio.Clamp(0.02, 0.07);
            double m = mach.Clamp(0, 5);
            double at = a * t;
            // the charts start at A tanLE 1: below it, toward the straight wing's centre
            if (at >= 1)
                return Swept(m, a, t, l, tc);
            double straight = Straight(m, a, l, tc);
            double one = Swept(m, a, 1 / a, l, tc);
            return straight + at * (one - straight);
        }

        private static double Swept(double m, double a, double t, double l, double tc)
        {
            double xLe = a * t * (1 + 2 * l) / 12, mac = 2.0 / 3 * (1 + l + l * l) / (1 + l);
            if (m <= SubsonicEnd || m >= SupersonicStart)
                return (Chart26(m, a * t, t, l) - xLe) / mac;
            // through Mach 1: from the subsonic chart at M 0.6 by the transonic one's points to the supersonic at M 1.4
            double m0 = SubsonicEnd, x0 = (Chart26(SubsonicEnd, a * t, t, l) - xLe) / mac;
            foreach (double vb in W3)
            {
                double mv = Math.Sqrt(1 + vb * Math.Pow(tc, 2.0 / 3));
                if (mv <= m0 || mv >= SupersonicStart)
                    continue;
                double xv = (Chart30(a * Math.Pow(tc, 1.0 / 3), a * t, vb, l) - xLe) / mac;
                if (m <= mv)
                    return x0 + (m - m0) / (mv - m0) * (xv - x0);
                m0 = mv;
                x0 = xv;
            }

            double x1 = (Chart26(SupersonicStart, a * t, t, l) - xLe) / mac;
            return x0 + (m - m0) / (SupersonicStart - m0) * (x1 - x0);
        }

        // an unswept wing: the quarter chord subsonic; supersonic a rectangular wing's, its tips' Mach cones carrying half
        // the two-dimensional loading, (3 beta A - 2) / (6 beta A - 3) of the chord; through Mach 1 the transonic chart's
        // A tanLE 0 row
        private static double Straight(double m, double a, double l, double tc)
        {
            if (m <= SubsonicEnd)
                return 0.25;
            if (m >= SupersonicStart)
            {
                double ba = Math.Max(Math.Sqrt(m * m - 1) * a, 1);
                return (3 * ba - 2) / (6 * ba - 3);
            }

            double mac = 2.0 / 3 * (1 + l + l * l) / (1 + l);
            double m0 = SubsonicEnd, x0 = 0.25;
            foreach (double vb in W3)
            {
                double mv = Math.Sqrt(1 + vb * Math.Pow(tc, 2.0 / 3));
                if (mv <= m0 || mv >= SupersonicStart)
                    continue;
                double xv = Chart30(a * Math.Pow(tc, 1.0 / 3), 0, vb, l) / mac;
                if (m <= mv)
                    return x0 + (m - m0) / (mv - m0) * (xv - x0);
                m0 = mv;
                x0 = xv;
            }

            double b1 = Math.Max(Math.Sqrt(SupersonicStart * SupersonicStart - 1) * a, 1);
            double x1 = (3 * b1 - 2) / (6 * b1 - 3);
            return x0 + (m - m0) / (SupersonicStart - m0) * (x1 - x0);
        }

        private static double Chart26(double m, double aTanLE, double tanLE, double l)
        {
            double arg;
            double[] near, far;
            if (m < 1)
            {
                arg = Math.Max(tanLE, 1e-6) / Math.Sqrt(1 - m * m);
                near = Sub1;
                far = Sub2;
            }
            else
            {
                arg = Math.Sqrt(m * m - 1) / Math.Max(tanLE, 1e-6);
                near = Sup1;
                far = Sup2;
            }

            return arg <= 1 ? Interp3(near, arg, aTanLE, l) : Interp3(far, 1 / arg, aTanLE, l);
        }

        private static double Chart30(double aTc, double aTanLE, double vb, double l)
        {
            Cell(W1, aTc, out int i, out double fi);
            Cell(W2, aTanLE, out int j, out double fj);
            Cell(W3, vb, out int k, out double fk);
            Cell(W4, l, out int n, out double fn);
            double v = 0;
            for (int di = 0; di < 2; di++)
            for (int dj = 0; dj < 2; dj++)
            for (int dk = 0; dk < 2; dk++)
            for (int dn = 0; dn < 2; dn++)
            {
                double w = (di == 0 ? 1 - fi : fi) * (dj == 0 ? 1 - fj : fj) * (dk == 0 ? 1 - fk : fk) * (dn == 0 ? 1 - fn : fn);
                if (w != 0)
                    v += w * Transonic[i + di + 7 * (j + dj) + 63 * (k + dk) + 252 * (n + dn)];
            }

            return v;
        }

        private static double Interp3(double[] tab, double x, double y, double z)
        {
            Cell(V1, x, out int i, out double fi);
            Cell(V2, y, out int j, out double fj);
            Cell(V3, z, out int k, out double fk);
            double v = 0;
            for (int di = 0; di < 2; di++)
            for (int dj = 0; dj < 2; dj++)
            for (int dk = 0; dk < 2; dk++)
            {
                double w = (di == 0 ? 1 - fi : fi) * (dj == 0 ? 1 - fj : fj) * (dk == 0 ? 1 - fk : fk);
                if (w != 0)
                    v += w * tab[i + di + 6 * (j + dj) + 36 * (k + dk)];
            }

            return v;
        }

        // the grid cell holding x (clamped to the grid's ends) and how far across it x is
        private static void Cell(double[] grid, double x, out int i, out double f)
        {
            int last = grid.Length - 2;
            if (x <= grid[0])
            {
                i = 0;
                f = 0;
                return;
            }

            for (i = 0; i < last; i++)
                if (x <= grid[i + 1])
                    break;
            f = ((x - grid[i]) / (grid[i + 1] - grid[i])).Clamp(0, 1);
        }

        // Figure 4.1.4.2-26 subsonic (table 1, table 2), supersonic (table 1, table 2); Figure 4.1.4.2-30
        private static readonly double[] Sub1 =
        {
            0.25, 0.245, 0.24, 0.235, 0.23, 0.225, 0.335, 0.335, 0.335, 0.335, 0.335, 0.335,
            0.42, 0.43, 0.435, 0.445, 0.45, 0.455, 0.5, 0.515, 0.53, 0.54, 0.55, 0.56,
            0.58, 0.6, 0.63, 0.645, 0.66, 0.68, 0.68, 0.695, 0.72, 0.74, 0.76, 0.78,
            0.285, 0.275, 0.27, 0.265, 0.26, 0.255, 0.4, 0.41, 0.415, 0.415, 0.415, 0.41,
            0.51, 0.53, 0.535, 0.54, 0.545, 0.55, 0.64, 0.65, 0.66, 0.675, 0.685, 0.69,
            0.75, 0.765, 0.78, 0.785, 0.8, 0.815, 0.87, 0.88, 0.895, 0.905, 0.92, 0.93,
            0.3, 0.295, 0.285, 0.28, 0.275, 0.265, 0.42, 0.42, 0.425, 0.425, 0.425, 0.43,
            0.545, 0.55, 0.56, 0.565, 0.575, 0.58, 0.67, 0.68, 0.69, 0.7, 0.71, 0.72,
            0.795, 0.805, 0.815, 0.83, 0.84, 0.85, 0.925, 0.945, 0.96, 0.965, 0.975, 0.98,
            0.325, 0.32, 0.315, 0.305, 0.3, 0.29, 0.46, 0.46, 0.46, 0.46, 0.455, 0.455,
            0.595, 0.6, 0.6, 0.6, 0.61, 0.62, 0.735, 0.74, 0.75, 0.76, 0.765, 0.775,
            0.885, 0.89, 0.895, 0.9, 0.91, 0.925, 1.045, 1.05, 1.05, 1.06, 1.065, 1.075,
            0.355, 0.35, 0.345, 0.34, 0.33, 0.32, 0.53, 0.53, 0.525, 0.525, 0.52, 0.52,
            0.7, 0.7, 0.7, 0.705, 0.71, 0.71, 0.88, 0.88, 0.885, 0.89, 0.89, 0.895,
            1.04, 1.045, 1.05, 1.055, 1.06, 1.065, 1.2, 1.205, 1.21, 1.215, 1.225, 1.23,
            0.51, 0.49, 0.48, 0.47, 0.46, 0.45, 0.75, 0.75, 0.75, 0.75, 0.745, 0.74,
            1, 1, 1, 1, 1, 1, 1.25, 1.25, 1.25, 1.25, 1.25, 1.25,
            1.5, 1.5, 1.5, 1.49, 1.49, 1.49, 1.74, 1.74, 1.74, 1.73, 1.73, 1.73,
        };

        private static readonly double[] Sub2 =
        {
            0.165, 0.18, 0.2, 0.21, 0.22, 0.225, 0.335, 0.335, 0.335, 0.335, 0.335, 0.335,
            0.5, 0.48, 0.465, 0.46, 0.46, 0.455, 0.67, 0.625, 0.595, 0.58, 0.575, 0.56,
            0.83, 0.75, 0.73, 0.705, 0.695, 0.68, 0.99, 0.86, 0.835, 0.81, 0.795, 0.78,
            0.2, 0.215, 0.23, 0.24, 0.25, 0.255, 0.4, 0.4, 0.4, 0.405, 0.41, 0.41,
            0.6, 0.58, 0.565, 0.56, 0.555, 0.55, 0.795, 0.76, 0.735, 0.715, 0.7, 0.69,
            0.97, 0.91, 0.87, 0.84, 0.825, 0.815, 1.15, 1.05, 1, 0.965, 0.94, 0.93,
            0.23, 0.24, 0.245, 0.25, 0.26, 0.265, 0.415, 0.42, 0.425, 0.425, 0.43, 0.43,
            0.63, 0.615, 0.6, 0.59, 0.585, 0.58, 0.83, 0.785, 0.76, 0.74, 0.73, 0.72,
            1.03, 0.95, 0.905, 0.88, 0.865, 0.85, 1.25, 1.09, 1.05, 1.015, 0.99, 0.98,
            0.22, 0.24, 0.25, 0.265, 0.28, 0.29, 0.44, 0.445, 0.45, 0.45, 0.455, 0.455,
            0.67, 0.655, 0.64, 0.63, 0.625, 0.62, 0.88, 0.83, 0.805, 0.79, 0.78, 0.775,
            1.07, 1, 0.96, 0.94, 0.935, 0.925, 1.27, 1.17, 1.12, 1.1, 1.085, 1.075,
            0.25, 0.27, 0.295, 0.31, 0.315, 0.32, 0.5, 0.505, 0.51, 0.515, 0.52, 0.52,
            0.75, 0.74, 0.73, 0.72, 0.715, 0.71, 0.98, 0.94, 0.915, 0.9, 0.9, 0.895,
            1.19, 1.12, 1.09, 1.08, 1.07, 1.065, 1.38, 1.3, 1.27, 1.25, 1.24, 1.23,
            0.34, 0.38, 0.41, 0.43, 0.44, 0.45, 0.68, 0.7, 0.72, 0.73, 0.73, 0.74,
            0.95, 0.98, 1, 1, 1, 1, 1.2, 1.23, 1.25, 1.25, 1.25, 1.25,
            1.44, 1.47, 1.48, 1.48, 1.49, 1.49, 1.68, 1.71, 1.71, 1.72, 1.72, 1.73,
        };

        private static readonly double[] Sup1 =
        {
            0.165, 0.21, 0.25, 0.29, 0.31, 0.345, 0.335, 0.365, 0.39, 0.415, 0.445, 0.47,
            0.5, 0.54, 0.56, 0.56, 0.56, 0.56, 0.67, 0.67, 0.67, 0.67, 0.67, 0.67,
            0.83, 0.775, 0.775, 0.775, 0.775, 0.775, 0.99, 0.93, 0.895, 0.895, 0.895, 0.895,
            0.2, 0.23, 0.28, 0.305, 0.335, 0.36, 0.4, 0.445, 0.485, 0.5, 0.52, 0.53,
            0.6, 0.63, 0.65, 0.66, 0.665, 0.665, 0.795, 0.8, 0.8, 0.805, 0.81, 0.815,
            0.97, 0.965, 0.955, 0.955, 0.955, 0.955, 1.15, 1.135, 1.12, 1.1, 1.1, 1.105,
            0.23, 0.275, 0.3, 0.33, 0.35, 0.37, 0.415, 0.47, 0.5, 0.53, 0.545, 0.55,
            0.63, 0.67, 0.68, 0.685, 0.69, 0.69, 0.83, 0.835, 0.835, 0.84, 0.845, 0.85,
            1.03, 1.015, 1.005, 1, 1.005, 1.01, 1.25, 1.225, 1.2, 1.17, 1.165, 1.16,
            0.22, 0.28, 0.315, 0.345, 0.375, 0.39, 0.44, 0.5, 0.535, 0.56, 0.57, 0.58,
            0.67, 0.7, 0.72, 0.725, 0.74, 0.74, 0.88, 0.885, 0.895, 0.9, 0.9, 0.9,
            1.07, 1.07, 1.075, 1.075, 1.08, 1.08, 1.27, 1.26, 1.26, 1.255, 1.255, 1.255,
            0.25, 0.3, 0.33, 0.38, 0.415, 0.445, 0.5, 0.56, 0.6, 0.62, 0.635, 0.64,
            0.75, 0.78, 0.8, 0.82, 0.82, 0.825, 0.98, 0.99, 1, 1.02, 1.02, 1.02,
            1.19, 1.2, 1.2, 1.21, 1.22, 1.225, 1.38, 1.39, 1.4, 1.41, 1.42, 1.42,
            0.34, 0.38, 0.41, 0.46, 0.5, 0.54, 0.68, 0.7, 0.73, 0.77, 0.79, 0.84,
            0.95, 0.99, 1.01, 1.05, 1.08, 1.12, 1.2, 1.24, 1.29, 1.33, 1.37, 1.42,
            1.44, 1.5, 1.55, 1.61, 1.67, 1.72, 1.68, 1.76, 1.82, 1.89, 1.95, 2.02,
        };

        private static readonly double[] Sup2 =
        {
            0.415, 0.41, 0.4, 0.385, 0.37, 0.345, 0.5, 0.5, 0.495, 0.485, 0.48, 0.47,
            0.585, 0.58, 0.58, 0.575, 0.57, 0.56, 0.67, 0.67, 0.67, 0.67, 0.67, 0.67,
            0.75, 0.75, 0.755, 0.76, 0.765, 0.775, 0.83, 0.84, 0.845, 0.855, 0.87, 0.895,
            0.46, 0.455, 0.445, 0.42, 0.39, 0.36, 0.575, 0.575, 0.57, 0.56, 0.545, 0.53,
            0.695, 0.695, 0.69, 0.685, 0.68, 0.665, 0.8, 0.805, 0.805, 0.81, 0.815, 0.815,
            0.92, 0.93, 0.935, 0.945, 0.97, 0.955, 1.04, 1.045, 1.05, 1.075, 1.11, 1.105,
            0.475, 0.465, 0.45, 0.43, 0.4, 0.37, 0.6, 0.6, 0.595, 0.585, 0.575, 0.55,
            0.725, 0.73, 0.73, 0.725, 0.715, 0.69, 0.85, 0.85, 0.855, 0.865, 0.87, 0.85,
            0.97, 0.975, 0.98, 1, 1.02, 1.01, 1.11, 1.11, 1.11, 1.13, 1.18, 1.16,
            0.5, 0.49, 0.47, 0.45, 0.425, 0.39, 0.64, 0.635, 0.63, 0.62, 0.6, 0.58,
            0.77, 0.775, 0.78, 0.775, 0.765, 0.74, 0.92, 0.915, 0.92, 0.93, 0.935, 0.9,
            1.05, 1.055, 1.06, 1.08, 1.105, 1.08, 1.195, 1.2, 1.205, 1.225, 1.265, 1.255,
            0.55, 0.535, 0.525, 0.5, 0.475, 0.445, 0.72, 0.715, 0.71, 0.69, 0.67, 0.64,
            0.89, 0.89, 0.89, 0.885, 0.87, 0.825, 1.06, 1.05, 1.05, 1.06, 1.065, 1.02,
            1.215, 1.215, 1.22, 1.245, 1.27, 1.225, 1.38, 1.38, 1.395, 1.42, 1.47, 1.42,
            0.76, 0.73, 0.7, 0.65, 0.6, 0.54, 1, 1, 0.97, 0.93, 0.89, 0.84,
            1.24, 1.23, 1.23, 1.22, 1.19, 1.12, 1.5, 1.48, 1.48, 1.49, 1.47, 1.42,
            1.75, 1.72, 1.73, 1.76, 1.78, 1.72, 2, 1.97, 1.98, 2.02, 2.07, 2.02,
        };

        private static readonly double[] Transonic =
        {
            0, 0.1, 0.125, 0.14, 0.16, 0.173, 0.21, 0.175, 0.23, 0.26, 0.264, 0.28,
            0.3, 0.37, 0.34, 0.375, 0.39, 0.392, 0.4, 0.412, 0.45, 0.496, 0.504, 0.509,
            0.51, 0.518, 0.53, 0.565, 0.655, 0.625, 0.623, 0.623, 0.625, 0.627, 0.63, 0.81,
            0.735, 0.735, 0.732, 0.729, 0.725, 0.705, 0.97, 0.855, 0.845, 0.835, 0.835, 0.825,
            0.805, 1.61, 1.28, 1.26, 1.245, 1.215, 1.17, 1.035, 2.405, 1.8, 1.725, 1.705,
            1.635, 1.555, 1.28, 0, 0.09, 0.115, 0.14, 0.168, 0.2, 0.29, 0.173, 0.245,
            0.27, 0.288, 0.305, 0.32, 0.365, 0.34, 0.39, 0.405, 0.425, 0.435, 0.445, 0.49,
            0.5, 0.525, 0.53, 0.533, 0.54, 0.553, 0.585, 0.664, 0.65, 0.652, 0.654, 0.66,
            0.667, 0.685, 0.815, 0.78, 0.776, 0.776, 0.778, 0.78, 0.785, 0.97, 0.9, 0.88,
            0.88, 0.88, 0.88, 0.88, 1.61, 1.4, 1.325, 1.27, 1.28, 1.29, 1.31, 2.41,
            1.98, 1.84, 1.72, 1.745, 1.765, 1.84, 0, 0.11, 0.15, 0.199, 0.199, 0.199,
            0.199, 0.18, 0.26, 0.285, 0.31, 0.321, 0.321, 0.321, 0.35, 0.405, 0.427, 0.44,
            0.445, 0.445, 0.445, 0.5, 0.533, 0.543, 0.55, 0.55, 0.55, 0.55, 0.665, 0.663,
            0.662, 0.661, 0.66, 0.66, 0.66, 0.818, 0.793, 0.788, 0.78, 0.78, 0.78, 0.78,
            0.975, 0.923, 0.905, 0.89, 0.89, 0.89, 0.89, 1.615, 1.43, 1.38, 1.32, 1.32,
            1.32, 1.32, 2.415, 2.08, 1.96, 1.845, 1.845, 1.845, 1.845, 0, 0.12, 0.165,
            0.2, 0.2, 0.2, 0.2, 0.175, 0.275, 0.3, 0.324, 0.324, 0.324, 0.324, 0.335,
            0.417, 0.445, 0.445, 0.445, 0.445, 0.445, 0.5, 0.548, 0.548, 0.548, 0.548, 0.548,
            0.548, 0.665, 0.665, 0.665, 0.665, 0.665, 0.665, 0.665, 0.815, 0.775, 0.775, 0.775,
            0.775, 0.775, 0.775, 0.985, 0.88, 0.88, 0.88, 0.88, 0.88, 0.88, 1.63, 1.28,
            1.28, 1.28, 1.28, 1.28, 1.28, 2.435, 1.73, 1.73, 1.73, 1.73, 1.73, 1.73,
            0, 0.12, 0.135, 0.15, 0.168, 0.186, 0.24, 0.2, 0.27, 0.28, 0.284, 0.296,
            0.315, 0.375, 0.4, 0.425, 0.426, 0.43, 0.44, 0.45, 0.483, 0.6, 0.575, 0.575,
            0.575, 0.576, 0.577, 0.589, 0.795, 0.73, 0.718, 0.719, 0.72, 0.721, 0.725, 0.98,
            0.86, 0.837, 0.835, 0.83, 0.825, 0.805, 1.175, 1.02, 0.98, 0.975, 0.965, 0.955,
            0.91, 1.955, 1.59, 1.47, 1.405, 1.4, 1.39, 1.37, 2.93, 2.36, 2.16, 1.96,
            1.94, 1.91, 1.83, 0, 0.085, 0.12, 0.145, 0.186, 0.215, 0.295, 0.205, 0.27,
            0.3, 0.325, 0.348, 0.368, 0.43, 0.4, 0.449, 0.47, 0.485, 0.495, 0.51, 0.53,
            0.6, 0.61, 0.614, 0.618, 0.632, 0.649, 0.7, 0.8, 0.778, 0.77, 0.773, 0.78,
            0.794, 0.83, 0.978, 0.935, 0.915, 0.916, 0.919, 0.919, 0.919, 1.165, 1.085, 1.06,
            1.06, 1.055, 1.05, 1.045, 1.94, 1.75, 1.695, 1.645, 1.62, 1.585, 1.48, 2.905,
            2.505, 2.485, 2.45, 2.38, 2.275, 1.965, 0, 0.125, 0.175, 0.21, 0.215, 0.215,
            0.215, 0.2, 0.29, 0.32, 0.355, 0.36, 0.36, 0.36, 0.4, 0.465, 0.485, 0.505,
            0.51, 0.51, 0.51, 0.6, 0.63, 0.64, 0.648, 0.65, 0.65, 0.65, 0.8, 0.795,
            0.794, 0.793, 0.793, 0.793, 0.793, 0.98, 0.94, 0.925, 0.91, 0.91, 0.91, 0.91,
            1.175, 1.07, 1.04, 1.04, 1.04, 1.04, 1.04, 1.96, 1.61, 1.49, 1.49, 1.49,
            1.49, 1.49, 2.94, 2.24, 2, 2, 2, 2, 2, 0, 0.15, 0.2,
            0.237, 0.237, 0.237, 0.237, 0.2, 0.32, 0.37, 0.382, 0.382, 0.382, 0.382, 0.4,
            0.49, 0.523, 0.523, 0.523, 0.523, 0.523, 0.6, 0.64, 0.65, 0.65, 0.65, 0.65,
            0.65, 0.8, 0.782, 0.78, 0.78, 0.78, 0.78, 0.78, 0.98, 0.895, 0.888, 0.888,
            0.888, 0.888, 0.888, 1.175, 1.04, 1, 1, 1, 1, 1, 1.96, 1.54,
            1.42, 1.42, 1.42, 1.42, 1.42, 2.94, 1.91, 1.91, 1.91, 1.91, 1.91, 1.91,
            0, 0.12, 0.15, 0.163, 0.178, 0.195, 0.255, 0.26, 0.335, 0.35, 0.351, 0.365,
            0.385, 0.43, 0.5, 0.53, 0.535, 0.54, 0.55, 0.565, 0.61, 0.753, 0.738, 0.738,
            0.738, 0.735, 0.735, 0.725, 0.975, 0.912, 0.908, 0.904, 0.894, 0.884, 0.845, 1.22,
            1.14, 1.11, 1.08, 1.06, 1.04, 0.96, 1.46, 1.33, 1.28, 1.24, 1.21, 1.18,
            1.09, 2.42, 2.07, 1.96, 1.84, 1.785, 1.725, 1.52, 3.6, 3.18, 3.04, 2.9,
            2.48, 2.365, 2, 0, 0.095, 0.14, 0.173, 0.23, 0.278, 0.42, 0.26, 0.34,
            0.37, 0.394, 0.42, 0.455, 0.55, 0.51, 0.56, 0.585, 0.593, 0.61, 0.634, 0.705,
            0.75, 0.775, 0.78, 0.786, 0.798, 0.81, 0.85, 0.98, 0.955, 0.95, 0.95, 0.948,
            0.945, 0.935, 1.18, 1.105, 1.097, 1.094, 1.08, 1.065, 1.015, 1.385, 1.27, 1.24,
            1.23, 1.22, 1.205, 1.17, 2.15, 1.86, 1.76, 1.65, 1.64, 1.62, 1.56, 3.05,
            2.5, 2.31, 2.14, 2.115, 2.085, 2, 0, 0.15, 0.2, 0.26, 0.275, 0.275,
            0.275, 0.26, 0.37, 0.405, 0.445, 0.455, 0.455, 0.455, 0.51, 0.583, 0.605, 0.63,
            0.634, 0.634, 0.634, 0.755, 0.788, 0.8, 0.8, 0.8, 0.8, 0.8, 0.98, 0.96,
            0.95, 0.943, 0.943, 0.943, 0.943, 1.175, 1.11, 1.093, 1.064, 1.064, 1.064, 1.064,
            1.36, 1.24, 1.21, 1.163, 1.163, 1.163, 1.163, 2.07, 1.75, 1.645, 1.54, 1.54,
            1.54, 1.54, 2.91, 2.32, 2.125, 1.94, 1.94, 1.94, 1.94, 0, 0.165, 0.245,
            0.28, 0.28, 0.28, 0.28, 0.26, 0.405, 0.475, 0.475, 0.475, 0.475, 0.475, 0.51,
            0.61, 0.65, 0.65, 0.65, 0.65, 0.65, 0.755, 0.8, 0.82, 0.82, 0.82, 0.82,
            0.82, 0.98, 0.961, 0.96, 0.96, 0.96, 0.96, 0.96, 1.18, 1.08, 1.08, 1.08,
            1.08, 1.08, 1.08, 1.37, 1.25, 1.25, 1.25, 1.25, 1.25, 1.25, 2.09, 1.78,
            1.78, 1.78, 1.78, 1.78, 1.78, 2.91, 2.4, 2.4, 2.4, 2.4, 2.4, 2.4,
        };
    }
}
