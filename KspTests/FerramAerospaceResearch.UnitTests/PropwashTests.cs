using System;
using System.Collections.Generic;
using System.Linq;
using FerramAerospaceResearch.FARAeroComponents;
using UnityEngine;
using Xunit;
using Xunit.Abstractions;

namespace FerramAerospaceResearch.UnitTests
{
    /// <summary>
    /// Propwash's slipstream on a tail against NACA WR L-411 (Pass 1942, "Wind-Tunnel Study of the Effects of Propeller
    /// Operation and Flap Deflection on the Pitching Moments and Elevator Hinge Moments of a Single-Engine Pursuit-Type
    /// Airplane", NTRS 19930093682): a full-size mock-up in the Langley full-scale tunnel, its tails off, the dynamic
    /// pressure surveyed by a rake along the elevator hinge line. Table I (flaps retracted) gives the tail-span average
    /// (q/q0)av at each thrust coefficient Tc = T / (rho V^2 D^2) and thrust-axis angle alphaT.
    /// </summary>
    public class PropwashTests
    {
        private readonly ITestOutputHelper output;

        public PropwashTests(ITestOutputHelper output) => this.output = output;

        private const double Ft = 0.3048;
        // Fig. 1: propeller 10.0 ft across; its disc 8.83 + 16.19 = 25.02 ft ahead of the elevator hinge line, which is
        // 1.06 ft above the thrust line; horizontal tail 30.1 sq ft over 10.1 ft of span (mean chord 2.98 ft). The
        // hinge line at 65% of the mean chord (the quarter chord about 23.8 ft behind the disc)
        private const double D = 10.0 * Ft, Hinge = 25.02 * Ft, Height = 1.06 * Ft, Span = 10.1 * Ft, Chord = 30.1 / 10.1 * Ft;

        // Table I, flaps retracted, propeller on: alphaT (deg), Tc, (q/q0)av
        private static readonly (double alpha, double tc, double q)[] Survey =
        {
            (-2.8, 0.00, 0.91), (-2.5, 0.02, 0.92), (-1.5, 0.00, 0.90), (-1.5, 0.02, 0.96), (-0.2, 0.01, 0.85),
            (-0.2, 0.04, 0.95), (1.0, 0.08, 1.07), (3.1, 0.03, 0.91), (3.1, 0.09, 1.03), (5.0, 0.16, 1.26),
            (5.1, 0.01, 0.93), (6.8, 0.11, 1.07), (6.8, 0.18, 1.46), (8.9, 0.05, 1.00), (10.7, 0.31, 1.63),
            (14.5, 0.46, 2.01), (14.7, 0.12, 1.15),
        };

        /// <summary>
        /// The tail's mean dynamic pressure over the free stream's in FAR's slipstream (both halves of the tail, root at
        /// the plane of symmetry), the airspeed V at alphaT to the thrust axis (z forward, y up)
        /// </summary>
        private static double TailQ(double alphaDeg, double tc)
        {
            const double rho = 1.225, v = 40;
            double a = alphaDeg * Math.PI / 180;
            var velocity = new Vector3d(0, -v * Math.Sin(a), v * Math.Cos(a));
            var discs = new List<Propwash.Disc>
            {
                new Propwash.Disc { Center = Vector3.zero, Axis = Vector3.forward, Radius = (float)(D / 2), Thrust = (float)(tc * rho * v * v * D * D) },
            };
            double le = -Hinge + 0.65 * Chord, te = le - Chord, q = 0;
            foreach (double side in new[] { -1.0, 1.0 })
            {
                Vector3[] corners =
                {
                    new Vector3(0, (float)Height, (float)le), new Vector3(0, (float)Height, (float)te),
                    new Vector3((float)(side * Span / 2), (float)Height, (float)te), new Vector3((float)(side * Span / 2), (float)Height, (float)le),
                };
                q += Propwash.Apply(corners, discs, velocity, rho).sqrMagnitude / velocity.sqrMagnitude / 2;
            }
            return q;
        }

        /// <summary>
        /// The rise in the tail's dynamic pressure with thrust, (q/q0)av less its value at Tc 0 (the survey's own straight
        /// line's intercept, 0.871: the wing and fuselage's wake, which FAR does not model, takes 0.13 off; 0.79 to 0.84
        /// with the propeller removed), against FAR's rise over 1 with the same Tc and alphaT. The survey's line rises
        /// 2.49 per Tc, FAR's 2.52 (the far slipstream's 8 / pi = 2.55, the tail all but wholly in it); rms 0.048, the
        /// worst point alphaT 6.8, Tc 0.18 (0.45 against 0.59; its neighbour at Tc 0.11 is 0.08 over)
        /// </summary>
        [Fact]
        public void TailDynamicPressureRiseAsSurveyed()
        {
            // the survey's least-squares line in Tc
            double n = Survey.Length, mt = Survey.Average(s => s.tc), mq = Survey.Average(s => s.q);
            double slope = Survey.Sum(s => (s.tc - mt) * (s.q - mq)) / Survey.Sum(s => (s.tc - mt) * (s.tc - mt));
            double q0 = mq - slope * mt;
            output.WriteLine($"survey: q/q0 = {q0:F3} + {slope:F3} Tc (8/pi = {8 / Math.PI:F3})");
            double sq = 0;
            foreach ((double alpha, double tc, double q) in Survey)
            {
                double rise = q - q0, far = TailQ(alpha, tc) - 1;
                sq += (far - rise) * (far - rise);
                output.WriteLine($"alphaT {alpha,5:F1}  Tc {tc:F2}  surveyed rise {rise,6:F3}  FAR {far,6:F3}  diff {far - rise,6:F3}");
                // each point: the survey's scatter (repeat Tc 0 points 0.90 and 0.91; Tc 0.01 to 0.03: 0.85 to 0.96)
                // and up to a sixth of the rise
                Assert.InRange(far, rise - 0.08 - rise / 6, rise + 0.08 + rise / 6);
            }
            double rms = Math.Sqrt(sq / n);
            output.WriteLine($"rms {rms:F3}");
            Assert.True(rms < 0.06, $"rms {rms:F3}");
            // FAR's rise per Tc (its own line through 0) within a tenth of the survey's
            double farSlope = Survey.Sum(s => s.tc * (TailQ(s.alpha, s.tc) - 1)) / Survey.Sum(s => s.tc * s.tc);
            output.WriteLine($"FAR's slope {farSlope:F3}, the survey's {slope:F3}");
            Assert.InRange(farSlope / slope, 0.9, 1.1);
        }

        /// <summary>No thrust, no slipstream: the tail in the free stream</summary>
        [Fact]
        public void NoThrustNoRise() => Assert.Equal(1, TailQ(5, 0), 9);

        /// <summary>A tail well above the stream (twice the propeller's diameter) sees none of it</summary>
        [Fact]
        public void TailOutOfTheStream()
        {
            var discs = new List<Propwash.Disc> { new Propwash.Disc { Center = Vector3.zero, Axis = Vector3.forward, Radius = (float)(D / 2), Thrust = 5000 } };
            var velocity = new Vector3d(0, 0, 40);
            float y = (float)(2 * D), le = (float)(-Hinge + 0.65 * Chord), te = (float)(le - Chord);
            Vector3[] corners = { new Vector3(0, y, le), new Vector3(0, y, te), new Vector3((float)(Span / 2), y, te), new Vector3((float)(Span / 2), y, le) };
            Assert.Equal(1, Propwash.Apply(corners, discs, velocity, 1.225).sqrMagnitude / velocity.sqrMagnitude, 12);
        }
    }
}
