using System;
using System.Collections.Generic;
using System.Linq;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>A point flown at: Mach, altitude in the standard atmosphere (m), and the real aircraft's numbers there.</summary>
    internal sealed class FlightPoint
    {
        public string Name;
        public double Mach, AltM;
        /// <summary>The lift coefficient flown at; else the one that carries MassKg there; else the test's fixed one.</summary>
        public double CL = double.NaN, MassKg = double.NaN;
        /// <summary>The climb's throttle here (NaN: the aircraft's ClimbThrottle).</summary>
        public double Throttle = double.NaN;
        public double RefLD = double.NaN, RefRocFpm = double.NaN;
        /// <summary>The real drag coefficient at the point's CL (a published polar read at it).</summary>
        public double RefCD = double.NaN;
        /// <summary>The real aerodynamic centre here, % of the reference chord from its leading edge.</summary>
        public double RefAcPct = double.NaN;
        /// <summary>The real lift-curve slope here (per deg), the pitch surfaces held as the test holds them (not trimmed).</summary>
        public double RefCLalphaPerDeg = double.NaN;
        public string RefNote;
    }

    /// <summary>
    /// A point of a re-entry, flown at its angle of attack (not at a lift coefficient: an entry is flown on an angle
    /// schedule), and the real vehicle's lift and drag coefficients there.
    /// </summary>
    internal sealed class EntryPoint
    {
        public string Name;
        public double Mach, AltM, AoADeg, RefCL = double.NaN, RefCD = double.NaN;
        /// <summary>The real flight's CG (m from the nose), when known: a trimmed hold trims about it, not the craft's CoM</summary>
        public double CgFromNoseM = double.NaN;
        /// <summary>The flight's normal force and pitching moment slopes (per deg, about CgFromNoseM), when known: beside the
        /// trimmed holds' (slopes.csv refCNalpha, refCmAlpha)</summary>
        public double RefCNalpha = double.NaN, RefCmAlpha = double.NaN;
        /// <summary>The real pitching moment coefficient here, about the aircraft's RefCgFromNoseM (entry.csv refCm)</summary>
        public double RefCm = double.NaN;
        public string RefNote;
    }

    /// <summary>
    /// The engines held at a point at a throttle (or at the throttle that gives TargetThrustKN: a real thrust, so the fuel
    /// flow is compared at the same thrust), and the real engines' thrust (all of them, kN) and fuel flow there.
    /// </summary>
    internal sealed class EnginePoint
    {
        public string Name;
        public double Mach, AltM, AoADeg = 2, Throttle = 1, MaxThrottle = 1, TargetThrustKN = double.NaN;
        public double RefThrustKN = double.NaN, RefFuelKgH = double.NaN, RefTsfc = double.NaN;
        public string RefNote;
    }

    /// <summary>
    /// A point of a rocket's ascent, held at zero angle of attack: the real forebody axial force coefficient there (on the
    /// reference area) and the base pressure less the ambient (N/cm2) the flight measured with the engines running; the
    /// real axial force the sum of the forebody's and the base's (-BaseAreaRatio dp Sref)
    /// </summary>
    internal sealed class AscentPoint
    {
        public string Name;
        public double Mach, AltM, RefCAf, RefBaseDpNcm2 = double.NaN;
        // the base's axial force coefficient itself, where the flight data give it rather than a base pressure
        public double RefCAbase = double.NaN;
        public string RefNote;
    }

    /// <summary>A low-speed condition: a lift coefficient in a flap setting, gear up or down, and the real angle and L/D there.</summary>
    internal sealed class LowPoint
    {
        public string Name;
        public double FlapDeg, CL, RefAoADeg = double.NaN, RefLD = double.NaN;
        public bool GearDown;
        public string RefNote;
    }

    /// <summary>A published drag polar CD = CD0 + k CL^2, good below MachMax.</summary>
    internal sealed class Polar
    {
        public string Name;
        public double CD0, K, MachMax;
        public double CD(double cl) => CD0 + K * cl * cl;
    }

    /// <summary>
    /// Poll and Schumann's cruise drag model for the 737-800 without winglets (Aeronaut. J. 2025, "... Part 3", eqs 30-45,
    /// the B738's parameters from its Table 2): profile drag from skin friction, a lift-dependent term, and wave drag on a
    /// crest-critical Mach number. Its design point, L/D 17.4 at M0.758, CL 0.581, FL373.4, is Aeronaut. J. 2024 Table 2.
    /// The wave drag is fitted to about X 1.02 (M0.78 at CL 0.5) and uncalibrated past it.
    /// </summary>
    internal static class PollSchumann737
    {
        private const double S = 124.6, Span = 34.30, FuselageW = 3.76, SweepDeg = 25, Psi0 = 8.18, Mdo = 0.758, CLdo = 0.581,
                             Mtf = 0.754, J1 = 0.074, J2 = 0.870, J3 = 40;

        public static double LD(double mach, double altM, double cl)
        {
            double t = RealAircraftTests.Isa.TemperatureK(altM), p = RealAircraftTests.Isa.PressurePa(altM);
            double a = Math.Sqrt(1.4 * 287.05 * t), mu = 1.458e-6 * Math.Pow(t, 1.5) / (t + 110.4);
            double cd0 = Psi0 * 0.0269 / Math.Pow(Math.Sqrt(S) * 1.4 * p * mach / (mu * a), 0.14);   // eqs 32-34
            double cosL = Math.Cos(SweepDeg * Math.PI / 180);
            double k = 0.80 * (1 - 0.53 * cosL) * cd0 + (1.03 + 2 * Math.Pow(FuselageW / Span, 2)) / (Math.PI * Span * Span / S);  // 36-38
            double x = mach * cosL / (Mtf - 0.10 * cl / (cosL * cosL));                // eqs 40-41
            double xdo = Mdo * cosL / (Mtf - 0.10 * CLdo / (cosL * cosL));              // eq 43
            double cdw = (x > J2 ? J1 * (x - J2) * (x - J2) : 0) + (x > xdo ? J3 * Math.Pow(x - xdo, 4) : 0);   // eqs 42, 44
            return cl / (cd0 + k * cl * cl + cdw * cosL * cosL * cosL);                 // eq 45
        }
    }

    /// <summary>An aircraft's reference geometry, the conditions each regime is measured at, and its published numbers.</summary>
    internal sealed class Aircraft
    {
        public string Name, Craft;
        public int Engines;
        /// <summary>
        /// The parts whose engines are the craft's (counted against Engines and lit), by part name: null for every engine
        /// part (the RO Saturn V's Apollo LES has its own motors, never lit)
        /// </summary>
        public string EnginePart;

        public bool IsEngine(Part p) => p.Modules.OfType<ModuleEngines>().Any() && (EnginePart == null || p.partInfo.name == EnginePart);
        public double SrefM2, MacM, LengthM = double.NaN;
        /// <summary>The reference chord's leading edge is the wing's apex (Concorde's c0, the root chord), measured in flight.</summary>
        public bool ChordFromWingApex;
        /// <summary>What the craft is fuelled to weigh in the tests (kg): it flies held, so only the gear and CoM see it.</summary>
        public double TestMassKg = double.NaN;

        // low speed
        public double LowMach, LowAltM, LinearAoAMax = 8;
        public double[] LowAoAs, FlapsDeg = new double[0];
        /// <summary>Lower bounds on the real CLmax by flap setting, and the real VREF (kt) at LandingMassKg.</summary>
        public Dictionary<double, double> CLmaxAtLeast = new Dictionary<double, double>(), VrefKt = new Dictionary<double, double>();
        public double LandingMassKg = double.NaN;
        public List<LowPoint> Low = new List<LowPoint>();

        public double CLmaxFor(double flap) => CLmaxAtLeast.TryGetValue(flap, out double v) ? v : double.NaN;
        public double VrefFor(double flap) => VrefKt.TryGetValue(flap, out double v) ? v : double.NaN;

        // cruise: the drag rise is taken at CruiseCL
        public List<FlightPoint> Cruise = new List<FlightPoint>(), Supersonic = new List<FlightPoint>();
        public double CruiseCL = double.NaN;
        public List<Polar> Polars = new List<Polar>();

        // engines and the climb
        public List<EnginePoint> EnginePoints = new List<EnginePoint>();
        public List<FlightPoint> Climb = new List<FlightPoint>();
        public double ClimbThrottle = 1, RefClimbMin = double.NaN;
        public string RefClimbNote;

        // re-entry: the points of the entry, and the Mach and altitude the test starts the craft at
        public List<EntryPoint> Entry = new List<EntryPoint>();
        /// <summary>A rocket's ascent points, and its base's area over the reference area the base pressure acts on.</summary>
        public List<AscentPoint> Ascent = new List<AscentPoint>();
        public double BaseAreaRatio = double.NaN;
        public double EntryStartMach = double.NaN, EntryStartAltM = double.NaN;
        /// <summary>The real CG (m aft of the nose), the pitching moment taken about it too when the craft's is elsewhere.</summary>
        public double RefCgFromNoseM = double.NaN;
        /// <summary>The entry/flight holds trimmed (the pitch input that leaves no pitching moment about the CoM), as the data is</summary>
        public bool EntryTrimmed;
    }

    /// <summary>
    /// The real aircraft's published numbers. planecraft/sources/reference-data-737-concorde.md has each one's source,
    /// what it was measured at and how sure it is (published, derived, secondary); the notes here name the source.
    /// Altitudes are pressure altitudes in the standard atmosphere; the tests fly each at the game altitude of the same
    /// pressure (RealAircraftTests.At), so the Mach and dynamic pressure are the real point's.
    /// </summary>
    internal static class RealAircraftData
    {
        private const double Ft = 0.3048, Kt = 0.514444, G0 = 9.80665;

        private static double[] Range(double from, double to, double step) =>
            Enumerable.Range(0, (int)Math.Round((to - from) / step) + 1).Select(i => from + i * step).ToArray();

        /// <summary>A table read linearly at x (xs rising), held at its ends</summary>
        private static double Interp(double x, double[] xs, double[] ys)
        {
            if (x <= xs[0]) return ys[0];
            for (int i = 1; i < xs.Length; i++)
                if (x <= xs[i])
                    return ys[i - 1] + (x - xs[i - 1]) / (xs[i] - xs[i - 1]) * (ys[i] - ys[i - 1]);
            return ys[ys.Length - 1];
        }

        private static FlightPoint P(string name, double mach, double altFt) => new FlightPoint { Name = name, Mach = mach, AltM = altFt * Ft };

        /// <summary>The CL a weight needs at a calibrated airspeed (kt) at sea level.</summary>
        private static double LowCL(Aircraft a, double massKg, double kt) =>
            massKg * G0 / (0.5 * RealAircraftTests.Isa.DensityKgM3(0) * (kt * Kt) * (kt * Kt) * a.SrefM2);

        // ------------------------------------------------------------------------------------------ Boeing 737-800

        public static readonly Aircraft B737 = Make737(RealAircraftTests.B737);
        public static readonly Aircraft B737HL = Make737(RealAircraftTests.B737HighLift);

        private static Aircraft Make737(string craft)
        {
            // Boeing D6-58325-7 (airport planning) and EASA TCDS IM.A.120: S 124.6 m2 (Boeing's reference wing), MAC 3.96 m,
            // length 39.47 m, MLW 66,360 kg
            var a = new Aircraft
            {
                Name = "737-800", Craft = craft, Engines = 2,
                SrefM2 = 124.6, MacM = 3.96, LengthM = 39.47, TestMassKg = 65000,
                LowMach = 0.2, LowAltM = 2000 * Ft,
                LowAoAs = new[] { -2.0, 0, 2, 4, 6, 8, 10, 12, 13, 14, 15, 16, 17, 18, 20 },
                FlapsDeg = new[] { 0.0, 5, 15, 30, 40 },
                LandingMassKg = 60000,
            };
            // QRH VREF at 60 t (secondary: Boeing QRH copies); CLmax lower bounds from VREF >= 1.23 VS1g (derived)
            a.VrefKt[30] = 141.5;
            a.VrefKt[40] = 134;
            a.CLmaxAtLeast[30] = 2.2;
            a.CLmaxAtLeast[40] = 2.5;
            a.Low.Add(new LowPoint
            {
                Name = "approach F30 VREF+5 60 t", FlapDeg = 30, CL = LowCL(a, 60000, 146.5), RefAoADeg = 5.4, GearDown = true,
                RefNote = "FCTM approach body attitude 2.4 deg on a 3 deg glideslope (secondary), AoA derived",
            });
            a.Low.Add(new LowPoint
            {
                Name = "take-off F5 V2 70 t", FlapDeg = 5, CL = LowCL(a, 70000, 150), GearDown = false,
                RefNote = "FCOM V2 150 kt at 70 t, F5, sea level (secondary); lift-off attitude 8.0 deg on the runway",
            });

            // the drag rise at the cruise CL of 65 t at M0.785, FL350
            a.CruiseCL = RealAircraftTests.WeightCL(a, 65000, 0.785, 35000 * Ft);
            a.Cruise.AddRange(new[] { 0.5, 0.6, 0.7, 0.74, 0.76, 0.78, 0.785, 0.8, 0.82, 0.84, 0.86, 0.88, 0.9 }
                                  .Select(m => P($"M{m:0.###}", m, 35000)));
            // the reference from Mach 0.6 to 0.80: Poll and Schumann's model at the point's CL (above, its wave drag is
            // uncalibrated)
            foreach (FlightPoint fp in a.Cruise.Where(f => f.Mach >= 0.6 && f.Mach <= 0.8))
            {
                fp.RefLD = PollSchumann737.LD(fp.Mach, fp.AltM, a.CruiseCL);
                fp.RefNote = "Poll & Schumann 737-800 model (Part 3 eqs 30-45, no winglets)";
            }
            a.Cruise.Add(new FlightPoint
            {
                Name = "Poll design cruise", Mach = 0.758, AltM = 37340 * Ft, CL = 0.581, RefLD = 17.4,
                RefNote = "Poll & Schumann 2024 Table 2: the model's L/D at its design point (80 % MTOM, FL373.4)",
            });
            // clean polars fitted to ADS-B climbs out of Schiphol (mostly winglet aircraft), no wave drag: Sun et al.
            // 2020 Table 4, and OpenAP b738 (the same group's later re-estimate)
            a.Polars.Add(new Polar { Name = "Sun 2020", CD0 = 0.023, K = 0.044, MachMax = 0.8 });
            a.Polars.Add(new Polar { Name = "OpenAP", CD0 = 0.019, K = 0.042, MachMax = 0.8 });

            // CFM56-7B26: EASA TCDS E.004 116.99 kN take-off (sea-level static), ICAO EDB 8CM051 1.221 kg/s at 100 %
            a.EnginePoints.AddRange(new[]
            {
                new EnginePoint
                {
                    Name = "take-off (M0.1)", Mach = 0.1, AltM = 0, Throttle = 1, RefThrustKN = 2 * 116.99, RefFuelKgH = 2 * 1.221 * 3600,
                    RefTsfc = 0.369, RefNote = "EASA E.004 rating and ICAO EDB 8CM051, both static (M0)",
                },
                new EnginePoint { Name = "climb FL200 full", Mach = 0.65, AltM = 20000 * Ft, Throttle = 1 },
                new EnginePoint
                {
                    // the real drag at 65 t, M0.785 FL350 (L/D 17.4) as the thrust: 36.6 kN; TSFC from Poll's overall efficiency
                    Name = "cruise M0.785 FL350 at the real drag", Mach = 0.785, AltM = 35000 * Ft, TargetThrustKN = 65000 * G0 / 17.4 / 1000,
                    RefTsfc = 0.66, RefFuelKgH = 0.66 * (65000 * G0 / 17.4) / G0,
                    RefNote = "TSFC from Poll & Schumann's overall efficiency 0.287 (derived, indicative)",
                },
            });

            // max-climb rate of climb at 70 t, 280 KIAS / M0.76 (QRH unreliable-airspeed table, secondary)
            double[][] climb =
            {
                new[] { 1000, 3630.0 }, new[] { 10000, 3000.0 }, new[] { 20000, 2100.0 }, new[] { 30000, 1100.0 }, new[] { 35000, double.NaN },
            };
            foreach (double[] c in climb)
                a.Climb.Add(new FlightPoint
                {
                    Name = $"{c[0]:0} ft", AltM = c[0] * Ft, Mach = Math.Min(0.76, RealAircraftTests.Isa.MachFromCasKt(280, c[0] * Ft)),
                    MassKg = 70000, RefRocFpm = c[1], RefNote = "QRH max climb, 70 t (sea level 3,700 interpolated to 1,000 ft)",
                });
            a.ClimbThrottle = 1;
            a.RefClimbNote = "no published time to FL350; ADS-B averages put it near 19 min (rough)";
            return a;
        }

        // ------------------------------------------------------------------------------------------ Concorde

        public static readonly Aircraft Concorde = MakeConcorde();

        private static Aircraft MakeConcorde()
        {
            // S 358.25 m2 (gross wing, secondary), c0 27.66 m the root chord all CG and a.c. data use, length 61.66 m
            var a = new Aircraft
            {
                Name = "Concorde", Craft = RealAircraftTests.Concorde, Engines = 4,
                SrefM2 = 358.25, MacM = 27.66, ChordFromWingApex = true, LengthM = 61.66, TestMassKg = 170000,
                LowMach = 0.25, LowAltM = 2000 * Ft, LinearAoAMax = 6,
                LowAoAs = Range(-2, 26, 2),
            };
            // Cormery (NASA TM-75464) Table 4 L/D and CL by phase; BEA take-off at 185.07 t: VR 199 kt, V2 220 kt
            a.Low.Add(new LowPoint { Name = "rotation VR 185 t", CL = LowCL(a, 185070, 199), RefLD = 3.94, GearDown = true,
                                     RefNote = "Cormery take-off zero-rate-of-climb CL 0.77, L/D 3.94; BEA VR 199 kt at 185.07 t" });
            a.Low.Add(new LowPoint { Name = "second segment", CL = 0.61, RefLD = 4.97, GearDown = false,
                                     RefNote = "Cormery second segment" });
            a.Low.Add(new LowPoint { Name = "approach", CL = 0.60, RefLD = 4.35, GearDown = true, RefNote = "Cormery approach" });
            a.Low.Add(new LowPoint { Name = "Salmon 12 deg", CL = 0.50, RefAoADeg = 12, GearDown = false,
                                     RefNote = "Salmon, ONERA model with vortex lift, out of ground effect (1969 design data)" });

            // subsonic: the drag rise at Cormery's M0.93 cruise CL, and the hold
            a.CruiseCL = 0.20;
            a.Cruise.AddRange(new[] { 0.6, 0.7, 0.8, 0.85, 0.9, 0.95, 0.98, 1.0, 1.05, 1.1, 1.2, 1.3 }
                                  .Select(m => P($"M{m:0.##}", m, 29000)));
            a.Cruise.Add(new FlightPoint { Name = "M0.93 cruise", Mach = 0.93, AltM = 29000 * Ft, CL = 0.20, RefLD = 11.47,
                                           RefNote = "Cormery Table 4 subsonic cruise" });
            a.Cruise.Add(new FlightPoint { Name = "hold 250 kt FL100", Mach = RealAircraftTests.Isa.MachFromCasKt(250, 10000 * Ft),
                                           AltM = 10000 * Ft, CL = 0.28, RefLD = 9.27, RefNote = "Cormery Table 4 hold" });

            // supersonic: the aerodynamic centre along the climb (Rech & Leyman via Mason Fig 10-33, digitized, % c0) and the
            // M2 cruise L/D (Cormery: 7.14 at CL 0.125, ISA+5; 7.3 with the thrust effect)
            (double m, double ft, double mass, double ac)[] sched =
            {
                (0.5, 10000, 180000, 55.0), (0.7, 20000, 179000, 56.6), (0.9, 28000, 178000, 58.4), (1.02, 30000, 176000, 64.5),
                (1.5, 41500, 170000, 62.0), (2.0, 55000, double.NaN, 61.3),
            };
            foreach (var s in sched)
                a.Supersonic.Add(new FlightPoint
                {
                    Name = $"M{s.m:0.##} FL{s.ft / 100:0}", Mach = s.m, AltM = s.ft * Ft, MassKg = s.mass, RefAcPct = s.ac,
                    CL = double.IsNaN(s.mass) ? 0.125 : double.NaN, RefLD = s.m == 2.0 ? 7.14 : double.NaN,
                    RefNote = s.m == 2.0 ? "Cormery M2 cruise, ISA+5" : null,
                });

            // Olympus 593 Mk610 per engine (Calder & Gupta SAE 751056 via the AIAA RFP, secondary): end-of-runway take-off
            // M0.302 SL ISA+10 reheat 149.5 kN SFC 1.39; max climb M1.2 40,000 ft reheat 60.5 kN SFC 1.41; cruise M2.0
            // 53,000 ft ISA+5 dry 44.6 kN SFC 1.19. FAA TCDS E20EU (via search text): dry take-off 139.4 kN static.
            a.EnginePoints.AddRange(new[]
            {
                new EnginePoint { Name = "take-off reheat M0.3", Mach = 0.302, AltM = 0, Throttle = 1, RefThrustKN = 4 * 149.5,
                                  RefTsfc = 1.39, RefFuelKgH = 4 * 149.5e3 / G0 * 1.39, RefNote = "Calder & Gupta, ISA+10" },
                new EnginePoint { Name = "take-off dry (M0.1)", Mach = 0.1, AltM = 0, Throttle = 2.0 / 3, RefThrustKN = 4 * 139.4,
                                  RefNote = "TCDS E20EU dry take-off rating, static (secondary)" },
                new EnginePoint { Name = "max climb reheat M1.2 FL400", Mach = 1.2, AltM = 40000 * Ft, Throttle = 1, AoADeg = 3,
                                  RefThrustKN = 4 * 60.5, RefTsfc = 1.41, RefFuelKgH = 4 * 60.5e3 / G0 * 1.41, RefNote = "Calder & Gupta, ISA+5" },
                new EnginePoint { Name = "cruise M2.0 FL530 at the real thrust", Mach = 2.0, AltM = 53000 * Ft, AoADeg = 4,
                                  TargetThrustKN = 4 * 44.6, MaxThrottle = 2.0 / 3, RefTsfc = 1.19, RefFuelKgH = 4 * 44.6e3 / G0 * 1.19,
                                  RefNote = "Calder & Gupta cruise, ISA+5, dry; intake recovery 0.937-0.95" },
                // the end of a cruise: dry at full, the fuel the Cruise Control Manual gives at 110 t (17,232 kg/h: thrust
                // enough when the fuel here is at least that at the same TSFC)
                new EnginePoint { Name = "cruise M2.0 FL600 max dry (110 t)", Mach = 2.0, AltM = 60000 * Ft, AoADeg = 4,
                                  Throttle = 2.0 / 3, RefFuelKgH = 17232,
                                  RefNote = "BA Cruise Control Manual via PPRuNe (Bellerophon), 110 t, ISA-15, M2.00" },
            });

            // the climb and acceleration: EUROCONTROL's indicative rates (secondary) to FL240, M0.95 at FL280 (AAIB), reheat
            // M0.95-1.7 (Hooker), FL415 at about M1.56 27 min after take-off (AAIB, derived), then 530 KIAS to M2 (PPRuNe,
            // M2dude: reheat off at M1.7 at FL430, M2 "fractionally over FL500"): 530 kt CAS is M1.7 at 42,600 ft, M1.9 at
            // 47,800 ft, M2 at 50,300 ft
            (double ft, double m, double mass, double thr, double roc)[] climb =
            {
                (1000, RealAircraftTests.Isa.MachFromCasKt(250, 1000 * Ft), 182000, 2.0 / 3, 4000),
                (10000, RealAircraftTests.Isa.MachFromCasKt(400, 10000 * Ft), 180000, 2.0 / 3, 2000),
                (20000, RealAircraftTests.Isa.MachFromCasKt(400, 20000 * Ft), 178000, 2.0 / 3, 1500),
                (28000, 0.95, 176000, 2.0 / 3, double.NaN),
                (33000, 1.2, 174000, 1, double.NaN), (41500, 1.56, 170000, 1, double.NaN), (42600, 1.7, 167000, 1, double.NaN),
                (47800, 1.9, 164000, 2.0 / 3, double.NaN), (50300, 2.0, 162000, 2.0 / 3, double.NaN),
            };
            foreach (var c in climb)
                a.Climb.Add(new FlightPoint
                {
                    Name = $"{c.ft:0} ft M{c.m:0.##}", AltM = c.ft * Ft, Mach = c.m, MassKg = c.mass, Throttle = c.thr, RefRocFpm = c.roc,
                    RefNote = double.IsNaN(c.roc) ? null : "EUROCONTROL APD, indicative",
                });
            a.RefClimbNote = "AAIB: FL415 at ~M1.56 27 min after take-off, a subsonic cruise leg at M0.95 FL280 included";
            return a;
        }

        // ------------------------------------------------------------------------------------------ Space Shuttle orbiter

        public static readonly Aircraft Orbiter = MakeOrbiter("Orbiter", RealAircraftTests.Orbiter);

        /// <summary>
        /// The Orbiter on a stock Mk3 body TweakScaled to the Spine body's width (crafts/Space Shuttle Orbiter Mk3 FAR.craft):
        /// the same wings, fin, body flap and gear where they were; the same data
        /// </summary>
        public static readonly Aircraft OrbiterMk3 = MakeOrbiter("Orbiter Mk3", RealAircraftTests.OrbiterMk3);

        /// <summary>
        /// The Space Shuttle System mod's Orbiter (crafts/sss_orbiter.py: its one-part Orbiter, fin, elevons, body flap and
        /// OMS pods, its table-driven wing model SssShuttleModel.cs): what a player of that mod flies, against the same data
        /// </summary>
        public static readonly Aircraft OrbiterSss = MakeOrbiter("Orbiter SSS", RealAircraftTests.OrbiterSss);

        private static Aircraft MakeOrbiter(string name, string craft)
        {
            // S 2690 ft2 (249.9 m2), b 78.06 ft (23.79 m), MAC 39.56 ft (12.06 m), body length 1290.3 in (32.77 m); entry
            // weight about 90 t (STS-1 landed at 89 t); the CG 66 % of the body back (Xo 1076-1109 in, FlightGear's 21.6 m
            // from the nose)
            var a = new Aircraft
            {
                Name = name, Craft = craft, Engines = 0,
                SrefM2 = 249.9, MacM = 12.06, LengthM = 32.77, TestMassKg = 90000,
                EntryStartMach = 2, EntryStartAltM = 22000, RefCgFromNoseM = 21.6,
            };
            // The entry's lift and drag: STS-4's flight-extracted CL and CD against Mach, Compton et al., NASA CP-2283 p 499
            // Fig 11 (the flight circles, read off the scan away from the PTI maneuvers at Mach 7.5 and 12); the angle of
            // attack STS-4 flew there, Romere & Whitnah, CP-2283 p 294 Fig 2(a); the altitudes of a nominal entry. The
            // flight was trimmed (body flap and elevons deflected, speed brake about closed hypersonically); the craft holds
            // its surfaces neutral.
            const string fig11 = "STS-4 flight, NASA CP-2283 Fig 11 (Compton et al.)";
            (double m, double km, double aoa, double cl, double cd)[] schedule =
            {
                (24, 71, 40, 0.790, 0.775), (20, 67, 40.5, 0.860, 0.820), (15, 61, 41, 0.910, 0.875),
                (10, 50, 39.5, 0.870, 0.790), (8.5, 46, 34, 0.760, 0.585), (5, 36, 22.5, 0.490, 0.270),
                (3, 28, 17, 0.400, 0.220), (2.5, 25, 15, 0.400, 0.220),
            };
            foreach (var p in schedule)
                a.Entry.Add(new EntryPoint
                {
                    Name = $"M{p.m:0.#} entry", Mach = p.m, AltM = p.km * 1000, AoADeg = p.aoa, RefCL = p.cl, RefCD = p.cd,
                    RefNote = fig11,
                });
            // The sweeps: STS-4's pullup/pushover maneuvers at Mach 7.7 and 12.4, Kirsten et al., CP-2283 p 518-519 Figs 2
            // and 3: the flight normal and axial force coefficients read off the scans, turned into lift and drag (their L/D
            // within 1-3 % of Fig 1's)
            const string kirsten = "STS-4 flight, NASA CP-2283 Figs 2-3 (Kirsten et al.)";
            (double m, double km, (double aoa, double cn, double ca)[] pts)[] sweeps =
            {
                (7.7, 44, new[] { (25.0, 0.635, 0.0715), (28.0, 0.720, 0.0720), (32.0, 0.885, 0.0710) }),
                (12.4, 55, new[] { (33.0, 0.920, 0.0695), (36.0, 1.060, 0.0690), (40.0, 1.210, 0.0695), (44.0, 1.350, 0.0690) }),
            };
            foreach (var s in sweeps)
                foreach (var p in s.pts)
                {
                    double r = p.aoa * Math.PI / 180;
                    a.Entry.Add(new EntryPoint
                    {
                        Name = $"M{s.m:0.#} {p.aoa:0} deg", Mach = s.m, AltM = s.km * 1000, AoADeg = p.aoa,
                        RefCL = p.cn * Math.Cos(r) - p.ca * Math.Sin(r), RefCD = p.cn * Math.Sin(r) + p.ca * Math.Cos(r),
                        RefNote = kirsten,
                    });
                }
            return a;
        }

        // ------------------------------------------------------------------------------------------ X-15

        public static readonly Aircraft X15 = MakeX15();

        private static Aircraft MakeX15()
        {
            // S 200 ft2 (18.58 m2, the fuselage's share in), MAC 10.27 ft (3.130 m), length 50.75 ft (15.47 m); landing
            // (about burnout) 14,700 lb; CG 20 % MAC. Saltzman & Garringer, NASA TN D-3343 Table I; Yancey, TN D-2532
            var a = new Aircraft
            {
                Name = "X-15", Craft = RealAircraftTests.X15, Engines = 0,
                SrefM2 = 18.58, MacM = 3.130, LengthM = 15.47, TestMassKg = 6670,
                EntryStartMach = 0.89, EntryStartAltM = 6600, EntryTrimmed = true, RefCgFromNoseM = 9.3,
            };
            // the CG at 20 % MAC: the MAC's leading edge 8.58 m from the nose (c/4 sweep 25.64 deg, root chord 14.91 ft,
            // tip 2.98 ft, the exposed root's leading edge where FlightGear's model has it), scaled to 15.47 m: 9.3 m
            // Trimmed, power-off, speed brakes closed, lower fin on: TN D-3343 Fig 7, read by eye (+-0.3 deg, +-0.01 CL,
            // +-0.005 CD plus scatter between flights); the flights' nominal q of 500 psf sets each Mach's altitude. Below
            // M3.1 the interim configuration (LR11 engines, a 10 % smaller base, CG aft; boom-vane alpha +-0.5 deg), above
            // it the basic (ball-nose alpha +-1 deg). The points at zero lift are left out (a ratio to zero). Trimmed about
            // the flights' CG, 17 to 23 % MAC, the interim's nearer the high end, the basic's the low (TN D-3343 p 7): 22 and
            // 18 %, not the craft's CoM (36 % MAC: trimmed there the tail's download for trim fell short, the lift 0.06-0.09 high)
            const string s = "NASA TN D-3343 Fig 7 (flight, trimmed, power-off)";
            (double m, double km, (double aoa, double cl, double cd)[] pts)[] points =
            {
                (0.65, 1.9, new[] { (3.7, 0.20, 0.072), (6.6, 0.40, 0.099), (8.4, 0.50, 0.127) }),
                (0.89, 6.6, new[] { (3.7, 0.20, 0.076), (5.6, 0.40, 0.104), (9.6, 0.60, 0.163), (14.8, 0.80, 0.276) }),
                (1.9, 16.5, new[] { (4.9, 0.20, 0.095), (7.2, 0.30, 0.125), (9.7, 0.39, 0.154) }),
                (2.9, 21.9, new[] { (6.1, 0.20, 0.088), (9.5, 0.30, 0.118) }),
                (3.7, 25.0, new[] { (5.3, 0.10, 0.061), (8.8, 0.20, 0.092), (11.5, 0.30, 0.14), (14.5, 0.40, 0.198), (21.0, 0.60, 0.357) }),
                (5.3, 29.7, new[] { (5.3, 0.10, 0.049), (10.0, 0.20, 0.089), (17.4, 0.38, 0.186), (22.4, 0.53, 0.33), (24.5, 0.60, 0.40) }),
                (5.7, 30.7, new[] { (6.0, 0.10, 0.050), (11.5, 0.21, 0.096), (14.8, 0.31, 0.156), (17.7, 0.39, 0.20) }),
            };
            foreach (var p in points)
                foreach (var q in p.pts)
                    a.Entry.Add(new EntryPoint
                    {
                        Name = $"M{p.m:0.##} {q.aoa:0.#} deg", Mach = p.m, AltM = p.km * 1000, AoADeg = q.aoa, RefCL = q.cl, RefCD = q.cd,
                        CgFromNoseM = a.RefCgFromNoseM + ((p.m < 3.1 ? 22 : 18) - 20) / 100.0 * a.MacM,
                        RefNote = s,
                    });
            return a;
        }

        // ------------------------------------------------------------------------------------------ Lockheed YF-12A

        public static readonly Aircraft YF12 = MakeYF12();

        private static Aircraft MakeYF12()
        {
            // S 1605 ft2 (149.1 m2), MAC 37.7 ft (11.5 m), length 107.4 ft (32.74 m; the craft, from FlightGear's model, is
            // 32.0 m, its tail cone 4 ft short); moment reference FS 900 = 25 % MAC (Smith & Shirakata, NASA TM-4749), the
            // MAC's leading edge at FS 787: 22.86 m from the nose. Two J58s (AJE's turboFanEngine) in the nacelles, RO's shock
            // cone inlets on them
            var a = new Aircraft
            {
                Name = "YF-12A", Craft = RealAircraftTests.YF12, Engines = 2,
                SrefM2 = 149.1, MacM = 11.5, LengthM = 32.74, TestMassKg = 43100,
                EntryStartMach = 0.7, EntryStartAltM = 2400, EntryTrimmed = true, RefCgFromNoseM = 22.86,
            };
            // Trimmed 1 g flight, ventral fin on: Gilyard & Hill, NASA TM-72852 Table 1 (flight-determined derivatives; the
            // trim points' Mach, altitude, KEAS, weight, CG and nose-boom alpha), CL = W / (q S) with q from KEAS. Trimmed
            // about each flight's CG (19 to 27 % MAC; 22.86 m is 25 %), not the craft's CoM, engines at the test's throttle.
            // No measured drag: the inlet and bypass forces are the propulsion's in NASA's bookkeeping (half the M3 drag)
            const string s = "NASA TM-72852 Table 1 (flight, trimmed 1 g; CL = W/qS)";
            (double m, double altM, double aoa, double cl, double cgPct, double elevon)[] points =
            {
                (0.698, 2408, 2.5, 0.0964, 19.1, -2.6),
                (0.814, 4572, 3.2, 0.1318, 20.3, -2.4),
                (0.898, 6309, 3.2, 0.1342, 21.6, -2.8),
                (0.944, 7132, 3.3, 0.1344, 22.1, -2.9),
                (1.108, 9388, 2.1, 0.1012, 24.1, -4.6),
                (1.218, 10302, 2.1, 0.0965, 24.3, -5.2),
                (1.402, 12619, 2.5, 0.1031, 23.5, -6.3),
                (1.602, 14082, 2.9, 0.1006, 24.7, -6.2),
                (2.041, 16703, 4.4, 0.1221, 25.2, -7.0),
                (2.196, 17831, 4.3, 0.1189, 27.1, -5.6),
                (2.407, 19111, 4.2, 0.1155, 27.0, -6.2),
                (2.591, 20330, 4.2, 0.1103, 26.0, -7.1),
                (2.783, 21031, 4.4, 0.1112, 26.2, -6.8),
                (2.910, 21519, 3.9, 0.0988, 26.2, -6.7),
                (2.985, 21885, 3.9, 0.0986, 26.9, -6.1),
            };
            foreach (var p in points)
                a.Entry.Add(new EntryPoint
                {
                    Name = $"M{p.m:0.00} {p.aoa:0.#} deg", Mach = p.m, AltM = p.altM, AoADeg = p.aoa, RefCL = p.cl,
                    CgFromNoseM = a.RefCgFromNoseM + (p.cgPct - 25) / 100 * a.MacM,
                    RefNote = $"{s}; CG {p.cgPct:0.#} % MAC, elevons {p.elevon:0.#} deg",
                });
            return a;
        }

        // ------------------------------------------------------------------------------------------ Lockheed SR-71A

        public static readonly Aircraft SR71 = MakeSR71();

        private static Aircraft MakeSR71()
        {
            // The YF-12A's craft: FlightGear's SR-71 geometry (chines to the nose), the YF-12A's nacelle ventral fins its only
            // difference from an SR-71A here. S 1605 ft2, MAC 37.7 ft, moment reference 0.25 c (FS 900, 22.86 m)
            var a = new Aircraft
            {
                Name = "SR-71A", Craft = RealAircraftTests.YF12, Engines = 2,
                SrefM2 = 149.1, MacM = 11.5, LengthM = 32.74, TestMassKg = 43100,
                EntryStartMach = 0.7, EntryStartAltM = 2400, EntryTrimmed = true, RefCgFromNoseM = 22.86,
            };
            // Flight-determined angle-of-attack derivatives of the baseline SR-71A (Moes and Iliff, NASA TP-2002-210718
            // Fig 16; pEst maximum likelihood about trim, alpha 2.5-6 deg): the low-KEAS fairing (less flexed) from Mach 0.9,
            // the high-KEAS below it, read off the figure (+-0.001 CNalpha, +-0.1e-3 Cmalpha). Cmalpha about 0.25 c. No
            // trimmed CL. Altitudes and angles of the YF-12A's 400 KEAS trim points (TM-72852), FAR being rigid
            const string s = "NASA TP-2002-210718 Fig 16 (SR-71A flight, baseline)";
            (double m, double altM, double aoa, double cna, double cma)[] points =
            {
                (0.60, 2000, 2.5, 0.0414, 1.23e-3),
                (0.70, 2408, 2.5, 0.0429, 0.92e-3),
                (0.80, 4572, 3.2, 0.0449, 0.29e-3),
                (0.90, 6309, 3.2, 0.0491, -0.11e-3),
                (0.95, 7132, 3.3, 0.0491, -0.63e-3),
                (1.10, 9388, 2.1, 0.0449, -2.64e-3),
                (1.25, 10302, 2.5, 0.0425, -3.27e-3),
                (1.50, 12619, 2.9, 0.0388, -2.64e-3),
                (1.80, 15300, 3.6, 0.0353, -1.78e-3),
                (2.00, 16703, 4.3, 0.0334, -1.38e-3),
                (2.20, 17831, 4.3, 0.0319, -1.15e-3),
                (2.50, 20000, 4.2, 0.0292, -0.80e-3),
                (2.80, 21031, 4.4, 0.0268, -0.57e-3),
                (3.00, 21885, 3.9, 0.0251, -0.49e-3),
            };
            foreach (var p in points)
                a.Entry.Add(new EntryPoint
                {
                    Name = $"M{p.m:0.00} {p.aoa:0.#} deg", Mach = p.m, AltM = p.altM, AoADeg = p.aoa,
                    CgFromNoseM = a.RefCgFromNoseM, RefCNalpha = p.cna, RefCmAlpha = p.cma, RefNote = s,
                });
            return a;
        }

        // ------------------------------------------------------------------------------------------ North American XB-70A

        public static readonly Aircraft XB70 = MakeXB70(false), XB70Tips65 = MakeXB70(true);

        private static Aircraft MakeXB70(bool tips65)
        {
            // NASA TP-1514 (Daugherty, XB-70 0.03-scale model, Ames 11 ft and 9x7 ft), its numbers full scale: S 6297.8 ft2
            // (585.1 m2), c 78.53 ft (23.94 m), fuselage 183.3 ft (55.88 m); moments about 37.93 m from the nose (FS 1489,
            // 0.25 c). Six J93s (AJE's turboFanEngine, RO's WS-10 config) at the test's throttle. The tips folded 65 deg
            // above Mach 1.5 (xb70_tips.py)
            var a = new Aircraft
            {
                Name = tips65 ? "XB-70A tips 65" : "XB-70A", Craft = tips65 ? RealAircraftTests.XB70Tips65 : RealAircraftTests.XB70, Engines = 6,
                SrefM2 = 585.1, MacM = 23.94, LengthM = 55.88, TestMassKg = 150000,
                EntryStartMach = tips65 ? 1.6 : 0.6, EntryStartAltM = tips65 ? 12500 : 6000, RefCgFromNoseM = 37.93,
            };
            // TP-1514 Fig 17, the complete configuration (W1E1B2K1N2C1V1G7: canard flap and elevons 0, tips 0 to Mach 1.4 and
            // 65 deg from 1.6), read off the figure at 200 dpi (+-0.1 deg, +-0.003 CL, +-0.0005 CD, +-0.001 Cm). The drag
            // corrected to free-stream base pressure and the ducts' internal drag taken out, the moments about 0.25 c. Points
            // from CL 0.03 up. Wind tunnel Reynolds numbers (1.6 to 3 million per ft model), flown here at full scale at
            // altitudes the airplane flew those Mach numbers at
            const string s = "NASA TP-1514 Fig 17 (0.03-scale tunnel, complete configuration)";
            (double m, double km, (double aoa, double cl, double cd, double cm)[] pts)[] points = tips65
                ? new[]
                {
                    (1.60, 12.5, new[] { (2.09, 0.0541, 0.0123, 0.0075), (4.55, 0.1378, 0.0189, 0.0034), (7.04, 0.2281, 0.0338, -0.0034),
                                         (8.27, 0.2778, 0.0448, -0.0069) }),
                    (2.10, 16.0, new[] { (2.22, 0.0500, 0.0119, 0.0025), (4.55, 0.1172, 0.0174, -0.0010), (6.96, 0.1882, 0.0289, -0.0056),
                                         (9.35, 0.2607, 0.0473, -0.0104) }),
                    (2.53, 19.8, new[] { (2.07, 0.0459, 0.0112, 0.0016), (4.28, 0.1043, 0.0161, -0.0010), (6.63, 0.1665, 0.0261, -0.0049),
                                         (8.90, 0.2243, 0.0417, -0.0089) }),
                }
                : new[]
                {
                    (0.60, 6.0, new[] { (1.76, 0.0408, 0.0091, 0.0046), (2.86, 0.0854, 0.0106, 0.0031), (4.01, 0.1306, 0.0134, 0.0018),
                                        (5.19, 0.1866, 0.0193, 0.0008), (6.37, 0.2432, 0.0276, -0.0008), (7.50, 0.2911, 0.0370, -0.0019) }),
                    (0.95, 9.0, new[] { (1.85, 0.0408, 0.0117, 0.0066), (3.14, 0.1056, 0.0138, 0.0011), (4.41, 0.1655, 0.0188, -0.0045),
                                        (5.75, 0.2417, 0.0278, -0.0099), (7.14, 0.3120, 0.0396, -0.0152) }),
                    (1.20, 10.7, new[] { (1.94, 0.0434, 0.0129, 0.0106), (3.17, 0.1053, 0.0152, 0.0036), (4.45, 0.1687, 0.0208, -0.0037),
                                         (5.85, 0.2371, 0.0298, -0.0123), (7.13, 0.3011, 0.0417, -0.0206) }),
                    (1.40, 11.6, new[] { (2.02, 0.0441, 0.0124, 0.0092), (3.34, 0.1032, 0.0146, 0.0011), (4.63, 0.1559, 0.0196, -0.0060),
                                         (5.90, 0.2188, 0.0283, -0.0145), (7.22, 0.2742, 0.0392, -0.0224) }),
                };
            foreach (var p in points)
                foreach (var q in p.pts)
                    a.Entry.Add(new EntryPoint
                    {
                        Name = $"M{p.m:0.00} {q.aoa:0.#} deg", Mach = p.m, AltM = p.km * 1000, AoADeg = q.aoa,
                        RefCL = q.cl, RefCD = q.cd, RefCm = q.cm, RefNote = s,
                    });
            return a;
        }

        // ------------------------------------------------------------------------------------------ 1903 Wright Flyer

        public static readonly Aircraft Wright = MakeWright();

        private static Aircraft MakeWright()
        {
            // 510 ft2 (47.38 m2, both wings), chord 6.5 ft (1.98 m), length 21 ft (6.43 m), 750 lb with the pilot: the Wright
            // brothers' spec sheet via Selig's FDM and Deters, Broughton & Selig (AIAA 2004-0211)
            var a = new Aircraft
            {
                Name = "Wright Flyer", Craft = RealAircraftTests.Wright, Engines = 0,
                SrefM2 = 47.38, MacM = 1.98, LengthM = 6.43, TestMassKg = 340,
                EntryStartMach = 0.12, EntryStartAltM = 0,
            };
            // The full-scale replica in NASA Ames' 40 x 80 ft tunnel, props off, alpha from the skid line (Jex, Grimm, Latz &
            // Hange, AIAA 2000-0512, slide 14; read off the figure, +-0.01 CL, +-0.003 CD, +-0.2 deg): the whole airplane,
            // its canard's lift in. Tested at 25 kt (Re 1.8e6 on the chord); held here at Mach 0.12, where the lift carries
            // the craft (the coefficients barely depend on speed this slow; the skin friction does, a little). The craft's
            // wings lie level with its skids (as FlightGear's model has them, so its struts meet them): each point is held
            // at the skid angle plus their 4.07 deg effective incidence (Culick). Uncambered (B9's sections are symmetric): the
            // 1:20 camber's lift (about 0.33 of CL) is missing at every angle, so the lift slope and the drag's growth with
            // lift are the test, not CL at an angle (camber as extra incidence flew the wings 10 deg steeper, into FAR's
            // stall and high-angle drag). The wires, struts and skids (CD0 ~0.10) aren't modeled
            const string s = "NASA Ames full-scale, props off (AIAA 2000-0512 slide 14)";
            (double aoa, double cl, double cd)[] pts =
            {
                (-3.6, 0.32, 0.103), (-1.4, 0.47, 0.106), (0.8, 0.64, 0.119), (3.0, 0.775, 0.136), (5.2, 0.93, 0.162), (7.5, 1.04, 0.191),
            };
            foreach (var p in pts)
                a.Entry.Add(new EntryPoint
                {
                    Name = $"{p.aoa:0.#} deg", Mach = 0.12, AltM = 0, AoADeg = p.aoa + 4.07, RefCL = p.cl, RefCD = p.cd, RefNote = s,
                });
            return a;
        }

        // ------------------------------------------------------------------------------------------ Saturn V

        public static readonly Aircraft SaturnV = MakeSaturnV("Saturn V", RealAircraftTests.SaturnV);

        /// <summary>
        /// The Saturn V of RO parts in an RP-1 install (crafts/Saturn V RO FAR.craft: ROTanks' Katniss Saturn stages and
        /// interstages at 10.06 m, their S-IC with its fairings and fins; a ProceduralParts cone for the SLA; ROCapsules'
        /// Apollo; five ROEngines F-1s): the same data
        /// </summary>
        public static readonly Aircraft SaturnVRo = MakeSaturnV("Saturn V RO", RealAircraftTests.SaturnVRo);

        private static Aircraft MakeSaturnV(string name, string craft)
        {
            // reference: the S-IC's 10.06 m diameter (79.49 m2) as the report's; length 363 ft (110.6 m). Held as built
            // (crafts/saturn_v.py, from the SA-503 flight manual's dimensions), fuelled to 1,500 t (about its mass near max q)
            var a = new Aircraft
            {
                Name = name, Craft = craft, Engines = 5,
                SrefM2 = 79.49, MacM = 10.06, LengthM = 110.6, TestMassKg = 1500000, BaseAreaRatio = 0.798,
            };
            if (craft == RealAircraftTests.SaturnVRo)
                a.EnginePart = "ROE-F1";     // ROEngines' F-1s; not the Apollo LES's motors
            // Saturn V Aerothermodynamics Flight Evaluation Summary, AS-501 through AS-503 (Boeing D5-15796-1, 1969; NTRS
            // 20160013592): Fig 2-8 the forebody axial force coefficient against Mach (AS-502/503; predicted from wind-tunnel
            // data), Fig 2-7 the S-IC base's average pressure less the ambient against altitude (AS-503 in flight, five F-1s
            // running: suction to about 9.5 km, then the plumes' recirculation pushing on the base, +0.42 N/cm2 at 17 km),
            // and FA = CAf q Sref - 0.798 (Pb - Pinf) Sref. The points: AS-503's trajectory (Fig 2-3: Mach against time, the
            // altitude where its dynamic pressure and Mach agree in the standard atmosphere). Read off the scans: CAf +-0.01,
            // the base pressure +-0.02 N/cm2 (far-validation/figures/saturnv-fig27.json, -fig28.json draw them back on)
            const string s = "D5-15796-1 Figs 2-7 (AS-503 flight) and 2-8 (AS-502/503 forebody)";
            (double m, double km, double caf, double dp)[] points =
            {
                (0.54, 3.0, 0.150, -0.217), (0.80, 5.3, 0.206, -0.35), (1.14, 7.9, 0.536, -0.29), (1.58, 11.4, 0.495, 0.19),
                (2.11, 15.9, 0.415, 0.40), (2.69, 20.3, 0.377, 0.39), (3.31, 26.9, 0.348, 0.27), (3.96, 34.0, 0.310, 0.11),
                (4.65, 40.5, 0.250, 0.045), (5.6, 48.0, 0.205, 0.03),
            };
            foreach (var p in points)
                a.Ascent.Add(new AscentPoint { Name = $"M{p.m:0.00}", Mach = p.m, AltM = p.km * 1000, RefCAf = p.caf, RefBaseDpNcm2 = p.dp, RefNote = s });
            return a;
        }

        // ------------------------------------------------------------------------------------------ Space Shuttle

        public static readonly Aircraft Shuttle = MakeShuttle();

        private static Aircraft MakeShuttle()
        {
            // reference: the orbiter's wing area, 2690 ft2 (249.9 m2), and length 1290 in, the launch vehicle's in the
            // flight-data papers. Held as built (crafts/shuttle_stack.py, from LMSC-HEC TR D951415's drawings: the Orbiter
            // FAR craft over the ET and boosters), fuelled to 1,400 t (about the stack's mass near max q)
            var a = new Aircraft
            {
                Name = "Space Shuttle", Craft = RealAircraftTests.Shuttle, Engines = 5,
                SrefM2 = 249.9, MacM = 32.77, LengthM = 56.1, TestMassKg = 1400000,
            };
            // NASA CP-2283 (Shuttle Performance: Lessons Learned, 1983; NTRS 19840002048): p30 Fig 14, the launch vehicle's
            // forebody axial force coefficient extracted from STS-1's flight (the bases' force taken off); p73 Fig 6, its
            // base axial force coefficient from STS-2's against altitude (three SSMEs and the boosters running: drag to
            // about 14 km, the plumes pushing above). The total is their sum, as the Saturn V's. The points: Mach 0.6 to
            // 1.4 at the reference trajectory's pressures (CR-179077, NTRS 19870012425, Table 5-1), above it STS-1's
            // altitude against Mach (CP-2283 p71 Fig 2). Read off the scans: CAf +-0.015, base CA +-0.01. Left out: the
            // forebody above Mach 3.2 (the extraction rises with the falling dynamic pressure, which the paper doubts)
            const string s = "CP-2283 Figs 14 (STS-1 forebody, flight) and 6 (STS-2 base, flight)";
            (double m, double km, double caf, double cab)[] points =
            {
                (0.6, 2.81, 0.170, 0.094), (0.8, 4.76, 0.165, 0.077), (0.9, 5.81, 0.210, 0.069), (1.05, 7.48, 0.285, 0.077),
                (1.25, 9.54, 0.330, 0.060), (1.4, 10.99, 0.347, 0.037), (2.0, 16.76, 0.339, -0.015), (2.4, 19.2, 0.336, -0.027),
                (2.8, 22.25, 0.347, -0.040), (3.2, 26.82, 0.387, -0.058),
            };
            foreach (var p in points)
                a.Ascent.Add(new AscentPoint { Name = $"M{p.m:0.00}", Mach = p.m, AltM = p.km * 1000, RefCAf = p.caf, RefCAbase = p.cab, RefNote = s });
            return a;
        }

        // ------------------------------------------------------------------------------------------ F-104G

        public static readonly Aircraft F104 = MakeF104();

        private static Aircraft MakeF104()
        {
            // S 196.1 ft2 (18.22 m2), MAC 9.55 ft (2.91 m), length 54.8 ft (16.69 m); NASA TM 81237 (Axelson & Hill 1981)
            // Table 2: AR 2.46, quarter-chord sweep 18.1 deg, taper 0.38, t/c 0.034, sharp leading edge, CG 0.30-0.35 c
            var a = new Aircraft
            {
                Name = "F-104G", Craft = RealAircraftTests.F104, Engines = 1,
                SrefM2 = 18.22, MacM = 2.91, LengthM = 16.69, TestMassKg = 9000,
                LowMach = 0.3, LowAltM = 2000 * Ft, LowAoAs = Range(-2, 16, 2),
                // the MAC's leading edge 9.53 m from the nose (the craft's wing: its leading edge at the real trapezoid's
                // MAC station, 1.42 m out); CR-2144's trim points are about 7 % c (9.73 m), the craft's CoM is at 13 %
                EntryStartMach = 1.2, EntryStartAltM = 35000 * Ft, EntryTrimmed = true, RefCgFromNoseM = 9.73,
            };
            // NASA Memo 2-2-59H (Andrews & Rediess 1959) Fig 6: the YF-104A's lift-curve slope CL_alpha' in flight at 40,000 ft
            // from stabilizer pulses (the stabilizer held through the response, as the test's sweeps hold it), the faired
            // line read off the scan (+-0.002 /deg). Supersonic only; the test's subsonic points have none
            double FlightClAlpha(double m) =>
                m < 1.1 ? double.NaN : Interp(m, new[] { 1.15, 1.25, 1.35, 1.45, 1.55, 1.65, 1.75, 1.85, 1.95, 2.0 },
                                              new[] { 0.076, 0.074, 0.067, 0.063, 0.060, 0.055, 0.052, 0.050, 0.047, 0.046 });
            // TM 81237 figure 23(b): the F-104G's trimmed lift-drag polars from Lockheed LR 16097 ("F-104G Performance
            // Characteristics", 1962), read off the scan (+-0.001): CD at CL 0 and 0.1 (its M1.8 cruise CL at 36,000 ft is
            // about 0.08). The altitude is not given: flown at 35,000 ft. Zero-lift drag rises 3x from M0.9 to M1.2.
            (double m, double cd0, double cd1)[] polar =
            {
                (0.8, 0.0158, 0.0171), (0.9, 0.0170, 0.0183), (1.0, 0.0385, 0.0396), (1.2, 0.0489, 0.0520),
                (1.4, 0.0460, 0.0498), (1.8, 0.0438, 0.0476),
            };
            foreach (var p in polar)
                foreach (double cl in new[] { 0.0, 0.1 })
                    a.Supersonic.Add(new FlightPoint
                    {
                        Name = $"M{p.m:0.0} CL{cl:0.0}", Mach = p.m, AltM = 35000 * Ft, CL = cl, RefCD = cl == 0 ? p.cd0 : p.cd1,
                        RefCLalphaPerDeg = FlightClAlpha(p.m),
                        RefNote = "Lockheed LR 16097 via TM 81237 fig. 23(b), trimmed" +
                                  (p.m < 1.1 ? "" : "; CL_alpha Memo 2-2-59H fig. 6 (flight, stabilizer fixed)"),
                    });

            // Trimmed 1 g level flight, Mach 1.1 to 2: NASA CR-2144 (Heffley & Jewell 1972) Table III-2, the F-104A's flight
            // conditions from Lockheed LR-10794 (estimates with Memo 2-2-59H's flight data): 16,300 lb, CG 0.07 c, the
            // trimmed alpha (fuselage axis), CL = W / (q S) from the table's q. A published table
            const string s = "NASA CR-2144 Table III-2 (Lockheed LR-10794, trimmed 1 g; CL = W/qS)";
            (double m, double ft, double aoa, double cl)[] trims =
            {
                (1.10, 0, 1.0, 0.0464), (1.20, 35000, 3.0, 0.1653), (1.50, 45000, 3.8, 0.1700), (1.80, 55000, 4.8, 0.1906),
                (2.00, 45000, 3.0, 0.0957),
            };
            foreach (var p in trims)
                a.Entry.Add(new EntryPoint
                {
                    Name = $"M{p.m:0.00} {p.aoa:0.#} deg", Mach = p.m, AltM = p.ft * Ft, AoADeg = p.aoa, RefCL = p.cl,
                    CgFromNoseM = a.RefCgFromNoseM, RefNote = $"{s}; {p.ft:0} ft",
                });
            return a;
        }
    }
}
