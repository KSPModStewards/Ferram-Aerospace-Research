using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using ferram4;
using KspTest;
using UnityEngine;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// FAR on two real aircraft, measured where their published numbers are (RealAircraftData): the Boeing 737-800 and
    /// Concorde (crafts/real_aircraft.py: planecraft's RP-1 builds of their published planforms, the RO parts swapped for
    /// stock-instance ones; mods/FARTestAirliners: AJE's jet model set to the CFM56-7B26 and Olympus 593 Mk610 on the
    /// stock models the crafts were built with). Each test holds the craft at conditions (FarFlightProbe: placed at a
    /// Mach, altitude and angle of attack, the attitude held, FAR's force averaged) and records FAR's coefficients on the
    /// real reference area and chord beside the real aircraft's: low speed (lift curve, maximum lift, the speeds and L/D
    /// at the real take-off and approach points), cruise (L/D at the real cruise lift coefficients, the drag rise with
    /// Mach), Concorde supersonic (L/D, and the aerodynamic centre moving aft) and the engines (thrust and fuel flow at
    /// the real engines' operating points, and the climb they give with FAR's drag).
    /// Kind Measure: numbers only (each test's results folder has a summary and CSVs); bands come once they are known.
    /// The engines run above half throttle in the aerodynamic holds: FAR's intake ram drag is zero there, as a real
    /// aircraft's drag polar (thrust and drag booked with the engine running) has it.
    /// </summary>
    public static partial class RealAircraftTests
    {
        /// <summary>AJE for the engines, Kerbal Foundries for the gear, CustomProceduralParts for the Spine fuselages.</summary>
        public const string Mods = "AdvancedJetEngine;KerbalFoundriesContinued;CustomProceduralParts;" +
                                   @"..\FerramAerospaceResearch.KspTests.Run\mods\FARTestAirliners";

        private const string Requires = "AJE";
        public const string B737 = "Boeing 737-800 FAR", B737HighLift = "Boeing 737-800 HL FAR", Concorde = "Concorde FAR", F104 = "F-104G FAR",
                            Orbiter = "Space Shuttle Orbiter FAR", OrbiterMk3 = "Space Shuttle Orbiter Mk3 FAR",
                            OrbiterSss = "Space Shuttle Orbiter SSS FAR", X15 = "X-15 FAR",
                            Wright = "Wright Flyer FAR", YF12 = "YF-12A FAR", SaturnV = "Saturn V FAR", SaturnVRo = "Saturn V RO FAR",
                            Shuttle = "Space Shuttle FAR", XB70 = "XB-70A FAR", XB70Tips65 = "XB-70A FAR Tips65";
        private const double G0 = 9.80665, Kt = 0.514444, Ft = 0.3048, Fpm = Ft / 60;
        private static double AeroThrottle = 0.6;   // the aeroThrottle parameter, set in Start
        private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

        private static string F(double v, string fmt = "G5") => double.IsNaN(v) || double.IsInfinity(v) ? "n/a" : v.ToString(fmt, Inv);

        /// <summary>A value beside the real one: "v (real r, xv/r)", or v alone without a real one.</summary>
        private static string Vs(double v, double reference, string fmt = "F3") =>
            double.IsNaN(reference) ? F(v, fmt) : $"{F(v, fmt)} (real {F(reference, "G4")}, x{F(v / reference, "F2")})";

        /// <summary>The normal and axial force coefficients (body axes) from lift and drag at an angle of attack</summary>
        private static double BodyN(double cl, double cd, double aoaDeg) =>
            cl * Math.Cos(aoaDeg * Math.PI / 180) + cd * Math.Sin(aoaDeg * Math.PI / 180);

        private static double BodyA(double cl, double cd, double aoaDeg) =>
            cd * Math.Cos(aoaDeg * Math.PI / 180) - cl * Math.Sin(aoaDeg * Math.PI / 180);

        // ------------------------------------------------------------------------------------------ the atmosphere

        /// <summary>
        /// A real point (Mach, altitude in the standard atmosphere) as a condition in the game's: at the same Mach where
        /// the home body's pressure is the standard atmosphere's at that altitude, so the dynamic pressure (0.7 p M^2),
        /// and with it the lift a weight needs, is the real point's. The temperature (so the speed, Reynolds number and
        /// the engines' inlet temperature) is the game's there, recorded beside. The game's Mach comes out off the one
        /// placed at (the air at the placement's latitude is warmer than the altitude's curve), so each altitude keeps a
        /// factor on the Mach asked for, learned from the holds there.
        /// </summary>
        private static FarFlightProbe.Condition At(double mach, double realAltM, double aoa, string name = null) =>
            Far.At(mach * MachScale(realAltM), GameAltitude(realAltM), aoa, name ?? $"M{mach} {realAltM / 1000:0.#} km {aoa} deg");

        private static readonly Dictionary<double, double> gameAlt = new Dictionary<double, double>(), machScale = new Dictionary<double, double>();

        private static double MachScale(double realAltM) => machScale.TryGetValue(realAltM, out double k) ? k : 1;

        /// <summary>
        /// The home body's altitude (m) whose pressure is the standard atmosphere's at realAltM, 600 m at least (the
        /// placement keeps 500 m above the terrain): a lower real point is flown there, its coefficients the same, the
        /// engines' thrust and fuel flow corrected to its pressure (PressureRatio).
        /// </summary>
        internal static double GameAltitude(double realAltM)
        {
            if (gameAlt.TryGetValue(realAltM, out double h)) return h;
            CelestialBody b = FlightGlobals.GetHomeBody();
            double target = Isa.PressurePa(realAltM) / 1000, lo = 0, hi = b.atmosphereDepth;   // GetPressure is kPa
            for (int i = 0; i < 60; ++i)
            {
                double mid = 0.5 * (lo + hi);
                if (b.GetPressure(mid) > target) lo = mid; else hi = mid;
            }
            return gameAlt[realAltM] = Math.Max(MinGameAltM, 0.5 * (lo + hi));
        }

        private const double MinGameAltM = 600;

        /// <summary>The real point's pressure over the game's where it is flown: 1 unless flown higher than it is.</summary>
        private static double PressureRatio(double realAltM) =>
            Isa.PressurePa(realAltM) / (FlightGlobals.GetHomeBody().GetPressure(GameAltitude(realAltM)) * 1000);

        /// <summary>The CL that carries a weight at a real point: q = 0.7 p M^2 with the standard atmosphere's p.</summary>
        internal static double WeightCL(Aircraft a, double massKg, double mach, double realAltM) =>
            massKg * G0 / (0.7 * Isa.PressurePa(realAltM) * mach * mach * a.SrefM2);

        /// <summary>The 1976 standard atmosphere to 84.85 km (geopotential altitude).</summary>
        internal static class Isa
        {
            private const double P0 = 101325, T0 = 288.15, Gm = 9.80665 * 0.0289644 / 8.31446;

            // its layers: base altitude (m), lapse rate (K/m); the base temperatures and pressures follow
            private static readonly double[] Hb = { 0, 11000, 20000, 32000, 47000, 51000, 71000 };
            private static readonly double[] Lb = { -0.0065, 0, 0.001, 0.0028, 0, -0.0028, -0.002 };
            private static readonly double[] Tb = new double[7], Pb = new double[7];

            static Isa()
            {
                Tb[0] = T0;
                Pb[0] = P0;
                for (int i = 1; i < Hb.Length; ++i)
                {
                    Tb[i] = Tb[i - 1] + Lb[i - 1] * (Hb[i] - Hb[i - 1]);
                    Pb[i] = LayerPressure(i - 1, Hb[i]);
                }
            }

            private static int Layer(double h)
            {
                int i = Hb.Length - 1;
                while (i > 0 && h < Hb[i]) --i;
                return i;
            }

            private static double LayerPressure(int i, double h) =>
                Lb[i] == 0 ? Pb[i] * Math.Exp(-Gm * (h - Hb[i]) / Tb[i]) : Pb[i] * Math.Pow(1 + Lb[i] * (h - Hb[i]) / Tb[i], -Gm / Lb[i]);

            public static double TemperatureK(double h)
            {
                int i = Layer(h);
                return Tb[i] + Lb[i] * (h - Hb[i]);
            }

            public static double PressurePa(double h) => LayerPressure(Layer(h), h);

            /// <summary>
            /// The calibrated airspeed (km/h) of a Mach at a static pressure p (Pa): the pitot's impact pressure (the
            /// Rayleigh pitot formula above Mach 1) read at sea level, as an airspeed indicator reads it.
            /// </summary>
            public static double CasKmh(double mach, double p)
            {
                double m2 = mach * mach;
                double p0OverP = mach <= 1 ? Math.Pow(1 + 0.2 * m2, 3.5) : Math.Pow(1.2 * m2, 3.5) * Math.Pow(6 / (7 * m2 - 1), 2.5);
                double qc = p * (p0OverP - 1);
                return SpeedOfSound(0) * Math.Sqrt(5 * (Math.Pow(qc / P0 + 1, 2 / 7.0) - 1)) * 3.6;   // impact pressure below sea level's sonic
            }

            /// <summary>The altitude (m) whose pressure is p (Pa): the pressure altitude, 0 to 32 km.</summary>
            public static double PressureAltitude(double p)
            {
                double lo = 0, hi = 32000;
                for (int i = 0; i < 50; ++i)
                {
                    double mid = 0.5 * (lo + hi);
                    if (PressurePa(mid) > p) lo = mid; else hi = mid;
                }
                return 0.5 * (lo + hi);
            }

            public static double DensityKgM3(double h) => PressurePa(h) / (287.053 * TemperatureK(h));
            public static double SpeedOfSound(double h) => Math.Sqrt(1.4 * 287.053 * TemperatureK(h));

            /// <summary>The Mach of a calibrated airspeed (kt) at an altitude, subsonic.</summary>
            public static double MachFromCasKt(double kt, double h)
            {
                double vc = kt * Kt / SpeedOfSound(0);
                double qc = P0 * (Math.Pow(1 + 0.2 * vc * vc, 3.5) - 1);
                return Math.Sqrt(5 * (Math.Pow(qc / PressurePa(h) + 1, 2 / 7.0) - 1));
            }
        }

        // ------------------------------------------------------------------------------------------ holding a point

        /// <summary>FAR's aero force held at a condition, averaged; coefficients on the aircraft's real reference.</summary>
        internal sealed class Point
        {
            public string Name;
            public double Mach, AltM, AoADeg, QkPa, Rho, Speed, Lift, Drag, Pitch;
            public double CL, CD, CN, CmCoM;
            public double AoASd, PitchRateDegS, PitchRateSd, DragSdKN;   // the hold's steadiness over its frames
            public int Frames;
            // the last frame's normal force (kN, craft up) and pitching moment about the CoM (kN m, nose up +) of the unshielded
            // wing panels and of the control surfaces; the body model's the vessel's less these
            public double PanelsN, PanelsM, ControlsN, ControlsM;
            // a predicted point's wing models (panels and controls) as the prediction had them: their lift and drag (kN)
            // and each one's load; null for a flown point
            public double WingLift = double.NaN, WingDrag = double.NaN;
            public List<PanelLoad> Loads;

            public double Normal => Lift * Math.Cos(AoADeg * Mathf.Deg2Rad) + Drag * Math.Sin(AoADeg * Mathf.Deg2Rad);

            public string Csv() => string.Join(",", Name, F(Mach, "F4"), F(AltM, "F0"), F(AoADeg, "F3"), F(QkPa, "F4"),
                                               F(Rho, "G6"), F(Speed, "F2"), F(Lift, "G6"), F(Drag, "G6"), F(Pitch, "G6"),
                                               F(CL, "F5"), F(CD, "F6"), F(CN, "F5"), F(CmCoM, "F5"), Frames,
                                               F(AoASd, "G4"), F(PitchRateDegS, "G4"), F(PitchRateSd, "G4"), F(DragSdKN, "G4"));

            public const string CsvHead = "name,mach,gameAltM,aoaDeg,qkPa,rho,speedMs,liftKN,dragKN,pitchKNm,CL,CD,CN,CmCoM,frames," +
                                          "aoaSd,pitchRateDegS,pitchRateSd,dragSdKN";
        }

        /// <summary>
        /// One wing model's load in a prediction: its force (kN, the capture's frame), lift and drag along the predicted
        /// velocity, normal force (craft up) and pitching moment about the CoM (kN m, nose up +, at the aerodynamic
        /// centre the prediction put it).
        /// </summary>
        internal sealed class PanelLoad
        {
            public FARWingAerodynamicModel W;
            public Vector3 F;
            public double Lift, Drag, N, M;
        }

        /// <summary>
        /// Lengths along the craft's axis, measured once in flight: its CoM from the nose, its length, and for an aircraft
        /// whose reference chord starts at the wing's apex, that apex from the nose (else NaN).
        /// </summary>
        internal sealed class Frame
        {
            public double CoMFromNose, Length, RefLeFromNose = double.NaN;

            public static Frame Of(Vessel v, Aircraft a)
            {
                Vector3 n = v.ReferenceTransform.up, com = v.CoM;
                List<double> Along(IEnumerable<Part> parts) =>
                    parts.SelectMany(p => p.FindModelComponents<MeshFilter>())
                         .Where(mf => mf.GetComponent<Renderer>() is Renderer r && r.enabled)
                         .SelectMany(Far.MeshPoints).Select(w => (double)Vector3.Dot(w - com, n)).ToList();
                List<double> all = Along(v.parts);
                if (all.Count == 0) throw new UITestFailure("the craft has no drawn mesh to measure");
                var f = new Frame { CoMFromNose = all.Max(), Length = all.Max() - all.Min() };
                if (a.ChordFromWingApex)
                {
                    List<double> wing = Along(v.parts.Where(p => p.Modules.OfType<FARWingAerodynamicModel>().Any() &&
                                                                 !p.Modules.OfType<FARControllableSurface>().Any()));
                    if (wing.Count > 0) f.RefLeFromNose = f.CoMFromNose - wing.Max();
                }
                return f;
            }

            /// <summary>A point aft of the CoM as % of the reference chord from its leading edge (NaN without one).</summary>
            public double PercentChord(Aircraft a, double aftOfCoM) => 100 * (CoMFromNose + aftOfCoM - RefLeFromNose) / a.MacM;
        }

        /// <summary>
        /// Holds the vessel at a real point and averages FAR's force; a hold more than 0.4% off the Mach is flown again.
        /// settle frames before measuring; with minSettle, fewer once the pitch surfaces have stopped moving (FAR moves
        /// them at a limited rate: a hold measured while they still travelled read another moment for the same input).
        /// </summary>
        private static IEnumerator Hold(Aircraft a, string name, double mach, double altM, double aoa, Point into, int settle = 25,
                                        int frames = 50, int minSettle = -1, bool fly = false)
        {
            if (predictOnly && !fly)
            {
                yield return PredictHold(a, name, mach, altM, aoa, into, settle + frames);
                yield break;
            }
            FarFlightProbe.Condition c = null;
            var samples = new List<FarFlightProbe.Sample>();
            var rates = new List<double>();
            for (int attempt = 0; attempt < 2; ++attempt)
            {
                c = At(mach, altM, aoa, name);
                yield return FarFlightProbe.Place(c);
                FarFlightProbe.SetEngineThrottle(FlightGlobals.ActiveVessel, AeroThrottle);
                samples.Clear();
                rates.Clear();
                flex?.Begin(c.ToString());
                int settleNow = settle, still = 0;
                double lastDefl = double.NaN;
                for (int i = 0; i < settleNow + frames; ++i)   // a frame at a time, the wings' flex taken each frame
                {
                    int before = samples.Count;
                    yield return FarFlightProbe.Hold(c, 0, 1, samples, predict: predictHolds);
                    if (i < settleNow) samples.RemoveRange(before, samples.Count - before);
                    flex?.Frame(FlightGlobals.ActiveVessel, i, i < settleNow);
                    if (minSettle >= 0 && i < settleNow)
                    {
                        // the pitch surfaces still for 5 frames (0.02 deg a frame or less): settled
                        double defl = PitchSurfaceDeflection();
                        still = double.IsNaN(defl) || Math.Abs(defl - lastDefl) < 0.02 ? still + 1 : 0;
                        lastDefl = defl;
                        if (i + 1 >= minSettle && still >= 5)
                            settleNow = i + 1;
                    }
                    Vessel hv = FlightGlobals.ActiveVessel;
                    if (i >= settle && hv.rootPart.Rigidbody != null)
                        rates.Add(Vector3.Dot(hv.rootPart.Rigidbody.angularVelocity, Flight.PitchUpAxis(hv)) * Mathf.Rad2Deg);
                }
                flex?.End();
                Intact(c.ToString());
                if (samples.Count < frames / 2) throw new UITestFailure($"{c}: {samples.Count} frames measured");
                double off = mach / samples.Average(s => s.Mach);
                machScale[altM] = MachScale(altM) * off;
                if (Math.Abs(off - 1) < 0.004) break;
            }
            foreach (FarFlightProbe.Sample s in samples)
                if (s.Flight.Any(x => double.IsNaN(x) || double.IsInfinity(x)) || s.QkPa <= 0)
                    throw new UITestFailure($"{c}: FAR's force is not finite (drag {s.Flight[0]}, lift {s.Flight[1]}, q {s.QkPa})");
            into.Name = name;
            into.Frames = samples.Count;
            into.Mach = samples.Average(s => s.Mach);
            into.AltM = samples.Average(s => s.AltM);
            into.AoADeg = samples.Average(s => s.AoADeg);
            into.QkPa = samples.Average(s => s.QkPa);
            into.Rho = samples.Average(s => s.RhoFlight);
            into.Speed = samples.Average(s => s.Airspeed);
            into.Drag = samples.Average(s => s.Flight[0]);
            into.Lift = samples.Average(s => s.Flight[1]);
            into.Pitch = samples.Average(s => s.Flight[3]);
            double Sd(IEnumerable<double> xs)
            {
                List<double> l = xs.ToList();
                double m = l.Average();
                return Math.Sqrt(l.Sum(x => (x - m) * (x - m)) / l.Count);
            }
            into.AoASd = Sd(samples.Select(s => s.AoADeg));
            into.DragSdKN = Sd(samples.Select(s => s.Flight[0]));
            if (rates.Count > 0)
            {
                into.PitchRateDegS = rates.Average();
                into.PitchRateSd = Sd(rates);
            }
            double qs = into.QkPa * a.SrefM2;
            into.CL = into.Lift / qs;
            into.CD = into.Drag / qs;
            into.CN = into.Normal / qs;
            into.CmCoM = into.Pitch / (qs * a.MacM);
            Vessel pv = FlightGlobals.ActiveVessel;
            Vector3 upV = -pv.ReferenceTransform.forward, fwdV = pv.ReferenceTransform.up;
            into.PanelsN = into.PanelsM = into.ControlsN = into.ControlsM = 0;   // a point held again (a trim's) starts over
            foreach (FARWingAerodynamicModel w in pv.parts.SelectMany(q => q.Modules.OfType<FARWingAerodynamicModel>()).Where(w => !w.isShielded))
            {
                double n = Vector3.Dot(w.worldSpaceForce, upV), m = n * Vector3.Dot((Vector3)w.GetAerodynamicCenter() - pv.CoM, fwdV);
                if (w is FARControllableSurface) { into.ControlsN += n; into.ControlsM += m; }
                else { into.PanelsN += n; into.PanelsM += m; }
            }
            HoldDiag(a, into, samples);
            if (predictHolds)
                PredictDiag(a, into, samples);
        }

        // param predictOnly (default on; off with predict=1, which compares the two): a hold is FAR's prediction for the
        // point instead of a flight (PredictHold); predictOnly=0 flies them. The holds that measure the flight itself
        // (per-part forces, the elevons' panels, engines, idling) still fly
        private static bool predictOnly;

        /// <summary>
        /// The point from FAR's prediction API instead of a flight, from a snapshot of the craft: one evaluation at the
        /// condition's Mach (the prediction's own speed of sound), angle of attack and place, the control surfaces
        /// deflected for the stick's inputs. The snapshot is kept while the craft's configuration is (the same vessel,
        /// voxels and flaps), so every point of a test reads the same captured craft: captures differ by the live craft's
        /// flex (Cm 5e-4 apart on the X-15, enough to send a trim search astray). The live craft flies only when there is
        /// something to settle: placed at the condition and held until its surfaces (flaps, the inputs' controls) stop
        /// moving and its voxels are current - before the first capture and after a change of configuration. The pitch
        /// surfaces' deflection is the prediction's too (PredictedPitchDeflection).
        /// </summary>
        private static IEnumerator PredictHold(Aircraft a, string name, double mach, double altM, double aoa, Point into, int maxFrames)
        {
            FarFlightProbe.Condition c = Far.At(mach, GameAltitude(altM), aoa, name);
            Vessel v = FlightGlobals.ActiveVessel;
            Vector3 inputs = new Vector3(Ctrl.Pitch ?? 0, Ctrl.Yaw ?? 0, Ctrl.Roll ?? 0);
            bool sameCraft = predSnap != null && predVessel == v && predSnap.IsCurrent && FlapSignature(v) == predFlaps;
            int held = 0;
            if (!sameCraft)
            {
                yield return FarFlightProbe.Place(c);
                FarFlightProbe.SetEngineThrottle(FlightGlobals.ActiveVessel, AeroThrottle);
                var discard = new List<FarFlightProbe.Sample>();
                double last = double.NaN;
                int still = 0;
                for (; held < Math.Max(maxFrames, 10); ++held)
                {
                    Vessel hv = FlightGlobals.ActiveVessel;
                    double defl = hv.parts.SelectMany(q => q.Modules.OfType<FARControllableSurface>())
                                    .Sum(s => Math.Abs(Num(s, "AoAcurrentControl")) + Math.Abs(Num(s, "AoAcurrentFlap")));
                    still = Math.Abs(defl - last) < 0.01 ? still + 1 : 0;
                    last = defl;
                    FARAeroComponents.FARVesselAero va = hv.GetComponent<FARAeroComponents.FARVesselAero>();
                    if (held >= 3 && still >= 3 && va != null && va.HasValidVoxelizationCurrently())
                        break;
                    yield return FarFlightProbe.Hold(c, 0, 1, discard, predict: false);
                }
                Intact(c.ToString());
                v = FlightGlobals.ActiveVessel;
                if (!(predSnap != null && predVessel == v && predSnap.IsCurrent && FlapSignature(v) == predFlaps))
                {
                    predSnap = FARAPI.CaptureVesselSnapshot(v);
                    if (predSnap == null) throw new UITestFailure($"{c}: FAR gave no snapshot of the vessel");
                    predVessel = v;
                    predFlaps = FlapSignature(v);
                    predNose = v.ReferenceTransform.up;
                    predRoof = -v.ReferenceTransform.forward;
                    predPitchAxis = Flight.PitchUpAxis(v);
                    ++predCaptures;
                }
            }
            Predict(a, c, into, inputs.x, inputs.y, inputs.z);
            // the holddiag row a flight writes (its sweeps are read from it), from the prediction: the live craft's
            // states (controls, SAS, the multipliers) n/a
            double qs = into.QkPa * a.SrefM2, wCL = into.WingLift / qs, wCD = into.WingDrag / qs;
            holdDiag.Add(string.Join(",", new object[]
            {
                into.Name, into.Mach, into.AoADeg, into.CL, into.CD, wCL, wCD, into.CL - wCL, into.CD - wCD, double.NaN, double.NaN, double.NaN,
                double.NaN, double.NaN, (double)inputs.x, double.NaN, "n/a", "n/a", double.NaN, double.NaN, double.NaN, double.NaN,
            }.Select(o => o is double d ? F(d, "G6") : Convert.ToString(o, Inv))));
            into.Frames = held;
            predFrames += held;
            ++predPoints;
        }

        /// <summary>The kept snapshot predicted at a condition and stick inputs into a point, coefficients as a hold's.</summary>
        private static void Predict(Aircraft a, FarFlightProbe.Condition c, Point into, float pitch, float yaw, float roll)
        {
            var lla = new Vector3d(c.Lat, c.Lon, c.AltM);
            double ut = Planetarium.GetUniversalTime();
            FerramAerospaceResearch.GasProperties gas = FerramAerospaceResearch.FARAtmosphere.GetPredictionGasProperties(predVessel.mainBody, lla, ut);
            double speed = c.Mach * gas.SpeedOfSound, ar = c.AoADeg * Math.PI / 180;
            Vector3 velN = ((float)Math.Cos(ar) * predNose - (float)Math.Sin(ar) * predRoof).normalized;   // AoA +: the air from below
            bool capture = FarSectionCapture.EnsurePatched();
            if (capture) FarSectionCapture.Arm();
            bool ok;
            Vector3 f, t;
            try { ok = FARAPI.CalculateSnapshotAeroForcesWithControlsAt(predSnap, out f, out t, velN * (float)speed, lla, ut, pitch, yaw, roll); }
            finally { if (capture) FarSectionCapture.Disarm(); }
            if (!ok)
                throw new UITestFailure($"{c}: the prediction failed");
            if (float.IsNaN(f.x) || float.IsInfinity(f.x) || float.IsNaN(t.x))
                throw new UITestFailure($"{c}: FAR's predicted force is not finite ({f}, {t})");
            Vector3 liftDir = Vector3.ProjectOnPlane(predRoof, velN).normalized;
            into.Name = c.Name;
            into.Mach = c.Mach;
            into.AltM = c.AltM;
            into.AoADeg = c.AoADeg;
            into.Rho = gas.Density;
            into.Speed = speed;
            predSpeed = speed;
            predRho = gas.Density;
            into.QkPa = 0.0005 * gas.Density * speed * speed;
            into.Drag = -Vector3.Dot(f, velN);
            into.Lift = Vector3.Dot(f, liftDir);
            into.Pitch = Vector3.Dot(t, predPitchAxis);
            into.AoASd = into.DragSdKN = 0;
            into.PitchRateDegS = into.PitchRateSd = double.NaN;
            double qs = into.QkPa * a.SrefM2;
            into.CL = into.Lift / qs;
            into.CD = into.Drag / qs;
            into.CN = into.Normal / qs;
            into.CmCoM = into.Pitch / (qs * a.MacM);
            into.PanelsN = into.PanelsM = into.ControlsN = into.ControlsM = double.NaN;
            into.WingLift = into.WingDrag = double.NaN;
            into.Loads = null;
            if (!capture) return;
            // the wings' split from the capture: each wing's force and its torque about the CoM, from the change it made to
            // the prediction's centre query (its force at the aerodynamic centre the prediction gave it)
            Vector3d com = predSnap.CenterOfMass;
            into.Loads = new List<PanelLoad>();
            into.PanelsN = into.PanelsM = into.ControlsN = into.ControlsM = into.WingLift = into.WingDrag = 0;
            Vector3d sum = Vector3d.zero;
            foreach (var kv in FarSectionCapture.Wings)
            {
                if (!(kv.Key is FARWingAerodynamicModel w)) continue;
                Vector3d tw = FarSectionCapture.WingTorques.TryGetValue(kv.Key, out Vector3d tq) ? tq : Vector3d.zero;
                Vector3 fw = kv.Value.force;
                var load = new PanelLoad
                {
                    W = w, F = fw, Lift = Vector3.Dot(fw, liftDir), Drag = -Vector3.Dot(fw, velN), N = Vector3.Dot(fw, predRoof),
                    M = Vector3d.Dot(tw - Vector3d.Cross(com, kv.Value.force), (Vector3d)predPitchAxis),
                };
                into.Loads.Add(load);
                sum += kv.Value.force;
                into.WingLift += load.Lift;
                into.WingDrag += load.Drag;
                if (w is FARControllableSurface) { into.ControlsN += load.N; into.ControlsM += load.M; }
                else { into.PanelsN += load.N; into.PanelsM += load.M; }
            }
            foreach (FarSectionCapture.PartForce pf in FarSectionCapture.Parts.Values)
                sum += pf.Force;
            // the captured pieces should add up to the prediction (a wing called twice for the sum would not)
            if ((sum - (Vector3d)f).magnitude > 1e-3 * Math.Max(1, f.magnitude) && !predSplitWarned)
            {
                predSplitWarned = true;
                Log.Warn($"{c}: the captured wings and sections give {sum.magnitude:F2} kN, the prediction {f.magnitude:F2} kN: the split is off");
            }
        }

        private static bool predSplitWarned;

        /// <summary>
        /// The flaps' and spoilers' commanded deflections: a change is a new configuration to capture. The flap setting
        /// (level x max deflection) as well as the desired deflection: SetDeflection sets the level at once, but FAR moves
        /// the desired deflection only in the next physics frame, and a prediction from the kept snapshot runs none (the
        /// 737's flaps 5-30 were predicted clean).
        /// </summary>
        private static double FlapSignature(Vessel v) =>
            v.parts.SelectMany(q => q.Modules.OfType<FARControllableSurface>())
             .Sum(s => Math.Abs(Num(s, "AoAdesiredFlap")) + (s.isFlap ? Math.Abs(s.maxdeflectFlap * s.flapDeflectionLevel) : 0)
                       + (s.isSpoiler && s.brake ? 1 : 0));

        private static FARVesselSnapshot predSnap;
        private static Vessel predVessel;
        private static double predFlaps;
        private static Vector3 predNose, predRoof, predPitchAxis;
        private static double predSpeed, predRho;
        private static int predCaptures, predPoints, predFrames;

        /// <summary>
        /// HoldTrimmed by prediction: the pitch input that zeroes the predicted Cm about the trim point, solved on the kept
        /// snapshot by the secant (no frames, the same captured craft at every input), then held at it as a point.
        /// </summary>
        private static IEnumerator PredictTrimmed(Aircraft a, string name, double mach, double altM, double aoa, Point into, double[] trim, double refDx)
        {
            Ctrl.Set(pitch: (float)lastTrimInput);
            yield return PredictHold(a, name, mach, altM, aoa, into, 75);
            FarFlightProbe.Condition c = Far.At(mach, GameAltitude(altM), aoa, name);
            double Cm(double u)
            {
                Predict(a, c, into, (float)u, 0, 0);
                return into.CmCoM + into.CN * refDx;
            }
            double u0 = lastTrimInput, cm0 = Cm(u0), u1 = Clamp1(u0 + (cm0 < 0 ? 0.2 : -0.2)), cm1 = Cm(u1);
            int i = 0;
            for (; i < 30 && Math.Abs(cm1) > 1e-5 && Math.Abs(cm1 - cm0) > 1e-9; ++i)
            {
                double un = Clamp1(u1 - cm1 * (u1 - u0) / (cm1 - cm0));
                u0 = u1; cm0 = cm1; u1 = un; cm1 = Cm(u1);
                if (u1 == u0) break;   // pinned at a stop
            }
            trimLog.Add(string.Join(",", name, i, F(u1, "F4"), F(aoa, "F3"), F(into.CmCoM, "F5"), F(cm1, "F5"), F(into.CL, "F4"),
                                    F(into.CD, "F5"), "", "predicted"));
            Ctrl.Set(pitch: (float)u1);
            yield return PredictHold(a, name, mach, altM, aoa, into, 75);
            lastTrimInput = u1;
            trim[0] = u1;
            trim[1] = PitchSurfaceDeflection();
            Ctrl.Set(pitch: 0);
        }

        // param predict=1: every hold's frames also asked of FAR's prediction API for the state the vessel measured, flight
        // and prediction side by side (predict.csv): whether these tests could be predictions instead of flights. Off by
        // default: a prediction can leave state on the wings the next physics frame reads
        private static bool predictHolds;
        private static readonly List<string> predictRows = new List<string>();
        private const string PredictHead = "point,mach,aoaDeg,qkPa,frames,CDflight,CDpred,CLflight,CLpred,CYflight,CYpred," +
                                           "Cmflight,Cmpred,Cnflight,Cnpred,Clflight,Clpred,dCD,dCL,dCm,relCD,relCL,rhoFlight,rhoPred";

        /// <summary>The hold's flight and predicted coefficients (means over its frames), with their differences.</summary>
        private static void PredictDiag(Aircraft a, Point p, List<FarFlightProbe.Sample> samples)
        {
            List<FarFlightProbe.Sample> ok = samples.Where(x => x.Predicted.All(y => !double.IsNaN(y) && !double.IsInfinity(y))).ToList();
            if (ok.Count == 0) return;
            double qs = p.QkPa * a.SrefM2, qsc = qs * a.MacM;
            double[] f = new double[6], pr = new double[6];
            for (int k = 0; k < 6; ++k)
            {
                double div = k < 3 ? qs : qsc;
                f[k] = ok.Average(x => x.Flight[k]) / div;
                pr[k] = ok.Average(x => x.Predicted[k]) / div;
            }
            predictRows.Add(string.Join(",", new object[]
            {
                p.Name, p.Mach, p.AoADeg, p.QkPa, ok.Count, f[0], pr[0], f[1], pr[1], f[2], pr[2], f[3], pr[3], f[4], pr[4], f[5], pr[5],
                pr[0] - f[0], pr[1] - f[1], pr[3] - f[3], f[0] != 0 ? pr[0] / f[0] - 1 : double.NaN, f[1] != 0 ? pr[1] / f[1] - 1 : double.NaN,
                ok.Average(x => x.RhoFlight), ok.Average(x => x.RhoPredicted),
            }.Select(c => c is double d ? F(d, "G6") : Convert.ToString(c, Inv))));
            PredictSplit(a, p);
        }

        private static readonly List<string> splitRows = new List<string>();
        private const string SplitHead = "point,mach,aoaDeg,rhoVessel,rhoWingParts,rhoBodyParts,rhoFar,pseudoReMult,bodyLiftMultMin,bodyLiftMultMax," +
                                         "CDbodyFlight,CDbodyPred,CLbodyFlight,CLbodyPred,CDwingFlight,CDwingPred,CLwingFlight,CLwingPred," +
                                         "CLshieldedPred,shielded,wings,predWingCalls,CmFlight,CmPred," +
                                         "CDflight,CLflight,CDmatch,CLmatch,CmMatch,soundRatio,topWings";

        /// <summary>
        /// Where the prediction parts from the flight, this frame: one prediction with FarSectionCapture armed, its
        /// body sections and wings apart, beside the flight's body (FARAeroPartModule) and unshielded wings; the
        /// densities each uses (the vessel's, the parts', FARAtmosphere's); and the wings whose lift differs most.
        /// </summary>
        private static void PredictSplit(Aircraft a, Point p)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            if (v == null || !FarSectionCapture.EnsurePatched()) return;
            Vector3 vel = v.srf_velocity, velN = vel.normalized;
            Vector3 liftDir = Vector3.ProjectOnPlane(-v.ReferenceTransform.forward, velN).normalized;
            Vector3 axis = FarApi.PitchUpAxis(v);
            double qs = v.dynamicPressurekPa * a.SrefM2;
            if (qs <= 0) return;
            FarApi.ClearMemo(v);
            FarSectionCapture.Arm();
            bool okPred;
            Vector3 fPred, tPred;
            try { okPred = FarApi.PredictAtFull(v, vel, v.latitude, v.longitude, v.altitude, Planetarium.GetUniversalTime(), out fPred, out tPred); }
            finally { FarSectionCapture.Disarm(); }
            if (!okPred) return;
            FarApi.FlightForceAndTorque(v, out _, out Vector3 tFlight);
            double D(Vector3 f) => -Vector3.Dot(f, velN) / qs;
            double L(Vector3 f) => Vector3.Dot(f, liftDir) / qs;

            Vector3 bodyF = Vector3.zero, wingF = Vector3.zero;
            var rhoWing = new List<double>();
            var rhoBody = new List<double>();
            var liftMult = new List<double>();
            int shielded = 0, wings = 0;
            var flightWing = new Dictionary<PartModule, Vector3>();
            foreach (Part part in v.parts)
            {
                liftMult.Add(part.bodyLiftMultiplier);
                foreach (PartModule m in part.Modules)
                {
                    if (m is FARWingAerodynamicModel w)
                    {
                        wings++;
                        rhoWing.Add(part.atmDensity);
                        if (w.isShielded) { shielded++; continue; }
                        wingF += w.worldSpaceForce;
                        flightWing[w] = w.worldSpaceForce;
                    }
                    else if (m is FerramAerospaceResearch.FARAeroComponents.FARAeroPartModule am)
                    {
                        bodyF += am.worldSpaceAeroForce;
                        rhoBody.Add(part.atmDensity);
                    }
                }
            }
            Vector3d predBody = Vector3d.zero, predWing = Vector3d.zero, predShielded = Vector3d.zero;
            foreach (var kv in FarSectionCapture.Parts) predBody += kv.Value.Force;
            int calls = 0;
            var diffs = new List<KeyValuePair<double, string>>();
            foreach (var kv in FarSectionCapture.Wings)
            {
                predWing += kv.Value.force;
                calls += kv.Value.calls;
                if (kv.Key is FARWingAerodynamicModel w && w.isShielded) predShielded += kv.Value.force;
                flightWing.TryGetValue(kv.Key, out Vector3 fw);
                double lp = L((Vector3)kv.Value.force), lf = L(fw);
                diffs.Add(new KeyValuePair<double, string>(lp - lf, string.Format(Inv, "{0}:{1:F4}/{2:F4}", kv.Key.part.partInfo.title.Replace(",", ""), lf, lp)));
            }
            diffs.Sort((x, y) => Math.Abs(y.Key).CompareTo(Math.Abs(x.Key)));
            double pseudo = PhysicsGlobals.DragCurvePseudoReynolds.Evaluate((float)(v.atmDensity * v.srfSpeed));

            // the prediction at the flight's Mach in FAR's own atmosphere (velocity scaled by the two speeds of
            // sound), on its own dynamic pressure: the conditions a prediction-only test would set
            FerramAerospaceResearch.GasProperties gas = FerramAerospaceResearch.FARAtmosphere.GetGasProperties(v, v.altitude, Planetarium.GetUniversalTime());
            Vector3 velM = vel * (float)(gas.SpeedOfSound / v.speedOfSound);
            double qsM = 0.0005 * gas.Density * velM.sqrMagnitude * a.SrefM2;
            FarApi.ClearMemo(v);
            FarApi.PredictAtFull(v, velM, v.latitude, v.longitude, v.altitude, Planetarium.GetUniversalTime(), out Vector3 fM, out Vector3 tM);
            FarApi.FlightForceAndTorque(v, out Vector3 fFlight, out _);
            splitRows.Add(string.Join(",", new object[]
            {
                p.Name, p.Mach, p.AoADeg, v.atmDensity, rhoWing.DefaultIfEmpty(double.NaN).Average(), rhoBody.DefaultIfEmpty(double.NaN).Average(),
                FarApi.FarPredictionDensity(v), pseudo, liftMult.DefaultIfEmpty(double.NaN).Min(), liftMult.DefaultIfEmpty(double.NaN).Max(),
                D(bodyF), D((Vector3)predBody), L(bodyF), L((Vector3)predBody), D(wingF), D((Vector3)predWing), L(wingF), L((Vector3)predWing),
                L((Vector3)predShielded), shielded, wings, calls,
                Vector3.Dot(tFlight, axis) / (qs * a.MacM), Vector3.Dot(tPred, axis) / (qs * a.MacM),
                D(fFlight), L(fFlight), -Vector3.Dot(fM, velN) / qsM, Vector3.Dot(fM, liftDir) / qsM, Vector3.Dot(tM, axis) / (qsM * a.MacM),
                gas.SpeedOfSound / v.speedOfSound,
                string.Join(" ", diffs.Take(4).Select(x => x.Value)),
            }.Select(c => c is double d ? F(d, "G6") : Convert.ToString(c, Inv))));
        }

        /// <summary>
        /// Each hold's split, for runs that differ for no reason (holddiag.csv): the wing model's lift and drag (its
        /// unshielded panels' Cl and Cd on their areas, this frame), the rest the body model's; the control surfaces'
        /// deflections; the pitch input; and the lift the vessel's own acceleration shows (gravity out) beside FAR's
        /// </summary>
        private static void HoldDiag(Aircraft a, Point p, List<FarFlightProbe.Sample> samples)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            if (v == null) return;
            double wCL = 0, wCD = 0, ctlMax = 0, ctlMean = 0, flapMax = 0;
            int ctl = 0, shielded = 0;
            foreach (FARWingAerodynamicModel w in v.parts.SelectMany(q => q.Modules.OfType<FARWingAerodynamicModel>()))
            {
                if (w.isShielded) { shielded++; continue; }
                double s = Num(w, "S");
                wCL += s * Math.Abs(Num(w._scratch, "Cl"));
                wCD += s * Num(w._scratch, "Cd");
                if (w is FARControllableSurface cs)
                {
                    double c = Num(cs, "AoAcurrentControl"), f = Num(cs, "AoAcurrentFlap");
                    ctlMax = Math.Max(ctlMax, Math.Abs(c));
                    ctlMean += c;
                    flapMax = Math.Max(flapMax, Math.Abs(f));
                    ctl++;
                }
            }
            wCL /= a.SrefM2;
            wCD /= a.SrefM2;
            int k = 0;
            foreach (FARWingAerodynamicModel w in v.parts.SelectMany(q => q.Modules.OfType<FARWingAerodynamicModel>()))
            {
                ferram4.FARWingInteraction wi = w.WingInteraction;
                holdPanels.Add(string.Join(",", new object[]
                {
                    p.Name, k++, w.isShielded, Num(w, "S"), Num(w._scratch, "Cl"), Num(w._scratch, "Cd"), Num(w._scratch, "cosSweepAngle"),
                    Num(w._scratch, "liftslope"), Num(w._scratch, "rawLiftSlope"), Num(w._scratch, "FinalLiftSlope"), Num(w._scratch, "stall"),
                    Num(w._scratch, "AoAmax"), Num(w._scratch, "e"), Num(w._scratch, "effective_AR"), Num(w._scratch, "ClIncrementFromRear"),
                    wi?.EffectiveUpstreamInfluence ?? double.NaN, wi?.ClInterferenceFactor ?? double.NaN, Num(w, "EffectiveAR"),
                    Num(w, "MidChordSweep"), Num(w, "ThicknessRatio"),
                }.Select(c => c is double d ? F(d, "G6") : Convert.ToString(c, Inv))));
            }
            double qs = p.QkPa * a.SrefM2;
            double kinLift = samples.Where(x => !double.IsNaN(x.Kinematic[1])).Select(x => x.Kinematic[1]).DefaultIfEmpty(double.NaN).Average() / qs;
            double pitchIn = samples.Average(x => x.CtrlPitch);
            holdDiag.Add(string.Join(",", new object[]
            {
                p.Name, p.Mach, p.AoADeg, p.CL, p.CD, wCL, wCD, p.CL - wCL, p.CD - wCD, kinLift, ctl, ctlMean / Math.Max(ctl, 1), ctlMax, flapMax,
                pitchIn, shielded, v.ActionGroups[KSPActionGroup.SAS], v.Autopilot.Enabled, FlightInputHandler.state.pitchTrim,
                PhysicsGlobals.LiftMultiplier, PhysicsGlobals.DragMultiplier, v.parts.Average(q => (double)q.bodyLiftMultiplier),
            }.Select(c => c is double d ? F(d, "G6") : Convert.ToString(c, Inv))));
        }

        private static readonly List<string> holdDiag = new List<string>(), holdPanels = new List<string>();
        private const string NL = "\n";
        private const string HoldDiagHead = "point,mach,aoaDeg,CL,CD,wingCL,wingCD,bodyCL,bodyCD,kinematicCL,controls,ctlMeanDeg,ctlMaxDeg," +
                                            "flapMaxDeg,pitchInput,shieldedPanels,sas,autopilot,pitchTrim,liftMult,dragMult,bodyLiftMult";

        private static double lastTrimInput;

        // the trim search's holds' frames to settle and to measure (searchFrames: 50 or more makes every hold a full one)
        private static int searchFrames = 25;

        /// <summary>
        /// A hold trimmed: the pitch input that leaves FAR no pitching moment at the angle of attack about the CoM, or
        /// about a point refDx MACs aft of it (the real flight's CG: CmCoM + CN refDx), found by the secant from the last
        /// point's input (two to five holds). The search's holds are short (settled once the pitch surfaces stop
        /// moving, 15 to 50 frames, then searchFrames measured);
        /// once one is trimmed, or after five, a full hold at that input (50 and 50) is the one measured: the wings'
        /// flex has the time to settle for it alone. trim[0] the input, trim[1] the pitch surfaces' mean deflection (deg).
        /// </summary>
        private static IEnumerator HoldTrimmed(Aircraft a, string name, double mach, double altM, double aoa, Point into, double[] trim,
                                               double refDx = 0)
        {
            if (predictOnly)
            {
                yield return PredictTrimmed(a, name, mach, altM, aoa, into, trim, refDx);
                yield break;
            }
            double u0 = lastTrimInput, u1 = double.NaN, cm0 = double.NaN, cm1 = double.NaN;
            double u = u0;
            bool full = searchFrames >= 50;
            for (int i = 0; i < 6; ++i)
            {
                Ctrl.Set(pitch: (float)u);
                yield return full ? Hold(a, name, mach, altM, aoa, into, settle: 50)
                                  : Hold(a, name, mach, altM, aoa, into, settle: 50, frames: searchFrames, minSettle: 15);
                double cm = into.CmCoM + into.CN * refDx;
                trimLog.Add(string.Join(",", name, i, F(u, "F4"), F(into.AoADeg, "F3"), F(into.CmCoM, "F5"), F(cm, "F5"), F(into.CL, "F4"),
                                        F(into.CD, "F5"), F(PitchSurfaceDeflection(), "F2"), full ? "full" : "search"));
                if (full) break;
                // trimmed (or the search done): the measured hold at this input next
                if (Math.Abs(cm) < 0.0005 || i >= 4) { full = true; continue; }
                if (i == 0) { cm0 = cm; u1 = Clamp1(u0 + (cm < 0 ? 0.2 : -0.2)); u = u1; continue; }
                cm1 = cm;
                double un = Math.Abs(cm1 - cm0) > 1e-6 ? u1 - cm1 * (u1 - u0) / (cm1 - cm0) : u1;
                u0 = u1; cm0 = cm1; u1 = Clamp1(un); u = u1;
            }
            lastTrimInput = u;
            trim[0] = u;
            trim[1] = PitchSurfaceDeflection();
            Ctrl.Set(pitch: 0);
        }

        /// <summary>The pitch surfaces' mean deflection (deg, magnitude: mirrored halves carry opposite signs) as FAR has it this frame</summary>
        private static double PitchSurfaceDeflection()
        {
            if (predictOnly && predSnap != null)
                return PredictedPitchDeflection(Ctrl.Pitch ?? 0);
            List<FARControllableSurface> surf = FlightGlobals.ActiveVessel.parts.SelectMany(q => q.Modules.OfType<FARControllableSurface>())
                                                            .Where(s => Math.Abs(s.pitchaxis) > 1).ToList();
            return surf.Count > 0 ? surf.Average(s => Math.Abs(Num(s, "AoAcurrentControl"))) : double.NaN;
        }

        /// <summary>
        /// The pitch surfaces' mean deflection (deg, magnitude) a prediction from the kept snapshot gives them for a pitch
        /// input at the last predicted speed and density: FAR's settled deflection (FARControllableSurface.ApplySnapshotControls)
        /// from each captured surface's settings and place. NaN with a surface that also deflects with the angle of attack.
        /// </summary>
        private static double PredictedPitchDeflection(double pitch)
        {
            var d = new List<double>();
            foreach (FARWingAerodynamicModel.SnapshotState ws in predSnap.WingStates)
            {
                ControlSurfaceScratch sc = ws.Control;
                ControlSurfaceSettings st = sc?.Settings;
                if (st == null || !st.Deflects || Math.Abs(st.PitchAxis) <= 1)
                    continue;
                if (Math.Abs(st.PitchAxisDueToAoA) > 1e-6)
                    return double.NaN;
                double desired = sc.PitchLocation * pitch * st.PitchAxis * 0.01 * st.MaxDeflect * sc.AoAsign, factor = 1;
                if (predRho > 0.01 && st.IsDynamicDeflection && predSpeed > 0)
                    factor = Math.Pow(st.DynamicControlStartSpeed / predSpeed, st.Exponent) / (predRho / st.AtmDensityASL);
                desired *= Math.Max(st.MinControl, Math.Min(1, factor));
                d.Add(Math.Min(Math.Abs(st.MaxDeflect), Math.Abs(desired)));
            }
            return d.Count > 0 ? d.Average() : double.NaN;
        }

        private static readonly List<string> trimLog = new List<string>();

        private static double Clamp1(double x) => x < -1 ? -1 : x > 1 ? 1 : x;

        /// <summary>A sweep of angles of attack at one Mach and altitude.</summary>
        private static IEnumerator Sweep(Aircraft a, string name, double mach, double altM, IEnumerable<double> aoas, List<Point> into,
                                         int firstSettle = 25)
        {
            bool first = true;
            foreach (double aoa in aoas)
            {
                var p = new Point();
                yield return Hold(a, $"{name} {aoa:0.#} deg", mach, altM, aoa, p, first ? firstSettle : 25);
                first = false;
                into.Add(p);
            }
        }

        /// <summary>Holds the attitude at a condition for a number of physics frames, measuring nothing (gear moving).</summary>
        private static IEnumerator Idle(double mach, double altM, double aoa, int frames)
        {
            FarFlightProbe.Condition c = At(mach, altM, aoa, "waiting");
            yield return FarFlightProbe.Place(c);
            yield return FarFlightProbe.Hold(c, frames, 1, new List<FarFlightProbe.Sample>(), predict: false);
            Intact(c.ToString());
        }

        /// <summary>
        /// FAR's aerodynamic failures off on a vessel already flying: FAR reads allowStructuralFailures only when it
        /// sets a part's limits (its areas at a voxel update, a wing's at its setup), both done at launch, so the
        /// limits the vessel has are lifted too. And no part counted as resting on the ground: KSP destroys those when
        /// the vessel goes on rails (Concorde's nacelles sit low on the runway). And the joints made unbreakable now:
        /// KSP reads CheatOptions.UnbreakableJoints only as it resets a part's joints (off rails), so a vessel
        /// already unpacked keeps its break forces (an XB-70 J58 tore off settling on the runway).
        /// </summary>
        private static void Unbreakable(Vessel v)
        {
            foreach (Part p in v.parts)
            {
                if (CheatOptions.UnbreakableJoints && !p.packed) p.ResetJoints();
                p.PermanentGroundContact = false;
                foreach (FARAeroComponents.FARAeroPartModule m in p.Modules.OfType<FARAeroComponents.FARAeroPartModule>())
                {
                    Refl.Set(m, "partForceMaxY", double.MaxValue);
                    Refl.Set(m, "partForceMaxXZ", double.MaxValue);
                }
                foreach (FARWingAerodynamicModel w in p.Modules.OfType<FARWingAerodynamicModel>())
                {
                    w.YmaxForce = double.MaxValue;
                    w.XZmaxForce = double.MaxValue;
                }
            }
        }

        private static Dictionary<uint, string> startParts;

        /// <summary>The parts the vessel has as the test starts, which every hold after must still have.</summary>
        private static void RecordParts(Vessel v) => startParts = v.parts.ToDictionary(p => p.flightID, p => p.partInfo.title);

        /// <summary>
        /// Fails the test when the vessel has lost a part since it started (torn off, broken off, destroyed): what is
        /// measured after that is another craft's.
        /// </summary>
        private static void Intact(string where)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            if (startParts == null || v == null) return;
            var now = new HashSet<uint>(v.parts.Select(p => p.flightID));
            List<string> lost = startParts.Where(kv => !now.Contains(kv.Key)).Select(kv => kv.Value).ToList();
            if (lost.Count > 0)
                throw new UITestFailure($"{where}: the craft lost {lost.Count} of its {startParts.Count} parts " +
                                        $"({string.Join(", ", lost.GroupBy(n => n).Select(g => g.Count() > 1 ? $"{g.Key} x{g.Count()}" : g.Key))})");
        }

        private static Flex flex;

        /// <summary>
        /// How far the wing panels have moved from their as-built places on the root part (orgPos, orgRot) as the
        /// joints give under the loads, each frame of a hold: the area-weighted twist about the pitch axis (+ nose up:
        /// a higher local angle of attack), the reference part's own (the attitude the hold keeps is its), and the
        /// outermost panel's rise and twist. Per hold (flex.csv) the measured frames' means and spreads; per frame
        /// (flexframes.csv) the settling ones too.
        /// </summary>
        private sealed class Flex
        {
            private readonly List<string> holds = new List<string>(), frames = new List<string>();
            private readonly List<double[]> cur = new List<double[]>();
            private string name;
            public double WorstTwist, WorstSd;
            public string WorstAt;

            private Part tip;

            public void Begin(string hold) { name = hold; cur.Clear(); tip = null; }

            public void Frame(Vessel v, int i, bool settling)
            {
                // the rigidbodies' poses, not the transforms' (an interpolated rigidbody's transform is where it is drawn)
                Rigidbody root = v.rootPart.Rigidbody;
                if (root == null) return;
                Vector3 pitch = Flight.PitchUpAxis(v), up = v.upAxis, side = v.ReferenceTransform.right;
                Vector3 Pos(Part p) => p.Rigidbody != null ? p.Rigidbody.position : p.transform.position;
                Quaternion Rot(Part p) => p.Rigidbody != null ? p.Rigidbody.rotation : p.transform.rotation;
                double Twist(Part p)
                {
                    Quaternion dq = Rot(p) * Quaternion.Inverse(root.rotation * p.orgRot);
                    dq.ToAngleAxis(out float ang, out Vector3 axis);
                    if (ang > 180) ang -= 360;
                    return ang * Vector3.Dot(axis, pitch);
                }
                double Rise(Part p) => Vector3.Dot(Pos(p) - (root.position + root.rotation * p.orgPos), up);
                List<FARWingAerodynamicModel> wings = v.parts.SelectMany(p => p.Modules.OfType<FARWingAerodynamicModel>()).ToList();
                if (tip == null || tip.vessel != v)   // the outermost panel, chosen once a hold
                    tip = wings.Select(w => w.part).OrderByDescending(p => Vector3.Dot(Pos(p) - root.position, side)).FirstOrDefault();
                double sw = 0, stw = 0, maxRise = 0;
                foreach (FARWingAerodynamicModel w in wings)
                {
                    Part p = w.part;
                    double s = Num(w, "S"), tw = Twist(p), rise = Rise(p);
                    sw += s;
                    stw += s * tw;
                    if (Math.Abs(rise) > Math.Abs(maxRise)) maxRise = rise;
                }
                double tipRise = tip != null ? Rise(tip) : 0, tipTwist = tip != null ? Twist(tip) : 0;
                Part refPart = v.GetReferenceTransformPart() ?? v.rootPart;
                double[] x = { sw > 0 ? stw / sw : 0, Twist(refPart), tipRise, tipTwist, maxRise };
                double rate = Vector3.Dot(root.angularVelocity, pitch) * Mathf.Rad2Deg;
                frames.Add(string.Join(",", Csv(name), i, settling ? 1 : 0, F(x[0], "G5"), F(x[1], "G5"), F(x[2], "G5"), F(x[3], "G5"),
                                       F(x[4], "G5"), F(Flight.AoA, "G5"), F(rate, "G5"), F(Vector3.Dot(Flight.LastHoldTorque, pitch), "G5")));
                if (!settling) cur.Add(x);
            }

            public void End()
            {
                if (cur.Count == 0) return;
                var cols = new List<string> { Csv(name), cur.Count.ToString(Inv) };
                for (int k = 0; k < 5; ++k)
                {
                    Stats(cur.Select(x => x[k]), out double mean, out double sd);
                    cols.Add(F(mean, "G5"));
                    cols.Add(F(sd, "G5"));
                }
                Stats(cur.Select(x => x[0] - x[1]), out double rel, out double relSd);
                cols.Add(F(rel, "G5"));
                if (Math.Abs(rel) > Math.Abs(WorstTwist)) { WorstTwist = rel; WorstAt = name; }
                WorstSd = Math.Max(WorstSd, relSd);
                holds.Add(string.Join(",", cols));
            }

            private static string Csv(string s) => "\"" + s.Replace("\"", "'") + "\"";

            private static void Stats(IEnumerable<double> xs, out double mean, out double sd)
            {
                List<double> l = xs.ToList();
                mean = l.Average();
                double m = mean;
                sd = Math.Sqrt(l.Sum(x => (x - m) * (x - m)) / l.Count);
            }

            public void Write(Report r)
            {
                foreach (string h in holds)
                    r.Row("flex", "hold,frames,wingTwistDeg,wingTwistSd,refTwistDeg,refTwistSd,tipRiseM,tipRiseSd,tipTwistDeg,tipTwistSd," +
                                  "maxRiseM,maxRiseSd,wingVsRefDeg", h);
                foreach (string f in frames)
                    r.Row("flexframes", "hold,frame,settling,wingTwistDeg,refTwistDeg,tipRiseM,tipTwistDeg,maxRiseM,aoaDeg,pitchRateDegS,holdPitchKNm", f);
                if (holds.Count > 0)
                    r.Line("flex", $"wing panels' twist against the reference part, area-weighted: largest mean {WorstTwist:F2} deg " +
                                   $"({WorstAt}), largest spread over a hold {WorstSd:F2} deg");
            }
        }

        // ------------------------------------------------------------------------------------------ reductions

        private static void LinearFit(IList<double> x, IList<double> y, out double slope, out double intercept)
        {
            double mx = x.Average(), my = y.Average();
            double sxx = x.Sum(v => (v - mx) * (v - mx)), sxy = x.Zip(y, (u, v) => (u - mx) * (v - my)).Sum();
            slope = sxx > 0 ? sxy / sxx : double.NaN;
            intercept = my - slope * mx;
        }

        /// <summary>Least squares y = c0 + c1 x + c2 x^2.</summary>
        private static double[] QuadFit(IList<double> x, IList<double> y)
        {
            var m = new double[3, 4];
            for (int i = 0; i < x.Count; ++i)
            {
                double[] row = { 1, x[i], x[i] * x[i] };
                for (int r = 0; r < 3; ++r)
                {
                    for (int c = 0; c < 3; ++c) m[r, c] += row[r] * row[c];
                    m[r, 3] += row[r] * y[i];
                }
            }
            for (int p = 0; p < 3; ++p)
            {
                int best = p;
                for (int r = p + 1; r < 3; ++r) if (Math.Abs(m[r, p]) > Math.Abs(m[best, p])) best = r;
                for (int c = 0; c < 4; ++c) { double t = m[p, c]; m[p, c] = m[best, c]; m[best, c] = t; }
                for (int r = 0; r < 3; ++r)
                {
                    if (r == p || m[p, p] == 0) continue;
                    double f = m[r, p] / m[p, p];
                    for (int c = 0; c < 4; ++c) m[r, c] -= f * m[p, c];
                }
            }
            return new[] { m[0, 3] / m[0, 0], m[1, 3] / m[1, 1], m[2, 3] / m[2, 2] };
        }

        private static double Eval(double[] c, double x) => c[0] + c[1] * x + c[2] * x * x;

        /// <summary>The angle of attack (deg) where CL reaches target, interpolated on the rising part of the lift curve.</summary>
        private static double AlphaForCL(IList<Point> pts, double target)
        {
            var s = pts.OrderBy(p => p.AoADeg).ToList();
            for (int i = 0; i + 1 < s.Count; ++i)
            {
                if (s[i + 1].CL < s[i].CL) break;   // past the stall
                if (target >= s[i].CL && target <= s[i + 1].CL)
                    return s[i].AoADeg + (target - s[i].CL) / (s[i + 1].CL - s[i].CL) * (s[i + 1].AoADeg - s[i].AoADeg);
            }
            return double.NaN;
        }

        private static double Interp(IList<Point> pts, double aoa, Func<Point, double> y)
        {
            var s = pts.OrderBy(p => p.AoADeg).ToList();
            for (int i = 0; i + 1 < s.Count; ++i)
                if (aoa >= s[i].AoADeg && aoa <= s[i + 1].AoADeg)
                    return y(s[i]) + (aoa - s[i].AoADeg) / (s[i + 1].AoADeg - s[i].AoADeg) * (y(s[i + 1]) - y(s[i]));
            return double.NaN;
        }

        /// <summary>The largest CL of a sweep, refined by a parabola through it and its neighbours, and its angle.</summary>
        private static void MaxLift(IList<Point> pts, out double clMax, out double aoaAtMax, out bool peaked)
        {
            var s = pts.OrderBy(p => p.AoADeg).ToList();
            int k = 0;
            for (int i = 1; i < s.Count; ++i) if (s[i].CL > s[k].CL) k = i;
            peaked = k > 0 && k < s.Count - 1;
            clMax = s[k].CL;
            aoaAtMax = s[k].AoADeg;
            if (!peaked) return;
            double[] c = QuadFit(new[] { s[k - 1].AoADeg, s[k].AoADeg, s[k + 1].AoADeg }, new[] { s[k - 1].CL, s[k].CL, s[k + 1].CL });
            if (c[2] >= 0) return;
            aoaAtMax = -c[1] / (2 * c[2]);
            clMax = Eval(c, aoaAtMax);
        }

        /// <summary>
        /// The neutral point from points in the linear range: CmCoM against CN has slope (x_cg - x_np) / c, x aft;
        /// returned as its distance aft of the CoM (m).
        /// </summary>
        private static double NeutralPointAftOfCoM(Aircraft a, IList<Point> pts)
        {
            LinearFit(pts.Select(p => p.CN).ToList(), pts.Select(p => p.CmCoM).ToList(), out double slope, out _);
            return -slope * a.MacM;
        }

        /// <summary>
        /// The neutral point's split over a point's holds: each part's normal-force slope (CN per deg) and where its
        /// increment acts (from the nose, and % of the reference chord), the wing panels, the control surfaces and the
        /// body model (the vessel's less the panels'); the whole's is their slope-weighted mean.
        /// </summary>
        private static void NeutralPointSplit(Report r, Aircraft a, Frame f, string name, IList<Point> pts)
        {
            List<double> aoa = pts.Select(p => p.AoADeg).ToList();
            double qS = pts.Average(p => p.QkPa) * a.SrefM2;
            var parts = new (string name, Func<Point, double> n, Func<Point, double> m)[]
            {
                ("all", p => p.Normal, p => p.Pitch),
                ("panels", p => p.PanelsN, p => p.PanelsM),
                ("controls", p => p.ControlsN, p => p.ControlsM),
                ("body", p => p.Normal - p.PanelsN - p.ControlsN, p => p.Pitch - p.PanelsM - p.ControlsM),
            };
            var text = new StringBuilder();
            var cells = new List<object> { name, pts.Average(p => p.Mach) };
            foreach (var part in parts)
            {
                LinearFit(aoa, pts.Select(part.n).ToList(), out double dn, out _);
                LinearFit(aoa, pts.Select(part.m).ToList(), out double dm, out _);
                double x = f.CoMFromNose - dm / dn;
                text.Append($"{(text.Length > 0 ? "; " : "")}{part.name} CN_alpha {dn / qS:F4} /deg at {x:F2} m" +
                            (double.IsNaN(f.RefLeFromNose) ? "" : $" ({100 * (x - f.RefLeFromNose) / a.MacM:F1}% c0)"));
                cells.Add(dn / qS);
                cells.Add(x);
            }
            r.Line(name + " np split", text.ToString());
            r.Row("npsplit", "point,mach,CNaAll,xAll,CNaPanels,xPanels,CNaControls,xControls,CNaBody,xBody", cells.ToArray());
        }

        private static string Where(Aircraft a, Frame f, double aftOfCoM) =>
            $"{F(aftOfCoM, "F2")} m aft of the CoM" + (double.IsNaN(f.RefLeFromNose) ? "" : $", {F(f.PercentChord(a, aftOfCoM), "F1")}% c0");

        private static double Num(object o, string member)
        {
            const BindingFlags all = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic;
            object v = o.GetType().GetField(member, all)?.GetValue(o) ?? o.GetType().GetProperty(member, all)?.GetValue(o);
            return v == null ? double.NaN : Convert.ToDouble(v, Inv);
        }

        // ------------------------------------------------------------------------------------------ the test session

        internal sealed class Report
        {
            private readonly TestContext ctx;
            private readonly string prefix;
            private readonly StringBuilder summary = new StringBuilder();
            private readonly StringBuilder points = new StringBuilder(Point.CsvHead + "\n");
            private readonly Dictionary<string, List<string>> tables = new Dictionary<string, List<string>>();

            public Report(TestContext ctx, Aircraft a, string prefix) { this.ctx = ctx; this.prefix = a.Name + "-" + prefix; }

            public void Line(string key, string text)
            {
                ctx.Record(key, text);
                summary.Append(key).Append(": ").Append(text).Append('\n');
            }

            public void Add(IEnumerable<Point> pts) { foreach (Point p in pts) points.Append(p.Csv()).Append('\n'); }

            /// <summary>A row of a CSV table (prefix-name.csv), its head given with the first row.</summary>
            public void Row(string table, string head, params object[] cells)
            {
                if (!tables.TryGetValue(table, out List<string> rows)) tables[table] = rows = new List<string> { head };
                rows.Add(string.Join(",", cells.Select(c => c is double d ? F(d, "G6") : Convert.ToString(c, Inv))));
            }

            public void Write()
            {
                if (predictRows.Count > 0)
                {
                    File.WriteAllText(Path.Combine(ctx.ResultsDir, prefix + "-predict.csv"), PredictHead + "\n" + string.Join("\n", predictRows) + "\n");
                    predictRows.Clear();
                }
                if (splitRows.Count > 0)
                {
                    File.WriteAllText(Path.Combine(ctx.ResultsDir, prefix + "-predsplit.csv"), SplitHead + "\n" + string.Join("\n", splitRows) + "\n");
                    splitRows.Clear();
                }
                if (holdDiag.Count > 0)
                {
                    File.WriteAllText(Path.Combine(ctx.ResultsDir, prefix + "-holddiag.csv"), HoldDiagHead + "\n" + string.Join("\n", holdDiag) + "\n");
                    holdDiag.Clear();
                    if (holdPanels.Count > 0)
                    File.WriteAllText(Path.Combine(ctx.ResultsDir, prefix + "-holdpanels.csv"),
                                      "point,panel,shielded,S,Cl,Cd,cosSweep,liftslope,rawLiftSlope,finalLiftSlope,stall,AoAmax,e,effAR,ClFromRear," +
                                      "upstream,interference,EffectiveAR,midChordSweep,tc\n" + string.Join("\n", holdPanels) + "\n");
                    holdPanels.Clear();
                }
                if (trimLog.Count > 0)
                {
                    File.WriteAllText(Path.Combine(ctx.ResultsDir, prefix + "-trim.csv"),
                                      "point,iteration,input,aoaDeg,CmCoM,CmTrimPoint,CL,CD,pitchSurfaceDeg,hold" + NL + string.Join(NL, trimLog) + NL);
                    trimLog.Clear();
                }
                if (Flight.HoldTrace != null && Flight.HoldTrace.Count > 0)
                {
                    File.WriteAllText(Path.Combine(ctx.ResultsDir, prefix + "-holdtrace.csv"),
                                      "frame,errDeg,alphaDegS2,omegaDegS,bodyRateDegS,targetRateDegS,rootRateDegS,worstPart,worstMassT,worstDevDegS,rbMassT,rbParts,rbDistinct,vesselMassT" + NL +
                                      string.Join(NL, Flight.HoldTrace) + NL);
                    Flight.HoldTrace = null;
                }
                File.WriteAllText(Path.Combine(ctx.ResultsDir, prefix + "-summary.txt"), summary.ToString());
                File.WriteAllText(Path.Combine(ctx.ResultsDir, prefix + "-points.csv"), points.ToString());
                foreach (KeyValuePair<string, List<string>> t in tables)
                    File.WriteAllText(Path.Combine(ctx.ResultsDir, $"{prefix}-{t.Key}.csv"), string.Join("\n", t.Value) + "\n");
            }
        }

        /// <summary>
        /// The vessel's liquid fuel set so it weighs massKg, each tank the same share full (ProceduralParts fills the
        /// crafts' tanks on load, far past any real weight). What the holds measure does not depend on the weight (the
        /// tests take the real one); it keeps the gear on the runway and the CoM where the fuel puts it.
        /// </summary>
        private static string SetMass(Vessel v, double massKg) => SetMass(v.parts, v.GetTotalMass(), massKg);

        /// <summary>As SetMass(Vessel, double) on any parts weighing totalT tonnes now (the editor's ship too).</summary>
        internal static string SetMass(List<Part> parts, double totalT, double massKg)
        {
            if (double.IsNaN(massKg)) return "as the craft has it";
            List<PartResource> lf = parts.SelectMany(p => p.Resources.Cast<PartResource>()).Where(x => x.resourceName == "LiquidFuel").ToList();
            double unitT = PartResourceLibrary.Instance.GetDefinition("LiquidFuel").density;
            double fuelT = lf.Sum(x => x.amount) * unitT, capT = lf.Sum(x => x.maxAmount) * unitT;
            double dryT = totalT - fuelT;
            double wantT = Math.Min(capT, Math.Max(0.05 * massKg / 1000, massKg / 1000 - dryT));   // 5% at least: the engines run on it
            foreach (PartResource x in lf)
                x.amount = capT > 0 ? x.maxAmount * wantT / capT : 0;
            return $"dry {dryT:F2} t; liquid fuel {wantT:F2} t of {capT:F2} t for {massKg / 1000:F1} t" +
                   (dryT * 1000 > massKg ? " (the dry craft is already heavier)" : "");
        }

        /// <summary>
        ///     The run's model options from its params (each the saved setting's by default): set before a craft is
        ///     voxelized again, as FAR reads most of them as it builds its sections
        /// </summary>
        private static void ApplyModelParams(TestContext ctx)
        {
            // param recommended: the Recommended group on or off (the saved state by default). The options below are
            // set with it on, as their own settings; it is switched off after them as from the window (each of its
            // options off: master's model). param hydro: FAR's hydrodynamics
            ModelOptionGroup recommended = ModelOptions.GetGroup(typeof(RecommendedOptions));
            bool recommendedOn = ctx.ParamBool("recommended", savedRecommended);
            recommended?.Switch(true);
            object[] optionsBefore = OptionValues();
            FARDebugValues.hydrodynamics = ctx.ParamBool("hydro", savedHydro);
            predictHolds = ctx.ParamBool("predict", false);
            predictOnly = ctx.ParamBool("predictOnly", !predictHolds);
            predSplitWarned = false;
            predSnap = null;
            predVessel = null;
            FARDebugValues.wholeWingAspectRatio = ctx.ParamBool("wholeWing", savedWholeWing);
            // param newtonBody: the body model's crossflow from the body's own outline (FARDebugValues.newtonianBodyCrossflow)
            FARDebugValues.newtonianBodyCrossflow = ctx.ParamBool("newtonBody", savedNewtonBody);
            // param acModel: "datcom" puts each wing panel's aerodynamic centre where DATCOM's wing-alone charts put the
            // whole wing's (FARDebugValues.datcomAerodynamicCenter), "far" FAR's own rule; FAR's setting by default
            string acModel = ctx.Param("acModel", "");
            FARDebugValues.datcomAerodynamicCenter = acModel == "datcom" || acModel != "far" && savedDatcomAc;
            // param downwash: a tail meets the downwash of the wing ahead (FARDebugValues.wingDownwash)
            FARDebugValues.wingDownwash = ctx.ParamBool("downwash", savedDownwash);
            // param combinedChord: a wing and the control surface on its trailing edge lift as one section
            // (FARDebugValues.combinedChordCenter)
            FARDebugValues.combinedChordCenter = ctx.ParamBool("combinedChord", savedCombinedChord);
            // param slenderBody: the body's lift by slender-body theory, its afterbody's download too
            // (FARDebugValues.slenderBodyLift)
            FARDebugValues.slenderBodyLift = ctx.ParamBool("slenderBody", savedSlenderBody);
            // param supStrip: a wing's body strip lift supersonic too (FARDebugValues.supersonicBodyStrip)
            FARDebugValues.supersonicBodyStrip = ctx.ParamBool("supStrip", savedSupStrip);
            // param wingBody: supersonic wing-body interference on a wing on a body (FARDebugValues.supersonicWingBody)
            FARDebugValues.supersonicWingBody = ctx.ParamBool("wingBody", savedWingBody);
            // param supBody: supersonic body lift past the nose (FARDebugValues.supersonicBodyLift)
            FARDebugValues.supersonicBodyLift = ctx.ParamBool("supBody", savedSupBody);
            // param planformEdge: the supersonic lift's leading edge the lifting planform's, chines ahead of the root in it
            // (FARDebugValues.planformEdge)
            FARDebugValues.planformEdge = ctx.ParamBool("planformEdge", savedPlanformEdge);
            // param flatBody: no supersonic wing-body interference for a wing on a flat body (FARDebugValues.flatBodyWing)
            FARDebugValues.flatBodyWing = ctx.ParamBool("flatBody", savedFlatBody);
            // param linearFlap: a control surface hinged behind a wing adds its section's lift in proportion to its deflection
            // (FARDebugValues.linearFlapLift)
            FARDebugValues.linearFlapLift = ctx.ParamBool("linearFlap", savedLinearFlap);
            // param rigidVoxels: the voxel model from the as-built shape, not the flexed one (FARDebugValues.rigidVoxelPose)
            FARDebugValues.rigidVoxelPose = ctx.ParamBool("rigidVoxels", savedRigidVoxels);
            // param intakeLift: slender-body lift on the body's outside, the intakes' area in (FARDebugValues.intakeBodyLift)
            FARDebugValues.intakeBodyLift = ctx.ParamBool("intakeLift", savedIntakeLift);
            // param wakeDw: a supersonic tail's downwash at least the wing's trailing vortices' (FARDebugValues.supersonicWakeDownwash)
            FARDebugValues.supersonicWakeDownwash = ctx.ParamBool("wakeDw", savedWakeDw);
            // param bodyAxes: body sections' axes along the body's own centroids, fins left out (FARDebugValues.bodySectionAxes)
            FARDebugValues.bodySectionAxes = ctx.ParamBool("bodyAxes", savedBodyAxes);
            // param dragSlopes: the supersonic body pressure drag curve's slopes signed right (FARDebugValues.supersonicDragSlopes)
            FARDebugValues.supersonicDragSlopes = ctx.ParamBool("dragSlopes", savedDragSlopes);
            // param detachedNewton: hypersonic wing panels Newtonian past leading-edge shock detachment
            // (FARDebugValues.newtonianDetachedWing)
            FARDebugValues.newtonianDetachedWing = ctx.ParamBool("detachedNewton", savedDetachedNewton);
            // param baseDrag: a blunt base drags subsonic too (FARDebugValues.subsonicBaseDrag)
            FARDebugValues.subsonicBaseDrag = ctx.ParamBool("baseDrag", savedBaseDrag);
            // param plateDrag: supersonic wing drag by its normal force (FARDebugValues.supersonicPlateDrag)
            FARDebugValues.supersonicPlateDrag = ctx.ParamBool("plateDrag", savedPlateDrag);
            // param crossflowEta: the body's crossflow of finite length (FARDebugValues.crossflowFiniteLength)
            FARDebugValues.crossflowFiniteLength = ctx.ParamBool("crossflowEta", savedCrossflowEta);
            // param faceNormal: the body's crossflow on flat faces along their normals (FARDebugValues.crossflowFaceNormal)
            FARDebugValues.crossflowFaceNormal = ctx.ParamBool("faceNormal", savedFaceNormal);
            // param rocketBells: rocket nozzles taken full of their exhaust (FARDebugValues.rocketBellPlume)
            FARDebugValues.rocketBellPlume = ctx.ParamBool("rocketBells", savedRocketBells);
            // param schlichting: turbulent skin friction by the Prandtl-Schlichting law (FARDebugValues.schlichtingFriction)
            FARDebugValues.schlichtingFriction = ctx.ParamBool("schlichting", savedSchlichting);
            // param supBases: bases held open supersonic, with their own base drag (FARDebugValues.supersonicBases)
            FARDebugValues.supersonicBases = ctx.ParamBool("supBases", savedSupBases);
            // param nearField: the sonic body pressure from slender-body theory's near field (FARDebugValues.nearFieldCp)
            FARDebugValues.nearFieldCp = ctx.ParamBool("nearField", savedNearField);
            // param localIncl: steep surfaces' pressure from their own slope (FARDebugValues.localInclination)
            FARDebugValues.localInclination = ctx.ParamBool("localIncl", savedLocalIncl);
            // param airFlow: jet intakes and exhausts in the area distribution (FARDebugValues.airBreathingFlow)
            FARDebugValues.airBreathingFlow = ctx.ParamBool("airFlow", savedAirBreathingFlow);
            // param wetted: skin friction on the wetted surface (FARDebugValues.wettedFriction)
            FARDebugValues.wettedFriction = ctx.ParamBool("wetted", savedWettedFriction);
            // param sonicP: body sonic pressure's sign and nonlinear terms (FARDebugValues.bodySonicPressure)
            FARDebugValues.bodySonicPressure = ctx.ParamBool("sonicP", savedBodySonicPressure);
            // param rise: body transonic rise near mach 1 (FARDebugValues.transonicRise)
            FARDebugValues.transonicRise = ctx.ParamBool("rise", savedTransonicRise);
            // param wingWave: wing wave drag from its thickness (FARDebugValues.wingWaveDrag)
            FARDebugValues.wingWaveDrag = ctx.ParamBool("wingWave", savedWingWaveDrag);
            // param wingLift: supersonic wing lift by the whole wing's leading edge (FARDebugValues.supersonicWingLift)
            FARDebugValues.supersonicWingLift = ctx.ParamBool("wingLift", savedSupersonicWingLift);
            // param fixes: fixes to the old model's bugs (FARDebugValues.modelFixes)
            FARDebugValues.modelFixes = ctx.ParamBool("fixes", savedModelFixes);
            // param wingVoxels: a wing panel's shielding counts the voxels it shares with parts on it (FARDebugValues.wingSharedVoxels)
            FARDebugValues.wingSharedVoxels = ctx.ParamBool("wingVoxels", savedWingVoxels);
            TellChanged(optionsBefore);
            if (!recommendedOn)
                recommended?.Switch(false);
        }

        // the model options as the run has them, for the summary's model line
        private static string ModelLine() =>
            $"FAR whole-wing aspect ratio {(FARDebugValues.wholeWingAspectRatio ? "on" : "off")}, body crossflow by shape " +
                            $"{(FARDebugValues.newtonianBodyCrossflow ? "on" : "off")}, wing aerodynamic centre " +
                            $"{(FARDebugValues.datcomAerodynamicCenter ? "DATCOM's" : "FAR's")}, downwash at the tail " +
                            $"{(FARDebugValues.wingDownwash ? "DATCOM's" : "none")}, control surfaces lifting " +
                            $"{(FARDebugValues.combinedChordCenter ? "with their wing" : "on their own")}, body lift " +
                            $"{(FARDebugValues.slenderBodyLift ? "slender-body theory's" : "FAR's")}, body strip lift " +
                            $"{(FARDebugValues.supersonicBodyStrip ? "at any Mach" : "subsonic")}, supersonic wing-body interference " +
                            $"{(FARDebugValues.supersonicWingBody ? "on" : "off")}, supersonic body lift " +
                            $"{(FARDebugValues.supersonicBodyLift ? "past the nose" : "slender")}, supersonic edge " +
                            $"{(FARDebugValues.planformEdge ? "the planform's" : "the wing's")}, wing-body interference on a flat body " +
                            $"{(FARDebugValues.flatBodyWing ? "off" : "on")}, flap lift " +
                            $"{(FARDebugValues.linearFlapLift ? "linear in deflection" : "by AoA (old)")}, voxels from the " +
                            $"{(FARDebugValues.rigidVoxelPose ? "as-built shape" : "flexed shape")}, body lift area " +
                            $"{(FARDebugValues.intakeBodyLift ? "outside" : "ducted")}, supersonic downwash " +
                            $"{(FARDebugValues.supersonicWakeDownwash ? "the wake's at least" : "DATCOM's charts")}, body section axes " +
                            $"{(FARDebugValues.bodySectionAxes ? "the body's" : "all voxels'")}, supersonic body drag slopes " +
                            $"{(FARDebugValues.supersonicDragSlopes ? "smooth" : "old")}, hypersonic wings past shock detachment " +
                            $"{(FARDebugValues.newtonianDetachedWing ? "Newtonian" : "wedge")}, subsonic base drag " +
                            $"{(FARDebugValues.subsonicBaseDrag ? "on" : "off")}, supersonic wing drag " +
                            $"{(FARDebugValues.supersonicPlateDrag ? "by its normal force" : "FAR's")}, body crossflow " +
                            $"{(FARDebugValues.crossflowFiniteLength ? "of finite length" : "infinite cylinder's")}" +
                            $"{(FARDebugValues.crossflowFaceNormal ? " on flat faces along their normals" : "")}" +
                            $"{(FARDebugValues.rocketBellPlume ? ", rocket nozzles full of exhaust" : "")}, turbulent friction " +
                            $"{(FARDebugValues.schlichtingFriction ? "Prandtl-Schlichting" : "1/5-power")}, bases " +
                            $"{(FARDebugValues.supersonicBases ? "held open supersonic" : "closed")}, sonic body pressure " +
                            $"{(FARDebugValues.nearFieldCp ? "near-field" : "far-field")}, steep surfaces " +
                            $"{(FARDebugValues.localInclination ? "by their own slope" : "smoothed")}" +
                            $", jet plumes {(FARDebugValues.airBreathingFlow ? "in the area" : "out")}" +
                            $", skin friction {(FARDebugValues.wettedFriction ? "on the wetted surface" : "FAR's")}" +
                            $", body sonic pressure {(FARDebugValues.bodySonicPressure ? "reworked" : "FAR's")}" +
                            $", transonic rise {(FARDebugValues.transonicRise ? "near Mach 1" : "smoothstep")}" +
                            $", wing wave drag {(FARDebugValues.wingWaveDrag ? "from thickness" : "DATCOM's increment")}" +
                            $", supersonic wing lift {(FARDebugValues.supersonicWingLift ? "by its leading edge" : "FAR's")}" +
                            $", old-model fixes {(FARDebugValues.modelFixes ? "on" : "off")}" +
                            $", Recommended {(ModelOptions.GetGroup(typeof(RecommendedOptions))?.On != false ? "on" : "off")}" +
                            $", hydrodynamics {(FARDebugValues.hydrodynamics ? "on" : "off")}" +
                            "; aerodynamic failures off, " +
                            $"joints unbreakable; attitude held by {FarFlightProbe.HoldMode} (wn {FarFlightProbe.HoldWn:0.#} rad/s)";

        /// <summary>
        /// Into flight: the craft fuelled to its test weight, placed in the air at the first condition with its engines
        /// lit and gear up, and its lengths measured.
        /// </summary>
        private static IEnumerator Start(TestContext ctx, Aircraft a, double mach, double altM, Report r, Frame[] frame)
        {
            // what is measured is the aerodynamics, not the structure: FAR's aerodynamic failures off (the B9 panels'
            // stress limits come from their small masses; Concorde's tore off at cruise dynamic pressure), and the wing
            // model as the run asks (param wholeWing: FAR's whole-wing aspect ratio, else its default)
            FARDebugValues.allowStructuralFailures = false;
            CheatOptions.UnbreakableJoints = true;   // Concorde's light B9 panels' joints part under its wing loads
            // power for the controls: FAR moves a control surface only while its part is controllable, and a craft with no
            // engine runs its probe core flat in about eight minutes (the X-15's tail froze where it was from the first
            // supersonic point on)
            CheatOptions.InfiniteElectricity = true;
            // and no crash damage: a craft built without gear (the X-15, the Wright Flyer) sits on its belly or its lower
            // wing on the runway at the start, and its tips broke off there
            CheatOptions.NoCrashDamage = true;
            ApplyModelParams(ctx);
            AeroThrottle = ctx.ParamDouble("aeroThrottle", 0.6);
            // param hold: how the probe keeps the attitude (FarFlightProbe.HoldMode); "teleport" puts every part back
            // at its as-built pose each frame, a rigid craft to set against the flexing one
            FarFlightProbe.HoldMode = ctx.Param("hold", savedHoldMode);
            // param holdWn: the torque hold's natural frequency (rad/s), the probe's own by default
            FarFlightProbe.HoldWn = ctx.ParamDouble("holdWn", savedHoldWn);
            // param quickPlace (default on): each point after the first reached by moving the flying craft there, not through
            // an orbit and off rails again (FarFlightProbe.QuickPlace: 2-4 s a hold saved)
            FarFlightProbe.QuickPlace = ctx.ParamBool("quickPlace", true);
            // param searchFrames: the trim search's holds measure this many frames each, settled as the pitch surfaces stop
            // (the hold measured, once trimmed, 50 and 50)
            searchFrames = (int)ctx.ParamDouble("searchFrames", 25);
            // param holdTrace: the torque hold's pitch terms each frame (holdtrace.csv)
            Flight.HoldTrace = ctx.ParamBool("holdTrace", false) ? new List<string>() : null;
            r.Line("model", ModelLine());
            Vessel v = FlightGlobals.ActiveVessel ?? throw new UITestFailure("no vessel in flight");
            Assert.True(v.vesselName.StartsWith(a.Craft), $"{a.Craft} in flight ({v.vesselName})");
            RecordParts(v);
            Unbreakable(v);   // the joints too, before it sits through the voxelization below
            // the switches FAR reads as it builds the sections (the bases held open, the near-field pressure, the plumes,
            // the friction...) take only at the next voxelization: the craft was voxelized as it loaded, before the params
            // were set (and with the saved settings, which may differ either way)
            {
                FARAeroComponents.FARVesselAero fvaModel = v.GetComponent<FARAeroComponents.FARVesselAero>();
                fvaModel.VesselUpdateEvent(v);
                yield return Wait.Frames(2);
                yield return Wait.Until(() => !Refl.Get<bool>(fvaModel, "_updateQueued") && !fvaModel.VehicleAero.Voxelizing,
                                        60, "FAR's voxelization of the vessel with the model params", shot: false);
                // each part's mesh bounds as the voxel model took them (vessel frame), and the voxel element size:
                // the same craft voxelized slightly differently by which tests had run before it (geobounds.csv)
                FARPartGeometry.VehicleVoxel vox = Refl.Get<FARPartGeometry.VehicleVoxel>(fvaModel.VehicleAero, "_voxel");
                r.Line("voxel", $"element size {(vox != null ? vox.ElementSize : double.NaN):F5} m, rigid pose {FARDebugValues.rigidVoxelPose}");
                foreach (Part gp in v.parts)
                {
                    FARPartGeometry.GeometryPartModule gm = gp.GetComponent<FARPartGeometry.GeometryPartModule>();
                    if (gm == null) continue;
                    Bounds mb = gm.overallMeshBounds;
                    // a control surface's deflection then, and how far the part has turned from its as-built pose
                    ferram4.FARControllableSurface cs = gp.GetComponent<ferram4.FARControllableSurface>();
                    object scr = cs != null ? Refl.TryGet<object>(cs, "_ctrlScratch") : null;
                    double defl = scr != null ? Convert.ToDouble(Refl.Get(scr, "AoAoffset")) : double.NaN;
                    double flexDeg = Quaternion.Angle(v.rootPart.transform.rotation * gp.orgRot, gp.transform.rotation);
                    r.Row("geobounds", "part,id,valid,minX,minY,minZ,maxX,maxY,maxZ,deflDeg,flexDeg", gp.partInfo.name, gp.persistentId, gm.Valid,
                          mb.min.x, mb.min.y, mb.min.z, mb.max.x, mb.max.y, mb.max.z, defl, flexDeg);
                }
            }
            flex = new Flex();
            Unbreakable(v);
            SetMass(v, 0);   // light on the runway (the tanks load full): the gear holds it
            // a craft without gear (the X-15, the Wright Flyer) straight into the air: on the runway it rests on its fin
            // tips and topples, and the install's Collision Enhancer explodes what hits (no crash damage or not)
            bool gear = v.parts.Any(p => p.partInfo.name.StartsWith("KF-") || p.Modules.OfType<ModuleWheelBase>().Any());
            if (gear)
            {
                yield return Wait.Seconds(5);
                v = FlightGlobals.ActiveVessel;
                Intact("on the runway");
            }
            Unbreakable(v);
            int engines = v.parts.Count(a.IsEngine);
            Assert.Equal(a.Engines, engines, $"{a.Name}'s engines (the test mod's parts loaded)");
            yield return FlightTests.Airborne(At(mach, altM, 2));
            v = FlightGlobals.ActiveVessel;
            Intact("placed in the air");
            Unbreakable(v);
            r.Line("fuel", SetMass(v, a.TestMassKg));
            foreach (ModuleEngines e in v.parts.Where(a.IsEngine).SelectMany(p => p.Modules.OfType<ModuleEngines>()))
            {
                if (!e.EngineIgnited) e.Activate();
                // RealFuels' engines (the RO Saturn V's F-1s) spool over seconds at their own rate, which the test's
                // throttle setting doesn't reach: they take their throttle at once (its instantThrottle), as RealFuels
                // has hypergolic ones do; nothing for other engines, which have no such field
                e.GetType().GetField("instantThrottle", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public)?.SetValue(e, true);
            }
            Ctrl.Set(pitch: 0, yaw: 0, roll: 0, throttle: (float)AeroThrottle);
            yield return FarFlightProbe.SpoolAt(At(mach, altM, 2), AeroThrottle);
            frame[0] = Frame.Of(v, a);
            Frame f = frame[0];
            {
                // the dry craft's mass and centre (parts without their resources), and each part's, for placing fuel
                Vector3 axis = v.ReferenceTransform.up, cm = v.CoM;
                double dryM = 0, dryMom = 0;
                foreach (Part p in v.parts)
                {
                    Vector3 at = p.Rigidbody != null ? p.Rigidbody.worldCenterOfMass : p.transform.position;
                    double fromNose = f.CoMFromNose - Vector3.Dot(at - cm, axis);
                    dryM += p.mass;
                    dryMom += p.mass * fromNose;
                    r.Row("partmass", "part,dryT,resourceT,fromNoseM", p.partInfo.name, p.mass, p.GetResourceMass(), fromNose);
                }
                r.Line("dry", $"{dryM:F2} t dry, its centre {dryMom / dryM:F2} m from the nose");
            }
            r.Line("craft", $"{v.vesselName}: {v.parts.Count} parts, {v.GetTotalMass():F2} t, length {f.Length:F2} m (real {F(a.LengthM)}), " +
                            $"CoM {f.CoMFromNose:F2} m from the nose" +
                            (double.IsNaN(f.RefLeFromNose) ? "" : $", wing apex {f.RefLeFromNose:F2} m (CoM at {F(f.PercentChord(a, 0), "F1")}% c0)") +
                            $"; reference S {a.SrefM2} m2, chord {a.MacM} m");
            WingDump(v, a, r, f);
            // param dumpState: every static of FAR's and every simple field of the vessel's part modules (statics.csv,
            // modules.csv), to set a run beside one that came out differently
            if (ctx.ParamBool("dumpState", false))
            {
                StaticsDump(r);
                ModulesDump(v, r);
            }
            CelestialBody b = FlightGlobals.GetHomeBody();
            r.Line("atmosphere", $"real altitude {altM:F0} m flown at {GameAltitude(altM):F0} m (same pressure {Isa.PressurePa(altM) / 1000:F2} kPa); " +
                                 $"standard temperature {Isa.TemperatureK(altM):F1} K, the game's curve {b.GetTemperature(GameAltitude(altM)):F1} K");
        }

        /// <summary>
        /// The static state a test could leave the next: every simple static field and property of FAR's types and the
        /// physics globals (statics.csv), to set a run beside a fresh one
        /// </summary>
        private static void ModulesDump(Vessel v, Report r)
        {
            const BindingFlags inst = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic;
            bool Simple(Type t) => t.IsPrimitive || t.IsEnum || t == typeof(string) || t == typeof(Vector3) || t == typeof(Vector3d) ||
                                   t == typeof(Quaternion);
            for (int i = 0; i < v.parts.Count; ++i)
            {
                Part part = v.parts[i];
                var objs = new List<(string, object)> { ("Part", part) };
                foreach (PartModule m in part.Modules) objs.Add((m.GetType().Name, m));
                foreach (FARWingAerodynamicModel w in part.Modules.OfType<FARWingAerodynamicModel>()) objs.Add(("_scratch", w._scratch));
                foreach ((string name, object o) in objs)
                {
                    if (o == null) continue;
                    for (Type t = o.GetType(); t != null && t != typeof(MonoBehaviour) && t != typeof(object); t = t.BaseType)
                        foreach (FieldInfo fi in t.GetFields(inst | BindingFlags.DeclaredOnly))
                        {
                            if (!Simple(fi.FieldType)) continue;
                            object val;
                            try { val = fi.GetValue(o); } catch { continue; }
                            r.Row("modules", "part,partName,module,member,value", i, part.partInfo.name, name, fi.Name,
                                  Convert.ToString(val, Inv)?.Replace(',', ';'));
                        }
                }
            }
        }

        private static void StaticsDump(Report r)
        {
            const BindingFlags st = BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic;
            bool Simple(Type t) => t.IsPrimitive || t.IsEnum || t == typeof(string) || t == typeof(Vector3) || t == typeof(Vector3d);
            foreach (Type t in typeof(FARWingAerodynamicModel).Assembly.GetTypes().Concat(new[] { typeof(PhysicsGlobals) }))
            {
                if (t.ContainsGenericParameters) continue;
                foreach (FieldInfo fi in t.GetFields(st))
                {
                    if (fi.IsLiteral || !Simple(fi.FieldType)) continue;
                    object val;
                    try { val = fi.GetValue(null); } catch { continue; }
                    r.Row("statics", "type,member,value", t.FullName, fi.Name, Convert.ToString(val, Inv)?.Replace(',', ';'));
                }
                foreach (PropertyInfo pi in t.GetProperties(st))
                {
                    if (!pi.CanRead || pi.GetIndexParameters().Length > 0 || !Simple(pi.PropertyType)) continue;
                    object val;
                    try { val = pi.GetValue(null); } catch { continue; }
                    r.Row("statics", "type,member,value", t.FullName, pi.Name, Convert.ToString(val, Inv)?.Replace(',', ';'));
                }
            }
        }

        /// <summary>Every wing panel as FAR has it at the start (wings.csv), and a line: how many are shielded, their area.</summary>
        private static void WingDump(Vessel v, Aircraft a, Report r, Frame f)
        {
            Vector3 n = v.ReferenceTransform.up, com = v.CoM;
            List<FARWingAerodynamicModel> wings = v.parts.SelectMany(p => p.Modules.OfType<FARWingAerodynamicModel>()).ToList();
            foreach (FARWingAerodynamicModel w in wings)
                r.Row("wings", "part,fromNoseM,sideM,S,MAC,b_2,effectiveAR,shielded,exposedFactor,exposedMax,wettedFraction,tc,sectionTc,liftKN,dragKN,controlSurface",
                      w.part.partInfo.name, f.CoMFromNose - Vector3.Dot(w.part.transform.position - com, n),
                      Vector3.Dot(w.part.transform.position - com, v.ReferenceTransform.right), Num(w, "S"), Num(w, "MAC_actual"),
                      Num(w, "b_2_actual"), Num(w, "EffectiveAR"), Num(w, "isShielded"), Num(w, "NUFAR_areaExposedFactor"),
                      Num(w, "NUFAR_totalExposedAreaFactor"), Num(w, "WettedFraction"), Num(w, "ThicknessRatio"),
                      Num(w, "SectionThicknessRatio"), Num(w, "liftForceWing"), Num(w, "dragForceWing"), w is FARControllableSurface);
            // each panel's planform as FAR models it (root LE, root TE, tip TE, tip LE): m from the nose (aft +), right, up
            var corners = new Vector3[4];
            foreach (FARWingAerodynamicModel w in wings)
            {
                w.PlanformCorners(corners);
                var row = new List<object> { w.part.partInfo.name, w.part.flightID, Num(w, "isShielded"), w is FARControllableSurface };
                foreach (Vector3 c in corners)
                {
                    row.Add(f.CoMFromNose - Vector3.Dot(c - com, n));
                    row.Add(Vector3.Dot(c - com, v.ReferenceTransform.right));
                    row.Add(Vector3.Dot(c - com, -v.ReferenceTransform.forward));
                }
                r.Row("planform", "part,id,shielded,control,x0,y0,z0,x1,y1,z1,x2,y2,z2,x3,y3,z3", row.ToArray());
            }
#if !FAR_UPSTREAM
            // each panel in a wing's downwash: the wing (its largest panel), the tail's arm and height, the wing's span,
            // and d(eps)/d(alpha) at low speed and at Mach 0.9, 1.4 and 2
            foreach (FARWingAerodynamicModel w in wings)
            {
                FARWingInteraction.DownwashSource d = w.WingInteraction?.DownwashFrom();
                if (d == null) continue;
                // and the supersonic charts' wing (taper, leading and trailing edges' tangents) and tail (its leading edge
                // behind the wing's apex at root and tip, its span and height over the wing's semispan)
                WingDownwash.Planform pf = d.Planform;
                r.Row("downwash", "part,fromNoseM,sideM,wing,wingFromNoseM,armM,heightM,spanM,AR,taper,tanLE,tanTE,tailRootXM,tailTipXM," +
                                  "tailSpanRatio,heightRatio,gradient0,gradientM09,gradientM12,gradientM14,gradientM18,gradientM2,gradientM3",
                      w.part.partInfo.name, f.CoMFromNose - Vector3.Dot(w.WingCentroid() - com, n), Vector3.Dot(w.WingCentroid() - com, v.ReferenceTransform.right),
                      d.Wings[0].part.partInfo.name + (d.Wings.Length > 1 ? $" +{d.Wings.Length - 1}" : ""),
                      f.CoMFromNose - Vector3.Dot(d.Wings[0].WingCentroid() - com, n), d.Arm, d.Height, d.Span, pf.AspectRatio,
                      pf.Taper, pf.TanLeadingEdge, pf.TanTrailingEdge, pf.TailRootX, pf.TailTipX, pf.TailSpanRatio, pf.HeightRatio,
                      d.LowSpeedGradient, WingDownwash.Gradient(d.LowSpeedGradient, 0.9, pf), WingDownwash.Gradient(d.LowSpeedGradient, 1.2, pf),
                      WingDownwash.Gradient(d.LowSpeedGradient, 1.4, pf), WingDownwash.Gradient(d.LowSpeedGradient, 1.8, pf),
                      WingDownwash.Gradient(d.LowSpeedGradient, 2, pf), WingDownwash.Gradient(d.LowSpeedGradient, 3, pf));
            }
#endif
            double area = wings.Sum(w => Num(w, "S")), shieldedArea = wings.Where(w => Num(w, "isShielded") > 0).Sum(w => Num(w, "S"));
            r.Line("wings", $"{wings.Count} panels, FAR area {area:F1} m2 (reference {a.SrefM2}), {wings.Count(w => Num(w, "isShielded") > 0)} shielded " +
                            $"({shieldedArea:F1} m2); wetted (skin friction) {wings.Sum(w => Num(w, "S") * Num(w, "WettedFraction")):F1} m2 of it");
            // the whole-wing groups the panels' aspect ratio and sweep come from (FARWingInteraction.WingGroup): members,
            // span, whether the root is on the body (the group's sweep replaces the panels' then), straddling the centerline
            MethodInfo groupFor = typeof(ferram4.FARWingInteraction).GetMethod("GroupForAR", BindingFlags.NonPublic | BindingFlags.Instance);
            var groups = new List<object>();
            foreach (FARWingAerodynamicModel w in wings.Where(w => w.WingInteraction != null))
            {
                object g = groupFor?.Invoke(w.WingInteraction, null);
                if (g == null || groups.Contains(g))
                    continue;
                groups.Add(g);
                var members = Refl.Get<List<FARWingAerodynamicModel>>(g, "Members");
                r.Line("wing group", $"{members?.Count} panels (first {members?.FirstOrDefault()?.part.partInfo.name} at " +
                                     $"{(members?.FirstOrDefault() is FARWingAerodynamicModel m0 ? Vector3.Dot(m0.part.transform.position - v.CoM, v.ReferenceTransform.right) : double.NaN):F2} m): " +
                                     $"span {Num(g, "B2"):F2} m, tip to tip {Num(g, "TipToTip"):F2}, root on body {Refl.Get<bool>(g, "RootOnBody")}, " +
                                     $"on center {Refl.Get<bool>(g, "RootOnCenter")}, straddles {Refl.Get<bool>(g, "Straddles")}, " +
                                     $"half-chord tan {Num(g, "HalfChordTan"):F3}, leading-edge tan {Num(g, "LeadingEdgeTan"):F3}, " +
                                     $"planform edge tan {F(PlanformTan(g, v), "F3")}, root body flatness {F(GroupCall(g, "RootBodyFlatness", v), "F2")}, " +
                                     $"area {Num(g, "Area"):F1} m2");
            }
#if !FAR_UPSTREAM
            // the voxel model's cross-sections before they are merged into the body's sections: each one's area and its
            // body's (the parts that are not wings), in order along the vessel's main axis (xsections.csv)
            FARAeroComponents.VehicleAerodynamics va = v.GetComponent<FARAeroComponents.FARVesselAero>()?.VehicleAero;
            var cross = va == null ? null : Refl.Get<FARPartGeometry.VoxelCrossSection[]>(va, "_vehicleCrossSection");
            if (cross != null)
            {
                int first = Refl.Get<int>(va, "firstSection"), count = Refl.Get<int>(va, "validSectionCount");
                double[] raw = Refl.Get<double[]>(va, "_rawArea");
                Vector3 axis = Refl.Get<Vector3>(va, "_vehicleMainAxis");
                // the tilt (deg) off the main axis of the line through the neighbours' centroids, all the voxels' and the body's
                double Tilt(Vector3d d) => Math.Atan2(Vector3.ProjectOnPlane((Vector3)d, axis).magnitude, Math.Abs(Vector3.Dot((Vector3)d, axis))) * 180 / Math.PI;
                for (int i = first; i <= first + count && i < cross.Length; i++)
                    r.Row("xsections", "index,thicknessM,lengthM,area,bodyArea,rawArea,tiltDeg,bodyTiltDeg", i - first, va.SectionThickness, va.Length, cross[i].area,
                          cross[i].bodyArea, raw != null && i < raw.Length ? raw[i] : double.NaN,
                          i > 0 && i + 1 < cross.Length ? Tilt(cross[i - 1].centroid - cross[i + 1].centroid) : double.NaN,
                          i > 0 && i + 1 < cross.Length ? Tilt(cross[i - 1].bodyCentroid - cross[i + 1].bodyCentroid) : double.NaN);
            }
            // the body model's sections as merged: where each is (m from the nose) and its potential-flow normal force,
            // FAR's and slender-body theory's (area changes, m2) (bodysections.csv)
            var merged = Refl.Get<List<FARAeroComponents.FARAeroSection>>(v.GetComponent<FARAeroComponents.FARVesselAero>(), "_currentAeroSections");
            if (merged != null)
                foreach (FARAeroComponents.FARAeroSection s in merged)
                    r.Row("bodysections", "fromNoseM,upM,potential,slender,axisUpDeg",
                          f.CoMFromNose - Vector3.Dot(s.CentroidWorld() - com, n), Vector3.Dot(s.CentroidWorld() - com, -v.ReferenceTransform.forward),
                          s.PotentialFlowNormalForce, s.SlenderBodyNormalForce,
                          Math.Asin(Mathf.Clamp(Vector3.Dot(s.XRefWorld(), -v.ReferenceTransform.forward), -1, 1)) * 180 / Math.PI);
#endif
            // the body model's friction area: its sections' skin-friction curves at Mach 2 are their surface area alone
            var sections = Refl.Get<List<FARAeroComponents.FARAeroSection>>(v.GetComponent<FARAeroComponents.FARVesselAero>(), "_currentAeroSections");
            if (sections != null)
                r.Line("body", $"skin-friction area (the parts' wetted surface, wings' own apart) {sections.Sum(s => (double)s.xForceSkinFriction.Evaluate(2f)):F1} m2 " +
                               $"over {sections.Count} sections");
            // the body's pressure drag at alpha 0 by Mach, its sections' forward curves summed (drag area m2, and as CD)
            if (sections != null)
                r.Line("body pressure drag", string.Join(", ", new[] { 1.2, 1.5, 2, 2.5, 3, 3.5, 4, 5, 7, 10 }.Select(m =>
                {
                    double d = -sections.Sum(s => s.xForcePressureAoA0.Evaluate(m));
                    return $"M{m:0.#} {d:F2} m2 (CD {d / a.SrefM2:F4})";
                })));
#if !FAR_UPSTREAM
            // the blunt base's subsonic drag area (FARDebugValues.subsonicBaseDrag; computed whether or not it is on) and the
            // base it is on: the last cross-section less the plume behind it
            if (sections != null && cross != null)
            {
                // the section loop runs through firstSection + validSectionCount (numSections + 1 cross-sections)
                int last = Refl.Get<int>(va, "firstSection") + Refl.Get<int>(va, "validSectionCount");
                double baseDrag = -sections.Sum(s => (double)s.SubsonicBaseDrag);
                double[] rawA = Refl.Get<double[]>(va, "_rawArea");
                double baseArea = va.BaseArea;
                var inner = va.InteriorBases;
                double allArea = baseArea + inner.Sum(b => b.area);
                r.Line("base", $"blunt base {baseArea:F2} m2 (plume behind {Refl.Get<double>(va, "_plumeAreaBehindBack"):F2}, last section {(last >= 0 && last < rawA.Length ? rawA[last] : double.NaN):F2}, " +
                               $"smoothed {(last >= 0 && last < cross.Length ? cross[last].area : double.NaN):F2}), {inner.Count} inside the body ({inner.Sum(b => b.area):F2} m2); " +
                               $"subsonic base drag area {baseDrag:F3} m2 (CD {baseDrag / a.SrefM2:F4}, Cp base {(allArea > 0 ? -baseDrag / 0.92 / allArea : 0):F3} over the " +
                               $"{allArea:F2} m2); applied {(FARDebugValues.subsonicBaseDrag ? "yes" : "no")}");
                // the bases inside the body (VehicleAerodynamics.FindInteriorBases): where each ends, its area, its rockets
                double fromFront = Refl.Get<int>(va, "firstSection");
                if (inner.Count > 0)
                    r.Line("bases inside", string.Join("; ", inner.Select(b => $"{(b.index - fromFront) * va.SectionThickness:F2} m from the front {b.area:F2} m2" +
                                                                                (b.rockets != null ? $" ({b.rockets.Count} rocket exits, shares {string.Join(" ", b.rockets.Select(x => x.share.ToString("F3", Inv)))})" : ""))));
                var rockets = sections.SelectMany(s => s.BaseRocketDrags).ToList();
                if (rockets.Count > 0)
                    r.Line("base rockets", $"{rockets.Count} rocket exits in the bases, taking {-rockets.Sum(x => x.drag):F3} m2 of the {baseDrag:F3} m2 of base drag " +
                                           $"(each {string.Join(" ", rockets.Select(x => (-x.drag).ToString("F3", Inv)))}): a running one's is off");
                // the plumes behind the bases with FARDebugValues.supersonicBases (FARAeroSection.BasePlumes)
                FARAeroComponents.FARAeroSection.BasePlumes plumes = sections.Select(sec => sec.Plumes).FirstOrDefault(x => x != null);
                if (plumes != null)
                    r.Line("base plumes", $"{plumes.Rockets.Count} rocket exits behind the bases, {plumes.Rockets.Sum(x => x.exit):F2} m2 of the bases' " +
                                          $"{plumes.BaseArea:F2} m2 (each {string.Join(" ", plumes.Rockets.Select(x => x.exit.ToString("F2", Inv)))})");
                // the steep faces by their own slope (FARDebugValues.localInclination): each knot's forward drag, as CA
                if (FARDebugValues.localInclination)
                    r.Line("local inclination", "forward curve's knots Mach 1/2/5/10/35: removed CA " +
                                                string.Join(" ", va.LocalInclinationRemoved.Select(x => (-x / a.SrefM2).ToString("F3", Inv))) +
                                                ", added CA " +
                                                string.Join(" ", va.LocalInclinationAdded.Select(x => (-x / a.SrefM2).ToString("F3", Inv))) +
                                                "; by part at Mach 2 (CA, slopes, sections): " +
                                                string.Join("; ", va.LocalInclinationByPart.OrderByDescending(x => x.Value.drag).Take(8)
                                                                    .Select(x => $"{x.Key} {x.Value.drag / a.SrefM2:F3} {x.Value.minSlope:F0}-{x.Value.maxSlope:F0} deg " +
                                                                                 $"{x.Value.first * va.SectionThickness:F1}-{x.Value.last * va.SectionThickness:F1} m")));
                r.Line("crossflow", $"body fineness {va.BodyFineness:F2}, finite-length factor eta {(sections.Count > 0 ? sections[0].CrossflowEta : float.NaN):F3}; " +
                                    $"applied {(FARDebugValues.crossflowFiniteLength ? "yes" : "no")}");
            }
#endif
        }

        // ------------------------------------------------------------------------------------------ low speed

        private static bool savedFailures, savedWholeWing, savedJoints, savedNewtonBody, savedPower, savedCrash, savedDatcomAc, savedDownwash, savedQuickPlace, savedCombinedChord, savedSlenderBody, savedSupStrip, savedWingBody, savedSupBody, savedPlanformEdge, savedFlatBody, savedLinearFlap, savedRigidVoxels, savedIntakeLift, savedWakeDw, savedBodyAxes, savedDragSlopes;

        private static bool savedDetachedNewton, savedBaseDrag, savedPlateDrag, savedCrossflowEta, savedFaceNormal, savedRocketBells, savedSchlichting, savedSupBases, savedNearField,
                            savedLocalIncl, savedAirBreathingFlow, savedWettedFriction, savedBodySonicPressure, savedTransonicRise, savedWingWaveDrag, savedSupersonicWingLift, savedModelFixes, savedWingVoxels;
        private static bool savedRecommended = true, savedHydro = true;
        private static string savedHoldMode = FarFlightProbe.HoldMode;
        private static double savedHoldWn = FarFlightProbe.HoldWn;

        private static void SaveSettings()
        {
            // the Recommended group's state; while it is off its options' own settings are saved, read with it on for a
            // moment (Load: nothing else told)
            ModelOptionGroup recommended = ModelOptions.GetGroup(typeof(RecommendedOptions));
            savedRecommended = recommended == null || recommended.On;
            if (!savedRecommended)
                recommended.Load(true);
            savedFailures = FARDebugValues.allowStructuralFailures;
            savedWholeWing = FARDebugValues.wholeWingAspectRatio;
            savedNewtonBody = FARDebugValues.newtonianBodyCrossflow;
            savedDatcomAc = FARDebugValues.datcomAerodynamicCenter;
            savedDownwash = FARDebugValues.wingDownwash;
            savedCombinedChord = FARDebugValues.combinedChordCenter;
            savedSlenderBody = FARDebugValues.slenderBodyLift;
            savedSupStrip = FARDebugValues.supersonicBodyStrip;
            savedWingBody = FARDebugValues.supersonicWingBody;
            savedSupBody = FARDebugValues.supersonicBodyLift;
            savedPlanformEdge = FARDebugValues.planformEdge;
            savedFlatBody = FARDebugValues.flatBodyWing;
            savedLinearFlap = FARDebugValues.linearFlapLift;
            savedRigidVoxels = FARDebugValues.rigidVoxelPose;
            savedIntakeLift = FARDebugValues.intakeBodyLift;
            savedWakeDw = FARDebugValues.supersonicWakeDownwash;
            savedBodyAxes = FARDebugValues.bodySectionAxes;
            savedDragSlopes = FARDebugValues.supersonicDragSlopes;
            savedDetachedNewton = FARDebugValues.newtonianDetachedWing;
            savedBaseDrag = FARDebugValues.subsonicBaseDrag;
            savedPlateDrag = FARDebugValues.supersonicPlateDrag;
            savedCrossflowEta = FARDebugValues.crossflowFiniteLength;
            savedFaceNormal = FARDebugValues.crossflowFaceNormal;
            savedRocketBells = FARDebugValues.rocketBellPlume;
            savedSchlichting = FARDebugValues.schlichtingFriction;
            savedSupBases = FARDebugValues.supersonicBases;
            savedNearField = FARDebugValues.nearFieldCp;
            savedLocalIncl = FARDebugValues.localInclination;
            savedAirBreathingFlow = FARDebugValues.airBreathingFlow;
            savedWettedFriction = FARDebugValues.wettedFriction;
            savedBodySonicPressure = FARDebugValues.bodySonicPressure;
            savedTransonicRise = FARDebugValues.transonicRise;
            savedWingWaveDrag = FARDebugValues.wingWaveDrag;
            savedSupersonicWingLift = FARDebugValues.supersonicWingLift;
            savedModelFixes = FARDebugValues.modelFixes;
            savedWingVoxels = FARDebugValues.wingSharedVoxels;
            savedQuickPlace = FarFlightProbe.QuickPlace;
            savedJoints = CheatOptions.UnbreakableJoints;
            savedPower = CheatOptions.InfiniteElectricity;
            savedCrash = CheatOptions.NoCrashDamage;
            savedHoldMode = FarFlightProbe.HoldMode;
            savedHoldWn = FarFlightProbe.HoldWn;
            savedHydro = FARDebugValues.hydrodynamics;
            if (!savedRecommended)
                recommended.Load(false);
        }

        // FAR's model options put back as SaveSettings found them
        private static void RestoreModelSettings()
        {
            // the options set with the Recommended group on, then the group as it was
            ModelOptionGroup recommended = ModelOptions.GetGroup(typeof(RecommendedOptions));
            recommended?.Switch(true);
            object[] optionsBefore = OptionValues();
            FARDebugValues.hydrodynamics = savedHydro;
            FARDebugValues.allowStructuralFailures = savedFailures;
            FARDebugValues.wholeWingAspectRatio = savedWholeWing;
            FARDebugValues.newtonianBodyCrossflow = savedNewtonBody;
            FARDebugValues.datcomAerodynamicCenter = savedDatcomAc;
            FARDebugValues.wingDownwash = savedDownwash;
            FARDebugValues.combinedChordCenter = savedCombinedChord;
            FARDebugValues.slenderBodyLift = savedSlenderBody;
            FARDebugValues.supersonicBodyStrip = savedSupStrip;
            FARDebugValues.supersonicWingBody = savedWingBody;
            FARDebugValues.supersonicBodyLift = savedSupBody;
            FARDebugValues.planformEdge = savedPlanformEdge;
            FARDebugValues.flatBodyWing = savedFlatBody;
            FARDebugValues.linearFlapLift = savedLinearFlap;
            FARDebugValues.rigidVoxelPose = savedRigidVoxels;
            FARDebugValues.intakeBodyLift = savedIntakeLift;
            FARDebugValues.supersonicWakeDownwash = savedWakeDw;
            FARDebugValues.bodySectionAxes = savedBodyAxes;
            FARDebugValues.supersonicDragSlopes = savedDragSlopes;
            FARDebugValues.newtonianDetachedWing = savedDetachedNewton;
            FARDebugValues.subsonicBaseDrag = savedBaseDrag;
            FARDebugValues.supersonicPlateDrag = savedPlateDrag;
            FARDebugValues.crossflowFiniteLength = savedCrossflowEta;
            FARDebugValues.crossflowFaceNormal = savedFaceNormal;
            FARDebugValues.rocketBellPlume = savedRocketBells;
            FARDebugValues.schlichtingFriction = savedSchlichting;
            FARDebugValues.supersonicBases = savedSupBases;
            FARDebugValues.nearFieldCp = savedNearField;
            FARDebugValues.localInclination = savedLocalIncl;
            FARDebugValues.airBreathingFlow = savedAirBreathingFlow;
            FARDebugValues.wettedFriction = savedWettedFriction;
            FARDebugValues.bodySonicPressure = savedBodySonicPressure;
            FARDebugValues.transonicRise = savedTransonicRise;
            FARDebugValues.wingWaveDrag = savedWingWaveDrag;
            FARDebugValues.supersonicWingLift = savedSupersonicWingLift;
            FARDebugValues.modelFixes = savedModelFixes;
            FARDebugValues.wingSharedVoxels = savedWingVoxels;
            TellChanged(optionsBefore);
            if (!savedRecommended)
                recommended?.Switch(false);
        }

        // every model option's value, for TellChanged
        private static object[] OptionValues() =>
            ModelOptions.All.Select(o => o.IsNumber ? (object)o.Number : o.Value).ToArray();

        // the Changed method of each option set straight to its field since OptionValues (once per method), as the
        // window's Switch would have called it: the wings' groups and neighbours found again
        private static void TellChanged(object[] before)
        {
            var called = new HashSet<string>();
            IReadOnlyList<ModelOption> all = ModelOptions.All;
            for (int i = 0; i < all.Count; i++)
                if (!Equals(all[i].IsNumber ? (object)all[i].Number : all[i].Value, before[i]))
                    all[i].CallChanged(called);
        }

        /// <summary>FAR's settings put back, and the parts left on the vessel recorded (a part lost spoils what followed).</summary>
        private static void Finish(Report r, Aircraft a)
        {
            RestoreModelSettings();
            FarFlightProbe.QuickPlace = savedQuickPlace;
            CheatOptions.UnbreakableJoints = savedJoints;
            CheatOptions.InfiniteElectricity = savedPower;
            CheatOptions.NoCrashDamage = savedCrash;
            FarFlightProbe.HoldMode = savedHoldMode;
            FarFlightProbe.HoldWn = savedHoldWn;
            flex?.Write(r);
            flex = null;
            if (FlightGlobals.ActiveVessel is Vessel v)
                r.Line("end", $"{v.parts.Count} parts on the vessel at the end");
        }

        private static IEnumerator LowSpeed(TestContext ctx, Aircraft a)
        {
            var r = new Report(ctx, a, "lowspeed");
            var frame = new Frame[1];
            SaveSettings();
            bool[] predictors = FarFlightProbe.QuietOtherPredictors();
            try
            {
                yield return Start(ctx, a, a.LowMach, a.LowAltM, r, frame);
                Vessel v = FlightGlobals.ActiveVessel;
                List<FARControllableSurface> flaps = v.parts.SelectMany(p => p.Modules.OfType<FARControllableSurface>()).Where(s => s.isFlap).ToList();
                var saved = flaps.Select(s => (s.maxdeflectFlap, s.flapDeflectionLevel)).ToList();
                double rho0 = Isa.DensityKgM3(0);   // VREF and the like are calibrated airspeeds: sea-level density
                const string head = "config,CLalphaPerDeg,zeroLiftDeg,CLmax,aoaCLmax,peaked,npAftOfCoMm,vs1gKt,vrefKt";
                foreach (double flap in a.FlapsDeg.DefaultIfEmpty(0))
                {
                    string cfg = flap > 0 ? $"flaps {flap:0}" : "clean";
                    ctx.Step($"{a.Name} {cfg}: lift curve at Mach {a.LowMach}, {a.LowAltM:0} m");
                    foreach (FARControllableSurface s in flaps)
                    {
                        s.maxdeflectFlap = (float)Math.Max(flap, 1);
                        s.SetDeflection(flap > 0 ? 3 : 0);
                    }
                    var pts = new List<Point>();
                    yield return Sweep(a, cfg, a.LowMach, a.LowAltM, a.LowAoAs, pts, flaps.Count > 0 ? 150 : 25);
                    r.Add(pts);
                    var linear = pts.Where(p => p.AoADeg <= a.LinearAoAMax).ToList();
                    LinearFit(linear.Select(p => p.AoADeg).ToList(), linear.Select(p => p.CL).ToList(), out double slope, out double cl0);
                    MaxLift(pts, out double clMax, out double aoaMax, out bool peaked);
                    double np = NeutralPointAftOfCoM(a, linear);
                    double m = a.LandingMassKg, vs = Math.Sqrt(2 * m * G0 / (rho0 * a.SrefM2 * clMax)) / Kt;
                    r.Row("curves", head, cfg, slope, -cl0 / slope, clMax, aoaMax, peaked, np, vs, 1.23 * vs);
                    r.Line($"{cfg}.liftCurve", $"CL_alpha {F(slope, "F4")} /deg, zero lift at {F(-cl0 / slope, "F2")} deg, CL {F(cl0, "F3")} at 0 deg; " +
                                               $"neutral point {Where(a, frame[0], np)}");
                    string bound = double.IsNaN(a.CLmaxFor(flap)) ? "" : $" (real at least {a.CLmaxFor(flap):F2})";
                    r.Line($"{cfg}.maxLift", (peaked ? "" : "no peak in the sweep, largest ") + $"CLmax {F(clMax, "F3")}{bound} at {F(aoaMax, "F1")} deg");
                    if (!double.IsNaN(m))
                        r.Line($"{cfg}.speeds", $"at {m / 1000:0.#} t: Vs1g {F(vs, "F1")} kt, 1.23 Vs1g {Vs(1.23 * vs, a.VrefFor(flap), "F1")} kt (VREF)");

                    // the real take-off and approach points in this setting: gear up from the sweep, gear down held anew
                    foreach (LowPoint lp in a.Low.Where(x => x.FlapDeg == flap && !x.GearDown))
                    {
                        double aoa = AlphaForCL(pts, lp.CL), cd = Interp(pts, aoa, p => p.CD);
                        ReportLow(r, lp, aoa, cd, "gear up");
                    }
                    List<LowPoint> down = a.Low.Where(x => x.FlapDeg == flap && x.GearDown).ToList();
                    if (down.Count > 0)
                    {
                        ctx.Step($"{a.Name} {cfg}: gear down");
                        Ctrl.Gear(true);
                        yield return Idle(a.LowMach, a.LowAltM, 4, 400);
                        foreach (LowPoint lp in down)
                        {
                            double guess = AlphaForCL(pts, lp.CL);
                            if (double.IsNaN(guess)) guess = 10;
                            var gp = new List<Point>();
                            yield return Sweep(a, $"{cfg} gear down", a.LowMach, a.LowAltM, new[] { guess - 1.5, guess + 1.5 }, gp);
                            r.Add(gp);
                            LinearFit(gp.Select(p => p.CL).ToList(), gp.Select(p => p.AoADeg).ToList(), out double k, out double b);
                            double aoa = b + k * lp.CL;
                            LinearFit(gp.Select(p => p.AoADeg).ToList(), gp.Select(p => p.CD).ToList(), out double kd, out double bd);
                            ReportLow(r, lp, aoa, bd + kd * aoa, "gear down");
                        }
                        Ctrl.Gear(false);
                        yield return Idle(a.LowMach, a.LowAltM, 4, 400);
                    }
                }
                for (int i = 0; i < flaps.Count; ++i) { flaps[i].maxdeflectFlap = saved[i].Item1; flaps[i].SetDeflection(saved[i].Item2); }
            }
            finally
            {
                FarFlightProbe.ResumeOtherPredictors(predictors);
                Finish(r, a);
                r.Write();
            }
        }

        private static void ReportLow(Report r, LowPoint lp, double aoa, double cd, string gear)
        {
            r.Row("points", "point,gear,CL,aoaDeg,refAoADeg,CD,LD,refLD", lp.Name, gear, lp.CL, aoa, lp.RefAoADeg, cd, lp.CL / cd, lp.RefLD);
            r.Line(lp.Name, $"CL {lp.CL:F3} ({gear}) at {Vs(aoa, lp.RefAoADeg, "F1")} deg, L/D {Vs(lp.CL / cd, lp.RefLD, "F2")}" +
                            (string.IsNullOrEmpty(lp.RefNote) ? "" : $" [{lp.RefNote}]"));
        }

        // ------------------------------------------------------------------------------------------ cruise and Mach

        private sealed class AtClResult
        {
            public double Mach, AoA, CD, ClAlpha, NpAft;
            public List<Point> Pts;
        }

        /// <summary>
        /// One Mach and altitude at a target CL: two angles of attack set the lift slope, two more bracket the angle that
        /// gives the target; CL linear and CD quadratic in CL over the four give the angle and drag there.
        /// </summary>
        private static IEnumerator AtCL(Aircraft a, string name, double mach, double altM, double clTarget, List<Point> all, AtClResult res)
        {
            var pts = new List<Point>();
            yield return Sweep(a, name, mach, altM, new[] { 0.0, 3.0 }, pts);
            double guess = pts[0].AoADeg + (clTarget - pts[0].CL) / (pts[1].CL - pts[0].CL) * (pts[1].AoADeg - pts[0].AoADeg);
            if (double.IsNaN(guess) || Math.Abs(guess) > 15) guess = 3;
            yield return Sweep(a, name, mach, altM, new[] { guess - 1, guess + 1 }, pts);
            all.AddRange(pts);
            LinearFit(pts.Select(p => p.CL).ToList(), pts.Select(p => p.AoADeg).ToList(), out double dAoA, out double aoa0);
            double[] polar = QuadFit(pts.Select(p => p.CL).ToList(), pts.Select(p => p.CD).ToList());
            LinearFit(pts.Select(p => p.AoADeg).ToList(), pts.Select(p => p.CL).ToList(), out double clAlpha, out _);
            res.Mach = pts.Average(p => p.Mach);
            res.AoA = aoa0 + dAoA * clTarget;
            res.CD = Eval(polar, clTarget);
            res.ClAlpha = clAlpha;
            res.NpAft = NeutralPointAftOfCoM(a, pts);
            res.Pts = pts;
        }

        private static IEnumerator Mach(TestContext ctx, Aircraft a, string prefix, IList<FlightPoint> schedule, double clFixed)
        {
            var r = new Report(ctx, a, prefix);
            var frame = new Frame[1];
            var all = new List<Point>();
            SaveSettings();
            bool[] predictors = FarFlightProbe.QuietOtherPredictors();
            double acFirst = double.NaN, refAcFirst = double.NaN;
            try
            {
                yield return Start(ctx, a, schedule[0].Mach, schedule[0].AltM, r, frame);
                foreach (FlightPoint fp in schedule)
                {
                    double cl = !double.IsNaN(fp.CL) ? fp.CL : !double.IsNaN(fp.MassKg) ? WeightCL(a, fp.MassKg, fp.Mach, fp.AltM) : clFixed;
                    ctx.Step($"{a.Name} {fp.Name}: Mach {fp.Mach:F3}, {fp.AltM / Ft:0} ft, CL {cl:F3}");
                    var res = new AtClResult();
                    yield return AtCL(a, fp.Name, fp.Mach, fp.AltM, cl, all, res);
                    double ld = cl / res.CD;
                    var text = new StringBuilder($"Mach {res.Mach:F3}, {fp.AltM / Ft:0} ft: CL {cl:F3} at {F(res.AoA, "F2")} deg, CD {Vs(res.CD, fp.RefCD, "F5")}, " +
                                                 $"L/D {Vs(ld, fp.RefLD, "F2")}; CL_alpha {Vs(res.ClAlpha, fp.RefCLalphaPerDeg, "F4")} /deg");
                    var polarCells = new List<object>();
                    foreach (Polar p in a.Polars)
                    {
                        bool valid = fp.Mach <= p.MachMax;
                        polarCells.Add(valid ? p.CD(cl) : double.NaN);
                        if (valid) text.Append($"; {p.Name} polar CD {p.CD(cl):F5} (FAR x{res.CD / p.CD(cl):F2})");
                    }
                    // the aerodynamic centre (the neutral point at the CoM's height), and how far it has moved since the first point
                    double ac = frame[0].PercentChord(a, res.NpAft);
                    if (double.IsNaN(acFirst)) { acFirst = ac; refAcFirst = fp.RefAcPct; }
                    text.Append($"; neutral point {Where(a, frame[0], res.NpAft)}");
                    if (!double.IsNaN(fp.RefAcPct))
                        text.Append($" (real a.c. {fp.RefAcPct:F1}% c0; moved {F(ac - acFirst, "F1")}% c0 since the first point, real " +
                                    $"{F(fp.RefAcPct - refAcFirst, "F1")})");
                    if (!string.IsNullOrEmpty(fp.RefNote)) text.Append($" [{fp.RefNote}]");
                    r.Line(fp.Name, text.ToString());
                    NeutralPointSplit(r, a, frame[0], fp.Name, res.Pts);
                    r.Row("mach", "point,mach,altFt,CL,aoaDeg,CD,refCD,LD,refLD,CLalphaPerDeg,refCLalphaPerDeg,npAftOfCoMm,acPctC0,refAcPctC0," +
                                  string.Join(",", a.Polars.Select(p => "CD_" + p.Name.Replace(' ', '_'))),
                          new object[] { fp.Name, res.Mach, fp.AltM / Ft, cl, res.AoA, res.CD, fp.RefCD, ld, fp.RefLD, res.ClAlpha, fp.RefCLalphaPerDeg, res.NpAft, ac, fp.RefAcPct }
                              .Concat(polarCells).ToArray());
                }
            }
            finally
            {
                FarFlightProbe.ResumeOtherPredictors(predictors);
                Finish(r, a);
                r.Add(all);
                r.Write();
            }
        }

        // ------------------------------------------------------------------------------------------ engines

        private sealed class EngineResult
        {
            public double Mach, Throttle, ThrustKN, FuelKgH, Tsfc, DragKN, Tpr, QkPa;
        }

        /// <summary>
        /// The engines' thrust and fuel flow, held at a point at a throttle: spooled there, placed again (the placement
        /// spools them down), set to the throttle's steady state and held a frame at a time. Fuel flow from the liquid
        /// fuel the vessel loses over the hold; the intakes' total pressure recovery (AJE) averaged.
        /// </summary>
        private static IEnumerator EngineAt(string name, double mach, double altM, double aoa, double throttle, EngineResult res)
        {
            FarFlightProbe.Condition c = At(mach, altM, aoa, name);
            yield return FarFlightProbe.Place(c);
            Ctrl.Set(throttle: (float)throttle);
            yield return FarFlightProbe.SpoolAt(c, throttle);
            yield return FarFlightProbe.Place(c);
            Ctrl.Set(throttle: (float)throttle);
            FarFlightProbe.SetEngineThrottle(FlightGlobals.ActiveVessel, throttle);
            var samples = new List<FarFlightProbe.Sample>();
            double thrust = 0, tpr = 0, fuel0 = double.NaN, ut0 = double.NaN, fuel1 = double.NaN, ut1 = double.NaN;
            int n = 0, nTpr = 0;
            for (int i = 0; i < 100; ++i)
            {
                int before = samples.Count;
                yield return FarFlightProbe.Hold(c, i == 0 ? 25 : 0, 1, samples, predict: false);
                Intact(c.ToString());
                if (samples.Count == before) continue;
                Vessel v = FlightGlobals.ActiveVessel;
                thrust += v.parts.SelectMany(p => p.Modules.OfType<ModuleEngines>()).Sum(e => e.finalThrust);
                foreach (PartModule inlet in v.parts.SelectMany(p => p.Modules.Cast<PartModule>()).Where(m => m.moduleName == "AJEInlet"))
                {
                    double t = Num(inlet, "overallTPR");
                    if (!double.IsNaN(t)) { tpr += t; ++nTpr; }
                }
                double lf = v.parts.SelectMany(p => p.Resources.Cast<PartResource>()).Where(x => x.resourceName == "LiquidFuel").Sum(x => x.amount);
                if (double.IsNaN(fuel0)) { fuel0 = lf; ut0 = Planetarium.GetUniversalTime(); }
                fuel1 = lf;
                ut1 = Planetarium.GetUniversalTime();
                ++n;
            }
            if (n == 0) throw new UITestFailure($"{name}: no frames held");
            double unitKg = PartResourceLibrary.Instance.GetDefinition("LiquidFuel").density * 1000;
            res.Mach = samples.Average(s => s.Mach);
            res.Throttle = throttle;
            double delta = PressureRatio(altM);   // thrust and fuel flow scale with the pressure (T/delta), a point flown higher
            res.ThrustKN = thrust / n * delta;
            res.FuelKgH = (fuel0 - fuel1) * unitKg / (ut1 - ut0) * 3600 * delta;
            res.Tsfc = res.FuelKgH / (res.ThrustKN * 1000 / G0);   // (kg/h)/kgf, the same number as (lb/h)/lbf
            res.DragKN = samples.Average(s => s.Flight[0]);
            res.QkPa = samples.Average(s => s.QkPa);
            res.Tpr = nTpr > 0 ? tpr / nTpr : double.NaN;
        }

        /// <summary>An engine point at its throttle, or at the throttle that gives its target thrust (two tries, then the secant).</summary>
        private static IEnumerator Engine(EnginePoint ep, EngineResult res)
        {
            if (double.IsNaN(ep.TargetThrustKN))
            {
                yield return EngineAt(ep.Name, ep.Mach, ep.AltM, ep.AoADeg, ep.Throttle, res);
                yield break;
            }
            var lo = new EngineResult();
            var hi = new EngineResult();
            yield return EngineAt(ep.Name, ep.Mach, ep.AltM, ep.AoADeg, 0.6 * ep.MaxThrottle, lo);
            yield return EngineAt(ep.Name, ep.Mach, ep.AltM, ep.AoADeg, ep.MaxThrottle, hi);
            double t = lo.Throttle + (ep.TargetThrustKN - lo.ThrustKN) / (hi.ThrustKN - lo.ThrustKN) * (hi.Throttle - lo.Throttle);
            if (double.IsNaN(t)) t = ep.MaxThrottle;
            t = Math.Max(0.05, Math.Min(ep.MaxThrottle, t));
            yield return EngineAt(ep.Name, ep.Mach, ep.AltM, ep.AoADeg, t, res);
        }

        private const string EngineHead = "point,mach,altFt,throttle,thrustKN,refThrustKN,fuelKgH,refFuelKgH,tsfc,refTsfc,intakeTPR,farDragKN";

        private static void ReportEngine(Report r, EnginePoint ep, EngineResult e)
        {
            r.Row("engines", EngineHead, ep.Name, e.Mach, ep.AltM / Ft, e.Throttle, e.ThrustKN, ep.RefThrustKN, e.FuelKgH, ep.RefFuelKgH, e.Tsfc,
                  ep.RefTsfc, e.Tpr, e.DragKN);
            r.Line(ep.Name, $"Mach {e.Mach:F3}, {ep.AltM / Ft:0} ft, throttle {e.Throttle:F3}: thrust {Vs(e.ThrustKN, ep.RefThrustKN, "F1")} kN, " +
                            $"fuel {Vs(e.FuelKgH, ep.RefFuelKgH, "F0")} kg/h, TSFC {Vs(e.Tsfc, ep.RefTsfc, "F3")} lb/(lbf h), " +
                            $"intake recovery {F(e.Tpr, "F3")}" + (string.IsNullOrEmpty(ep.RefNote) ? "" : $" [{ep.RefNote}]"));
        }

        private sealed class ClimbStep
        {
            public FlightPoint Point;
            public double V, Ps, Thrust, Drag, AoA, CL;
        }

        /// <summary>
        /// The climb the engines and FAR's drag give, by energy: at each point of the schedule, lift equal to the weight
        /// (the angle from a bracket of holds), FAR's drag there and the engines' thrust at the point's throttle; the
        /// specific excess power Ps = (T - D) V / W, the rate of climb along the schedule's speeds Ps / (1 + V/g dV/dh),
        /// and the time to climb and accelerate the sum of the energy height's steps over Ps.
        /// </summary>
        private static IEnumerator Climb(TestContext ctx, Aircraft a, Report r)
        {
            var steps = new List<ClimbStep>();
            foreach (FlightPoint fp in a.Climb)
            {
                ctx.Step($"{a.Name} climb: {fp.Name}");
                var pts = new List<Point>();
                double cl = WeightCL(a, fp.MassKg, fp.Mach, fp.AltM);
                yield return Sweep(a, "climb " + fp.Name, fp.Mach, fp.AltM, new[] { 1.0, 5.0 }, pts);
                LinearFit(pts.Select(p => p.CL).ToList(), pts.Select(p => p.AoADeg).ToList(), out double k, out double b);
                double aoa = b + k * cl;
                var at = new Point();
                yield return Hold(a, "climb " + fp.Name + " at weight", fp.Mach, fp.AltM, aoa, at);
                var e = new EngineResult();
                double throttle = double.IsNaN(fp.Throttle) ? a.ClimbThrottle : fp.Throttle;
                yield return EngineAt("climb " + fp.Name, fp.Mach, fp.AltM, aoa, throttle, e);
                double v = fp.Mach * Isa.SpeedOfSound(fp.AltM);   // the real true airspeed
                double drag = at.CD * 0.7 * Isa.PressurePa(fp.AltM) * fp.Mach * fp.Mach * a.SrefM2 / 1000;   // at the real q
                steps.Add(new ClimbStep { Point = fp, V = v, Thrust = e.ThrustKN, Drag = drag, AoA = aoa, CL = cl,
                                          Ps = (e.ThrustKN - drag) * 1000 * v / (fp.MassKg * G0) });
            }
            double minutes = 0;
            for (int i = 0; i < steps.Count; ++i)
            {
                ClimbStep s = steps[i];
                ClimbStep prev = steps[Math.Max(0, i - 1)], next = steps[Math.Min(steps.Count - 1, i + 1)];
                double dvdh = next.Point.AltM > prev.Point.AltM ? (next.V - prev.V) / (next.Point.AltM - prev.Point.AltM) : 0;
                double roc = s.Ps / (1 + s.V / G0 * dvdh);
                if (i > 0)
                {
                    double dHe = s.Point.AltM - prev.Point.AltM + (s.V * s.V - prev.V * prev.V) / (2 * G0);
                    minutes += s.Ps > 0 && prev.Ps > 0 ? dHe * 0.5 * (1 / s.Ps + 1 / prev.Ps) / 60 : double.NaN;
                }
                r.Row("climb", "point,mach,altFt,massKg,throttle,CL,aoaDeg,thrustKN,farDragKN,psFpm,rocFpm,refRocFpm,minutes",
                      s.Point.Name, s.Point.Mach, s.Point.AltM / Ft, s.Point.MassKg, double.IsNaN(s.Point.Throttle) ? a.ClimbThrottle : s.Point.Throttle,
                      s.CL, s.AoA, s.Thrust, s.Drag, s.Ps / Fpm, roc / Fpm, s.Point.RefRocFpm, minutes);
                r.Line("climb " + s.Point.Name, $"Mach {s.Point.Mach:F3}, {s.Point.MassKg / 1000:0.#} t: CL {s.CL:F3} at {F(s.AoA, "F2")} deg, " +
                                                $"FAR drag {s.Drag:F1} kN, thrust {s.Thrust:F1} kN, Ps {s.Ps / Fpm:F0} ft/min, " +
                                                $"climb {Vs(roc / Fpm, s.Point.RefRocFpm, "F0")} ft/min" +
                                                (string.IsNullOrEmpty(s.Point.RefNote) ? "" : $" [{s.Point.RefNote}]"));
            }
            r.Line("climb.time", $"{F(minutes, "F1")} min from {a.Climb[0].Name} to {a.Climb[a.Climb.Count - 1].Name}" +
                                 (double.IsNaN(a.RefClimbMin) ? "" : $" (real {a.RefClimbMin:F1})") + $" [{a.RefClimbNote}]");
        }

        private static IEnumerator Engines(TestContext ctx, Aircraft a)
        {
            var r = new Report(ctx, a, "engines");
            var frame = new Frame[1];
            SaveSettings();
            bool[] predictors = FarFlightProbe.QuietOtherPredictors();
            try
            {
                yield return Start(ctx, a, a.EnginePoints[0].Mach, a.EnginePoints[0].AltM, r, frame);
                foreach (EnginePoint ep in a.EnginePoints)
                {
                    ctx.Step($"{a.Name} engines: {ep.Name}");
                    var e = new EngineResult();
                    yield return Engine(ep, e);
                    ReportEngine(r, ep, e);
                }
                if (a.Climb.Count > 1)
                    yield return Climb(ctx, a, r);
            }
            finally
            {
                FarFlightProbe.ResumeOtherPredictors(predictors);
                Finish(r, a);
                r.Write();
            }
        }

        // ------------------------------------------------------------------------------------------ a rocket's ascent

        private const double AscentThrottle = 0.05;

        private const string AscentHead = "point,mach,altKm,qkPa,CAoff,CAon,refCAf,refBaseDpNcm2,refCAbase,refCA,thrustKN,farBaseDpNcm2";

        /// <summary>
        /// A rocket along its ascent at zero angle of attack: FAR's axial force coefficient with the engines off (throttle 0:
        /// a rocket's gives no thrust) and at full throttle, beside the real one, the forebody's plus the base's from the
        /// flight's base pressure (its engines running). farBaseDp: the base pressure FAR's power-on total implies, were its
        /// forebody the real one ((refCAf - CAon) q / BaseAreaRatio).
        /// </summary>
        private static IEnumerator Ascent(TestContext ctx, Aircraft a)
        {
            var r = new Report(ctx, a, "ascent");
            var frame = new Frame[1];
            SaveSettings();
            bool[] predictors = FarFlightProbe.QuietOtherPredictors();
            try
            {
                yield return Start(ctx, a, a.Ascent[0].Mach, a.Ascent[0].AltM, r, frame);
                double aeroThrottle = AeroThrottle;
                foreach (AscentPoint ap in a.Ascent)
                {
                    ctx.Step($"{a.Name} ascent: {ap.Name}");
                    // power off: the main throttle closed too (a rocket follows it at once: the engines' own throttle
                    // alone, set once, went straight back to the aero throttle's)
                    var off = new Point();
                    AeroThrottle = 0;
                    Ctrl.Set(throttle: 0);
                    try
                    {
                        yield return Hold(a, ap.Name + " power off", ap.Mach, ap.AltM, 0, off);
                    }
                    finally
                    {
                        AeroThrottle = aeroThrottle;
                    }
                    AscentSplit(a, r, ap.Name, off, frame[0]);
                    // power on at a low throttle: FAR fills the base by a running rocket's nozzle whatever its thrust,
                    // and full thrust (35 MN on 1,500 t) sped the held vehicle up 4-12 % in Mach over the hold
                    var on = new EngineResult();
                    yield return EngineAt(ap.Name + " power on", ap.Mach, ap.AltM, 0, AscentThrottle, on);
                    double caOn = on.DragKN / (on.QkPa * a.SrefM2);
                    double qReal = 0.7 * Isa.PressurePa(ap.AltM) * ap.Mach * ap.Mach;   // Pa, the real point's
                    double caBase = !double.IsNaN(ap.RefCAbase) ? ap.RefCAbase : -a.BaseAreaRatio * ap.RefBaseDpNcm2 * 1e4 / qReal;
                    double refCA = ap.RefCAf + caBase;
                    double farDp = a.BaseAreaRatio > 0 ? (ap.RefCAf - caOn) * on.QkPa * 1000 / a.BaseAreaRatio / 1e4 : double.NaN;
                    r.Row("ascent", AscentHead, ap.Name, on.Mach, ap.AltM / 1000, on.QkPa, off.CD, caOn, ap.RefCAf, ap.RefBaseDpNcm2, caBase,
                          refCA, on.ThrustKN, farDp);
                    string basePressure = double.IsNaN(ap.RefBaseDpNcm2) ? "flight base CA; FAR's base implies " +
                                                                         $"{caOn - ap.RefCAf:+0.000;-0.000} with the real forebody"
                                              : $"base pressure {ap.RefBaseDpNcm2:+0.000;-0.000} N/cm2; FAR's implies {farDp:+0.000;-0.000}";
                    r.Line(ap.Name, $"Mach {on.Mach:F3}, {ap.AltM / 1000:F1} km, q {on.QkPa:F2} kPa: CA power on {Vs(caOn, refCA, "F3")}, " +
                                    $"power off {F(off.CD, "F3")}; real = forebody {ap.RefCAf:F3} + base {caBase:+0.000;-0.000} " +
                                    $"({basePressure}); thrust {on.ThrustKN:F0} kN [{ap.RefNote}]");
                }
            }
            finally
            {
                FarFlightProbe.ResumeOtherPredictors(predictors);
                Finish(r, a);
                r.Write();
            }
        }

        /// <summary>
        /// Where the power-off axial force comes from (split.csv, a line per point): DragSplit's body friction and pressure
        /// and the fins' terms, the rest the subsonic base drag (and anything else); and each body section's pressure and
        /// friction by its station from the nose (splitsections.csv), to place the pressure drag on the shoulders.
        /// </summary>
        private static void AscentSplit(Aircraft a, Report r, string name, Point off, Frame f)
        {
            double[] sp = DragSplitValues(a, off.Mach, out double cf, out double re);
            sp[1] = -sp[1];   // the pressure curves hold a drag negative (a force along the body's forward axis)
            double rest = off.CD - sp.Sum();
            r.Row("split", "point,mach,CAoff,bodyFriction,bodyPressure,finIncrement,finFriction,finInduced,baseAndRest,Re,Cf",
                  name, off.Mach, off.CD, sp[0], sp[1], sp[2], sp[3], sp[4], rest, re, cf);
            r.Line(name + " split", $"CA power off {off.CD:F4}: body friction {sp[0]:F4} (Cf {cf:F5}, Re {re:E2}), body pressure " +
                                    $"{sp[1]:F4}, fins {sp[2] + sp[3]:F4} (wave {sp[2]:F4}, friction {sp[3]:F4}), base and the rest {rest:F4}");
            Vessel v = FlightGlobals.ActiveVessel;
            var sections = Refl.Get<List<FARAeroComponents.FARAeroSection>>(v.GetComponent<FARAeroComponents.FARVesselAero>(), "_currentAeroSections");
            if (sections == null)
                return;
            Vector3 n = v.ReferenceTransform.up, com = v.CoM;
            float m = (float)off.Mach;
#if !FAR_UPSTREAM
            foreach (FARAeroComponents.FARAeroSection s in sections)
                r.Row("splitsections", "point,mach,fromNoseM,pressureCA,frictionCA", name, off.Mach,
                      f.CoMFromNose - Vector3.Dot(s.CentroidWorld() - com, n), -s.xForcePressureAoA0.Evaluate(m) / a.SrefM2,
                      s.xForceSkinFriction.Evaluate(m) * cf / a.SrefM2);
#endif
        }

        // ------------------------------------------------------------------------------------------ the tests

        /// <summary>
        /// The 737-800's lift curve at approach speed, clean and at its flap settings (the HL build: inboard and outboard
        /// trailing-edge flaps, FAR's flap deflection set to each detent; no leading-edge slats, which FAR has no model
        /// for): lift slope, maximum lift, the 1-g stall and reference speeds they give at 60 t, and the angle and L/D
        /// at the real approach (flaps 30, gear down) and take-off (flaps 5, V2) points.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = B737HighLift, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 2400)]
        public static IEnumerator Real737_LowSpeed(TestContext ctx) => LowSpeed(ctx, RealAircraftData.B737HL);

        /// <summary>
        /// The 737-800 in cruise: the drag rise from Mach 0.5 to 0.9 at FL350 at the CL of 65 t at Mach 0.785, beside the
        /// flight-data polars (Sun 2020, OpenAP); the reference L/D from Mach 0.6 to 0.80 Poll and Schumann's model, and
        /// their design cruise point.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = B737, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 2400)]
        public static IEnumerator Real737_Cruise(TestContext ctx) =>
            Mach(ctx, RealAircraftData.B737, "cruise", RealAircraftData.B737.Cruise, RealAircraftData.B737.CruiseCL);

        /// <summary>
        /// The 737-800's CFM56-7B26s: thrust and fuel flow at take-off (beside the type certificate's rating and the ICAO
        /// databank), at FL200, and in cruise at the real cruise drag; then the max-climb rates of climb at 70 t beside
        /// the QRH's and the time to FL350.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = B737, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 2400)]
        public static IEnumerator Real737_Engines(TestContext ctx) => Engines(ctx, RealAircraftData.B737);

        /// <summary>
        /// Concorde at low speed: its lift curve to 26 deg (vortex lift, which FAR has no model for, is a third of the real
        /// lift by 12 deg), and the angle and L/D at the real rotation, second-segment and approach lift coefficients.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Concorde, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 2400)]
        public static IEnumerator RealConcorde_LowSpeed(TestContext ctx) => LowSpeed(ctx, RealAircraftData.Concorde);

        /// <summary>Concorde subsonic and transonic: L/D at its M0.93 cruise and hold, the drag rise through Mach 1 at CL 0.2.</summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Concorde, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 2400)]
        public static IEnumerator RealConcorde_Cruise(TestContext ctx) =>
            Mach(ctx, RealAircraftData.Concorde, "cruise", RealAircraftData.Concorde.Cruise, RealAircraftData.Concorde.CruiseCL);

        /// <summary>
        /// Concorde from Mach 0.5 to 2 along its climb: the aerodynamic centre moving aft (the shift Concorde trims by
        /// moving fuel aft: 6.3% c0 from M0.5 to M2, 9.5% to its peak near M1.02), and L/D at the M2 cruise CL.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Concorde, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 2400)]
        public static IEnumerator RealConcorde_Supersonic(TestContext ctx) =>
            Mach(ctx, RealAircraftData.Concorde, "supersonic", RealAircraftData.Concorde.Supersonic, double.NaN);

        /// <summary>
        /// The F-104G from Mach 0.8 to 1.8 at 35,000 ft: its drag at zero lift and at CL 0.1 beside Lockheed's trimmed flight
        /// polars - the zero-lift drag rise through Mach 1 (3x from M0.9 to M1.2) of a fighter with a thin, sharp,
        /// supersonic-leading-edge wing, the case Concorde's slender delta does not test.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = F104, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 2400)]
        public static IEnumerator RealF104_Supersonic(TestContext ctx) =>
            Mach(ctx, RealAircraftData.F104, "supersonic", RealAircraftData.F104.Supersonic, double.NaN);

        /// <summary>
        /// The Space Shuttle orbiter's hypersonic entry, Mach 24 to 2: lift, drag and L/D at the angle of attack flown
        /// (40 deg to about Mach 12, down to 10 by Mach 2) and in sweeps of 10 to 45 deg at Mach 20, 10, 5 and 2, beside
        /// Rockwell's Aerodynamic Design Data Book (FlightGear's tables of it); the pitching moment about the entry CG with
        /// the elevons and body flap neutral. Heating off: the game's thermal model would burn the airframe up.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Orbiter, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealOrbiter_Entry(TestContext ctx) => Entry(ctx, RealAircraftData.Orbiter);

        /// <summary>
        /// The X-15 held at the angles of attack NASA's flights measured it at, Mach 0.65 to 5.7 (and to 24.5 deg), beside
        /// Saltzman and Garringer's full-scale lift and drag (TN D-3343): trimmed, power off, speed brakes closed, the lower
        /// fin on. Heating off.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = X15, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealX15_Flight(TestContext ctx) => Entry(ctx, RealAircraftData.X15);

        /// <summary>
        /// The YF-12A held trimmed at the angles of attack NASA's flights trimmed it at, Mach 0.7 to 3.0, beside the lift
        /// those 1 g trim points imply (Gilyard and Hill, TM-72852): its J58s running, its shock cone inlets on. Heating off.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = YF12, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealYF12_Flight(TestContext ctx) => Entry(ctx, RealAircraftData.YF12);

        /// <summary>
        /// The SR-71A's flight-determined angle-of-attack derivatives, Mach 0.6 to 3.0 (Moes and Iliff, TP-2002-210718 Fig 16):
        /// CNalpha and Cmalpha about 0.25 c from the trimmed holds' +1 deg, on the YF-12A's craft (FlightGear's SR-71
        /// geometry). Heating off.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = YF12, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealSR71_Flight(TestContext ctx) => Entry(ctx, RealAircraftData.SR71);

        /// <summary>
        /// The XB-70A held at the angles of attack of NASA's 0.03-scale tunnel tests, Mach 0.6 to 1.4 (tips 0), beside its
        /// lift, base-corrected drag and pitching moment about 0.25 c (Daugherty, TP-1514 Fig 17): canard flap and elevons
        /// at 0, not trimmed. Heating off.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = XB70, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealXB70_Flight(TestContext ctx) => Entry(ctx, RealAircraftData.XB70);

        /// <summary>RealXB70_Flight's Mach 1.6 to 2.53, the wing tips folded 65 deg (TP-1514 Fig 17).</summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = XB70Tips65, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealXB70Tips65_Flight(TestContext ctx) => Entry(ctx, RealAircraftData.XB70Tips65);

        /// <summary>
        /// The F-104G held trimmed at the angles of attack of Lockheed's 1 g level flight conditions, Mach 1.1 to 2.0, beside
        /// the lift they imply (NASA CR-2144 Table III-2, from LR-10794): its J79 running. Heating off.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = F104, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealF104_Flight(TestContext ctx) => Entry(ctx, RealAircraftData.F104);

        /// <summary>
        /// The Saturn V (AS-503) along its first-stage ascent, Mach 0.54 to 5.6, at zero angle of attack: FAR's axial force with
        /// the F-1s off and running beside the flight's (Boeing D5-15796-1: the forebody's from wind-tunnel data, the base's
        /// from the base pressure AS-503 measured, suction low down and a push on the base above 10 km as the plumes spread).
        /// Heating off.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = SaturnV, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealSaturnV_Ascent(TestContext ctx) => Ascent(ctx, RealAircraftData.SaturnV);

        /// <summary>
        /// RealSaturnV_Ascent on the Saturn V of RO parts in an RP-1 install (RSS's Earth): ROTanks' Katniss Saturn stages,
        /// their S-IC's own fairings and fins, ROCapsules' Apollo and five ROEngines F-1s, no Spine. RealFuels' F-1 lights
        /// once, wants settled propellant and doesn't throttle: the run takes the infinite propellant cheat, which lets it
        /// light at every point on empty tanks (RealFuels waives its ignition and ullage limits under it); it runs at full
        /// thrust whatever the throttle, which FAR's base fill doesn't mind (any running nozzle fills it).
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = "RP-1", Mods = RoMods, StartsAt = StartState.Flight, Craft = SaturnVRo,
                CraftDir = "VAB", LaunchSite = "LaunchPad", TimeoutSec = 3600)]
        public static IEnumerator RealSaturnVRo_Ascent(TestContext ctx)
        {
            bool saved = CheatOptions.InfinitePropellant;
            CheatOptions.InfinitePropellant = true;
            // RealFuels' ullage off too: held at a point the vehicle has no acceleration to settle the propellant, and an
            // unsettled F-1 flames out ("vapor in feed line"), cheat or not; its limited ignitions off with it
            object rf = HarmonyLib.AccessTools.TypeByName("RealFuels.RFSettings")?.GetProperty("Instance", BindingFlags.Static | BindingFlags.Public)?.GetValue(null);
            FieldInfo ullage = rf?.GetType().GetField("simulateUllage"), ignitions = rf?.GetType().GetField("limitedIgnitions");
            object savedUllage = ullage?.GetValue(rf), savedIgnitions = ignitions?.GetValue(rf);
            ullage?.SetValue(rf, false);
            ignitions?.SetValue(rf, false);
            try
            {
                yield return Ascent(ctx, RealAircraftData.SaturnVRo);
            }
            finally
            {
                CheatOptions.InfinitePropellant = saved;
                if (savedUllage != null) ullage.SetValue(rf, savedUllage);
                if (savedIgnitions != null) ignitions.SetValue(rf, savedIgnitions);
            }
        }

        /// <summary>
        /// The Space Shuttle's launch stack along STS-1's ascent, Mach 0.6 to 3.2, at zero angle of attack: FAR's axial force with
        /// the SSMEs and boosters off and running beside the flight's (CP-2283: STS-1's flight-extracted forebody axial force, and
        /// STS-2's base axial force: drag low down, a push on the bases above 14 km as the plumes spread). Heating off.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Shuttle, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealShuttle_Ascent(TestContext ctx) => Ascent(ctx, RealAircraftData.Shuttle);

        /// <summary>
        /// Screenshots of crafts in the SPH from several sides (nose, side, top, quarter, and low from ahead), to check a
        /// craft built from an external model before it is flown. Param crafts: the crafts' names (default
        /// the X-15), '|' between. Explicit: a look, not a check.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods, StartsAt = StartState.Sph, Craft = X15, CraftDir = "SPH",
                TimeoutSec = 900)]
        public static IEnumerator RealCraft_Views(TestContext ctx) => Views(ctx, X15);

        /// <summary>RealCraft_Views of the Orbiter's Mk3 build and its Spine build (TweakScale for the Mk3's body).</summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = MkThreeMods, StartsAt = StartState.Sph, Craft = OrbiterMk3,
                CraftDir = "SPH", TimeoutSec = 900)]
        public static IEnumerator RealOrbiterMk3_Views(TestContext ctx) => Views(ctx, OrbiterMk3 + "|" + Orbiter);

        private static IEnumerator Views(TestContext ctx, string defaultCrafts)
        {
            string[] crafts = ctx.Param("crafts", defaultCrafts).Split('|');
            for (int c = 0; c < crafts.Length; ++c)
            {
                string craft = crafts[c].Trim();
                ctx.Step(craft);
                if (c > 0 || EditorLogic.fetch.ship.shipName != craft)
                    yield return Nav.LoadCraft(ctx, ctx.CraftPath(craft, "SPH"));
                yield return Wait.Until(() => EditorLogic.fetch != null && EditorLogic.fetch.ship != null && EditorLogic.fetch.ship.shipName == craft &&
                                              EditorLogic.RootPart != null, 120, craft + " in the SPH", shot: false);
                yield return Wait.Seconds(3);
                var b = new Bounds(EditorLogic.RootPart.transform.position, Vector3.zero);
                foreach (Part p in EditorLogic.fetch.ship.parts)
                    foreach (Renderer rd in p.GetComponentsInChildren<Renderer>())
                        if (rd.enabled) b.Encapsulate(rd.bounds);
                ctx.Record("bounds_" + craft, $"{b.size}");
                GameEvents.onHideUI.Fire();     // the parts list covered the side view's tail
                // param threeView=1: top, right side and front, level, on a plain background (the validation report's)
                bool three = ctx.ParamBool("threeView", false);
                var views = three
                    ? new[] { ("top", 0.0), ("side", 0.0), ("nose", 0.0) }
                    : new[] { ("nose", 10.0), ("rear", 10.0), ("side", 0.0), ("top", 0.0), ("quarter", 0.0), ("rear-quarter", 0.0), ("side-tail", 0.0), ("nose", -25.0) };
                var hidden = three ? HideAllBut(EditorLogic.fetch.ship.parts) : null;
                ShotGui gui = three ? ShotGui.HideOthers() : null;
                if (three)
                {
                    TestRunner.HideOverlay = true;
                    foreach (Part p in EditorLogic.fetch.ship.parts)
                    {
                        p.SetHighlightType(Part.HighlightType.Disabled);
                        p.SetHighlight(false, false);
                    }
                    // the meshes only (no effects): the framing's box
                    b = new Bounds(EditorLogic.RootPart.transform.position, Vector3.zero);
                    foreach (Part p in EditorLogic.fetch.ship.parts)
                        foreach (Renderer rd in p.GetComponentsInChildren<Renderer>())
                            if (rd.enabled && rd.gameObject.activeInHierarchy && (rd is MeshRenderer || rd is SkinnedMeshRenderer))
                                b.Encapsulate(rd.bounds);
                }
                try
                {
                    foreach ((string view, double above) in views)
                    {
                        Nav.EditorCamera(view, b, above, 0.75, 20);
                        if (three) ThreeViewCamera(view, b);
                        yield return Wait.Seconds(1);
                        yield return Snap.Shot(ctx, three ? $"{craft}-3v-{(view == "nose" ? "front" : view == "side" ? "right" : view)}"
                                                          : $"{craft}-{view}{(above < 0 ? "-below" : "")}");
                    }
                }
                finally
                {
                    if (hidden != null) foreach (Renderer rd in hidden) if (rd != null) rd.enabled = true;
                    gui?.Dispose();
                    if (three)
                    {
                        TestRunner.HideOverlay = false;
                        foreach (Part p in EditorLogic.fetch.ship.parts) p.SetHighlightType(Part.HighlightType.OnMouseOver);
                    }
                }
                GameEvents.onShowUI.Fire();
            }
        }

        /// <summary>Every enabled renderer in the scene but the parts' (the hangar, its props) turned off; returns them.</summary>
        private static List<Renderer> HideAllBut(List<Part> parts)
        {
            var keep = new HashSet<Renderer>(parts.SelectMany(p => p.GetComponentsInChildren<Renderer>(true)));
            var off = new List<Renderer>();
            foreach (Renderer rd in UnityEngine.Object.FindObjectsOfType<Renderer>())
                if (rd.enabled && !keep.Contains(rd) && rd.gameObject.layer != 5)   // 5: UI
                {
                    rd.enabled = false;
                    off.Add(rd);
                }
            return off;
        }

        /// <summary>
        /// The scene cameras posed for a drawing's view of the craft's box: square on from above (nose up the screen), the
        /// right side or the front, the box filling the frame with a margin, on a light grey instead of the sky (the first
        /// camera drawn clears, the rest keep it). The editor's cameras do not stay orthographic, so (as KspTest's
        /// EditorShots) a 6 deg lens from far off, near enough to a parallel view; the near plane just short of the craft.
        /// </summary>
        private static void ThreeViewCamera(string view, Bounds b)
        {
            Vector3 nose = Vector3.ProjectOnPlane(EditorLogic.RootPart.transform.up, Vector3.up);
            if (nose.sqrMagnitude < 1e-4f) nose = Vector3.ProjectOnPlane(EditorLogic.RootPart.transform.forward, Vector3.up);
            nose.Normalize();
            Vector3 right = Vector3.Cross(Vector3.up, nose).normalized;
            float span = 2 * (Mathf.Abs(b.extents.x * right.x) + Mathf.Abs(b.extents.z * right.z));
            float length = 2 * (Mathf.Abs(b.extents.x * nose.x) + Mathf.Abs(b.extents.z * nose.z)), height = 2 * b.extents.y;
            Vector3 look, up;
            float across, upward, depth;
            switch (view)
            {
                case "top": look = Vector3.down; up = nose; across = span; upward = length; depth = height; break;
                case "nose": look = -nose; up = Vector3.up; across = span; upward = height; depth = length; break;
                default: look = -right; up = Vector3.up; across = length; upward = height; depth = span; break;
            }
            Camera unity = EditorLogic.fetch.editorCamera ?? Camera.main;
            // the shot is the screen's shape (Snap); the camera's own aspect can be wider: the narrower one
            float aspect = Mathf.Min(unity.aspect, (float)Screen.width / Screen.height);
            float size = 0.58f * Mathf.Max(upward, across / aspect);   // half the height in view, m
            const float fov = 6;
            float dist = size / Mathf.Tan(fov / 2 * Mathf.Deg2Rad);
            var cams = Camera.allCameras.Where(c => c != null && !c.name.StartsWith("UI") && c.targetTexture == null).OrderBy(c => c.depth).ToList();
            // the editor shifts its view right of the parts list (an off-centre projection, put back every frame). The
            // camera stays on the craft's axis (moved across, a long craft seen from ahead is seen askew); the frame
            // takes the shift in, and the report's crop centres the craft again
            string shifted = string.Join(", ", cams.Select(c => $"{c.name} shift {c.projectionMatrix[0, 2]:F3} {c.projectionMatrix[1, 2]:F3}"));
            float shiftX = Mathf.Abs(unity.projectionMatrix[0, 2]), shiftY = Mathf.Abs(unity.projectionMatrix[1, 2]);
            size = 0.58f * Mathf.Max(upward / Mathf.Max(0.5f, 1 - shiftY), across / (aspect * Mathf.Max(0.5f, 1 - shiftX)));
            dist = size / Mathf.Tan(fov / 2 * Mathf.Deg2Rad);
            for (int i = 0; i < cams.Count; ++i)
            {
                Camera c = cams[i];
                c.fieldOfView = fov;
                c.transform.rotation = Quaternion.LookRotation(look, up);
                c.transform.position = b.center - look * dist;
                c.nearClipPlane = Mathf.Max(1, dist - depth / 2 - 5);
                c.farClipPlane = Mathf.Max(c.farClipPlane, dist + depth + 300);
                c.clearFlags = i == 0 ? CameraClearFlags.SolidColor : CameraClearFlags.Depth;
                c.backgroundColor = new Color(0.88f, 0.89f, 0.91f, 1f);
            }
            Log.Info($"three-view {view}: aspect {unity.aspect:F3} screen {Screen.width}x{Screen.height} span {span:F1} length {length:F1} height {height:F1} dist {dist:F0} cameras before: {shifted}");
        }

        /// <summary>
        /// The 1903 Wright Flyer, a biplane with a biplane canard, held at the angles NASA Ames' full-scale tunnel test
        /// measured it at, props off, beside its lift and drag (Jex et al., AIAA 2000-0512): the biplane's lift slope and its
        /// drag's growth with lift.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Wright, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 1800)]
        public static IEnumerator RealWright_Tunnel(TestContext ctx) => Entry(ctx, RealAircraftData.Wright);

        /// <summary>
        /// The side force with sideslip (CY per rad of it, on the real reference area) from FAR's static analysis in the SPH,
        /// at +-5 deg about the entry's angle of attack, with the body model's crossflow from the body's outline
        /// (FARDebugValues.newtonianBodyCrossflow) and without, in body axes: beside the STS flight values (Columbia,
        /// Challenger, Discovery) of NASA TM-100555 (Suit and Schiess 1988) fig. 2a, the median of the extracted points in
        /// each Mach's bin read off the scan (Mach 10 and 20 by eye). Below Mach 5 they scatter: the middle half spans about
        /// +-20% (M2.5 -0.45 to -0.73), so ratios of 0.8 to 1.25 there are within it. The preflight data book (Rockwell's
        /// ADDB, FlightGear's CYb) agrees with flight within 10% from Mach 3.5 up but sits in the flight points' most negative
        /// quarter at Mach 2.5 to 3 (-0.81, -0.75). The body's flat sides meet a sideslip as its belly meets the angle of
        /// attack.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Sph, Craft = Orbiter, CraftDir = "SPH",
                TimeoutSec = 900)]
        public static IEnumerator RealOrbiter_Sideslip(TestContext ctx) => Sideslip(ctx, RealAircraftData.Orbiter, OrbiterSideslip);

        private static readonly (double, double, double)[] OrbiterSideslip =
        {
            (2.48, 13.0, -0.58), (2.99, 15.0, -0.64), (3.51, 16.5, -0.60), (3.98, 18.0, -0.53), (4.47, 19.5, -0.53),
            (9.98, 36.0, -0.39), (20.0, 40.0, -0.39),
        };

        /// <summary>
        /// The Orbiter's entry on a stock Mk3 body (cockpit, LF 100, LF 50) TweakScaled to the Spine body's width (5.5 m;
        /// 6.35 m tall against its 5.75, 33.0 m long against its 32.4) in place of the Spine's sections, with the same
        /// wings, fin, body flap and gear: how much the body's exact outline matters (RealOrbiter_Entry's data).
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = MkThreeMods, StartsAt = StartState.Flight, Craft = OrbiterMk3,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealOrbiterMk3_Entry(TestContext ctx) => Entry(ctx, RealAircraftData.OrbiterMk3);

        /// <summary>RealOrbiter_Sideslip on the Mk3 build (RealOrbiterMk3_Entry).</summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = MkThreeMods, StartsAt = StartState.Sph, Craft = OrbiterMk3,
                CraftDir = "SPH", TimeoutSec = 900)]
        public static IEnumerator RealOrbiterMk3_Sideslip(TestContext ctx) =>
            Sideslip(ctx, RealAircraftData.OrbiterMk3, OrbiterSideslip);

        /// <summary>
        /// An RP-1 install from CKAN (RSS, RO, RealFuels: RP-1's own dependencies; KSPBurst, which RealAntennas needs and
        /// CKAN doesn't pull in) with the RO part packs it only recommends: ROTanks' modular tanks, ROEngines, ROCapsules;
        /// B9's procedural wings for the fins. The Saturn V of RO parts (RealSaturnVRo_*).
        /// </summary>
        public const string RoMods = "RP-1;RSSTextures4096;KSPBurst;ROTanks;ROEngines;ROCapsules;B9-PWings-Fork;ProceduralParts";

        /// <summary>Mods with TweakScale (Rescaled), which scales the Mk3 build's body.</summary>
        private const string MkThreeMods = Mods + ";TweakScaleRescaled";

        /// <summary>
        /// The Space Shuttle System mod's Orbiter parts (fetched by crafts/sss_orbiter.py, not in git) and B9PartSwitch for
        /// their switches (the tailcone and covers off as the mod starts them)
        /// </summary>
        private const string SssMods = Mods + ";B9PartSwitch;" + @"..\FerramAerospaceResearch.KspTests.Run\mods\SPACE_SHUTTLE_SYSTEM";

        /// <summary>
        /// RealOrbiter_Entry on the Space Shuttle System mod's Orbiter (giuliodondi/Space-Shuttle-System-realistic-
        /// aerodynamics; crafts/sss_orbiter.py): its one-part Orbiter's wing model takes its lift and drag from tables (the
        /// 1985 Operational Aerodynamic Data Book and the mod's deltas, SssShuttleModel.cs) applied over its b_2 x MAC
        /// (367 m2), FAR's body model on the same part's voxels, the fin's, elevons' and body flap's wing models beside: what
        /// a player of that mod flies, against the same flight data. The nose gear (part of the Orbiter) stowed first.
        /// Explicit: the mod's parts are fetched by hand (no licence to keep them here).
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = SssMods, StartsAt = StartState.Flight, Craft = OrbiterSss,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealOrbiterSss_Entry(TestContext ctx)
        {
            Assert.True(FARSpaceShuttleAerodynamicModel.Install(out string why), why);
            try
            {
                Vessel v = FlightGlobals.ActiveVessel;
                var sss = v.parts.SelectMany(p => p.Modules.OfType<FARSpaceShuttleAerodynamicModel>()).ToList();
                Assert.Equal(1, sss.Count, "the Orbiter's FARSpaceShuttleAerodynamicModel");
                ctx.Record("sss wing", $"S {sss[0].S:F1} m2 (b_2 {sss[0].b_2}, MAC {sss[0].MAC}); table at Mach 10, 40 deg: " +
                                       $"{FARSpaceShuttleAerodynamicModel.Table(10, 40 * Math.PI / 180)}");
                yield return SssGearUp(ctx, v.rootPart);
                yield return Entry(ctx, RealAircraftData.OrbiterSss);
            }
            finally
            {
                FARSpaceShuttleAerodynamicModel.Uninstall();
            }
        }

        /// <summary>
        /// Real Solar System for the flown entries: on Kerbin the orbiter can't reach an Earth entry's speed (its orbital
        /// speed is 2.3 km/s), so the point tests place it at the pressure and Mach instead.
        /// </summary>
        public const string RssMods = ";RealSolarSystem;RSSTextures2048;TimeControl";

        /// <summary>
        /// The orbiter's entry flown on RSS Earth from entry interface to Mach 2.5, not held at points: equatorial and
        /// eastbound, the angle of attack held on STS-4's schedule against Mach (the torque hold, surfaces neutral), the bank
        /// on a fixed law (75 deg at 7 km/s falling linearly to 48 deg at Mach 5, out by Mach 2.5) with roll reversals to keep
        /// the heading east. The trajectory (entryflight-traj.csv: altitude, speed, Mach, the air the craft met, bank, heading,
        /// CL and CD on the 249.9 m2 reference) is compared offline with the same law flown on STS-4's flight coefficients in
        /// the logged air (far-validation/entryflight.py). Heating off. Explicit: a slow RSS load and 20 min of flight.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods + RssMods, StartsAt = StartState.Flight, Craft = Orbiter,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 10800)]
        public static IEnumerator RealOrbiter_EntryFlight(TestContext ctx) => EntryFlight(ctx, RealAircraftData.Orbiter);

        /// <summary>RealOrbiter_EntryFlight on the Space Shuttle System mod's Orbiter (RealOrbiterSss_Entry's craft).</summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = SssMods + RssMods, StartsAt = StartState.Flight, Craft = OrbiterSss,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 10800)]
        public static IEnumerator RealOrbiterSss_EntryFlight(TestContext ctx)
        {
            Assert.True(FARSpaceShuttleAerodynamicModel.Install(out string why), why);
            try
            {
                yield return SssGearUp(ctx, FlightGlobals.ActiveVessel.rootPart);
                yield return EntryFlight(ctx, RealAircraftData.OrbiterSss);
            }
            finally
            {
                FARSpaceShuttleAerodynamicModel.Uninstall();
            }
        }

        /// <summary>The entry flight's control law and its log: run each physics frame on the vessel</summary>
        private sealed class EntryFlightPilot : MonoBehaviour
        {
            public Aircraft A;
            public double BankHi, BankLo, VHi, VLo, MachLo, MachOff, DeadbandDeg, RollRate, Wn, LogEvery;
            public double T, BankCmd, Side = 1, PeakG;
            public int Reversals;
            public double StartLat, StartLon;
            public readonly List<string> Rows = new List<string>();
            public const string Head = "t,altKm,speed,mach,rho,soundMs,tempK,pressKPa,lat,lon,rangeKm,headingErrDeg,gammaDeg,bankLawDeg,bankCmdDeg," +
                                       "aoaCmdDeg,holdErrDeg,CL,CD,LD,loadG,qkPa,massT";
            private double nextLog;
            private double[] machs, aoas;

            public void Begin()
            {
                var pts = A.Entry.Where(e => e.Name.EndsWith("entry")).OrderBy(e => e.Mach).ToList();
                machs = pts.Select(e => e.Mach).ToArray();
                aoas = pts.Select(e => e.AoADeg).ToArray();
            }

            public double Aoa(double mach)
            {
                if (mach <= machs[0]) return aoas[0];
                for (int i = 1; i < machs.Length; i++)
                    if (mach <= machs[i]) return aoas[i - 1] + (aoas[i] - aoas[i - 1]) * (mach - machs[i - 1]) / (machs[i] - machs[i - 1]);
                return aoas[aoas.Length - 1];
            }

            public double Law(double mach, double speed)
            {
                if (mach <= MachOff) return 0;
                if (mach < MachLo) return BankLo * (mach - MachOff) / (MachLo - MachOff);
                double x = Math.Max(0, Math.Min(1, (speed - VLo) / (VHi - VLo)));
                return BankLo + (BankHi - BankLo) * x;
            }

            private void FixedUpdate()
            {
                Vessel v = FlightGlobals.ActiveVessel;
                if (v == null || v.packed) return;
                CelestialBody b = v.mainBody;
                double dt = TimeWarp.fixedDeltaTime;
                T += dt;
                Vector3d up = (v.CoMD - b.position).normalized, vel = v.srf_velocity.normalized;
                Vector3d velH = Vector3d.Exclude(up, vel).normalized;
                Vector3d east = Vector3d.Exclude(up, b.getRFrmVel(v.CoMD)).normalized;
                double headErr = Vector3d.Angle(velH, east);
                Vector3d toward = Vector3d.Exclude(velH, east);
                Vector3d liftUp = Vector3d.Exclude(vel, up).normalized, side = Vector3d.Cross(vel, liftUp).normalized;
                double mach = v.mach, law = Law(mach, v.srfSpeed);
                // a roll reversal when the heading has strayed past the deadband and the lift leans away from east
                if (headErr > DeadbandDeg && Vector3d.Dot(side * Side, toward) < 0)
                {
                    Side = -Side;
                    Reversals++;
                }
                double target = Side * law, step = RollRate * dt;
                BankCmd += Math.Max(-step, Math.Min(step, target - BankCmd));
                double phi = BankCmd * Math.PI / 180;
                double aoa = Aoa(mach);
                double holdErr = Flight.TorqueHoldAoA(aoa, Wn, false, liftUp * Math.Cos(phi) + side * Math.Sin(phi));
                Vector3 f = Vector3.zero;
                foreach (Part p in v.parts)
                {
                    var m = p.FindModuleImplementing<FARAeroComponents.FARAeroPartModule>();
                    if (m != null) f += m.totalWorldSpaceAeroForce;
                }
                double q = 0.5 * v.atmDensity * v.srfSpeed * v.srfSpeed / 1000, drag = -Vector3d.Dot(f, vel), lift = Vector3d.Exclude(vel, f).magnitude;
                double massT = v.GetTotalMass(), g = f.magnitude / (massT * 9.80665);
                if (v.altitude < 100000) PeakG = Math.Max(PeakG, g);
                if (T < nextLog) return;
                nextLog += LogEvery;
                double cl = q > 0 ? lift / (q * A.SrefM2) : double.NaN, cd = q > 0 ? drag / (q * A.SrefM2) : double.NaN;
                Rows.Add(string.Join(",", new[] { T, v.altitude / 1000, v.srfSpeed, mach, v.atmDensity, v.speedOfSound, v.atmosphericTemperature, v.staticPressurekPa,
                    v.latitude, v.longitude, RangeKm(b, v), headErr, Math.Asin(Math.Max(-1, Math.Min(1, Vector3d.Dot(vel, up)))) * 180 / Math.PI, law, BankCmd,
                    aoa, holdErr, cl, cd, cl / cd, g, q, massT }.Select(x => x.ToString("G7", Inv))));
            }

            public double RangeKm(CelestialBody b, Vessel v)
            {
                double p1 = StartLat * Math.PI / 180, p2 = v.latitude * Math.PI / 180, dl = (v.longitude - StartLon) * Math.PI / 180;
                double h = Math.Sin((p2 - p1) / 2) * Math.Sin((p2 - p1) / 2) + Math.Cos(p1) * Math.Cos(p2) * Math.Sin(dl / 2) * Math.Sin(dl / 2);
                return 2 * b.Radius * Math.Asin(Math.Min(1, Math.Sqrt(h))) / 1000;
            }
        }

        /// <summary>RealOrbiter_EntryFlight's flight (see there). Params: startAltKm (121.9), startSpeed (7350 m/s, the air's),
        /// startGammaDeg (-1.2), bankHi (75) at vHi (7000 m/s) to bankLo (48) at Mach 5, out by endMach (2.5), deadbandDeg (10),
        /// rollRate (10 deg/s), holdWn (15), hyper (10: TimeControl's hyper-warp rate attempted, at physics accuracy 1 - the
        /// 0.02 s step kept, frames skipped; 0 off), physWarp (0: the rate index, without hyper-warp), maxSec (3000).</summary>
        private static IEnumerator EntryFlight(TestContext ctx, Aircraft a)
        {
            var r = new Report(ctx, a, "entryflight");
            var frame = new Frame[1];
            SaveSettings();
            bool[] predictors = FarFlightProbe.QuietOtherPredictors();
            bool heat = CheatOptions.IgnoreMaxTemperature;
            EntryFlightPilot pilot = null;
            try
            {
                CheatOptions.IgnoreMaxTemperature = true;
                yield return Start(ctx, a, a.EntryStartMach, a.EntryStartAltM, r, frame);
                Vessel v = FlightGlobals.ActiveVessel;
                CelestialBody b = v.mainBody;
                Assert.True(b.Radius > 6e6, $"an Earth-sized home body (RSS) for an orbital entry: {b.bodyName}, radius {b.Radius / 1000:F0} km");
                double h0 = ctx.ParamDouble("startAltKm", 121.9) * 1000, vRel = ctx.ParamDouble("startSpeed", 7350);
                double gam = ctx.ParamDouble("startGammaDeg", -1.2) * Math.PI / 180, endMach = ctx.ParamDouble("endMach", 2.5);
                double maxSec = ctx.ParamDouble("maxSec", 3000);
                // the inertial state of an eastbound equatorial pass at that air-relative speed, and the orbit through it
                double r0 = b.Radius + h0, mu = b.gravParameter, omega = 2 * Math.PI / b.rotationPeriod;
                double vh = vRel * Math.Cos(gam) + omega * r0, vv = vRel * Math.Sin(gam), vin2 = vh * vh + vv * vv;
                double sma = -mu / (2 * (vin2 / 2 - mu / r0)), hAng = r0 * vh, ecc = Math.Sqrt(Math.Max(0, 1 - hAng * hAng / (mu * sma)));
                double peAlt = sma * (1 - ecc) - b.Radius, apAlt = sma * (1 + ecc) - b.Radius;
                r.Line("body", $"{b.bodyName}: radius {b.Radius:F0} m, mu {mu:E6}, rotation {b.rotationPeriod:F1} s, atmosphere {b.atmosphereDepth / 1000:F0} km");
                r.Line("start orbit", $"{peAlt / 1000:F1} x {apAlt / 1000:F1} km, equatorial, descending through {h0 / 1000:F1} km at {Math.Sqrt(vin2):F0} m/s " +
                                      $"inertial ({vRel:F0} m/s air-relative, {gam * 180 / Math.PI:F2} deg)");
                ctx.Step($"{a.Name}: entry from {h0 / 1000:F1} km");
                Flight.SetOrbitDescendingAt(peAlt, apAlt, 0, 0, 0, h0);
                yield return Wait.Seconds(2);
                yield return Wait.Until(() => !FlightGlobals.ActiveVessel.packed, 60, "off rails");
                v = FlightGlobals.ActiveVessel;
                pilot = v.gameObject.AddComponent<EntryFlightPilot>();
                pilot.A = a;
                pilot.BankHi = ctx.ParamDouble("bankHi", 75);
                pilot.BankLo = ctx.ParamDouble("bankLo", 48);
                pilot.VHi = ctx.ParamDouble("vHi", 7000);
                pilot.VLo = 1550;
                pilot.MachLo = 5;
                pilot.MachOff = endMach;
                pilot.DeadbandDeg = ctx.ParamDouble("deadbandDeg", 10);
                pilot.RollRate = ctx.ParamDouble("rollRate", 10);
                pilot.Wn = ctx.ParamDouble("holdWn", 15);
                pilot.LogEvery = ctx.ParamDouble("logEvery", 1);
                pilot.StartLat = v.latitude;
                pilot.StartLon = v.longitude;
                pilot.Begin();
                pilot.BankCmd = pilot.Law(v.mach, v.srfSpeed);
                {
                    // pointed at the start (in vacuum the hold would swing it round from wherever the orbit left it)
                    Vector3d up = (v.CoMD - b.position).normalized, vel = v.srf_velocity.normalized;
                    Vector3d liftUp = Vector3d.Exclude(vel, up).normalized, side = Vector3d.Cross(vel, liftUp).normalized;
                    double phi = pilot.BankCmd * Math.PI / 180, mach0 = v.srfSpeed / Math.Max(1, v.speedOfSound);
                    Flight.PointAtAoA(pilot.Aoa(mach0), vel, liftUp * Math.Cos(phi) + side * Math.Sin(phi));
                    yield return Wait.Frames(2);
                }
                r.Line("start", $"{v.altitude / 1000:F1} km, {v.srfSpeed:F0} m/s air-relative, Mach {v.mach:F1}, lat {v.latitude:F2} lon {v.longitude:F2}");
                int warp = (int)ctx.ParamDouble("physWarp", 0);
                double hyper = ctx.ParamDouble("hyper", 10);
                bool hyperOn = hyper > 0 && Flight.HyperWarp(hyper, 1.0);
                if (!hyperOn && warp > 0) Flight.PhysicsWarp(warp);
                r.Line("warp", hyperOn ? $"hyper-warp {hyper}x attempted, step {Time.fixedDeltaTime:F3} s" : warp > 0 ? $"physics warp index {warp}" : "none");
                EntryFlightPilot pl = pilot;
                yield return Wait.Until(() => FlightGlobals.ActiveVessel == null || pl.T > 5 && (FlightGlobals.ActiveVessel.mach < endMach ||
                                              FlightGlobals.ActiveVessel.altitude < 5000) || pl.T > maxSec,
                                        maxSec * 3 + 600, "the entry down to Mach " + endMach, shot: false,
                                        detail: () => $"t {pl.T:F0} s, {FlightGlobals.ActiveVessel?.altitude / 1000:F1} km, Mach {FlightGlobals.ActiveVessel?.mach:F2}, bank {pl.BankCmd:F0}");
                if (hyperOn) Flight.HyperWarpOff();
                else if (warp > 0) Flight.PhysicsWarp(0);
                v = FlightGlobals.ActiveVessel;
                Assert.NotNull(v, "the orbiter flying at the end");
                Intact("at the end of the entry");
                r.Line("end", $"t {pilot.T:F0} s, {v.altitude / 1000:F1} km, {v.srfSpeed:F0} m/s, Mach {v.mach:F2}, range {pilot.RangeKm(v.mainBody, v):F0} km, " +
                              $"peak load {pilot.PeakG:F2} g, {pilot.Reversals} roll reversals");
                // the altitude where the flight passed each STS-4 entry point's Mach, against STS-4's: after the highest Mach
                // (the hot upper air puts the first Mach 24 near 107 km, before the craft has come down into the entry)
                var rows = pilot.Rows.Select(x => x.Split(',').Select(c => double.Parse(c, Inv)).ToArray()).ToList();
                int peak = rows.Count == 0 ? 0 : rows.IndexOf(rows.OrderByDescending(x => x[3]).First());
                rows = rows.Skip(peak).ToList();
                foreach (EntryPoint ep in a.Entry.Where(e => e.Name.EndsWith("entry")))
                {
                    var hit = rows.OrderBy(x => Math.Abs(x[3] - ep.Mach)).FirstOrDefault();
                    if (hit == null || Math.Abs(hit[3] - ep.Mach) > 0.5) continue;
                    r.Line("at " + ep.Name, $"{hit[1]:F1} km (STS-4 {ep.AltM / 1000:F0} km), {hit[2]:F0} m/s, t {hit[0]:F0} s, CL {hit[17]:F3} CD {hit[18]:F3} " +
                                            $"L/D {hit[19]:F3} at {hit[15]:F1} deg (STS-4 {ep.RefCL / ep.RefCD:F3}), bank {hit[14]:F0}");
                }
                foreach (string row in pilot.Rows) r.Row("traj", EntryFlightPilot.Head, row);
            }
            finally
            {
                if (pilot != null) UnityEngine.Object.Destroy(pilot);
                Flight.HyperWarpOff();
                CheatOptions.IgnoreMaxTemperature = heat;
                FarFlightProbe.ResumeOtherPredictors(predictors);
                Finish(r, a);
                r.Write();
            }
        }

        /// <summary>
        /// The SSS Orbiter's nose gear (KSPWheel on the Orbiter part itself) stowed through its gear action, waited for
        /// (KSPWheelBase's wheelState RETRACTED) and recorded: in flight before the entry's points, in the SPH before the
        /// screenshots
        /// </summary>
        private static IEnumerator SssGearUp(TestContext ctx, Part orbiter)
        {
            PartModule wheel = orbiter.Modules.Contains("KSPWheelBase") ? orbiter.Modules["KSPWheelBase"] : null;
            PartModule dep = orbiter.Modules.Contains("KSPWheelDeployment") ? orbiter.Modules["KSPWheelDeployment"] : null;
            Assert.NotNull(wheel, "the Orbiter's KSPWheelBase (its nose gear)");
            Assert.NotNull(dep, "the Orbiter's KSPWheelDeployment");
            string State() => Reflect.Get(wheel, "wheelState").ToString();
            ctx.Record("nose gear at start", State());
            if (State() != "RETRACTED")
            {
                // the gear action, on whichever of the part's KSPWheel modules has it (deployAction or toggleGearAction),
                // else the toggle event
                var wheelModules = orbiter.Modules.Cast<PartModule>().Where(m => m.moduleName.StartsWith("KSPWheel")).ToList();
                ctx.Record("nose gear modules", string.Join("; ", wheelModules.Select(m =>
                    $"{m.moduleName}: actions {string.Join(" ", m.Actions.Select(a => a.name))}, events {string.Join(" ", m.Events.Select(e => e.name))}")));
                BaseAction act = wheelModules.Select(m => m.Actions["deployAction"] ?? m.Actions["toggleGearAction"]).FirstOrDefault(a => a != null);
                if (act != null)
                {
                    ctx.Record("nose gear stowed by", $"{act.listParent.module.moduleName}.{act.name}");
                    act.Invoke(new KSPActionParam(KSPActionGroup.Gear, KSPActionType.Deactivate));
                }
                else
                {
                    BaseEvent ev = wheelModules.Select(m => m.Events["toggleGearEvent"] ?? m.Events["toggleDeploy"]).FirstOrDefault(e => e != null);
                    Assert.NotNull(ev, "a gear action or toggle event on the Orbiter's KSPWheel modules");
                    ctx.Record("nose gear stowed by", $"{ev.listParent.module.moduleName}.{ev.name}");
                    ev.Invoke();
                }
            }
            yield return Wait.Until(() => State() == "RETRACTED", 30, "the SSS Orbiter's nose gear stowed", shot: false, detail: State);
            yield return Wait.Seconds(1);
            ctx.Record("nose gear", State());
        }

        /// <summary>
        /// RealCraft_Views of the Space Shuttle System Orbiter (RealOrbiterSss_Entry's craft), and each part's mesh bounds
        /// along the Orbiter's axes (sssparts.csv): the fin and rudder sit as crafts/sss_orbiter.py turned them.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = SssMods, StartsAt = StartState.Sph, Craft = OrbiterSss,
                CraftDir = "SPH", TimeoutSec = 900)]
        public static IEnumerator RealOrbiterSss_Views(TestContext ctx)
        {
            yield return Wait.Until(() => EditorLogic.fetch != null && EditorLogic.RootPart != null, 120, "the SSS Orbiter", shot: false);
            yield return Wait.Seconds(3);
            // param gearUp (default on): the nose gear stowed, as RealOrbiterSss_Entry flies it
            if (ctx.ParamBool("gearUp", true))
                yield return SssGearUp(ctx, EditorLogic.RootPart);
            Transform root = EditorLogic.RootPart.transform;
            // the Orbiter's meshes one by one: each renderer's name, whether drawn, and its extent along the Orbiter's
            // forward axis (its y; the nose at +21.5) and up (its -z)
            var meshes = new StringBuilder("renderer,enabled,active,forwardMin,forwardMax,upMin,upMax,rightMin,rightMax\n");
            foreach (Renderer rd in EditorLogic.RootPart.GetComponentsInChildren<Renderer>(true))
            {
                if (rd.GetComponentInParent<Part>() != EditorLogic.RootPart) continue;
                Mesh m = rd is SkinnedMeshRenderer sk ? sk.sharedMesh : rd.GetComponent<MeshFilter>()?.sharedMesh;
                if (m == null) continue;
                double f0 = double.MaxValue, f1 = double.MinValue, u0 = double.MaxValue, u1 = double.MinValue, r0 = double.MaxValue, r1 = double.MinValue;
                foreach (Vector3 lv in m.vertices)
                {
                    Vector3 o = root.InverseTransformPoint(rd.transform.TransformPoint(lv));
                    f0 = Math.Min(f0, o.y); f1 = Math.Max(f1, o.y); u0 = Math.Min(u0, -o.z); u1 = Math.Max(u1, -o.z);
                    r0 = Math.Min(r0, o.x); r1 = Math.Max(r1, o.x);
                }
                meshes.AppendLine($"{rd.name},{rd.enabled},{rd.gameObject.activeInHierarchy},{f0:F2},{f1:F2},{u0:F2},{u1:F2},{r0:F2},{r1:F2}");
            }
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "sssmeshes.csv"), meshes.ToString());
            var sb = new StringBuilder("part,axis,min,max,atMin,atMax\n");
            foreach (Part p in EditorLogic.fetch.ship.parts)
            {
                var ext = new (double, double)[6];
                for (int i = 0; i < 6; ++i) ext[i] = (double.MaxValue, double.MinValue);
                // the part's own x, y, z bounds, and the vertex furthest along each (where the fin's tip and root are)
                var far = new Vector3[6];
                foreach (MeshFilter mf in p.GetComponentsInChildren<MeshFilter>())
                {
                    if (mf.sharedMesh == null || mf.GetComponentInParent<Part>() != p) continue;
                    Renderer rd = mf.GetComponent<Renderer>();
                    if (rd == null || !rd.enabled) continue;
                    foreach (Vector3 lv in mf.sharedMesh.vertices)
                    {
                        // along the Orbiter: right, forward (its y, the nose) and up (its -z, the back); and the part's own
                        Vector3 w = mf.transform.TransformPoint(lv);
                        Vector3 d = root.InverseTransformPoint(w), o = p.transform.InverseTransformPoint(w);
                        double[] c = { d.x, d.y, -d.z, o.x, o.y, o.z };
                        for (int i = 0; i < 6; ++i)
                            ext[i] = (Math.Min(ext[i].Item1, c[i]), Math.Max(ext[i].Item2, c[i]));
                        for (int i = 0; i < 3; ++i)
                        {
                            if (o[i] <= ext[3 + i].Item1) far[2 * i] = o;
                            if (o[i] >= ext[3 + i].Item2) far[2 * i + 1] = o;
                        }
                    }
                }
                string[] names = { "right", "forward", "up", "own_x", "own_y", "own_z" };
                for (int i = 0; i < 6; ++i)
                    sb.AppendLine($"{p.partInfo.name},{names[i]},{ext[i].Item1:F3},{ext[i].Item2:F3}" +
                                  (i >= 3 ? $",{far[2 * (i - 3)].ToString("F2").Replace(",", " ")},{far[2 * (i - 3) + 1].ToString("F2").Replace(",", " ")}" : ""));
                ctx.Record("part " + p.partInfo.name,
                           $"right {ext[0].Item1:F2}..{ext[0].Item2:F2}, forward {ext[1].Item1:F2}..{ext[1].Item2:F2}, up {ext[2].Item1:F2}..{ext[2].Item2:F2}; " +
                           $"modules {string.Join(" ", p.Modules.Cast<PartModule>().Select(m => m.moduleName))}");
            }
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "sssparts.csv"), sb.ToString());
            // every vertex of the fin and rudder in their own frames, and the Orbiter's (every 7th) in its: for placing them
            var vs = new StringBuilder("part,x,y,z\n");
            foreach (Part p in EditorLogic.fetch.ship.parts.Where(q => q.partInfo.name.StartsWith("ShuttleTail") || q == EditorLogic.RootPart))
            {
                int k = 0;
                foreach (MeshFilter mf in p.GetComponentsInChildren<MeshFilter>())
                {
                    if (mf.sharedMesh == null || mf.GetComponentInParent<Part>() != p) continue;
                    Renderer rd = mf.GetComponent<Renderer>();
                    if (rd == null || !rd.enabled) continue;
                    foreach (Vector3 lv in mf.sharedMesh.vertices)
                        if (p != EditorLogic.RootPart || k++ % 7 == 0)
                        {
                            Vector3 o = p.transform.InverseTransformPoint(mf.transform.TransformPoint(lv));
                            vs.AppendLine($"{p.partInfo.name},{o.x:F3},{o.y:F3},{o.z:F3}");
                        }
                }
            }
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "sssverts.csv"), vs.ToString());
            // and the fin's and rudder's triangles (own frame, each with its mesh's name and the Orbiter-frame normal's x)
            var tris = new StringBuilder("part,mesh,x0,y0,z0,x1,y1,z1,x2,y2,z2\n");
            foreach (Part p in EditorLogic.fetch.ship.parts.Where(q => q.partInfo.name.StartsWith("ShuttleTail")))
                foreach (MeshFilter mf in p.GetComponentsInChildren<MeshFilter>())
                {
                    if (mf.sharedMesh == null || mf.GetComponentInParent<Part>() != p) continue;
                    Renderer rd = mf.GetComponent<Renderer>();
                    if (rd == null || !rd.enabled) continue;
                    Vector3[] v = mf.sharedMesh.vertices;
                    int[] t = mf.sharedMesh.triangles;
                    for (int i = 0; i + 2 < t.Length; i += 3)
                    {
                        tris.Append($"{p.partInfo.name},{mf.name}");
                        for (int j = 0; j < 3; ++j)
                        {
                            Vector3 o = p.transform.InverseTransformPoint(mf.transform.TransformPoint(v[t[i + j]]));
                            tris.Append($",{o.x:F3},{o.y:F3},{o.z:F3}");
                        }
                        tris.AppendLine();
                    }
                }
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "ssstris.csv"), tris.ToString());
            yield return Views(ctx, OrbiterSss);
        }

        /// <summary>As RealOrbiter_Sideslip on round fuselages: the body's outline should change the side force little.</summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Sph, Craft = B737, CraftDir = "SPH",
                TimeoutSec = 900)]
        public static IEnumerator Real737_Sideslip(TestContext ctx) =>
            Sideslip(ctx, RealAircraftData.B737, new[] { (0.5, 2.0, double.NaN), (0.78, 2.0, double.NaN), (0.5, 12.0, double.NaN) });

        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Sph, Craft = Concorde, CraftDir = "SPH",
                TimeoutSec = 900)]
        public static IEnumerator RealConcorde_Sideslip(TestContext ctx) =>
            Sideslip(ctx, RealAircraftData.Concorde, new[] { (0.5, 4.0, double.NaN), (2.0, 4.0, double.NaN), (0.3, 12.0, double.NaN) });

        private static IEnumerator Sideslip(TestContext ctx, Aircraft a, (double mach, double aoa, double refCYb)[] points)
        {
            var r = new Report(ctx, a, "sideslip");
            SaveSettings();
            try
            {
                yield return Far.WaitForEditorVoxels();
                yield return Far.Settled(a.Name);
                // the run's model options (the editor's static analysis, not Start's flight), the craft voxelized again
                // with them: FAR reads most of them as it builds its sections
                ApplyModelParams(ctx);
                r.Line("model", ModelLine());
                yield return Far.Revoxelize(a.Name);
                // the static analysis's reference: the wings it counts (InstantConditionSim.Counts)
                double area = EditorLogic.fetch.ship.parts.SelectMany(q => q.Modules.OfType<FARWingAerodynamicModel>())
                                         .Where(w => w is FARControllableSurface || !w.isShielded).Sum(w => Num(w, "S"));
                r.Line("reference", $"the static analysis's area {area:F1} m2 (the wings it counts), the real {a.SrefM2:F1} m2");
                const double beta = 5;
                double perRad = area / a.SrefM2 / (2 * beta * Mathf.Deg2Rad);
                foreach ((double mach, double aoa, double refCYb) in points)
                {
                    double[] cyb = new double[2], cnb = new double[2], crb = new double[2], cy0 = new double[2],
                             body = new double[2];
                    for (int on = 0; on < 2; ++on)
                    {
                        FARDebugValues.newtonianBodyCrossflow = on == 1;
                        InstantConditionSimOutput right = Far.Instant(aoa, mach, beta), left = Far.Instant(aoa, mach, -beta),
                                                  zero = Far.Instant(aoa, mach);
                        cyb[on] = (right.Cy - left.Cy) * perRad;
                        // along the body's Y axis, as the data book and the flight extractions give it: the sim's side
                        // force is square to the wind, which turns by beta, so the drag adds its share (CY cos b - CD sin b)
                        body[on] = ((right.Cy - left.Cy) * Math.Cos(beta * Mathf.Deg2Rad) -
                                    (right.Cd + left.Cd) * Math.Sin(beta * Mathf.Deg2Rad)) * perRad;
                        cnb[on] = (right.Cn - left.Cn) / (2 * beta * Mathf.Deg2Rad);
                        crb[on] = (right.C_roll - left.C_roll) / (2 * beta * Mathf.Deg2Rad);
                        cy0[on] = zero.Cy * area / a.SrefM2;
                        Assert.True(!double.IsNaN(cyb[on]) && !double.IsInfinity(cyb[on]), $"M{mach} {aoa} deg: a finite side force");
                        // about the side force at no sideslip (the voxelized body is not quite symmetric: CY at 0)
                        Assert.True(Math.Abs(right.Cy + left.Cy - 2 * zero.Cy) < 0.05 * Math.Abs(right.Cy - left.Cy) + 1e-4,
                                    $"M{mach} {aoa} deg, body crossflow {(on == 1 ? "on" : "off")}: side force equal and opposite " +
                                    $"either side ({right.Cy:G4} / {left.Cy:G4}, {zero.Cy:G4} at none)");
                    }
                    string name = $"M{mach:0.##} {aoa:0.#} deg";
                    r.Line(name, $"CYb body axes {body[1]:F3} /rad with the body's outline, {body[0]:F3} without" +
                                 (double.IsNaN(refCYb) ? "" : $"; STS flight {refCYb:F2} (x{body[1] / refCYb:F2} / x{body[0] / refCYb:F2})") +
                                 $"; wind axes {cyb[1]:F3} / {cyb[0]:F3}" +
                                 $"; static analysis Cnb {cnb[1]:F4} / {cnb[0]:F4}, Crollb {crb[1]:F4} / {crb[0]:F4} per rad; CY at 0 {cy0[1]:G3}");
                    r.Row("sideslip", "mach,aoaDeg,CYbOn,CYbOff,refCYb,CnbOn,CnbOff,CrollbOn,CrollbOff,CY0On,CY0Off,CYbBodyOn,CYbBodyOff",
                          mach, aoa, cyb[1], cyb[0], refCYb, cnb[1], cnb[0], crb[1], crb[0], cy0[1], cy0[0], body[1], body[0]);
                    SideslipParts(r, a, name, mach, aoa, beta, body[1]);
                }
            }
            finally
            {
                RestoreModelSettings();
                r.Write();
            }
        }

        /// <summary>
        /// The side force with sideslip (body axes) by where it comes from: each wing model the static analysis counts (its
        /// force at +-beta along the body's Y axis, the sim's velocity as InstantConditionSim makes it in the SPH with no roll
        /// or rates), summed by part title and whether the panel stands upright (a fin), and the body's as the rest of the
        /// total; per rad on the real reference area. Run after Far.Instant at the point, so the control surfaces are set as
        /// the sim left them.
        /// </summary>
        private static void SideslipParts(Report r, Aircraft a, string name, double mach, double aoa, double beta, double total)
        {
            double sa = Math.Sin(aoa * Mathf.Deg2Rad), ca = Math.Cos(aoa * Mathf.Deg2Rad);
            var byTitle = new SortedDictionary<string, double>();
            double wings = 0;
            foreach (FARWingAerodynamicModel w in EditorLogic.fetch.ship.parts.SelectMany(q => q.Modules.OfType<FARWingAerodynamicModel>()))
            {
                if (!(w is FARControllableSurface) && w.isShielded)
                    continue;
                double d = 0;
                foreach (int s in new[] { 1, -1 })
                {
                    double sb = Math.Sin(s * beta * Mathf.Deg2Rad), cb = Math.Cos(beta * Mathf.Deg2Rad);
                    Vector3d vel = ((Vector3d)Vector3.forward * ca * cb + (Vector3d)Vector3.right * sb -
                                    (Vector3d)Vector3.up * sa * cb).normalized;
                    d += s * Vector3d.Dot(w.ComputeForceEditor(vel, mach, 2), Vector3.right) * 1000;
                }
                d /= a.SrefM2 * 2 * beta * Mathf.Deg2Rad;
                string t = w.part.partInfo.title +
                           (Math.Abs(Vector3.Dot(w.part.partTransform.forward, Vector3.right)) > 0.7f ? " (fin)" : "");
                byTitle[t] = (byTitle.TryGetValue(t, out double x) ? x : 0) + d;
                wings += d;
            }
            r.Line(name + " parts", $"body {total - wings:F3}, wings {wings:F3}: " +
                                    string.Join(", ", byTitle.Where(kv => Math.Abs(kv.Value) > 0.002)
                                                             .Select(kv => $"{kv.Key} {kv.Value:F3}")));
        }

        /// <summary>
        /// FAR's body model's normal force recomputed from its sections as FARAeroSection.CalculateAeroForces makes it, each
        /// section along its own axis, beside the body's normal force measured (the total less the wing model's): the
        /// potential flow's (slender-body theory's, about the section's slender axis with its own flatness factor, blended
        /// to FAR's own with the crossflow Mach; FAR's own times the flatness factor),
        /// the crossflow's (on the body's outline with FARDebugValues.newtonianBodyCrossflow, the cylinder's share and the flat
        /// faces' plate excess apart; else the equivalent diameter's times the flatness factor; times eta), and the part
        /// scalars the force is applied with (bodyLiftMultiplier, the flight integrator's pseudoReDragMult).
        /// </summary>
        private static void BodyCheck(Report r, Aircraft a, string point, Point p, double wCL, double wCD)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            FARAeroComponents.FARVesselAero fva = v.GetComponent<FARAeroComponents.FARVesselAero>();
            var sections = Refl.Get<List<FARAeroComponents.FARAeroSection>>(fva, "_currentAeroSections");
            if (sections == null) return;
            const BindingFlags inst = BindingFlags.NonPublic | BindingFlags.Instance;
            MethodInfo cross = typeof(FARAeroComponents.FARAeroSection).GetMethod("CalculateCrossFlowDrag", BindingFlags.NonPublic | BindingFlags.Static);
            MethodInfo eta = typeof(FARAeroComponents.FARAeroSection).GetMethod("CrossflowFiniteLength", inst);
            Vector3 vel = ((Vector3)v.srf_velocity).normalized;
            double mach = v.mach, pot = 0, round = 0, plateExcess = 0, visc = 0;
            if (p.Loads != null)
            {
                // a predicted point: its velocity in the live craft's frame (its attitude now is not the capture's)
                double ar = p.AoADeg * Math.PI / 180;
                vel = ((float)Math.Cos(ar) * v.ReferenceTransform.up + (float)Math.Sin(ar) * v.ReferenceTransform.forward).normalized;
                mach = p.Mach;
            }
            foreach (FARAeroComponents.FARAeroSection s in sections)
            {
                var data = Refl.Get<List<FARAeroComponents.FARAeroSection.PartData>>(s, "partData");
                if (data == null || data.Count == 0 || data[0].aeroModule == null) continue;
                FARAeroComponents.FARAeroSection.PartData d = data[0];
                Transform t = d.aeroModule.part.partTransform;
                Vector3 xRef = t.TransformDirection(d.xRefVectorPartSpace).normalized;
                Vector3 nRef = t.TransformDirection(d.nRefVectorPartSpace).normalized;
                double cosA = Vector3.Dot(xRef, vel), sin2 = Math.Max(1 - cosA * cosA, 0), sinA = Math.Sqrt(sin2);
                double shape = Math.Sign(cosA) * Math.Sqrt(0.5 + 0.5 * Math.Abs(cosA)) * 2 * sinA * Math.Abs(cosA);
                Vector3 nVec = Vector3.ProjectOnPlane(-vel, xRef).normalized;
                double flat = Num(s, "flatnessRatio");
                double f = Vector3.Dot(nVec, nRef);
                f *= f;
                double nff = (1 / flat) * (1 - f) + flat * f;
                double potF = Math.Max(Num(s, "potentialFlowNormalForce") * shape, 0);
                if (FARDebugValues.slenderBodyLift && Refl.Get<bool>(s, "hasSlenderBody"))
                {
#if FAR_UPSTREAM
                    double hyp = Math.Max(0, Math.Min(1, mach * sinA - 1));
                    hyp *= hyp * (3 - 2 * hyp);
                    double slender = Num(s, "slenderBodyNormalForce") * shape;
                    potF = slender + hyp * (potF - slender);
#else
                    // about the section's slender axis (its tilt across the plane of symmetry taken out), with the flatness
                    // factor by its own direction, apart from the potential flow's (FARAeroSection.CalculateAeroForces);
                    // its share along this section's crossflow direction, which the sum below is along
                    Vector3 sAxis = t.TransformDirection(d.slenderAxisPartSpace).normalized;
                    double cosB = Vector3.Dot(sAxis, vel), sinB = Math.Min(Vector3.Cross(sAxis, vel).magnitude, 1);
                    // the hypersonic blend by the crossflow about that axis too
                    double hyp = Math.Max(0, Math.Min(1, mach * sinB - 1));
                    hyp *= hyp * (3 - 2 * hyp);
                    double slender = Num(s, "slenderBodyNormalForce") * Math.Sign(cosB) * Math.Sqrt(0.5 + 0.5 * Math.Abs(cosB)) *
                                     2 * sinB * Math.Abs(cosB);
                    Vector3 sDir = Vector3.ProjectOnPlane(-vel, sAxis).normalized;
                    double sf = Vector3.Dot(sDir, nRef);
                    sf *= sf;
                    pot += (1 - hyp) * slender * ((1 / flat) * (1 - sf) + flat * sf) * Vector3.Dot(sDir, nVec);
                    potF *= hyp;
#endif
                }
                float mc = (float)(mach * sinA);
                double cyl = (float)cross.Invoke(null, new object[] { mc, 1e7f });
                double e = eta == null ? 1 : (double)eta.Invoke(s, new object[] { (double)mc }); // none on FAR master
                pot += potF * nff;
#if !FAR_UPSTREAM
                if (FARDebugValues.newtonianBodyCrossflow && Refl.Get<bool>(s, "hasNewton"))
                {
                    Vector3 sx = t.TransformDirection(d.sxPartSpace), sy = t.TransformDirection(d.syPartSpace);
                    double cx = Vector3.Dot(nVec, sx), cy = Vector3.Dot(nVec, sy);
                    double plate = FARWingAerodynamicModel.CdMaxFlatPlate(mc, Math.Sqrt(Math.Max(mc * mc - 1, 0.44)));
                    double wX = Num(s, cx > 0 ? "newtonXLo" : "newtonXHi"), wY = Num(s, cy > 0 ? "newtonYLo" : "newtonYHi");
                    double bY = Num(s, "newtonBreadthY"), bX = Num(s, "newtonBreadthX");
                    // the round share's area: the equivalent diameter with the flatness factor along the face's axis
                    double nx = Vector3.Dot(sx, nRef), ny = Vector3.Dot(sy, nRef), viscArea = Num(s, "viscCrossflowDrag");
                    double rX = viscArea * ((1 / flat) * (1 - nx * nx) + flat * nx * nx);
                    double rY = viscArea * ((1 / flat) * (1 - ny * ny) + flat * ny * ny);
                    double all = cx * cx * FARAeroComponents.FARAeroSection.CrossflowOnFace(wX, bY, cyl, plate, rX) +
                                 cy * cy * FARAeroComponents.FARAeroSection.CrossflowOnFace(wY, bX, cyl, plate, rY);
                    double cylOnly = cx * cx * FARAeroComponents.FARAeroSection.CrossflowOnFace(wX, bY, cyl, cyl, rX) +
                                     cy * cy * FARAeroComponents.FARAeroSection.CrossflowOnFace(wY, bX, cyl, cyl, rY);
                    round += cylOnly * sin2 * e;
                    plateExcess += (all - cylOnly) * sin2 * e;
                }
                else
#endif
                    visc += Num(s, "viscCrossflowDrag") * sin2 * cyl * e * nff;
            }
            double sr = a.SrefM2, aoa = p.AoADeg * Mathf.Deg2Rad;
            double cnBody = p.CN - (wCL * Math.Cos(aoa) + wCD * Math.Sin(aoa));
            double bodyLiftMult = v.parts.Average(q => (double)q.bodyLiftMultiplier);
            object fi = v.GetComponents<Component>().FirstOrDefault(c => c.GetType().Name.Contains("FlightIntegrator"));
            double pseudoRe = fi != null ? Num(fi, "pseudoReDragMult") : double.NaN;
            double sum = pot + round + plateExcess + visc;
            r.Row("bodycheck", "point,mach,aoaDeg,CNbodyMeasured,CNsectionsPredicted,CNpotential,CNcrossflowRound,CNcrossflowPlateExcess,CNviscous,sections,bodyLiftMult,pseudoReDragMult",
                  point, p.Mach, p.AoADeg, cnBody, sum / sr, pot / sr, round / sr, plateExcess / sr, visc / sr, sections.Count, bodyLiftMult, pseudoRe);
            r.Line(point + " body", $"body CN measured {cnBody:F4}, FAR's sections give {sum / sr:F4} (potential {pot / sr:F4}, crossflow " +
                                    (visc != 0 ? $"by diameter {visc / sr:F4}" : $"on the outline {(round + plateExcess) / sr:F4}: as round {round / sr:F4}, " +
                                                                               $"the flat faces' plate excess {plateExcess / sr:F4}") +
                                    $"); bodyLiftMultiplier {bodyLiftMult:F3}, pseudoReDragMult {F(pseudoRe, "F3")}");
        }

        /// <summary>A wing group's lifting-planform edge (WingGroup.PlanformEdgeTan, chines ahead of the root in it); NaN for none</summary>
        private static double PlanformTan(object group, Vessel v) => GroupCall(group, "PlanformEdgeTan", v);

        /// <summary>A wing group's method of the vessel (PlanformEdgeTan, RootBodyFlatness); NaN when it has none</summary>
        private static double GroupCall(object group, string name, Vessel v)
        {
            MethodInfo m = group.GetType().GetMethod(name, BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.Instance);
            return m == null ? double.NaN : (double)m.Invoke(group, new object[] { v });
        }

        private static IEnumerator Entry(TestContext ctx, Aircraft a)
        {
            var r = new Report(ctx, a, "entry");
            var frame = new Frame[1];
            var all = new List<Point>();
            SaveSettings();
            bool[] predictors = FarFlightProbe.QuietOtherPredictors();
            bool heat = CheatOptions.IgnoreMaxTemperature;
            try
            {
                CheatOptions.IgnoreMaxTemperature = true;
                yield return Start(ctx, a, a.EntryStartMach, a.EntryStartAltM, r, frame);
                // the body model's sections as FAR merged them: what its crossflow normal force is built from
                var sects = Refl.Get<List<FARAeroComponents.FARAeroSection>>(
                    FlightGlobals.ActiveVessel.GetComponent<FARAeroComponents.FARVesselAero>(), "_currentAeroSections");
                if (sects != null)
                {
                    double sumCross = 0;
                    foreach (FARAeroComponents.FARAeroSection s in sects)
                    {
                        double cross = Num(s, "viscCrossflowDrag"), flat = Num(s, "flatnessRatio");
                        sumCross += cross * flat;
                        r.Row("sections", "index,diameter,flatness,viscCrossflowDrag,potentialFlowNormalForce,merge",
                              sects.IndexOf(s), Num(s, "diameter"), flat, cross, Num(s, "potentialFlowNormalForce"), Num(s, "mergeFactor"));
                    }
                    r.Line("body", $"{sects.Count} sections; crossflow area (diameter x length) x flatness {sumCross:F1} m2: CN at 40 deg " +
                                   $"with the cylinder's 1.2 {1.2 * sumCross * 0.4132 / a.SrefM2:F3}");
                }
                // param only: the points whose names contain it ('|' between several), the rest skipped (a quick look)
                string[] only = ctx.Param("only", "").Split(new[] { '|' }, StringSplitOptions.RemoveEmptyEntries);
                // param trimAt: "flight" (default) trims about the point's real CG where it has one, "com" about the craft's CoM
                bool trimAtFlight = ctx.Param("trimAt", "flight") != "com";
                foreach (EntryPoint ep in a.Entry.Where(e => only.Length == 0 || only.Any(o => e.Name.Contains(o))))
                {
                    ctx.Step($"{a.Name} {ep.Name}: Mach {ep.Mach}, {ep.AltM / 1000:0.#} km, {ep.AoADeg} deg");
                    var p = new Point();
                    var trim = new double[2];
                    double realCg = double.IsNaN(ep.CgFromNoseM) ? a.RefCgFromNoseM : ep.CgFromNoseM;
                    double trimX = trimAtFlight && !double.IsNaN(ep.CgFromNoseM) ? ep.CgFromNoseM : frame[0].CoMFromNose;
                    if (a.EntryTrimmed)
                        yield return HoldTrimmed(a, ep.Name, ep.Mach, ep.AltM, ep.AoADeg, p, trim, (trimX - frame[0].CoMFromNose) / a.MacM);
                    else
                        yield return Hold(a, ep.Name, ep.Mach, ep.AltM, ep.AoADeg, p);
                    all.Add(p);
                    double ld = p.CL / p.CD, refLd = ep.RefCL / ep.RefCD;
                    // the wing model's share: its panels' own coefficients on their areas (the last frame's), the rest the body model's
                    double wCL = 0, wCD = 0, wInd = 0;
                    // the pitching moment's split, about the trim point (nose up +): each panel's normal force (kN, craft up) at its
                    // aerodynamic centre, controls apart, the body model's the vessel's less the panels' (its centre where that puts it)
                    double nW = 0, mW = 0, nC = 0, mC = 0;
                    if (p.Loads != null)
                    {
                        // predicted: the loads the prediction gave each wing model; its own states (stall, interference) are
                        // the prediction's scratch, not kept, so n/a here. Cl and Cd on the panel's area from its force
                        Vessel pv = FlightGlobals.ActiveVessel;
                        double q = p.QkPa;
                        wInd = double.NaN;
                        foreach (PanelLoad pl in p.Loads)
                        {
                            FARWingAerodynamicModel w = pl.W;
                            double s = Num(w, "S");
                            wCL += pl.Lift / q;
                            wCD += pl.Drag / q;
                            double acX = frame[0].CoMFromNose - (Math.Abs(pl.N) > 1e-9 ? pl.M / pl.N : double.NaN);
                            double mAbout = pl.M + pl.N * (trimX - frame[0].CoMFromNose);
                            if (w is FARControllableSurface) { nC += pl.N; mC += mAbout; }
                            else { nW += pl.N; mW += mAbout; }
                            Vector3 upV = -pv.ReferenceTransform.forward;
                            r.Row("entrypanels", "point,part,fromNoseM,sideM,upM,S,control,Cl,Cd,CdInduced,interference,stall,upstream,effAR,e,finalLiftSlope," +
                                                 "normalKN,acFromNoseM",
                                  ep.Name, w.part.partInfo.name, frame[0].CoMFromNose - Vector3.Dot(w.part.transform.position - pv.CoM, pv.ReferenceTransform.up),
                                  Vector3.Dot(w.part.transform.position - pv.CoM, pv.ReferenceTransform.right),
                                  Vector3.Dot(w.part.transform.position - pv.CoM, upV), s, w is FARControllableSurface,
                                  pl.Lift / (q * s), pl.Drag / (q * s), double.NaN, double.NaN, double.NaN, double.NaN, double.NaN, double.NaN, double.NaN,
                                  pl.N, acX);
                        }
                    }
                    else
                    foreach (FARWingAerodynamicModel w in FlightGlobals.ActiveVessel.parts.SelectMany(q => q.Modules.OfType<FARWingAerodynamicModel>())
                                                                     .Where(w => !w.isShielded))
                    {
                        double s = Num(w, "S");
                        wCL += s * Math.Abs(Num(w._scratch, "Cl"));   // a mirrored panel's Cl is of the other sign
                        wCD += s * Num(w._scratch, "Cd");
                        wInd += s * w.CdInduced;
                        Vessel pv = FlightGlobals.ActiveVessel;
                        Vector3 upV = -pv.ReferenceTransform.forward;
                        double nKN = Vector3.Dot(w.worldSpaceForce, upV);
                        double acX = frame[0].CoMFromNose - Vector3.Dot((Vector3)w.GetAerodynamicCenter() - pv.CoM, pv.ReferenceTransform.up);
                        if (w is FARControllableSurface) { nC += nKN; mC += nKN * (trimX - acX); }
                        else { nW += nKN; mW += nKN * (trimX - acX); }
                        r.Row("entrypanels", "point,part,fromNoseM,sideM,upM,S,control,Cl,Cd,CdInduced,interference,stall,upstream,effAR,e,finalLiftSlope," +
                                             "normalKN,acFromNoseM",
                              ep.Name, w.part.partInfo.name, frame[0].CoMFromNose - Vector3.Dot(w.part.transform.position - pv.CoM, pv.ReferenceTransform.up),
                              Vector3.Dot(w.part.transform.position - pv.CoM, pv.ReferenceTransform.right),
                              Vector3.Dot(w.part.transform.position - pv.CoM, upV), s, w is FARControllableSurface,
                              Num(w._scratch, "Cl"), Num(w._scratch, "Cd"), w.CdInduced, w.WingInteraction?.ClInterferenceFactor ?? double.NaN,
                              Num(w._scratch, "stall"), w.WingInteraction?.EffectiveUpstreamInfluence ?? double.NaN, Num(w._scratch, "effective_AR"),
                              Num(w._scratch, "e"), Num(w._scratch, "FinalLiftSlope"), nKN, acX);
                    }
                    {
                        double qS = p.QkPa * a.SrefM2, nT = p.CN * qS, mT = (p.CmCoM + p.CN * (trimX - frame[0].CoMFromNose) / a.MacM) * qS * a.MacM;
                        double nB = nT - nW - nC, mB = mT - mW - mC;
                        string At(double n, double m) => $"CN {n / qS:F4} at {trimX - m / n:F2} m (Cm {m / (qS * a.MacM):+0.0000;-0.0000})";
                        r.Line(ep.Name + " split", $"about {trimX:F2} m: all {At(nT, mT)}; panels {At(nW, mW)}; controls {At(nC, mC)}; body {At(nB, mB)}");
                        r.Row("split", "point,mach,aoaDeg,trimAtM,CNall,xAll,CNpanels,xPanels,CNcontrols,xControls,CNbody,xBody,CmPanels,CmControls,CmBody",
                              ep.Name, p.Mach, p.AoADeg, trimX, nT / qS, trimX - mT / nT, nW / qS, trimX - mW / nW, nC / qS, trimX - mC / nC,
                              nB / qS, trimX - mB / nB, mW / (qS * a.MacM), mC / (qS * a.MacM), mB / (qS * a.MacM));
                    }
                    wCL /= a.SrefM2;
                    wCD /= a.SrefM2;
                    wInd /= a.SrefM2;
                    // about the real CG: the normal force's moment over the distance from the craft's CoM to it (aft: nose up)
                    double cmCg = p.CmCoM + p.CN * (realCg - frame[0].CoMFromNose) / a.MacM;
                    BodyCheck(r, a, ep.Name, p, wCL, wCD);
                    r.Line(ep.Name, $"Mach {p.Mach:F2}, {ep.AltM / 1000:0.#} km, {p.AoADeg:F1} deg" +
                                    (a.EntryTrimmed ? $" trimmed about {trimX:F2} m (input {trim[0]:F3}, surfaces {F(trim[1], "F1")} deg)" : "") +
                                    $": CL {Vs(p.CL, ep.RefCL)}, CD {Vs(p.CD, ep.RefCD)}, " +
                                    $"L/D {Vs(ld, refLd, "F2")}; Cm about the CoM {p.CmCoM:F4}, about the real CG {F(cmCg, "F4")}" +
                                    (double.IsNaN(ep.RefCm) ? "" : $" (real {ep.RefCm:F4})") + $", q {p.QkPa:F2} kPa; wing model CL {wCL:F3}, " +
                                    $"CD {wCD:F3} (induced {wInd:F3}), body model CL {p.CL - wCL:F3}, CD {p.CD - wCD:F3}" +
                                    (string.IsNullOrEmpty(ep.RefNote) ? "" : $" [{ep.RefNote}]"));
                    r.Row("entry", "point,mach,altKm,aoaDeg,CL,refCL,CD,refCD,LD,refLD,CmCoM,CmRealCG,qkPa,wingCL,wingCD,wingInducedCD,bodyCL,bodyCD," +
                          "trimAtM,trimInput,pitchSurfaceDeg,CN,refCN,CA,refCA,refCm",
                          ep.Name, p.Mach, ep.AltM / 1000, p.AoADeg, p.CL, ep.RefCL, p.CD, ep.RefCD, ld, refLd, p.CmCoM, cmCg, p.QkPa,
                          wCL, wCD, wInd, p.CL - wCL, p.CD - wCD, a.EntryTrimmed ? trimX : double.NaN, trim[0], trim[1],
                          // body axes (the flight papers' normal and axial force) from lift and drag at the angle held
                          BodyN(p.CL, p.CD, p.AoADeg), BodyN(ep.RefCL, ep.RefCD, ep.AoADeg),
                          BodyA(p.CL, p.CD, p.AoADeg), BodyA(ep.RefCL, ep.RefCD, ep.AoADeg), ep.RefCm);
                    // param slopes=1 (trimmed: the default): a second hold 1 deg higher at the trim input, for the slopes against
                    // the flights' derivatives: CNalpha, Cmalpha about the trim point, the neutral point (x_np = x_cg - Cma / CNa c)
                    if (a.EntryTrimmed && ctx.Param("slopes", "1") == "1")
                    {
                        var p2 = new Point();
                        Ctrl.Set(pitch: (float)trim[0]);
                        yield return Hold(a, ep.Name + " +1", ep.Mach, ep.AltM, ep.AoADeg + 1, p2, settle: 50);
                        Ctrl.Set(pitch: 0);
                        double refDx = (trimX - frame[0].CoMFromNose) / a.MacM, da = p2.AoADeg - p.AoADeg;
                        double cna = (p2.CN - p.CN) / da, cla = (p2.CL - p.CL) / da;
                        double cma = (p2.CmCoM + p2.CN * refDx - (p.CmCoM + p.CN * refDx)) / da;
                        double xnp = trimX - cma / cna * a.MacM;
                        // and a third at the trim angle with the pitch input moved (about 2 deg of the surfaces, back toward
                        // the middle near full travel): the control power Cm_delta about the trim point, against the flights'
                        // (the X-15's TN D-2532 Fig 18); Cmalpha / Cm_delta the trim's slope, d(delta)/d(alpha)
                        var p3 = new Point();
                        double dIn = trim[0] > 0.85 ? -0.06 : 0.06;
                        Ctrl.Set(pitch: (float)(trim[0] + dIn));
                        yield return Hold(a, ep.Name + " +delta", ep.Mach, ep.AltM, ep.AoADeg, p3, settle: 50);
                        double defl3 = PitchSurfaceDeflection();
                        Ctrl.Set(pitch: 0);
                        double dDefl = defl3 - trim[1];
                        double cmd = Math.Abs(dDefl) > 0.1
                            ? (p3.CmCoM + p3.CN * refDx - (p.CmCoM + p.CN * refDx)) / dDefl
                            : double.NaN;
                        r.Line(ep.Name + " slopes", $"over {da:F2} deg: CNalpha {cna:F4}/deg, CLalpha {cla:F4}/deg, Cmalpha about {trimX:F2} m {cma:F5}/deg; " +
                                                    $"neutral point {xnp:F2} m from the nose, static margin {-cma / cna * 100:F1} % MAC; " +
                                                    $"over {dDefl:F2} deg of the pitch surfaces Cm_delta {cmd:F5}/deg (CN {(p3.CN - p.CN) / dDefl:F5}/deg), " +
                                                    $"trim slope d(delta)/d(alpha) {cma / cmd:F2}");
                        if (!double.IsNaN(ep.RefCNalpha))
                            r.Line(ep.Name + " flight slopes", $"CNalpha {cna:F4}/deg (flight {ep.RefCNalpha:F4}, x{cna / ep.RefCNalpha:F2}), " +
                                                               $"Cmalpha {cma:F5}/deg (flight {F(ep.RefCmAlpha, "F5")}) [{ep.RefNote}]");
                        r.Row("slopes", "point,mach,aoaDeg,dAoA,trimAtM,CNalpha,CLalpha,CmAlpha,xNeutralM,staticMarginPct,dDeltaDeg,CmDelta,CNDelta,trimSlope," +
                                        "refCNalpha,refCmAlpha",
                              ep.Name, p.Mach, p.AoADeg, da, trimX, cna, cla, cma, xnp, -cma / cna * 100, dDefl, cmd,
                              (p3.CN - p.CN) / dDefl, cma / cmd, ep.RefCNalpha, ep.RefCmAlpha);
                    }
                }
            }
            finally
            {
                CheatOptions.IgnoreMaxTemperature = heat;
                FarFlightProbe.ResumeOtherPredictors(predictors);
                Finish(r, a);
                r.Add(all);
                r.Write();
            }
        }

        /// <summary>
        /// Concorde's Olympus 593s at the published operating points (take-off with reheat, max climb at M1.2, cruise at
        /// M2 at the real cruise thrust), and the climb and acceleration to M2.
        /// </summary>
        [UITest(Kind = "Measure", Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Concorde, CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealConcorde_Engines(TestContext ctx) => Engines(ctx, RealAircraftData.Concorde);

        /// <summary>
        /// Concorde's elevons held at the stick's inputs (-1 to 1) at fixed angles of attack, M0.72 at 10,000 ft and
        /// M2 at 50,300 ft: CL, CD and Cm about the CoM against the deflection (elevons.csv), and each panel's lift at
        /// full up against neutral (elevonpanels.csv) - where the elevons' force lands.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Concorde,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 2400)]
        public static IEnumerator RealConcorde_Elevons(TestContext ctx)
        {
            Aircraft a = RealAircraftData.Concorde;
            var r = new Report(ctx, a, "elevons");
            var frame = new Frame[1];
            (double mach, double ft, double aoa)[] conds = { (0.72, 10000, 5), (2.0, 50300, 4) };
            SaveSettings();
            try
            {
                yield return Start(ctx, a, conds[0].mach, conds[0].ft * Ft, r, frame);
                Frame f = frame[0];
                foreach (var c in conds)
                {
                    var neutral = new Dictionary<uint, double>();
                    foreach (double input in new[] { 0.0, -1, -0.5, 0.5, 1 })
                    {
                        ctx.Step($"elevons M{c.mach} {c.aoa} deg, pitch input {input}");
                        Ctrl.Set(pitch: (float)input);
                        var p = new Point();
                        yield return Hold(a, $"M{c.mach} {c.aoa} deg input {input}", c.mach, c.ft * Ft, c.aoa, p, settle: 75, fly: true);
                        Vessel v = FlightGlobals.ActiveVessel;
                        List<FARWingAerodynamicModel> wings = v.parts.SelectMany(q => q.Modules.OfType<FARWingAerodynamicModel>()).ToList();
                        List<FARControllableSurface> surf = wings.OfType<FARControllableSurface>().ToList();
                        double defl = surf.Count > 0 ? surf.Average(s => s.ControlDeflection) : double.NaN;
                        double elevLift = surf.Sum(s => Num(s, "liftForceWing")), mainLift = wings.Where(w => !(w is FARControllableSurface)).Sum(w => Num(w, "liftForceWing"));
                        r.Row("elevons", "mach,aoaDeg,input,elevonDeg,CL,CD,CmCoM,liftKN,dragKN,pitchKNm,elevonLiftKN,panelLiftKN",
                              p.Mach, p.AoADeg, input, defl, p.CL, p.CD, p.CmCoM, p.Lift, p.Drag, p.Pitch, elevLift, mainLift);
                        r.Line($"M{c.mach} input {input}", $"elevons {F(defl, "F2")} deg: CL {p.CL:F4}, CD {p.CD:F5}, Cm {p.CmCoM:F5} at {p.AoADeg:F2} deg; " +
                                                           $"elevon panels' lift {elevLift:F0} kN, the other panels' {mainLift:F0} kN");
                        foreach (FARWingAerodynamicModel w in wings)
                        {
                            double l = Num(w, "liftForceWing");
                            if (input == 0) neutral[w.part.flightID] = l;
                            else if (input == 1 || input == -1)
                                r.Row("elevonpanels", "mach,input,part,fromNoseM,sideM,controlSurface,liftKN,neutralLiftKN,changeKN",
                                      c.mach, input, w.part.partInfo.name, f.CoMFromNose - Vector3.Dot(w.part.transform.position - v.CoM, v.ReferenceTransform.up),
                                      Vector3.Dot(w.part.transform.position - v.CoM, v.ReferenceTransform.right), w is FARControllableSurface,
                                      l, neutral.TryGetValue(w.part.flightID, out double n0) ? n0 : double.NaN, l - (neutral.TryGetValue(w.part.flightID, out n0) ? n0 : double.NaN));
                        }
                    }
                    Ctrl.Set(pitch: 0);
                }
            }
            finally
            {
                Finish(r, a);
                r.Write();
            }
        }

        /// <summary>
        /// Concorde flying its climb schedule (RealAircraftData's Climb, from point from=1: 10,000 ft) on
        /// AtmosphereAutopilot under TimeControl's hyper-warp (hyperWarp=10 at its physics accuracy physicsAccuracy=2):
        /// air-started at the point's Mach, pressure altitude and weight, the throttle the schedule's (dry full to M0.95, reheat to M1.7, dry full after;
        /// climbThrottle=2/3 from reheatOff to climbUntil=2.0, then dry full: some reheat above 2/3 stands in for the real engines'
        /// climb rating, above the cruise rating AJE's dry full is set to, which they used from M1.7 to about M1.95), AA's
        /// altitude target the schedule's at the Mach the craft has (leadMach=0.02 ahead): it climbs as fast as it
        /// accelerates and no faster, as a climb at a set speed does. Kerbin's lighter weight (its gravity, and the
        /// centrifugal relief of its small radius: some 10% at M2) put back (earthWeight=gravity: KSP's gravity
        /// multiplier, PhysicsGlobals.GraviticForceMultiplier, set each physics step so Kerbin's gravity less the relief
        /// is g0 where the craft is - Kerbin's gravitational parameter does not reach the flight's gravity; =force: an
        /// acceleration on every part, which took 2-3 times what it added; =off): the weight is the mass by g0, as the
        /// holds take it. The fuel burns as the engines use it. Ends at M2 (held
        /// on for holdSec=60), stuck (no Mach gained in stuckSec=300), or at maxMin=60 game minutes. Records each point as
        /// reached (at its Mach or its altitude, the first): the Mach, altitude and calibrated airspeed against the
        /// schedule's, the climb against the schedule's at the acceleration the craft has (its slope dh/dM by dM/dt) and
        /// the real one where the schedule has it; and the same along the track (climbflight-track.csv).
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods + ";AtmosphereAutopilot;TimeControl",
                StartsAt = StartState.Flight, Craft = Concorde, CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 5400)]
        public static IEnumerator RealConcorde_ClimbFlight(TestContext ctx)
        {
            Aircraft a = RealAircraftData.Concorde;
            var r = new Report(ctx, a, "climbflight");
            var frame = new Frame[1];
            List<FlightPoint> sched = a.Climb;
            int from = Math.Max(0, Math.Min(sched.Count - 2, ctx.ParamInt("from", 1)));
            double hyper = ctx.ParamDouble("hyperWarp", 10), physAcc = ctx.ParamDouble("physicsAccuracy", 2), lead = ctx.ParamDouble("leadMach", 0.02);
            double stuckSec = ctx.ParamDouble("stuckSec", 300), maxSec = 60 * ctx.ParamDouble("maxMin", 60), holdSec = ctx.ParamDouble("holdSec", 60);
            double reheatOn = ctx.ParamDouble("reheatOn", 0.95), reheatOff = ctx.ParamDouble("reheatOff", 1.7);
            double climbThrottle = ctx.ParamDouble("climbThrottle", 2.0 / 3), climbUntil = ctx.ParamDouble("climbUntil", 2.0);
            string weightMode = ctx.Param("earthWeight", "gravity").ToLowerInvariant();
            if (weightMode == "on" || weightMode == "true") weightMode = "gravity";
            bool earthWeight = weightMode == "gravity" || weightMode == "force";
            FlightPoint p0 = sched[from], last = sched[sched.Count - 1];
            if (!KspTest.AtmosphereAutopilot.Aa.Present) throw new UITestFailure("AtmosphereAutopilot is not installed");

            // the schedule's pressure altitude (m) at a Mach, linear between its points, the first point's below it
            double SchedAlt(double m)
            {
                if (m <= sched[from].Mach) return sched[from].AltM;
                for (int i = from; i + 1 < sched.Count; ++i)
                    if (m <= sched[i + 1].Mach)
                        return sched[i].AltM + (m - sched[i].Mach) / (sched[i + 1].Mach - sched[i].Mach) * (sched[i + 1].AltM - sched[i].AltM);
                return last.AltM;
            }
            // the schedule's Mach at a pressure altitude (its altitudes never fall), and its slope dh/dM at a Mach
            double SchedMach(double h)
            {
                if (h <= sched[from].AltM) return sched[from].Mach;
                for (int i = from; i + 1 < sched.Count; ++i)
                    if (h <= sched[i + 1].AltM && sched[i + 1].AltM > sched[i].AltM)
                        return sched[i].Mach + (h - sched[i].AltM) / (sched[i + 1].AltM - sched[i].AltM) * (sched[i + 1].Mach - sched[i].Mach);
                return last.Mach;
            }
            double SchedSlope(double m)
            {
                for (int i = from; i + 1 < sched.Count; ++i)
                    if (m < sched[i + 1].Mach)
                        return (sched[i + 1].AltM - sched[i].AltM) / (sched[i + 1].Mach - sched[i].Mach);
                return 0;
            }
            // the real aircraft's rate of climb (m/s) at a Mach where the schedule has one (EUROCONTROL's, below FL200),
            // linear between its points, NaN elsewhere
            double RefVs(double m)
            {
                for (int i = from; i + 1 < sched.Count; ++i)
                    if (m >= sched[i].Mach && m <= sched[i + 1].Mach && !double.IsNaN(sched[i].RefRocFpm) && !double.IsNaN(sched[i + 1].RefRocFpm))
                        return (sched[i].RefRocFpm + (m - sched[i].Mach) / (sched[i + 1].Mach - sched[i].Mach) * (sched[i + 1].RefRocFpm - sched[i].RefRocFpm)) * Fpm;
                return double.NaN;
            }
            bool reheatOffForGood = false, climbDone = false;
            double ThrottleAt(double m)
            {
                if (m >= reheatOff) reheatOffForGood = true;   // cancelled for good, as the crews did: not lit again at each dip under it
                if (m >= climbUntil) climbDone = true;         // the climb rating's end: cruise (dry full) from there on
                if (!reheatOffForGood) return m >= reheatOn ? 1 : 2.0 / 3;
                return climbDone ? 2.0 / 3 : climbThrottle;
            }

            ctx.Step($"{a.Name} climb flight: start at {p0.Name}");
            SaveSettings();
            try
            {
                yield return Start(ctx, a, p0.Mach, p0.AltM, r, frame);
                Vessel v = FlightGlobals.ActiveVessel;
                r.Line("fuel", SetMass(v, p0.MassKg));
                double aoa0 = 4;
                yield return FarFlightProbe.Place(At(p0.Mach, p0.AltM, aoa0));
                v = FlightGlobals.ActiveVessel;
                Unbreakable(v);
                // param rigid: every part autostrutted to the root, the B9 panels' joints stiffened against the elevons' loads
                bool rigid = ctx.ParamBool("rigid", false);
                if (rigid)
                {
                    foreach (Part p in v.parts)
                        if (p.parent != null) p.autoStrutMode = Part.AutoStrutMode.Root;
                    v.CycleAllAutoStrut();
                }
                // the wing panels' area-weighted twist about the pitch axis (+ nose up) against the reference part's, from
                // their as-built places on the root (as Flex has it), and the elevons' alone
                double Twist(Vessel w, bool elevons)
                {
                    Rigidbody root = w.rootPart.Rigidbody;
                    if (root == null) return double.NaN;
                    Vector3 pitchAxis = Flight.PitchUpAxis(w);
                    double Of(Part p)
                    {
                        Quaternion rot = p.Rigidbody != null ? p.Rigidbody.rotation : p.transform.rotation;
                        (rot * Quaternion.Inverse(root.rotation * p.orgRot)).ToAngleAxis(out float ang, out Vector3 axis);
                        if (ang > 180) ang -= 360;
                        return ang * Vector3.Dot(axis, pitchAxis);
                    }
                    double sw = 0, stw = 0;
                    foreach (FARWingAerodynamicModel wm in w.parts.SelectMany(p => p.Modules.OfType<FARWingAerodynamicModel>()))
                        if (elevons == wm is FARControllableSurface)
                        {
                            double s = Num(wm, "S");
                            sw += s;
                            stw += s * Of(wm.part);
                        }
                    return sw > 0 ? stw / sw - Of(w.GetReferenceTransformPart() ?? w.rootPart) : double.NaN;
                }
                // param cg: the CoM moved along the craft as Concorde moved its fuel, by the fuselage's centre of mass (the
                // heaviest part's CoMOffset): "far" (default) cgMargin=1 % c0 ahead of FAR's neutral point at the Mach
                // (RealConcorde_Supersonic: FAR's elevons trim little, their lift taken off the panels ahead of them), "real"
                // 0.5 % c0 ahead of the real aft limit (Mason, the CG envelope), "none" where the fuel puts it
                string cgMode = ctx.Param("cg", "far");
                double cgMargin = ctx.ParamDouble("cgMargin", 1);
                (double m, double pct)[] farNp = { (0.5, 53.1), (0.7, 53.1), (0.9, 53.2), (1.02, 53.8), (1.5, 62.6), (2.0, 62.8) };
                (double m, double pct)[] realAft = { (0.5, 53.7), (0.6, 54.3), (0.8, 55.9), (0.9, 56.8), (1.2, 57.6), (1.5, 58.5), (1.65, 59.1) };
                double Lerp((double m, double pct)[] tab, double m)
                {
                    if (m <= tab[0].m) return tab[0].pct;
                    for (int i = 0; i + 1 < tab.Length; ++i)
                        if (m <= tab[i + 1].m) return tab[i].pct + (m - tab[i].m) / (tab[i + 1].m - tab[i].m) * (tab[i + 1].pct - tab[i].pct);
                    return tab[tab.Length - 1].pct;
                }
                double CgTarget(double m) => cgMode == "far" ? Lerp(farNp, m) - cgMargin : cgMode == "real" ? Lerp(realAft, m) - 0.5 : double.NaN;
                Frame f0 = Frame.Of(v, a);
                Part heavy = v.parts.Where(p => p.Rigidbody != null).OrderByDescending(p => p.Rigidbody.mass).First();
                double noseAlong = Vector3.Dot(v.CoM - v.rootPart.transform.position, v.ReferenceTransform.up) + f0.CoMFromNose;
                double CoMPct(Vessel w) => (noseAlong - Vector3.Dot(w.CoM - w.rootPart.transform.position, w.ReferenceTransform.up) - f0.RefLeFromNose) / a.MacM * 100;
                Vector3 comOffset0 = heavy.CoMOffset, comOffset = heavy.CoMOffset;
                void MoveCoM(Vessel w, double m, double gain)
                {
                    double want = CgTarget(m);
                    if (double.IsNaN(want) || heavy.Rigidbody == null) return;
                    double aft = (want - CoMPct(w)) / 100 * a.MacM * w.GetTotalMass() / Math.Max(0.1, heavy.Rigidbody.mass);   // the part's shift for the vessel's
                    comOffset += heavy.transform.InverseTransformDirection(-w.ReferenceTransform.up) * (float)(gain * aft);
                    heavy.CoMOffset = comOffset;
                    heavy.Rigidbody.centerOfMass = comOffset;
                }
                double cg0 = CoMPct(v);
                MoveCoM(v, p0.Mach, 1);   // there before the flight starts (the vessel's CoM reads the move a frame later)
                for (int i = 0; i < 3; ++i) yield return new WaitForFixedUpdate();
                v = FlightGlobals.ActiveVessel;
                r.Line("cg", $"{cgMode}: CoM {cg0:F1}% c0 as fuelled, {CoMPct(v):F1}% at the start (target {F(CgTarget(p0.Mach), "F1")}); " +
                             $"moved by {heavy.partInfo.title}'s centre of mass ({heavy.Rigidbody.mass:F1} t)");
                Ctrl.Detach();   // the harness's stick (Start set it) holds the inputs at zero over AA's
                Ctrl.SetThrottle((float)ThrottleAt(p0.Mach));
                FarFlightProbe.SetEngineThrottle(v, ThrottleAt(p0.Mach));
                Frame f = Frame.Of(v, a);
                r.Line("start", $"{p0.Name}: {v.GetTotalMass():F1} t, CoM at {F(f.PercentChord(a, 0), "F1")}% c0; schedule from {p0.Name} to {last.Name}, " +
                                $"reheat M{reheatOn}-{reheatOff}, then throttle {climbThrottle:F3} to M{climbUntil} and dry full after, AA's altitude target the schedule's at Mach + {lead}; " +
                                (earthWeight ? $"Earth weight (mass x g0, by {(weightMode == "gravity" ? "KSP's gravity multiplier" : "a force on each part")})" : "Kerbin's weight") + (rigid ? "; every part autostrutted to the root" : ""));

                KspTest.AtmosphereAutopilot.Aa.Cruise(v, GameAltitude(SchedAlt(p0.Mach + lead)), 0, 90, maxClimbAngleDeg: 15, speedControl: false);
                object desiredAlt = KspTest.AtmosphereAutopilot.Aa.Read(v, "CruiseController", "desired_altitude");
                PropertyInfo desiredValue = desiredAlt?.GetType().GetProperty("Value");
                if (desiredValue == null) throw new UITestFailure("AtmosphereAutopilot: no CruiseController.desired_altitude");
                bool[] trajectories = FarFlightProbe.QuietOtherPredictors();
                bool warped = hyper > 1 && Flight.HyperWarp(hyper, physAcc);
                r.Line("warp", hyper <= 1 ? "real time" : warped ? $"TimeControl hyper-warp {hyper}x at physics accuracy {physAcc} asked" : "TimeControl hyper-warp unavailable: real time");

                double ut0 = Planetarium.GetUniversalTime(), wall0 = Time.realtimeSinceStartup, m0 = v.GetTotalMass();
                double bestMach = v.mach, bestAt = ut0, nextSample = ut0, nextTarget = ut0, reachedM2 = double.NaN;
                int nextPoint = from + 1;
                CelestialBody home = v.mainBody;
                double mu0 = home.gravParameter;
                // KSP's gravity multiplier (a static of PhysicsGlobals, field or property, or its instance's field)
                Type pgType = typeof(PhysicsGlobals);
                const BindingFlags anyStatic = BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic;
                FieldInfo gmField = pgType.GetField("GraviticForceMultiplier", anyStatic);
                PropertyInfo gmProp = gmField == null ? pgType.GetProperty("GraviticForceMultiplier", anyStatic) : null;
                FieldInfo gmInstField = pgType.GetField("graviticForceMultiplier", BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
                object pgInstance = pgType.GetProperty("Instance", anyStatic)?.GetValue(null, null);
                double GetGravityMult()
                {
                    object o = gmField != null ? gmField.GetValue(null) : gmProp != null ? gmProp.GetValue(null, null) : gmInstField?.GetValue(pgInstance);
                    return o == null ? double.NaN : Convert.ToDouble(o, Inv);
                }
                void SetGravityMult(double k)
                {
                    if (gmField != null) gmField.SetValue(null, Convert.ChangeType(k, gmField.FieldType, Inv));
                    else if (gmProp != null && gmProp.CanWrite) gmProp.SetValue(null, Convert.ChangeType(k, gmProp.PropertyType, Inv), null);
                    else if (gmInstField != null && pgInstance != null) gmInstField.SetValue(pgInstance, Convert.ChangeType(k, gmInstField.FieldType, Inv));
                    else throw new UITestFailure("no settable PhysicsGlobals.GraviticForceMultiplier");
                }
                double gravityMult0 = GetGravityMult();
                r.Line("gravityMultiplier", $"KSP's gravity multiplier {F(gravityMult0, "G4")} as found (" +
                                            (gmField != null ? "static field" : gmProp != null ? "static property" : gmInstField != null ? "instance field" : "none") + ")");
                double forceSteps = 0, forceDt = 0, lastSampleUt = ut0;   // the force's calls and their physics time since the last sample
                var machHistory = new Queue<(double t, double m)>();
                double dMdt = 0;
                string end = "time";
                var fixedWait = new WaitForFixedUpdate();
                var cols = new List<double[]>();
                try
                {
                    while (true)
                    {
                        yield return fixedWait;
                        v = FlightGlobals.ActiveVessel;
                        double ut = Planetarium.GetUniversalTime(), t = ut - ut0;
                        if (v == null || v.parts.Count < startParts.Count) { end = "parts lost"; break; }
                        if (v.heightFromTerrain > 0 && v.heightFromTerrain < 300) { end = "terrain"; break; }

                        Vector3d up = (v.CoMD - v.mainBody.position).normalized;
                        double rad = (v.CoMD - v.mainBody.position).magnitude;
                        double vh = Vector3d.Exclude(up, v.obt_velocity).magnitude;
                        double gEff = mu0 / (rad * rad) - vh * vh / rad;   // Kerbin's, level, centrifugal off
                        if (weightMode == "gravity")
                            SetGravityMult(gravityMult0 * (G0 + vh * vh / rad) / (mu0 / (rad * rad)));
                        else if (weightMode == "force")
                        {
                            Vector3 extra = (Vector3)(-up * (G0 - gEff));
                            foreach (Part p in v.parts)
                                if (p.Rigidbody != null) p.Rigidbody.AddForce(extra, ForceMode.Acceleration);
                        }
                        forceSteps++;
                        forceDt += Time.fixedDeltaTime;

                        double mach = v.mach, pAlt = Isa.PressureAltitude(v.staticPressurekPa * 1000);
                        double cas = Isa.CasKmh(mach, v.staticPressurekPa * 1000), schedMach = SchedMach(pAlt), schedCas = Isa.CasKmh(schedMach, v.staticPressurekPa * 1000);
                        double schedVs = SchedSlope(mach) * dMdt;   // the climb that keeps it on the schedule at the acceleration it has
                        if (ut >= nextTarget)
                        {
                            nextTarget = ut + 1;
                            desiredValue.SetValue(desiredAlt, (float)GameAltitude(SchedAlt(Math.Min(last.Mach, mach + lead))), null);
                            Ctrl.SetThrottle((float)ThrottleAt(mach));
                            MoveCoM(v, mach, 0.5);
                            machHistory.Enqueue((t, mach));
                            while (machHistory.Count > 1 && t - machHistory.Peek().t > 10) machHistory.Dequeue();
                            if (machHistory.Count > 1) dMdt = (mach - machHistory.Peek().m) / Math.Max(1e-3, t - machHistory.Peek().t);
                        }
                        if (mach > bestMach + 0.005) { bestMach = mach; bestAt = ut; }
                        while (nextPoint < sched.Count && (mach >= sched[nextPoint].Mach || pAlt >= sched[nextPoint].AltM))
                        {
                            FlightPoint sp = sched[nextPoint];
                            double spCas = Isa.CasKmh(sp.Mach, Isa.PressurePa(sp.AltM)), refVs = sp.RefRocFpm * Fpm;
                            r.Row("points", "point,by,minutes,mach,schedMach,altM,schedAltM,casKmh,schedCasKmh,vsMs,schedVsMs,refVsMs,massT,schedMassT",
                                  sp.Name, mach >= sp.Mach ? "mach" : "altitude", t / 60, mach, sp.Mach, pAlt, sp.AltM, cas, spCas,
                                  v.verticalSpeed, schedVs, refVs, v.GetTotalMass(), sp.MassKg / 1000);
                            r.Line("reached " + sp.Name, $"by its {(mach >= sp.Mach ? "Mach" : "altitude")} after {t / 60:F1} min: M{mach:F3} (schedule {sp.Mach:F3}), " +
                                                         $"{pAlt:F0} m (schedule {sp.AltM:F0}), CAS {cas:F0} km/h (schedule {spCas:F0}); climbing {v.verticalSpeed:F1} m/s " +
                                                         $"(schedule at this acceleration {schedVs:F1}" + (double.IsNaN(refVs) ? "" : $", real {refVs:F1}") + "); " +
                                                         $"{v.GetTotalMass():F1} t (schedule {sp.MassKg / 1000:F1})");
                            nextPoint++;
                        }
                        if (ut >= nextSample)
                        {
                            nextSample = ut + 2;
                            FarApi.TrueAeroForceKN(v, out double lift, out double drag);
                            double thrust = v.parts.SelectMany(p => p.Modules.OfType<ModuleEngines>()).Sum(e => (double)e.finalThrust);
                            var surf = v.parts.SelectMany(p => p.Modules.OfType<FARControllableSurface>()).ToList();
                            double elevon = surf.Count > 0 ? surf.Average(s => s.ControlDeflection) : double.NaN;
                            // the Earth-weight force's terms: Kerbin's gravity here (KSP's own and from mu/r^2), the horizontal inertial
                            // speed and the relief it gives, the force's calls per physics step (1: once a step) and their step
                            double kspG = FlightGlobals.getGeeForceAtPosition(v.CoMD).magnitude;
                            double callsPerStep = forceDt / Math.Max(1e-6, ut - lastSampleUt);
                            r.Row("gravity", "minutes,mach,srfSpeedMs,vhInertialMs,muOverR2,kspGravity,gravityMult,reliefMs2,gEff,extraMs2,calls,callsPerStep,fixedDt,timeScale",
                                  t / 60, mach, v.srfSpeed, vh, mu0 / (rad * rad), kspG, GetGravityMult(), vh * vh / rad, gEff, earthWeight ? G0 - gEff : 0,
                                  forceSteps, callsPerStep, Time.fixedDeltaTime, Time.timeScale);
                            forceSteps = forceDt = 0;
                            lastSampleUt = ut;
                            r.Row("track", "minutes,mach,schedMach,casKmh,schedCasKmh,altM,targetM,schedAltM,vsMs,schedVsMs,refVsMs,massT,throttle,thrustKN,dragKN," +
                                           "liftKN,weightKN,aoaDeg,pitchInput,elevonDeg,wingTwistDeg,elevonTwistDeg,cgPct,cgTargetPct,speedup",
                                  t / 60, mach, schedMach, cas, schedCas, pAlt, SchedAlt(Math.Min(last.Mach, mach + lead)), SchedAlt(mach),
                                  v.verticalSpeed, schedVs, RefVs(mach), v.GetTotalMass(),
                                  FarFlightProbe.EngineThrottleOf(v), thrust, drag, lift, v.GetTotalMass() * (earthWeight ? G0 : gEff),
                                  Flight.AoA, v.ctrlState.pitch, elevon, Twist(v, false), Twist(v, true), CoMPct(v), CgTarget(mach), t / Math.Max(1e-3, Time.realtimeSinceStartup - wall0));
                            cols.Add(new[] { t, mach, pAlt, thrust, drag, Flight.AoA, elevon });
                            ctx.Step($"{a.Name} climb flight: {t / 60:F1} min, M{mach:F2} (schedule {schedMach:F2}), {pAlt / 1000:F1} km (schedule {SchedAlt(mach) / 1000:F1}), " +
                                     $"climbing {v.verticalSpeed:F1} m/s (schedule {schedVs:F1}), {v.GetTotalMass():F1} t");
                        }
                        if (double.IsNaN(reachedM2) && mach >= last.Mach) reachedM2 = ut;
                        if (!double.IsNaN(reachedM2) && ut - reachedM2 >= holdSec) { end = "M2"; break; }
                        if (double.IsNaN(reachedM2) && ut - bestAt > stuckSec) { end = $"stuck: no Mach gained in {stuckSec:F0} s"; break; }
                        if (t > maxSec) { end = "time"; break; }
                    }
                }
                finally
                {
                    Flight.HyperWarpOff();
                    if (weightMode == "gravity") SetGravityMult(gravityMult0);   // Kerbin's own gravity again
                    if (FlightGlobals.ActiveVessel != null) KspTest.AtmosphereAutopilot.Aa.Off(FlightGlobals.ActiveVessel);
                    FarFlightProbe.ResumeOtherPredictors(trajectories);
                }

                v = FlightGlobals.ActiveVessel;
                double minutes = (Planetarium.GetUniversalTime() - ut0) / 60, wall = (Time.realtimeSinceStartup - wall0) / 60;
                double[] lastRow = cols.Count > 0 ? cols[cols.Count - 1] : null;
                r.Line("flight", $"{end} after {minutes:F1} game min ({wall:F1} min real, x{minutes / Math.Max(1e-3, wall):F2}); best Mach {bestMach:F3}" +
                              (lastRow == null ? "" : $"; last M{lastRow[1]:F3} at {lastRow[2]:F0} m (schedule {SchedAlt(lastRow[1]):F0}), " +
                                                      $"thrust {lastRow[3]:F0} kN, FAR drag {lastRow[4]:F0} kN, AoA {lastRow[5]:F2} deg, elevons {F(lastRow[6], "F2")} deg") +
                              (v == null ? "" : $"; {v.GetTotalMass():F1} t ({m0 - v.GetTotalMass():F1} t burned)"));
            }
            finally
            {
                Finish(r, a);
                r.Write();
            }
            Intact("after the climb flight");
        }

        // ------------------------------------------------------------------------------------------ drag breakdown

        /// <summary>What a part is, for the drag breakdown: by its kind and where it sits (the centreline for the fin).</summary>
        private static string Component(Vessel v, Part p)
        {
            double side = Math.Abs(Vector3.Dot(p.transform.position - v.CoM, v.ReferenceTransform.right));
            string n = p.partInfo.name;
            if (n.StartsWith("proceduralTank")) return side < 1 ? "fuselage" : "nacelles";
            if (n.Contains("TypeA")) return side < 0.5 ? "fin" : "wing";
            if (n.Contains("TypeB") || n.Contains("TypeC")) return side < 0.5 ? "rudder" : "elevons";
            if (n.Contains("Olympus") || n.Contains("CFM56")) return "engines";
            if (n.Contains("Intake")) return "intakes";
            if (n.StartsWith("KF-")) return "gear";
            return "other";
        }

        private sealed class PartDrag
        {
            public string Component;
            public double Body, Wing, BodyLift, WingLift;
        }

        /// <summary>
        /// Holds a point a frame at a time and averages each part's drag and lift: FAR's voxel force on it (the body
        /// model: skin friction, pressure and wave drag of the cross-sections it holds) and its wing model's force.
        /// </summary>
        private static IEnumerator PartForces(Aircraft a, string name, double mach, double altM, double aoa, Dictionary<Part, PartDrag> into,
                                              Point total)
        {
            yield return Hold(a, name, mach, altM, aoa, total, fly: true);   // places it, learns the Mach factor, and the totals
            FarFlightProbe.Condition c = At(mach, altM, aoa, name);
            yield return FarFlightProbe.Place(c);
            FarFlightProbe.SetEngineThrottle(FlightGlobals.ActiveVessel, AeroThrottle);
            var samples = new List<FarFlightProbe.Sample>();
            int n = 0;
            for (int i = 0; i < 60; ++i)
            {
                int before = samples.Count;
                yield return FarFlightProbe.Hold(c, i == 0 ? 25 : 0, 1, samples, predict: false);
                Intact(name);
                if (samples.Count == before) continue;
                Vessel v = FlightGlobals.ActiveVessel;
                Vector3 velN = ((Vector3)v.srf_velocity).normalized;
                Vector3 liftDir = Vector3.ProjectOnPlane(-v.ReferenceTransform.forward, velN).normalized;
                foreach (Part p in v.parts)
                {
                    if (!into.TryGetValue(p, out PartDrag d)) into[p] = d = new PartDrag { Component = Component(v, p) };
                    foreach (FARAeroComponents.FARAeroPartModule m in p.Modules.OfType<FARAeroComponents.FARAeroPartModule>())
                    {
                        d.Body -= Vector3.Dot(m.worldSpaceAeroForce, velN);
                        d.BodyLift += Vector3.Dot(m.worldSpaceAeroForce, liftDir);
                    }
                    foreach (FARWingAerodynamicModel w in p.Modules.OfType<FARWingAerodynamicModel>())
                        if (!w.isShielded)
                        {
                            d.Wing -= Vector3.Dot(w.worldSpaceForce, velN);
                            d.WingLift += Vector3.Dot(w.worldSpaceForce, liftDir);
                        }
                }
                ++n;
            }
            foreach (PartDrag d in into.Values) { d.Body /= n; d.Wing /= n; d.BodyLift /= n; d.WingLift /= n; }
        }

        /// <summary>
        /// FAR's zero-lift drag at a Mach split by where it comes from, as CD on the reference area. The body model: its
        /// sections' skin friction (FAR's flat-plate Cf at the vessel's Reynolds number times the friction curves) and
        /// pressure (the zero-angle pressure curves: wave drag from the area distribution, base drag). The wing model:
        /// each panel's zero-lift increment (DATCOM's, which takes no thickness) and its skin friction (twice its Cf),
        /// on its own area; and its induced drag as last flown.
        /// </summary>
        private static string DragSplit(Aircraft a, double mach)
        {
            double[] d = DragSplitValues(a, mach, out double cf, out double re);
            return $"body friction {d[0]:F5} (Cf {cf:F5}, Re {re:E2}), body pressure {d[1]:F5}; " +
                   $"wing zero-lift increment {d[2]:F5}, wing friction {d[3]:F5}, wing induced {d[4]:F5}";
        }

        /// <summary>DragSplit's numbers: body friction, body pressure, wing zero-lift increment, wing friction, wing
        /// induced, each as CD on the reference area.</summary>
        private static double[] DragSplitValues(Aircraft a, double mach, out double cf, out double re)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            FARAeroComponents.FARVesselAero va = v.GetComponent<FARAeroComponents.FARVesselAero>();
            var sections = Refl.Get<List<FARAeroComponents.FARAeroSection>>(va, "_currentAeroSections");
            float m = (float)mach;
            re = va.ReynoldsNumber;
            cf = FARAeroUtil.SkinFrictionDrag(re, mach);
            double friction = sections.Sum(s => (double)s.xForceSkinFriction.Evaluate(m)) * cf;
            double pressure = sections.Sum(s => (double)s.xForcePressureAoA0.Evaluate(m));
            double inc = 0, wingFriction = 0, induced = 0;
            foreach (FARWingAerodynamicModel w in v.parts.SelectMany(p => p.Modules.OfType<FARWingAerodynamicModel>()).Where(w => !w.isShielded))
            {
                double s = Num(w, "S"), z = Num(w._scratch, "zeroLiftCdIncrement");
                inc += s * z;
                wingFriction += s * w.CdProfile;   // the friction alone: CdProfile is set before the wave increment
                induced += s * w.CdInduced;
            }
            double sr = a.SrefM2;
            return new[] { friction / sr, pressure / sr, inc / sr, wingFriction / sr, induced / sr };
        }

        /// <summary>
        /// Where Concorde's drag comes from in FAR, at Mach 0.8 and 2 (and 1.2 between): each part's drag split between
        /// FAR's body (voxel) model and its wing model, summed by component, beside the M0.8 point's; and FAR's
        /// cross-section areas along the craft (the wave drag's input) against the Sears-Haack body of the same length and
        /// largest section, the least wave drag those allow. Explicit: an investigation, not a measurement to keep.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Concorde,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 2400)]
        public static IEnumerator RealConcorde_DragBreakdown(TestContext ctx)
        {
            Aircraft a = RealAircraftData.Concorde;
            var r = new Report(ctx, a, "drag");
            var frame = new Frame[1];
            SaveSettings();
            bool[] predictors = FarFlightProbe.QuietOtherPredictors();
            var all = new List<Point>();
            try
            {
                yield return Start(ctx, a, 2.0, 55000 * Ft, r, frame);
                (string name, double mach, double ft, double aoa)[] points =
                {
                    ("M0.8 FL290 4.8 deg", 0.8, 29000, 4.8), ("M1.2 FL330 6.5 deg", 1.2, 33000, 6.5),
                    ("M2 FL550 0 deg", 2.0, 55000, 0), ("M2 FL550 4.3 deg", 2.0, 55000, 4.3),
                };
                var byPoint = new List<(string name, Point total, Dictionary<Part, PartDrag> parts, string split)>();
                foreach (var pt in points)
                {
                    ctx.Step($"{a.Name} drag by part: {pt.name}");
                    var parts = new Dictionary<Part, PartDrag>();
                    var total = new Point();
                    yield return PartForces(a, pt.name, pt.mach, pt.ft * Ft, pt.aoa, parts, total);
                    all.Add(total);
                    byPoint.Add((pt.name, total, parts, DragSplit(a, total.Mach)));   // the wings' state as just flown
                    // each panel's state as just flown: its sweep, aspect ratio, lift slope and coefficients
                    Vessel pv = FlightGlobals.ActiveVessel;
                    Vector3 pn = pv.ReferenceTransform.up, pcom = pv.CoM;
                    foreach (FARWingAerodynamicModel w in pv.parts.SelectMany(p => p.Modules.OfType<FARWingAerodynamicModel>()))
                    {
                        WingScratch sc = w._scratch;
                        r.Row("panels", "point,part,fromNoseM,sideM,S,shielded,control,cosSweep,effAR,ownAR,liftSlope,finalLiftSlope,Cl,Cd,CdInduced,e,upstream,groupTanLE",
                              pt.name, w.part.partInfo.name, frame[0].CoMFromNose - Vector3.Dot(w.part.transform.position - pcom, pn),
                              Vector3.Dot(w.part.transform.position - pcom, pv.ReferenceTransform.right), Num(w, "S"), Num(w, "isShielded"),
                              w is FARControllableSurface, sc.cosSweepAngle, sc.effective_AR, sc.transformed_AR, sc.liftslope, sc.FinalLiftSlope,
                              sc.Cl, sc.Cd, sc.CdInduced, sc.e, w.WingInteraction?.EffectiveUpstreamInfluence ?? 0, Num(sc, "groupTanSweepLE"));
                    }
                }
                string[] comps = byPoint.SelectMany(b => b.parts.Values.Select(d => d.Component)).Distinct().OrderBy(s => s).ToArray();
                foreach (var b in byPoint)
                {
                    double qs = b.total.QkPa * a.SrefM2;
                    var line = new StringBuilder($"CL {b.total.CL:F3}, CD {b.total.CD:F5} (parts: body " +
                                                 $"{b.parts.Values.Sum(d => d.Body) / qs:F5}, wing {b.parts.Values.Sum(d => d.Wing) / qs:F5})");
                    foreach (string comp in comps)
                    {
                        List<PartDrag> ds = b.parts.Values.Where(d => d.Component == comp).ToList();
                        double body = ds.Sum(d => d.Body) / qs, wing = ds.Sum(d => d.Wing) / qs;
                        line.Append($"; {comp} {body + wing:F5} (body {body:F5}, wing {wing:F5})");
                        r.Row("components", "point,mach,component,parts,CDbody,CDwing,CD,CLbody,CLwing", b.name, b.total.Mach, comp, ds.Count,
                              body, wing, body + wing, ds.Sum(d => d.BodyLift) / qs, ds.Sum(d => d.WingLift) / qs);
                    }
                    r.Line(b.name, line.ToString());
                    r.Line(b.name + ".split", b.split);
                    foreach (KeyValuePair<Part, PartDrag> kv in b.parts.OrderByDescending(kv => kv.Value.Body + kv.Value.Wing).Take(12))
                        r.Row("parts", "point,part,component,dragBodyKN,dragWingKN,CD", b.name, kv.Key.partInfo.title, kv.Value.Component,
                              kv.Value.Body, kv.Value.Wing, (kv.Value.Body + kv.Value.Wing) / qs);
                }

                // the cross-sections FAR's body model works from, and the least wave drag a body of that length and largest
                // section can have (Sears-Haack: D/q = 9 pi Amax^2 / (2 L^2))
                FARAeroComponents.VehicleAerodynamics va = FlightGlobals.ActiveVessel.GetComponent<FARAeroComponents.FARVesselAero>().VehicleAero;
                double[] areas = va.GetCrossSectionAreas();
                double dx = va.SectionThickness, amax = areas.Max(), len = areas.Length * dx, vol = areas.Sum() * dx;
                for (int i = 0; i < areas.Length; ++i)
                    r.Row("areas", "fromFrontM,areaM2", i * dx, areas[i]);
                double sh = 4.5 * Math.PI * amax * amax / (len * len);
                r.Line("areas", $"{areas.Length} sections of {dx:F3} m: length {len:F2} m, largest section {amax:F2} m2 at " +
                                $"{Array.IndexOf(areas, amax) * dx:F1} m, volume {vol:F1} m3; Sears-Haack wave drag of that length and section: " +
                                $"D/q {sh:F3} m2, CD {sh / a.SrefM2:F5} on the reference area");
            }
            finally
            {
                FarFlightProbe.ResumeOtherPredictors(predictors);
                Finish(r, a);
                r.Add(all);
                r.Write();
            }
        }

        /// <summary>
        /// Where Concorde's transonic drag rise comes from: a Mach sweep at 0 and 5 deg (FL290 to Mach 1.3, then Mach 1.5
        /// at FL415 and 2 at FL550), each point's drag split as DragBreakdown's (body friction and pressure from the
        /// sections' curves, the wing model's terms) and between the body and wing models as flown (rise.csv); the body
        /// sections' summed zero-angle curves every 0.025 Mach (bodycurve.csv) and the body model's critical Mach, where
        /// its pressure rise starts. Explicit: an investigation.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Concorde,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealConcorde_DragRise(TestContext ctx) =>
            DragRise(ctx, RealAircraftData.Concorde, new (double, double)[]
            {
                (0.6, 29000), (0.7, 29000), (0.8, 29000), (0.85, 29000), (0.9, 29000), (0.93, 29000), (0.95, 29000),
                (0.98, 29000), (1.0, 29000), (1.05, 29000), (1.1, 29000), (1.2, 29000), (1.3, 29000), (1.5, 41500), (2.0, 55000),
            }, 5);

        /// <summary>
        /// The F-104G's drag rise from Mach 0.6 to 2 at 35,000 ft, split as RealConcorde_DragRise's (RealF104_Supersonic has
        /// FAR's zero-lift drag 0.55-0.6 of Lockheed's above Mach 1). Explicit: an investigation.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = F104,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 3600)]
        public static IEnumerator RealF104_DragRise(TestContext ctx) =>
            DragRise(ctx, RealAircraftData.F104, new[] { 0.6, 0.7, 0.8, 0.85, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.3, 1.4, 1.6, 1.8, 2.0 }
                                                     .Select(m => (m, 35000.0)).ToArray(), 3);

        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = F104,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator RealF104_Area(TestContext ctx) => Area(ctx, RealAircraftData.F104);

        private static IEnumerator DragRise(TestContext ctx, Aircraft a, (double mach, double ft)[] machs, double aoaLift)
        {
            var r = new Report(ctx, a, "rise");
            var frame = new Frame[1];
            SaveSettings();
            bool[] predictors = FarFlightProbe.QuietOtherPredictors();
            var all = new List<Point>();
            try
            {
                yield return Start(ctx, a, 0.9, machs[0].ft * Ft, r, frame);
                foreach (double aoa in new[] { 0.0, aoaLift })
                    foreach (var m in machs)
                    {
                        string name = $"M{m.mach:0.###} FL{m.ft / 100:0} {aoa:0} deg";
                        ctx.Step($"{a.Name} drag rise: {name}");
                        var parts = new Dictionary<Part, PartDrag>();
                        var total = new Point();
                        yield return PartForces(a, name, m.mach, m.ft * Ft, aoa, parts, total);
                        all.Add(total);
                        double qs = total.QkPa * a.SrefM2;
                        double body = parts.Values.Sum(d => d.Body) / qs, wing = parts.Values.Sum(d => d.Wing) / qs;
                        double[] sp = DragSplitValues(a, total.Mach, out double cf, out double re);
                        r.Row("rise", "point,mach,aoaDeg,CL,CD,CDbodyModel,CDwingModel,bodyFriction,bodyPressure0,wingIncrement,wingFriction,wingInduced,Re",
                              name, total.Mach, aoa, total.CL, total.CD, body, wing, sp[0], sp[1], sp[2], sp[3], sp[4], re);
                        r.Line(name, $"CL {total.CL:F3}, CD {total.CD:F5}: body model {body:F5}, wing model {wing:F5}; body friction {sp[0]:F5}, " +
                                     $"body pressure at 0 deg {sp[1]:F5}; wing increment {sp[2]:F5}, friction {sp[3]:F5}, induced {sp[4]:F5}");
                    }

                Vessel v = FlightGlobals.ActiveVessel;
                FARAeroComponents.FARVesselAero fva = v.GetComponent<FARAeroComponents.FARVesselAero>();
                var sections = Refl.Get<List<FARAeroComponents.FARAeroSection>>(fva, "_currentAeroSections");
                double cfNow = FARAeroUtil.SkinFrictionDrag(fva.ReynoldsNumber, 0.9);
                for (double mach = 0.5; mach <= 2.0001; mach += 0.025)
                {
                    float fm = (float)mach;
                    double pr = sections.Sum(s => (double)s.xForcePressureAoA0.Evaluate(fm)) / a.SrefM2;
                    double fr = sections.Sum(s => (double)s.xForceSkinFriction.Evaluate(fm)) / a.SrefM2;
                    r.Row("bodycurve", "mach,pressureCD,frictionAreaOverS,frictionCDatCfM0.9", mach, pr, fr, fr * cfNow);
                }
                r.Line("body", $"critical Mach {fva.VehicleAero.CriticalMach:F3} (the body's pressure drag rises from there to its sonic value at " +
                               $"Mach 1); {sections.Count} sections");
            }
            finally
            {
                FarFlightProbe.ResumeOtherPredictors(predictors);
                Finish(r, a);
                r.Add(all);
                r.Write();
            }
        }

        /// <summary>
        /// The body model's area distribution as flown (area.csv: each section's station from the front, area and second
        /// area derivative) and the terms of its critical Mach (the fineness ratio's and CriticalMachFactorForUnsmoothCrossSection's
        /// inputs). Explicit: an investigation.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = B737,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Real737_Area(TestContext ctx) => Area(ctx, RealAircraftData.B737);

        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Orbiter,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator RealOrbiter_Area(TestContext ctx) => Area(ctx, RealAircraftData.Orbiter);

        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Concorde,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator RealConcorde_Area(TestContext ctx) => Area(ctx, RealAircraftData.Concorde);

        /// <summary>
        /// The voxel grid (voxels.csv, written straight to the results folder: one row per filled voxel, its i j k, fill
        /// 0..1 and 1 for a wing part's) with its element size, cell counts and the vehicle's main axis in the summary.
        /// VoxelChunk is internal: its chunks are read through reflection.
        /// </summary>
        private static void VoxelDump(TestContext ctx, Aircraft a, FerramAerospaceResearch.FARPartGeometry.VehicleVoxel vox,
                                      Vector3 axis, Report r)
        {
            int nx = Refl.Get<int>(vox, "xCellLength"), ny = Refl.Get<int>(vox, "yCellLength"), nz = Refl.Get<int>(vox, "zCellLength");
            var chunks = (Array)Refl.Get<object>(vox, "voxelChunks");
            MethodInfo pair = null;
            var wingParts = new HashSet<Part>(FlightGlobals.ActiveVessel.parts.Where(p => p.FindModuleImplementing<FARWingAerodynamicModel>() != null));
            var sb = new StringBuilder("i,j,k,fill,wing\n");
            int count = 0;
            for (int ci = 0; ci < chunks.GetLength(0); ci++)
                for (int cj = 0; cj < chunks.GetLength(1); cj++)
                    for (int ck = 0; ck < chunks.GetLength(2); ck++)
                    {
                        object chunk = chunks.GetValue(ci, cj, ck);
                        if (chunk == null)
                            continue;
                        pair = pair ?? chunk.GetType().GetMethod("GetVoxelPartSizePairGlobalIndex", Refl.Members);
                        for (int li = 0; li < 8; li++)
                            for (int lj = 0; lj < 8; lj++)
                                for (int lk = 0; lk < 8; lk++)
                                {
                                    int i = ci * 8 + li, j = cj * 8 + lj, k = ck * 8 + lk;
                                    if (i >= nx || j >= ny || k >= nz)
                                        continue;
                                    var ps = (FerramAerospaceResearch.FARPartGeometry.PartSizePair)pair.Invoke(chunk, new object[] { i + j * 8 + k * 64 });
                                    if (ps == null || ps.part == null)
                                        continue;
                                    float fill = ps.GetSize();
                                    if (fill <= 0)
                                        continue;
                                    sb.Append(i).Append(',').Append(j).Append(',').Append(k).Append(',')
                                      .Append(fill.ToString("0.###", CultureInfo.InvariantCulture)).Append(',')
                                      .Append(wingParts.Contains(ps.part) ? 1 : 0).Append('\n');
                                    count++;
                                }
                    }
            File.WriteAllText(Path.Combine(ctx.ResultsDir, $"{a.Name}-voxels.csv"), sb.ToString());
            r.Line("voxels", FormattableString.Invariant(
                       $"{count} filled of {nx} x {ny} x {nz}, element {vox.ElementSize:G6} m; main axis {axis.x:F3},{axis.y:F3},{axis.z:F3}"));
        }

        private static IEnumerator Area(TestContext ctx, Aircraft a)
        {
            var r = new Report(ctx, a, "area");
            var frame = new Frame[1];
            SaveSettings();
            bool[] predictors = FarFlightProbe.QuietOtherPredictors();
            try
            {
                yield return Start(ctx, a, 0.8, 30000 * Ft, r, frame);
                FARAeroComponents.FARVesselAero fva = FlightGlobals.ActiveVessel.GetComponent<FARAeroComponents.FARVesselAero>();
                FARAeroComponents.VehicleAerodynamics va = fva.VehicleAero;
                double[] areas = va.GetCrossSectionAreas(), d2 = va.GetCrossSection2ndAreaDerivs();
                double dx = va.SectionThickness, maxA = va.MaxCrossSectionArea;
                // each section's raw (unsmoothed) voxel area split between the wing parts (a FARWingAerodynamicModel) and the rest
                var raw = Refl.Get<FerramAerospaceResearch.FARPartGeometry.VoxelCrossSection[]>(va, "_vehicleCrossSection");
                double vox = Refl.Get<double>(va, "_voxelElementSize");
                int first = Refl.Get<int>(va, "firstSection");
                double maxRate = 0, maxD2 = 0, prev = 0;
                int iRate = 0, iD2 = 0;
                for (int i = 0; i < areas.Length; i++)
                {
                    double rate = Math.Abs(areas[i] - prev) / dx;
                    if (rate > maxRate) { maxRate = rate; iRate = i; }
                    if (Math.Abs(d2[i]) > maxD2) { maxD2 = Math.Abs(d2[i]); iD2 = i; }
                    prev = areas[i];
                    double wingA = 0, otherA = 0;
                    var sides = raw[first + i].partSideAreaValues;
                    if (sides != null)
                        foreach (var kv in sides)
                        {
                            double ai = kv.Value.crossSectionalAreaCount * vox * vox;
                            if (kv.Key != null && kv.Key.FindModuleImplementing<ferram4.FARWingAerodynamicModel>() != null) wingA += ai;
                            else otherA += ai;
                        }
                    var sec = raw[first + i];
                    r.Row("area", "x,area,secondAreaDeriv,rawWing,rawOther,flatness,cpSonicForward,cpSonicBackward", i * dx,
                          areas[i], d2[i], wingA, otherA, sec.flatnessRatio, sec.cpSonicForward, sec.cpSonicBackward);
                }
                double fineness = dx * areas.Length * 0.5 / Math.Sqrt(maxA / Math.PI);
                r.Line("body", $"{areas.Length} sections of {dx:F4} m ({areas.Length * dx:F2} m); largest area {maxA:F2} m2; fineness {fineness:F2}; " +
                               $"largest |dA/dx| {maxRate:F2} m2/m at x {iRate * dx:F2}, largest |d2A/dx2| {maxD2:F2} m2/m2 at x {iD2 * dx:F2}; " +
                               $"critical Mach {va.CriticalMach:F4}");
                FieldInfo plumeField = va.GetType().GetField("_plumeAreaBehindBack", Refl.Members);
                if (plumeField != null)
                    r.Line("plume", $"exhaust plume area past the back {(double)plumeField.GetValue(va):F3} m2");
                // each aero section's zero-angle pressure force curve (sectionforce.csv: m2 of force per unit q, drag
                // negative) at the critical Mach, Mach 1, 1.2 and 1.8, front to back
                var aeroSections = Refl.Get<List<FARAeroComponents.FARAeroSection>>(fva, "_currentAeroSections");
                double[] sum = new double[5];
                for (int i = 0; i < aeroSections.Count; i++)
                {
                    var s = aeroSections[i];
                    float[] ms = { (float)va.CriticalMach, 1f, 1.2f, 1.8f };
                    double[] f = ms.Select(m => (double)s.xForcePressureAoA0.Evaluate(m)).ToArray();
                    double b = s.xForcePressureAoA180.Evaluate(1f);
                    for (int k = 0; k < 4; k++) sum[k] += f[k];
                    sum[4] += b;
                    r.Row("sectionforce", "index,critMach,M1,M1.2,M1.8,aoa180M1", i, f[0], f[1], f[2], f[3], b);
                }
                r.Line("sectionforce", $"{aeroSections.Count} aero sections, summed zero-angle pressure force (m2, drag negative): " +
                                       $"critical Mach {sum[0]:F4}, M1 {sum[1]:F4}, M1.2 {sum[2]:F4}, M1.8 {sum[3]:F4}; 180 deg at M1 {sum[4]:F4}");
                // the voxel grid itself (voxels.csv: each filled voxel's indices, fill and whether a wing part's), for the
                // supersonic area rule's Mach-plane cuts offline. Kept by Voxelization.debugInFlight for one revoxelization
                bool debug0 = FARConfig.Voxelization.DebugInFlight;
                try
                {
                    FARConfig.Voxelization.DebugInFlight = true;
                    fva.VesselUpdateEvent(FlightGlobals.ActiveVessel);
                    yield return Wait.Frames(2);
                    yield return Wait.Until(() => !Refl.Get<bool>(fva, "_updateQueued") && !va.Voxelizing && Refl.Get<object>(va, "_voxel") != null,
                                            60, "FAR's voxelization of the vessel", shot: false);
                    VoxelDump(ctx, a, Refl.Get<FerramAerospaceResearch.FARPartGeometry.VehicleVoxel>(va, "_voxel"),
                              Refl.Get<Vector3>(va, "_vehicleMainAxis"), r);
                }
                finally
                {
                    FARConfig.Voxelization.DebugInFlight = debug0;
                }
                // each wing panel's drag divergence inputs (FARWingAerodynamicModel.TransonicWaveDrag)
                foreach (Part p in FlightGlobals.ActiveVessel.parts)
                {
                    var w = p.FindModuleImplementing<FARWingAerodynamicModel>();
                    if (w == null)
                        continue;
                    r.Row("wingtc", "part,x,y,z,MAC,b_2,midChordSweepDeg,thicknessRatio,chordWithDownstream,bodyCriticalMach",
                          p.partInfo.name, p.orgPos.x, p.orgPos.y, p.orgPos.z, w.MAC_actual, w.b_2_actual, w.MidChordSweep,
                          Num(w, "thicknessRatio"), Num(w, "chordWithDownstream"), Num(w, "BodyCriticalMach"));
                }
                EngineSection(r);
                IntakeSections(r, va, raw, vox, first, areas, dx);

                // each part's exposed voxel faces summed over the sections (the body model's skin-friction area, before the
                // staircase factor), largest first (parts.csv)
                var faces = new Dictionary<Part, double>();
                for (int i = 0; i < areas.Length; i++)
                {
                    var sides = raw[first + i].partSideAreaValues;
                    if (sides == null) continue;
                    foreach (var kv in sides)
                        if (kv.Key != null)
                        {
                            var s = kv.Value;
                            faces[kv.Key] = (faces.TryGetValue(kv.Key, out double f0) ? f0 : 0) + s.iN + s.iP + s.jN + s.jP + s.kN + s.kP;
                        }
                }
                foreach (var kv in faces.OrderByDescending(kv => kv.Value))
                    r.Row("parts", "part,exposedFacesM2,isWing", kv.Key.partInfo.name, kv.Value,
                          kv.Key.FindModuleImplementing<ferram4.FARWingAerodynamicModel>() != null);
                r.Line("parts", string.Join(", ", faces.OrderByDescending(kv => kv.Value).Take(8)
                                                         .Select(kv => $"{kv.Key.partInfo.name} {kv.Value:F1}")) + " m2 of exposed voxel faces");
            }
            finally
            {
                FarFlightProbe.ResumeOtherPredictors(predictors);
                Finish(r, a);
                r.Write();
            }
        }

        /// <summary>
        /// The meshes cut at the starboard engine's spanwise station (section.csv: every vertex within 0.15 m of it, in the
        /// root part's frame, by part and mesh) and each engine mesh's bounds in its part's frame (enginemesh.csv): how the
        /// nacelle and pylon sit against the wing.
        /// </summary>
        private static void EngineSection(Report r)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            Transform root = v.rootPart.partTransform;
            Part engine = null;
            foreach (Part p in v.parts)
                if (p.FindModuleImplementing<ModuleEngines>() != null && root.InverseTransformPoint(p.partTransform.position).x > 0.5)
                {
                    engine = p;
                    break;
                }
            if (engine == null)
                return;
            float station = root.InverseTransformPoint(engine.partTransform.position).x;
            r.Line("engine", $"{engine.partInfo.name} at x {station:F3} m in the root frame; rescaleFactor {engine.rescaleFactor:F3}");
            foreach (Part p in v.parts)
                foreach (MeshFilter mf in p.FindModelComponents<MeshFilter>())
                {
                    Mesh mesh = mf.sharedMesh;
                    if (mesh == null || !mesh.isReadable)
                        continue;
                    MeshRenderer mr = mf.GetComponent<MeshRenderer>();
                    if (mr != null && !mr.enabled)
                        continue;
                    Vector3[] verts = mesh.vertices;
                    Matrix4x4 toRoot = root.worldToLocalMatrix * mf.transform.localToWorldMatrix;
                    if (p == engine)
                    {
                        Matrix4x4 toPart = p.partTransform.worldToLocalMatrix * mf.transform.localToWorldMatrix;
                        Vector3 lo = Vector3.one * float.MaxValue, hi = Vector3.one * float.MinValue;
                        foreach (Vector3 vert in verts)
                        {
                            Vector3 q = toPart.MultiplyPoint3x4(vert);
                            lo = Vector3.Min(lo, q);
                            hi = Vector3.Max(hi, q);
                        }
                        r.Row("enginemesh", "mesh,verts,minX,maxX,minY,maxY,minZ,maxZ", mf.name, verts.Length, lo.x, hi.x, lo.y, hi.y, lo.z, hi.z);
                    }
                    // the mesh's cut by the plane x = station: where its triangles' edges cross it
                    var rootVerts = new Vector3[verts.Length];
                    for (int k = 0; k < verts.Length; k++)
                        rootVerts[k] = toRoot.MultiplyPoint3x4(verts[k]);
                    int[] tris = mesh.triangles;
                    for (int t = 0; t + 2 < tris.Length; t += 3)
                        for (int e = 0; e < 3; e++)
                        {
                            Vector3 a0 = rootVerts[tris[t + e]], a1 = rootVerts[tris[t + (e + 1) % 3]];
                            float d0 = a0.x - station, d1 = a1.x - station;
                            if (d0 * d1 > 0 || d0 == d1)
                                continue;
                            Vector3 q = Vector3.Lerp(a0, a1, d0 / (d0 - d1));
                            r.Row("section", "part,mesh,x,y,z", p.partInfo.name, mf.name, q.x, q.y, q.z);
                        }
                }
        }

        /// <summary>
        /// The intakes against the nacelles behind them: the meshes cut face-on (intakecut.csv: planes normal to the axis
        /// from the inner starboard intake to the nacelle behind it, every 0.1 m, each cut's points in the plane's lateral and
        /// vertical coordinates from the intake's origin) and each section's raw voxel area by kind (ductarea.csv: intakes,
        /// engines, wings, the rest), FAR's ducted-area adjustment (_ductedAreaAdjustment, the area taken off for the air
        /// going through) and the smoothed area the body model uses.
        /// </summary>
        private static void IntakeSections(Report r, FARAeroComponents.VehicleAerodynamics va,
                                           FerramAerospaceResearch.FARPartGeometry.VoxelCrossSection[] raw, double vox, int first,
                                           double[] areas, double dx)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            double[] duct = Refl.Get<double[]>(va, "_ductedAreaAdjustment");
            // each intake's and engine's cross-section adjuster: the area it takes off along the vehicle's axis, either way
            Vector3 mainAxis = Refl.Get<Vector3>(va, "_vehicleMainAxis");
            foreach (Part p in v.parts)
            {
                var g = p.FindModuleImplementing<FerramAerospaceResearch.FARPartGeometry.GeometryPartModule>();
                var adjusters = g == null ? null : Refl.Get<System.Collections.IList>(g, "crossSectionAdjusters");
                if (adjusters == null || adjusters.Count == 0)
                    continue;
                var intakeModule = p.FindModuleImplementing<ModuleResourceIntake>();
                foreach (object ao in adjusters)
                {
                    var adj = (FerramAerospaceResearch.FARPartGeometry.GeometryModification.ICrossSectionAdjuster)ao;
                    string extra = "";
                    if (intakeModule != null)
                    {
                        Transform it = intakeModule.intakeTransform != null ? intakeModule.intakeTransform : p.partTransform;
                        Vector3 fwdVessel = v.vesselTransform.InverseTransformDirection(it.forward);
                        extra = $"; intake.area {intakeModule.area:G4}, intake transform {(intakeModule.intakeTransform != null ? intakeModule.intakeTransform.name : "none")} " +
                                $"forward (vessel) {fwdVessel.x:F2},{fwdVessel.y:F2},{fwdVessel.z:F2}";
                    }
                    r.Row("adjusters", "part,x,adjuster,alongAxis,againstAxis,removed,threshold,extra", p.partInfo.name,
                          v.vesselTransform.InverseTransformPoint(p.partTransform.position).x, ao.GetType().Name,
                          adj.AreaRemovedFromCrossSection(mainAxis), adj.AreaRemovedFromCrossSection(-mainAxis),
                          adj.AreaRemovedFromCrossSection(), adj.AreaThreshold(), extra);
                }
            }
            r.Line("axis", $"vehicle main axis {mainAxis.x:F3},{mainAxis.y:F3},{mainAxis.z:F3}");
            for (int i = 0; i < areas.Length; i++)
            {
                double intake = 0, engine = 0, wing = 0, other = 0;
                var sides = raw[first + i].partSideAreaValues;
                if (sides != null)
                    foreach (var kv in sides)
                    {
                        double ai = kv.Value.crossSectionalAreaCount * vox * vox;
                        Part p = kv.Key;
                        if (p == null) other += ai;
                        else if (p.FindModuleImplementing<ModuleResourceIntake>() != null) intake += ai;
                        else if (p.FindModuleImplementing<ModuleEngines>() != null) engine += ai;
                        else if (p.FindModuleImplementing<ferram4.FARWingAerodynamicModel>() != null) wing += ai;
                        else other += ai;
                    }
                r.Row("ductarea", "x,rawIntake,rawEngine,rawWing,rawOther,rawTotal,ductAdjustment,area", i * dx, intake, engine, wing, other,
                      intake + engine + wing + other, duct != null && duct.Length > first + i ? duct[first + i] : double.NaN, areas[i]);
            }

            // the intake with the smallest positive lateral offset, and the engine behind it
            Transform root = v.rootPart.partTransform;
            Part inlet = null, engine0 = null;
            foreach (Part p in v.parts)
            {
                float x = root.InverseTransformPoint(p.partTransform.position).x;
                if (x < 0.5f)
                    continue;
                if (p.FindModuleImplementing<ModuleResourceIntake>() != null &&
                    (inlet == null || x < root.InverseTransformPoint(inlet.partTransform.position).x))
                    inlet = p;
            }
            if (inlet == null)
                return;
            foreach (Part p in v.parts)
                if (p.FindModuleImplementing<ModuleEngines>() != null &&
                    (engine0 == null || (p.partTransform.position - inlet.partTransform.position).sqrMagnitude <
                                        (engine0.partTransform.position - inlet.partTransform.position).sqrMagnitude))
                    engine0 = p;
            if (engine0 == null)
                return;
            Vector3 o = inlet.partTransform.position;
            Vector3 axis = (engine0.partTransform.position - o).normalized; // backwards, from the intake to the engine
            Vector3 up = Vector3.ProjectOnPlane((Vector3)(o - (Vector3)v.mainBody.position), axis).normalized; // the local vertical, the craft near level
            Vector3 side = Vector3.Cross(axis, up);
            r.Line("intake", $"{inlet.partInfo.name}: engine {engine0.partInfo.name} {(engine0.partTransform.position - o).magnitude:F2} m behind");
            for (int s = -10; s <= 40; s++)
            {
                float d = s * 0.1f;
                foreach (Part p in v.parts)
                {
                    if ((p.partTransform.position - o).magnitude > 15)
                        continue;
                    foreach (MeshFilter mf in p.FindModelComponents<MeshFilter>())
                    {
                        Mesh mesh = mf.sharedMesh;
                        if (mesh == null || !mesh.isReadable)
                            continue;
                        MeshRenderer mr = mf.GetComponent<MeshRenderer>();
                        if (mr == null || !mr.enabled)
                            continue;
                        Vector3[] verts = mesh.vertices;
                        var w = new Vector3[verts.Length];
                        Matrix4x4 m = mf.transform.localToWorldMatrix;
                        for (int k = 0; k < verts.Length; k++)
                            w[k] = m.MultiplyPoint3x4(verts[k]) - o;
                        int[] tris = mesh.triangles;
                        for (int t = 0; t + 2 < tris.Length; t += 3)
                            for (int e = 0; e < 3; e++)
                            {
                                Vector3 a0 = w[tris[t + e]], a1 = w[tris[t + (e + 1) % 3]];
                                float d0 = Vector3.Dot(a0, axis) - d, d1 = Vector3.Dot(a1, axis) - d;
                                if (d0 * d1 > 0 || d0 == d1)
                                    continue;
                                Vector3 q = Vector3.Lerp(a0, a1, d0 / (d0 - d1));
                                r.Row("intakecut", "s,part,mesh,u,v", d, p.partInfo.name, mf.name, Vector3.Dot(q, side), Vector3.Dot(q, up));
                            }
                    }
                }
            }
        }

        /// <summary>
        /// Why Concorde's wing panels shake: the same 100 frames from a fresh placement at Mach 2, FL550, 3 deg, flown
        /// as the tests do (the torque hold), free (no hold), with the wing model's forces off (its modules disabled),
        /// with PhysX given 16x the solver iterations, and held by a moment on the root part alone - which of them the shaking follows (flex.csv, flexframes.csv).
        /// And the panels' masses against the fuselage's. Explicit: an investigation.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = Requires, Mods = Mods, StartsAt = StartState.Flight, Craft = Concorde,
                CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1800)]
        public static IEnumerator RealConcorde_Flutter(TestContext ctx)
        {
            Aircraft a = RealAircraftData.Concorde;
            var r = new Report(ctx, a, "flutter");
            var frame = new Frame[1];
            SaveSettings();
            bool[] predictors = FarFlightProbe.QuietOtherPredictors();
            try
            {
                yield return Start(ctx, a, 2.0, 55000 * Ft, r, frame);
                Vessel v = FlightGlobals.ActiveVessel;
                List<Part> panels = v.parts.Where(p => p.Modules.OfType<FARWingAerodynamicModel>().Any()).ToList();
                foreach (Part p in panels)
                {
                    FARWingAerodynamicModel w = p.Modules.OfType<FARWingAerodynamicModel>().First();
                    r.Row("panels", "part,S,massKg,kgPerM2,rbMassKg", p.partInfo.name, Num(w, "S"), p.mass * 1000,
                          p.mass * 1000 / Math.Max(1e-3, Num(w, "S")), p.Rigidbody != null ? p.Rigidbody.mass * 1000 : double.NaN);
                }
                List<Part> others = v.parts.Except(panels).ToList();
                double panelKg = panels.Sum(p => p.Rigidbody != null ? p.Rigidbody.mass : 0) * 1000;
                double otherKg = others.Sum(p => p.Rigidbody != null ? p.Rigidbody.mass : 0) * 1000;
                r.Line("masses", $"{panels.Count} wing panels {panelKg:F0} kg (lightest {panels.Min(p => p.Rigidbody.mass) * 1000:F0} kg, " +
                                 $"heaviest {panels.Max(p => p.Rigidbody.mass) * 1000:F0} kg); {others.Count} other parts {otherKg:F0} kg " +
                                 $"(heaviest {others.Max(p => p.Rigidbody != null ? p.Rigidbody.mass : 0) * 1000:F0} kg); " +
                                 $"solver iterations {v.rootPart.Rigidbody.solverIterations}/{v.rootPart.Rigidbody.solverVelocityIterations}, " +
                                 $"fixed step {Time.fixedDeltaTime:F3} s");

                (string name, string mode, bool pin, bool wingsOff, int iters)[] variants =
                {
                    ("torque hold", "torque", true, false, 0), ("free", "torque", false, false, 0),
                    ("wing forces off", "torque", true, true, 0), ("solver x16", "torque", true, false, 16),
                    ("root hold", "root", true, false, 0),
                };
                foreach (var vt in variants)
                {
                    ctx.Step($"{a.Name} flutter: {vt.name}");
                    FarFlightProbe.Condition c = At(2.0, 55000 * Ft, 3, vt.name);
                    yield return FarFlightProbe.Place(c);
                    v = FlightGlobals.ActiveVessel;
                    var saved = v.parts.Where(p => p.Rigidbody != null)
                                 .ToDictionary(p => p, p => (p.Rigidbody.solverIterations, p.Rigidbody.solverVelocityIterations));
                    List<FARWingAerodynamicModel> wings = v.parts.SelectMany(p => p.Modules.OfType<FARWingAerodynamicModel>()).ToList();
                    if (vt.wingsOff) foreach (FARWingAerodynamicModel w in wings) w.enabled = false;
                    FarFlightProbe.HoldMode = vt.mode;
                    if (vt.iters > 0)
                        foreach (KeyValuePair<Part, (int, int)> kv in saved)
                        {
                            kv.Key.Rigidbody.solverIterations = kv.Value.Item1 * vt.iters;
                            kv.Key.Rigidbody.solverVelocityIterations = Math.Max(1, kv.Value.Item2) * vt.iters;
                        }
                    var samples = new List<FarFlightProbe.Sample>();
                    flex.Begin(c.ToString());
                    try
                    {
                        for (int i = 0; i < 100; ++i)
                        {
                            yield return FarFlightProbe.Hold(c, 0, 1, samples, pin: vt.pin, predict: false);
                            flex.Frame(FlightGlobals.ActiveVessel, i, i < 50);
                        }
                    }
                    finally
                    {
                        flex.End();
                        foreach (FARWingAerodynamicModel w in wings) if (w != null) w.enabled = true;
                        foreach (KeyValuePair<Part, (int, int)> kv in saved)
                            if (kv.Key != null && kv.Key.Rigidbody != null)
                            {
                                kv.Key.Rigidbody.solverIterations = kv.Value.Item1;
                                kv.Key.Rigidbody.solverVelocityIterations = kv.Value.Item2;
                            }
                    }
                    Intact(c.ToString());
                }
            }
            finally
            {
                FarFlightProbe.ResumeOtherPredictors(predictors);
                Finish(r, a);
                r.Write();
            }
        }

        // ------------------------------------------------------------------------------- for RealAircraftPerf's timings

        /// <summary>A real-aircraft report (summary.txt) for the timing tests.</summary>
        internal sealed class PerfReport
        {
            internal readonly Report R;
            internal bool[] Predictors;
            public PerfReport(TestContext ctx, Aircraft a, string prefix = "perf") { R = new Report(ctx, a, prefix); }
            public void Line(string key, string text) => R.Line(key, text);
        }

        /// <summary>The flight tests' start (the run's model params, the craft voxelized with them) for a timing test.</summary>
        internal static IEnumerator PerfStart(TestContext ctx, Aircraft a, double mach, double altM, PerfReport r)
        {
            SaveSettings();
            r.Predictors = FarFlightProbe.QuietOtherPredictors();
            yield return Start(ctx, a, mach, altM, r.R, new Frame[1]);
        }

        internal static void PerfFinish(PerfReport r, Aircraft a)
        {
            if (r.Predictors != null)
                FarFlightProbe.ResumeOtherPredictors(r.Predictors);
            Finish(r.R, a);
            r.R.Write();
        }

        /// <summary>The run's model params in the editor, for a timing test (the craft voxelized again with them next).</summary>
        internal static void PerfEditorStart(TestContext ctx, PerfReport r)
        {
            SaveSettings();
            ApplyModelParams(ctx);
            r.Line("model", ModelLine());
        }

        internal static void PerfEditorFinish(PerfReport r)
        {
            RestoreModelSettings();
            r.R.Write();
        }
    }
}
