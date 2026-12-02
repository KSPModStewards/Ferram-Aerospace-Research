using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using KspTest;
using UnityEngine;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// The Test Boat (crafts/test_boat.py: the Planing Hull with the FAR test electric motor under its stern, a B9
    /// procedural control surface for its spade rudder, a probe core) driven about the water as a player would, after FarWaterTools' button put it there.
    /// </summary>
    public static class BoatTests
    {
        // the active vessel kept on rails while it lives (KSP unpacks it on its own the next frames otherwise)
        private sealed class KeepPacked : MonoBehaviour
        {
            private static void Hold()
            {
                Vessel v = FlightGlobals.ActiveVessel;
                if (v != null && v.packed)
                    OrbitPhysicsManager.HoldVesselUnpack(2);
            }

            private void Update() => Hold();
            private void FixedUpdate() => Hold();
        }

        // the frames' times while it lives (real time)
        private sealed class FrameWatch : MonoBehaviour
        {
            public float Worst, Total;
            public int Frames, Over50;

            private void Update()
            {
                float dt = Time.unscaledDeltaTime;
                Frames++;
                Total += dt;
                Worst = Math.Max(Worst, dt);
                if (dt > 0.05f)
                    Over50++;
            }
        }

        // the floatplane tests' (one instance): CustomProceduralParts for the hull, FARTestFloatplane for the motor
        private const string Mods = TestWarp.WaterMods;   // the water tests' instance

        /// <summary>
        /// The Test Boat put on the water by FarWaterTools.PutOnWater (the button's own code), after the Set Position
        /// cheat's ease-in has cut its gravity to a tenth: it floats at rest at full gravity. Then full throttle, rudder
        /// centered, for runSec (default 45): it gets going, and the motor's thrust is its curve's at the speed it makes
        /// (10 kN at rest, none at 25 m/s; the motor works in the water). Then slowed to turnThrottle (default 0.3) and
        /// full rudder one way for turnSec (default 8) and the other: the rudder turns it both ways, the boat heeling under
        /// 30 deg. mass (t, default 4) the hull's fuel makes it. Writes boat.csv.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Mods = Mods, StartsAt = StartState.Flight, Craft = "Test Boat", CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_MotorRun(TestContext ctx)
        {
            double massT = ctx.ParamDouble("mass", 4), runSec = ctx.ParamDouble("runSec", 45), turnSec = ctx.ParamDouble("turnSec", 8);
            WaterParams.Apply(ctx);
            try
            {
                yield return Wait.Seconds(5);
                Vessel v = FlightGlobals.ActiveVessel;
                Part hull = v.rootPart;
                foreach (PartResource r in hull.Resources)
                    r.amount = 0;
                yield return Wait.Frames(2);
                PartResource lf = hull.Resources.Get("LiquidFuel");
                double dry = v.parts.Sum(q => q.mass + q.GetResourceMass());
                if (lf != null)
                    lf.amount = Math.Max(0, Math.Min(lf.maxAmount, (massT - dry) / lf.info.density));
                yield return Wait.Frames(2);
                using IDisposable cheats = FarWaterTools.TestCheats(ctx);

                // the Set Position cheat's ease-in on (its gravity a tenth), for the button to undo
                typeof(FlightGlobals).GetMethod("ToggleVesselEaseIn", BindingFlags.NonPublic | BindingFlags.Instance)
                    ?.Invoke(FlightGlobals.fetch, new object[] { v, true, 0.1 });
                ctx.Record("ease-in", $"on: gravity x{v.gravityMultiplier:F2}");
                string said = null;
                yield return FarWaterTools.PutOnWater(s => said = s);
                v = FlightGlobals.ActiveVessel;
                yield return Wait.GameSeconds(5);
                Vector3 up = v.upAxis;
                Vector3 fwd = v.ReferenceTransform.up, right = v.ReferenceTransform.right;
                double roll = Math.Asin(Mathf.Clamp(Vector3.Dot(right, up), -1, 1)) * 180 / Math.PI;
                double trim = Math.Asin(Mathf.Clamp(Vector3.Dot(fwd, up), -1, 1)) * 180 / Math.PI;
                ctx.Record("on the water", $"{said}; {v.situation}, gravity x{v.gravityMultiplier:F2}, {v.srfSpeed:F2} m/s, trim {trim:F1} deg, " +
                                           $"roll {roll:F1} deg, mass {v.GetTotalMass():F3} t");
                Assert.True(v.situation == Vessel.Situations.SPLASHED, $"splashed ({v.situation})");
                Assert.True(Math.Abs(v.gravityMultiplier - 1) < 1e-6, $"full gravity (x{v.gravityMultiplier:F2})");
                Assert.True(v.srfSpeed < 0.5 && Math.Abs(roll) < 5, $"at rest, upright ({v.srfSpeed:F2} m/s, roll {roll:F1} deg)");

                Part motorPart = v.parts.First(q => q.partInfo.name == "FARTest.BoatMotor");
                ModuleEngines motor = motorPart.Modules.GetModule<ModuleEngines>();
                motor.Activate();
                Ctrl.Attach();
                Ctrl.SetThrottle(1);
                TestWarp.Hyper(ctx, true);
                var csv = new StringBuilder("t,phase,V_ms,thrust_kN,curve_kN,water_drag_kN,heading_deg,trim_deg,roll_deg,yaw\n");
                var fixedWait = new WaitForFixedUpdate();
                Vector3 h0 = Vector3.ProjectOnPlane(fwd, up).normalized;
                double t0 = Planetarium.GetUniversalTime();
                double Heading() => Vector3.SignedAngle(h0, Vector3.ProjectOnPlane(v.ReferenceTransform.up, up), up);
                var tail = new List<(double V, double thrust, double curve)>();
                double turn1 = double.NaN, turn2 = double.NaN, hStart = 0, heel = 0;
                // the turns at turnThrottle (default 0.3, about 5 m/s): at full speed, hard over, this flat-bottomed box (its
                // CG a meter above the keel) heels out of the turn until its rudder leaves the water
                float turnThrottle = (float)ctx.ParamDouble("turnThrottle", 0.3);
                foreach (var (phase, yaw, sec, throttle) in new[]
                         {
                             ("run", 0f, runSec, 1f), ("slow", 0f, 15, turnThrottle), ("right", 1f, turnSec, turnThrottle),
                             ("left", -1f, 2 * turnSec, turnThrottle)
                         })
                {
                    Ctrl.Yaw = yaw;
                    Ctrl.SetThrottle(throttle);
                    double ts = Planetarium.GetUniversalTime(), hs = Heading();
                    while (Planetarium.GetUniversalTime() - ts < sec)
                    {
                        yield return fixedWait;
                        up = v.upAxis;
                        double V = v.srfSpeed, thrust = motor.finalThrust, curve = 10 * Math.Max(0, 1 - V / 25);
                        Vector3 dir = ((Vector3)v.srf_velocity).normalized;
                        Vector3 water = Vector3.zero;
                        foreach (Part q in v.parts)
                        {
                            var hq = q.Modules.GetModule<FARAeroComponents.FARAeroPartModule>()?.Hydrodynamics;
                            if (hq != null)
                                water += hq.LastForce;
                        }
                        double t = Planetarium.GetUniversalTime() - t0;
                        double tr = Math.Asin(Mathf.Clamp(Vector3.Dot(v.ReferenceTransform.up, up), -1, 1)) * 180 / Math.PI;
                        double rl = Math.Asin(Mathf.Clamp(Vector3.Dot(v.ReferenceTransform.right, up), -1, 1)) * 180 / Math.PI;
                        csv.AppendLine(string.Join(",", F(t), phase, F(V), F(thrust), F(curve), F(-Vector3.Dot(water, dir)), F(Heading()), F(tr), F(rl),
                                                   F(yaw)));
                        if (phase == "right" || phase == "left")
                            heel = Math.Max(heel, Math.Abs(rl));
                        if (phase == "run" && Planetarium.GetUniversalTime() - ts > sec - 5)
                            tail.Add((V, thrust, curve));
                    }
                    double dh = Mathf.DeltaAngle((float)hs, (float)Heading());
                    if (phase == "right")
                        turn1 = dh;
                    else if (phase == "left")
                        turn2 = dh;
                    else if (phase == "run")
                        hStart = Heading();
                }
                Ctrl.Yaw = 0;
                Ctrl.SetThrottle(0);
                File.WriteAllText(Path.Combine(ctx.ResultsDir, "boat.csv"), csv.ToString());
                double vEnd = tail.Average(x => x.V), thrustEnd = tail.Average(x => x.thrust), curveEnd = tail.Average(x => x.curve);
                ctx.Record("run", $"{vEnd:F2} m/s after {runSec:F0} s at full throttle: thrust {thrustEnd:F2} kN, its curve's {curveEnd:F2} kN");
                ctx.Record("turns", $"full rudder one way for {turnSec:F0} s: heading {turn1:+0.0;-0.0} deg; the other way for {2 * turnSec:F0} s: {turn2:+0.0;-0.0} deg; heel up to {heel:F1} deg");
                Assert.True(vEnd > 5, $"under way ({vEnd:F2} m/s)");
                Assert.True(Math.Abs(thrustEnd - curveEnd) < 0.05 * 10, $"the motor's thrust its curve's ({thrustEnd:F2} against {curveEnd:F2} kN)");
                Assert.True(Math.Abs(turn1) > 10 && Math.Sign(turn2) == -Math.Sign(turn1), $"the rudder turns it both ways ({turn1:F1}, {turn2:F1} deg)");
                Assert.True(heel < 30, $"upright in its turns (heel up to {heel:F1} deg)");
            }
            finally
            {
                TestWarp.Hyper(ctx, false);
                Ctrl.Yaw = 0;
                WaterParams.Restore();
            }
        }

        /// <summary>
        /// A player's jet boat (Boaty McTestFace x4: Mk3 stock parts for its hulls, four AJE turbofans, B9 wings) put on
        /// the water by FarWaterTools.PutOnWater and run at full throttle, the stick held at each of pitches (default
        /// 0, -0.5, +0.5: level, nose down, nose up) for phaseSec (default 30) in turn: its speed and trim, and the
        /// water's forces along its course (each part's: the hull model's momentum, friction, impact, crossflow and
        /// hydrostatic forces; the foils') beside its engines' thrust, recorded at each phase's fastest. Recorded, not
        /// asserted. Writes jetboat.csv.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Mods = Mods, StartsAt = StartState.Flight, Craft = "Boaty McTestFace x4", CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_JetRun(TestContext ctx) => JetRun(ctx);

        /// <summary>Boat_JetRun's run of the player's next version: one turbofan, cargo ramps at the bows.</summary>
        [UITest(Kind = "Measure", Explicit = true, Mods = Mods, StartsAt = StartState.Flight, Craft = "Boaty McTestFace", CraftDir = "SPH",
                LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_JetRunSingle(TestContext ctx) => JetRun(ctx);

        /// <summary>Boat_JetRun's run of Bonnie: a 70 m Spine V-hull (procedural, ~950 t with its fuel and ore keel), two
        /// gas turbine generators driving two 800 kN propellers (Kerbal Powers Naval, from CKAN with KSPCommunityPartModules
        /// for its turbine's converter; mods/FARTestFloatplane/KerbalPowersNaval.cfg mends its engine type).</summary>
        [UITest(Kind = "Measure", Explicit = true, Mods = Mods + ";KerbalPowersNaval;KSPCommunityPartModules", StartsAt = StartState.Flight,
                Craft = "Bonnie", CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_RunBonnie(TestContext ctx) => JetRun(ctx, 0.5);   // (straight to the water: a V hull on the runway rolls over)

        // the bow shapes for the WakeSplashEffects bow-wave comparisons with Houdini FLIP (D:/claude-scratch/hou/bow/hulls,
        // make_crafts.py): run as Bonnie is, best with speeds=... (each speed held)

        /// <summary>Bonnie with an axe bow (plumb stem, deep forefoot, a long fine entrance).</summary>
        [UITest(Kind = "Measure", Explicit = true, Mods = Mods + ";KerbalPowersNaval;KSPCommunityPartModules", StartsAt = StartState.Flight,
                Craft = "Bow Axe", CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_RunBowAxe(TestContext ctx) => JetRun(ctx, 0.5);

        /// <summary>Bonnie with a cargo ship's round bow (U sections, an elliptical waterline, a rounded forefoot).</summary>
        [UITest(Kind = "Measure", Explicit = true, Mods = Mods + ";KerbalPowersNaval;KSPCommunityPartModules", StartsAt = StartState.Flight,
                Craft = "Bow Bonnie Round", CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_RunBowBonnieRound(TestContext ctx) => JetRun(ctx, 0.5);

        // (the same with 4, 6 and 8 propellers, each set's turbine and air scoop with it: how fast more power drives
        // a round bow, its wave drag against the V bow's)
        [UITest(Kind = "Measure", Explicit = true, Mods = Mods + ";KerbalPowersNaval;KSPCommunityPartModules", StartsAt = StartState.Flight,
                Craft = "Bow Bonnie Round 4P", CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_RunBowBonnieRound4P(TestContext ctx) => JetRun(ctx, 0.5);

        [UITest(Kind = "Measure", Explicit = true, Mods = Mods + ";KerbalPowersNaval;KSPCommunityPartModules", StartsAt = StartState.Flight,
                Craft = "Bow Bonnie Round 6P", CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_RunBowBonnieRound6P(TestContext ctx) => JetRun(ctx, 0.5);

        [UITest(Kind = "Measure", Explicit = true, Mods = Mods + ";KerbalPowersNaval;KSPCommunityPartModules", StartsAt = StartState.Flight,
                Craft = "Bow Bonnie Round 8P", CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_RunBowBonnieRound8P(TestContext ctx) => JetRun(ctx, 0.5);

        /// <summary>A 70 m coaster hull with a round bow, on Bonnie's keel and drive.</summary>
        [UITest(Kind = "Measure", Explicit = true, Mods = Mods + ";KerbalPowersNaval;KSPCommunityPartModules", StartsAt = StartState.Flight,
                Craft = "Bow Round", CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_RunBowRound(TestContext ctx) => JetRun(ctx, 0.5);

        /// <summary>A 10 m planing boat (one Spine tank, no drive: run with speeds=...).</summary>
        [UITest(Kind = "Measure", Explicit = true, Mods = Mods, StartsAt = StartState.Flight,
                Craft = "Bow Planing", CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_RunBowPlaning(TestContext ctx) => JetRun(ctx, 0.5);

        /// <summary>The Los Angeles Submarine craft, ballasted to float awash.</summary>
        [UITest(Kind = "Measure", Explicit = true, Mods = Mods + @";..\FerramAerospaceResearch.KspTests.Run\mods\FARTestSubMotor",
                StartsAt = StartState.Flight, Craft = "Bow Sub Awash", CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 1200)]
        public static IEnumerator Boat_RunBowSub(TestContext ctx) => JetRun(ctx, 0.5);

        // real ships at full scale (crafts/ships.py: one Spine hull each from their lines, the fuel their displacement;
        // split_hull.py, make_5415_dome.py, make_props.py): their water drag held at speed against their tow-tank
        // resistance (Holtrop and Mennen's where there is none), and their top speed on their real power (the harness's
        // push, or KSP propeller parts) against their trials. Each test's settings are its defaults: a run's parameters
        // override them (power=, speeds=, phaseSec=, ...: JetRun's)
        private const string KpnMods = Mods + ";KerbalPowersNaval;KSPCommunityPartModules";
        private const string Ship5415 = "mass=8635;com=-5.81+7.5;vertAxis=-z;pitches=0;record=false;stopSec=0;linearFlapLift=true;hyperWarp=16";
        private const string ShipLiberty = "mass=14473;com=4.19+6.4;vertAxis=-z;pitches=0;record=false;stopSec=0;linearFlapLift=true;hyperWarp=16";
        // (the masses above and the resistances below are in seawater, 1.025 t/m3: ShipRun scales both to the body's ocean
        // density, so the hull floats at its real draft and the references are for that water)
        private const double SeaRho = 1.025;
        // (DTMB 5415's bare hull resistance at full scale, kN: NSWC's 5415 database bare hull tow (the 5.72 m model, 1:24.824) by
        // ITTC-57, no correlation allowance)
        private static readonly (double v, double r)[] Tank5415 = { (10, 411.3), (12, 711.7), (14, 1228.2), (16, 2241.4) };
        // (the Liberty ship's, kN: Holtrop and Mennen (1984) from its lines and displacement)
        private static readonly (double v, double r)[] HoltropLiberty = { (5, 93.1), (6, 142.0), (7, 222.0), (8, 354.7) };
        // (their speeds on their real power: DDG-51 makes 30+ kn on 100,000 shp (74,570 kW); the Liberty ship 11 kn in
        // service, the model ~13 kn on the harness's 0.7 of 2,250 hp (1,678 kW; its hull runs a little light on Holtrop's,
        // eta generous): a band round each that a regression leaves)
        private const double Top5415Lo = 28.5, Top5415Hi = 32.5, TopLibertyLo = 10.0, TopLibertyHi = 13.5;

        /// <summary>
        /// DTMB Model 5415 (the DDG-51 preliminary design, bare hull with its sonar dome: 142 m, 8,635 t) on its real
        /// power, the harness's push (74,570 kW, propulsive efficiency 0.45, at most 3,000 kN), from 15.5 m/s for
        /// 120 s, the helm holding its heading: its speed over the last 10 s within 28.5 - 32.5 kn, going straight.
        /// </summary>
        [UITest(Kind = "Measure", Mods = Mods, StartsAt = StartState.Flight, Craft = "Ship DTMB 5415", CraftDir = "SPH", LaunchSite = "Runway",
                TimeoutSec = 1800)]
        public static IEnumerator Ship_DTMB5415Top(TestContext ctx) =>
            ShipRun(ctx, Ship5415 + ";startSpeed=15.5;phaseSec=120;power=74570;eta=0.45;bollard=3000",
                    ph => CheckTop(ctx, ph, Top5415Lo, Top5415Hi, double.NaN));

        /// <summary>
        /// DTMB 5415 split into three parts along its length (crafts/split_hull.py at spine positions 0.305 and 0.695)
        /// held at 10, 12, 14 and 16 m/s for 30 s each: its water drag (the static pressure's swing along the course
        /// left out) over each speed's last 10 s within 15% of the tow tank's, going straight. The water model should
        /// take it as the one-part hull.
        /// </summary>
        [UITest(Kind = "Measure", Mods = Mods, StartsAt = StartState.Flight, Craft = "Ship DTMB 5415 Split", CraftDir = "SPH", LaunchSite = "Runway",
                TimeoutSec = 1800)]
        public static IEnumerator Ship_DTMB5415SplitTow(TestContext ctx) =>
            ShipRun(ctx, Ship5415 + ";comFrom=52.54;phaseSec=30;speeds=10+12+14+16", ph => CheckTow(ctx, ph, Tank5415, "the tow tank's", 0.15));

        /// <summary>
        /// The Liberty ship (EC2-S-C1) at full load (416 ft between perpendiculars, 14,245 LT) held at 5 - 8 m/s for 30 s
        /// each: its water drag within 15% of Holtrop and Mennen's, going straight.
        /// </summary>
        [UITest(Kind = "Measure", Mods = Mods, StartsAt = StartState.Flight, Craft = "Ship Liberty", CraftDir = "SPH", LaunchSite = "Runway",
                TimeoutSec = 1800)]
        public static IEnumerator Ship_LibertyTow(TestContext ctx) =>
            ShipRun(ctx, ShipLiberty + ";phaseSec=30;speeds=5+6+7+8", ph => CheckTow(ctx, ph, HoltropLiberty, "Holtrop's", 0.15));

        /// <summary>
        /// The Liberty ship on its real power, the harness's push (1,678 kW, efficiency 0.7, at most 350 kN), from 4.5 m/s
        /// (below the band) for 500 s (about four of its surge time constants, m / (dR/dV + eta P / V^2) ~ 125 s): its speed
        /// over the last 10 s within 10 - 13.5 kn, going straight.
        /// </summary>
        [UITest(Kind = "Measure", Mods = Mods, StartsAt = StartState.Flight, Craft = "Ship Liberty", CraftDir = "SPH", LaunchSite = "Runway",
                TimeoutSec = 1800)]
        public static IEnumerator Ship_LibertyTop(TestContext ctx) =>
            ShipRun(ctx, ShipLiberty + ";startSpeed=4.5;phaseSec=500;power=1678;eta=0.7;bollard=350",
                    ph => CheckTop(ctx, ph, TopLibertyLo, TopLibertyHi, double.NaN));

        // the same on KSP propeller parts (crafts/make_props.py: Kerbal Powers Naval propellers and gas turbines, each
        // propeller's thrust limiter at the ship's thrust at its trial speed, eta x power / V), the helm holding its
        // heading (no rudder)

        /// <summary>
        /// The Liberty ship on one Herring propeller (207.5 kN: 0.7 x 1,678 kW at 11 kn) and a gas turbine, from 4.5 m/s
        /// for 500 s (as Ship_LibertyTop): the propeller's thrust what it was set to, and the speed within the harness run's band.
        /// </summary>
        [UITest(Kind = "Measure", Mods = KpnMods, StartsAt = StartState.Flight, Craft = "Ship Liberty Props", CraftDir = "SPH", LaunchSite = "Runway",
                TimeoutSec = 1800)]
        public static IEnumerator Ship_LibertyProps(TestContext ctx) =>
            ShipRun(ctx, ShipLiberty + ";startSpeed=4.5;phaseSec=500;helm=true",
                    ph => CheckTop(ctx, ph, TopLibertyLo, TopLibertyHi, 0.7 * 1678 / 5.66));

        /// <summary>
        /// DTMB 5415 with its sonar dome on four Herring propellers (2,175 kN: 0.45 x 74,570 kW at 30 kn; a Sturgeon's
        /// thrust falls past 14.5 m/s) from 15.5 m/s for 120 s, on infinite electricity (two KPN turbines can't get the
        /// air for it): the propellers' thrust what they were set to, and the speed within the harness run's band.
        /// </summary>
        [UITest(Kind = "Measure", Mods = KpnMods, StartsAt = StartState.Flight, Craft = "Ship DTMB 5415 Props", CraftDir = "SPH", LaunchSite = "Runway",
                TimeoutSec = 1800)]
        public static IEnumerator Ship_DTMB5415Props(TestContext ctx) =>
            ShipRun(ctx, Ship5415 + ";startSpeed=15.5;phaseSec=120;helm=true;infiniteEC=true",
                    ph => CheckTop(ctx, ph, Top5415Lo, Top5415Hi, 0.45 * 74570 / 15.43));

        // (the Naples Systematic Series' C1 tank model, test 1: 92.25 kg, LCG 0.944 m forward of the transom, static trim
        // 0, free to trim and heave, in fresh water (999.1 kg/m3 taken); its resistance, kN, from its total resistance
        // coefficient on its dynamic wetted surface (De Luca and Pensa 2017, Appendix A: 80.6, 111.1, 136.9, 151.0, 163.5,
        // 183.1 N), less its whisker spray's drag, which FAR's water has none of: the spray sheet between the stagnation
        // line (tan a = pi tan(tau) / (2 tan(beta)), the tank's trim, the deadrise where that line meets the chine) and its
        // reflection off it (2a) out to the chines, b^2 / (4 sin 2a cos beta), its water at V, ITTC-57 friction at the
        // sheet's length, cos 2a of it against the motion (as Savitsky, DeLorme and Datla 2007): 7.3 - 20.1 N, 7 - 11% of
        // the total, the sheet 20 - 41% of the tank's wetted surface (CFD of this hull: 25% at Fr_V 3.26, Sulman et al.
        // 2025). And its dynamic trim, deg)
        private const double FreshRho = 1.0;
        private static readonly (double v, double r)[] TankNSSC1 =
            { (2.5, 0.07333), (3.5, 0.10350), (4.5, 0.12779), (5.5, 0.14049), (6.5, 0.14896), (7.5, 0.16311) };
        private static readonly (double v, double trim)[] TrimNSSC1 = { (2.5, 2.95), (3.5, 3.61), (4.5, 4.47), (5.5, 4.66), (6.5, 4.12), (7.5, 3.63) };

        /// <summary>
        /// The Naples Systematic Series' parent planing hull C1 (De Luca and Pensa 2017; crafts/ships.py from its offsets:
        /// a warped hard-chine hull, its 2.611 m tank model) at its test 1 load, held at 2.5 - 7.5 m/s (Fr_V 1.2 - 3.6,
        /// through its hump to planing) for 20 s each, free to trim and heave only as in the tank (restrain=true): its water drag within 15% of
        /// the tank's (less its whisker spray's drag, which FAR's water does not model) and its trim within 1 deg, going straight.
        /// </summary>
        [UITest(Kind = "Measure", Mods = Mods, StartsAt = StartState.Flight, Craft = "NSS C1", CraftDir = "SPH", LaunchSite = "Runway",
                TimeoutSec = 1800)]
        public static IEnumerator Ship_NSSC1(TestContext ctx) =>
            ShipRun(ctx, "mass=0.09225;com=-0.364+0.2;vertAxis=-z;pitches=0;record=false;stopSec=0;phaseSec=20;restrain=true;speeds=" +
                         string.Join("+", TankNSSC1.Select(x => x.v.ToString(CultureInfo.InvariantCulture))),
                    ph => CheckTow(ctx, ph, TankNSSC1, "the tow tank's less whisker spray", 0.15, FreshRho, TrimNSSC1, 1.0), FreshRho);

        /// <summary>DTMB 5415 (hull and sonar dome) left open in the SPH to edit by hand, the ship tests' mods: up to
        /// editSec (default 4 h), a log line a minute (the runner's freeze watchdog).</summary>
        [UITest(Kind = "Measure", Explicit = true, Mods = KpnMods, StartsAt = StartState.Sph,
                Craft = "Ship DTMB 5415 Edit", CraftDir = "SPH", TimeoutSec = 15000)]
        public static IEnumerator Edit_DTMB5415(TestContext ctx)
        {
            double until = Time.realtimeSinceStartup + ctx.ParamDouble("editSec", 14400);
            while (Time.realtimeSinceStartup < until)
            {
                yield return Wait.Seconds(60);
                Debug.Log("[FAR test] Edit_DTMB5415: the SPH is still open for editing");
            }
        }

        /// <summary>A JetRun phase's means over its last 10 s (kN along the course; drift, roll and turn deg).</summary>
        public sealed class PhaseMean
        {
            public double Hold, Pitch;
            public int N;
            public double V, Water, WaterNoStatic, Thrust, Residual, Drift, Roll, Trim;
            // (trims=: the trim it was held at, deg (NaN: free); the water's lift (kN), its pitching moment about the CoM,
            // bow up (kN m): the hydrostatics' and the rest's; its CoM's height)
            public double HeldTrim = double.NaN, Lift, MomentHs, MomentDyn, Alt;
            // (the heading's change over the last 10 s, deg: a held speed sets the velocity along the heading every step,
            // so its drift is nil however the hull yaws)
            public double Turn;

            public void Finish()
            {
                if (N == 0)
                    return;
                V /= N;
                Water /= N;
                WaterNoStatic /= N;
                Thrust /= N;
                Residual /= N;
                Drift /= N;
                Roll /= N;
                Trim /= N;
                Lift /= N;
                MomentHs /= N;
                MomentDyn /= N;
                Alt /= N;
            }
        }

        // a ship run (JetRun) on its settings ("k=v;..") where the run's parameters don't set them (taken off again after:
        // the session's next test doesn't see them), then its checks on the phases' means; mass= in water of density rho
        private static IEnumerator ShipRun(TestContext ctx, string settings, Action<List<PhaseMean>> check, double rho = SeaRho)
        {
            var added = new List<string>();
            double water = FlightGlobals.ActiveVessel.mainBody.oceanDensity / rho;
            foreach (string kv in settings.Split(';'))
            {
                int eq = kv.IndexOf('=');
                if (eq <= 0)
                    continue;
                string k = kv.Substring(0, eq).Trim();
                if (ctx.Config.Params.ContainsKey(k))
                    continue;
                string val = kv.Substring(eq + 1).Trim();
                // (the seawater displacement to the body's water: the same volume, its real draft)
                if (k == "mass")
                    val = (double.Parse(val, CultureInfo.InvariantCulture) * water).ToString("R", CultureInfo.InvariantCulture);
                ctx.Config.Params[k] = val;
                added.Add(k);
            }
            ctx.Record("ship settings", string.Join(";", added.Select(k => k + "=" + ctx.Config.Params[k])));
            IEnumerator run = JetRun(ctx, 0.5);
            try
            {
                while (run.MoveNext())
                    yield return run.Current;
            }
            finally
            {
                // (driven by hand, the runner doesn't dispose it: its own finally restores the cheats, warp and water
                // when the test times out or fails inside it)
                (run as IDisposable)?.Dispose();
                foreach (string k in added)
                    ctx.Config.Params.Remove(k);
            }
            check(ctx.Values.TryGetValue("phases", out object p) ? (List<PhaseMean>)p : new List<PhaseMean>());
        }

        // held speeds: each one's water drag (static pressure left out) within tol of the reference's at that speed (its
        // water's density rho), and its heading turned under 1 deg over the last 10 s; with a reference trim, its trim
        // over the last 10 s within trimTol deg of it
        private static void CheckTow(TestContext ctx, List<PhaseMean> ph, (double v, double r)[] reference, string refName, double tol,
                                     double rho = SeaRho, (double v, double trim)[] trimRef = null, double trimTol = 0)
        {
            Assert.True(ph.Count == reference.Length, $"{reference.Length} speeds held ({ph.Count})");
            // (the reference in the body's water: the same hull at the same draft, its resistance as the density)
            double water = FlightGlobals.ActiveVessel.mainBody.oceanDensity / rho;
            var rows = new List<string>();
            var off = new List<string>();
            for (int i = 0; i < ph.Count; i++)
            {
                PhaseMean p = ph[i];
                double rRef = reference[i].r * water, ratio = p.WaterNoStatic / rRef;
                string row = $"{reference[i].v:0.#} m/s: {p.WaterNoStatic:G3} kN ({rRef:G3}, {ratio:F2}x)";
                bool bad = Math.Abs(p.Hold - reference[i].v) > 1e-6 || Math.Abs(ratio - 1) > tol || Math.Abs(p.Turn) > 1;
                if (trimRef != null)
                {
                    row += $", trim {p.Trim:F2} deg ({trimRef[i].trim:F2})";
                    bad |= Math.Abs(trimRef[i].v - reference[i].v) > 1e-6 || Math.Abs(p.Trim - trimRef[i].trim) > trimTol;
                }
                row += $", turned {p.Turn:+0.00;-0.00} deg";
                rows.Add(row);
                if (bad)
                    off.Add(row);
            }
            ctx.Record("drag / reference", string.Join("; ", rows));
            string trimSaid = trimRef != null ? $", trim within {trimTol:0.#} deg of its" : "";
            Assert.True(off.Count == 0, $"water drag within {tol:P0} of {refName}{trimSaid} and going straight (heading turned under 1 deg in the last 10 s): {string.Join("; ", off)}");
        }

        // a top-speed run: its speed over the last 10 s within lo - hi kn, going straight (drift under 1 deg); with engine
        // parts (thrust set, kN), their thrust that and the forces along the course accounting for its motion
        private static void CheckTop(TestContext ctx, List<PhaseMean> ph, double lo, double hi, double thrust)
        {
            Assert.True(ph.Count == 1, $"one run ({ph.Count} phases)");
            PhaseMean p = ph[0];
            double kn = p.V / 0.514444;
            ctx.Record("top speed", $"{p.V:F2} m/s ({kn:F1} kn; {lo:F1} - {hi:F1}), thrust {p.Thrust:F0} kN, water {p.Water:F0} kN, unaccounted " +
                                    $"{p.Residual:F0} kN, drift {p.Drift:+0.00;-0.00} deg, roll {p.Roll:+0.00;-0.00} deg");
            Assert.True(kn >= lo && kn <= hi, $"top speed within {lo:F1} - {hi:F1} kn ({kn:F1})");
            Assert.True(Math.Abs(p.Drift) < 1, $"going straight (drift {p.Drift:F2} deg)");
            if (!double.IsNaN(thrust))
            {
                Assert.True(Math.Abs(p.Thrust / thrust - 1) < 0.02, $"the propellers' thrust as set ({p.Thrust:F0} kN of {thrust:F0})");
                Assert.True(Math.Abs(p.Residual) < 0.05 * thrust, $"the forces along its course account for its motion ({p.Residual:F0} kN unaccounted)");
            }
        }

        // the part it's steered from (its forward, trim and heading, the rudders' yaw): one lying along its engines'
        // thrust and level, belly down, as a player picks "control from here", a command part first; left as it is when
        // that one is (a user's ship with an armour panel for its root: its forward straight up, a trim of 90 deg, the
        // helm's yaw a roll)
        private static void ControlAlongThrust(TestContext ctx, Vessel v)
        {
            Vector3 up = v.upAxis, thrust = Vector3.zero;
            foreach (Part q in v.parts)
                foreach (ModuleEngines e in q.FindModulesImplementing<ModuleEngines>())
                    foreach (Transform tt in e.thrustTransforms)
                        thrust -= tt.forward;
            Vector3 dir = Vector3.ProjectOnPlane(thrust, up);
            if (dir.sqrMagnitude < 1e-4f)
                return;
            dir.Normalize();
            // (2: its forward along the thrust, its belly straight down)
            float Fit(Part q)
            {
                Transform rt = q.GetReferenceTransform();
                return Vector3.Dot(rt.up, dir) - Vector3.Dot(rt.forward, up);
            }
            Part now = v.GetReferenceTransformPart() ?? v.rootPart;
            float fitNow = Fit(now);
            if (fitNow > 1.8f)
                return;
            Part best = null;
            float fitBest = 1.8f;
            foreach (Part q in v.parts)
            {
                float f = Fit(q) + (q.FindModuleImplementing<ModuleCommand>() != null ? 0.1f : 0);
                if (f > fitBest)
                {
                    fitBest = f;
                    best = q;
                }
            }
            if (best == null)
            {
                ctx.Record("control from", $"{now.partInfo.name} (fit {fitNow:F2} of 2; no part lies along its thrust)");
                return;
            }
            v.SetReferenceTransform(best);
            ctx.Record("control from", $"{best.partInfo.name} (fit {Fit(best):F2} of 2) in place of {now.partInfo.name} ({fitNow:F2})");
        }

        private static IEnumerator JetRun(TestContext ctx, double settleSec = 5)
        {
            double phaseSec = ctx.ParamDouble("phaseSec", 30);
            double[] pitches = ctx.ParamList("pitches", "0+-0.5+0.5").Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
            WaterParams.Apply(ctx);
            bool ecWas = CheatOptions.InfiniteElectricity;
            bool hydroWas = FARDebugValues.hydrodynamics, failuresWas = FARDebugValues.allowStructuralFailures;
            // (failures=false: FAR's structural failures off, its aero stress limits too, which the unbreakable joints
            // cheat doesn't cover)
            if (ctx.Param("failures") == "false")
                FARDebugValues.allowStructuralFailures = false;
            // (cheats=true: no crash damage and unbreakable joints from the start, held through the placement's
            // unpacking; else none: a craft that holds together in stock should in FAR's water too)
            using IDisposable cheats = FarWaterTools.TestCheats(ctx);
            GameObject recorderGo = null;
            Action<int> setView = null;
            Action<Vector3> aimView = null;
            GameObject anchorGo = null, packedGo = null;
            var limits = new List<(ModuleEngines e, float was)>();
            bool hyper = ctx.Param("hyperWarp") != null;
            // (physicsDt=S: the physics step S s in place of KSP's while it runs, put back after: a small model's motions
            // against the step)
            float physDt = (float)ctx.ParamDouble("physicsDt", 0), dtWas = Time.fixedDeltaTime;
            try
            {
                // each part's offset from the root and its joint, now and after it is put on the water (a part coming loose)
                void Parts(string when)
                {
                    Vessel pv = FlightGlobals.ActiveVessel;
                    ctx.Record($"parts {when}", string.Join("; ", pv.parts.Select(q =>
                        $"{q.partInfo.name} {(q.transform.position - pv.rootPart.transform.position).magnitude:F1} m{(q.attachJoint != null ? $" joint {(q.attachJoint.Joint != null ? "ok" : "none")}" : "")}")));
                }
                // (jointDump=true: each part's rigidbody, joint and place in the root's frame, as the test begins)
                if (ctx.Param("jointDump") == "true")
                {
                    Vessel jv = FlightGlobals.ActiveVessel;
                    Transform rt0 = jv.rootPart.transform;
                    ctx.Record("joint dump vessel", $"packed {jv.packed}, situation {jv.situation}, landed {jv.Landed}, parts {jv.parts.Count}, " +
                                                    $"root up {rt0.InverseTransformDirection(jv.upAxis):F3}");
                    foreach (Part q in jv.parts)
                    {
                        PartJoint pj = q.attachJoint;
                        string joint = pj == null ? "no PartJoint"
                            : $"PartJoint host {pj.Host?.persistentId}, target {pj.Target?.persistentId}, joints {(pj.joints == null ? -1 : pj.joints.Count)}, " +
                              $"Joint {(pj.Joint != null ? "set" : "null")}";
                        ctx.Record($"joint dump {q.persistentId}", $"{q.partInfo.name}: parent {q.parent?.persistentId}, attachMode {q.attachMode}, rb {(q.rb != null ? $"mass {q.rb.mass:F1} kinematic {q.rb.isKinematic}" : "none")}, " +
                                                                    $"significance {q.physicalSignificance}, state {q.State}, place in the root's frame {rt0.InverseTransformPoint(q.transform.position):F3}, " +
                                                                    $"turned {Quaternion.Angle(rt0.rotation, q.transform.rotation):F2} deg; {joint}");
                    }
                }
                // (on rails from here until it is put on the water, as VesselMover puts a ship on the sea: a runway is no
                // place for one, and with no cheats a 142 m hull of four parts, 27,700 t, broke its joints there in 5 s)
                // (held from now: KSP unpacks it again on its next physics step, before the holder's first)
                OrbitPhysicsManager.HoldVesselUnpack(2);
                FlightGlobals.ActiveVessel.GoOnRails();
                packedGo = new GameObject("FARTestKeepPacked", typeof(KeepPacked));
                Parts("at start");
                int partsAtStart = FlightGlobals.ActiveVessel.parts.Count;
                ctx.Record("mass at start", $"{FlightGlobals.ActiveVessel.GetTotalMass():F1} t, {partsAtStart} parts");
                // (hydro=false: stock's water from the start, the placement on the water too)
                if (ctx.Param("hydro") == "false")
                    FARDebugValues.hydrodynamics = false;
                // (noon=true: the clock moved on to when the sun stands highest over the water site, hour by hour over a
                // day, the craft held on rails meanwhile; for demos lit from above)
                if (ctx.Param("noon") == "true")
                    yield return Noon(ctx);
                Vessel v = FlightGlobals.ActiveVessel;
                // (shots=true: the craft as built, on rails as it was spawned (before a round hull rolls over on the
                // runway), the UI hidden: its parts' meshes written out (mesh.obj, the root part's frame, m) and
                // shot_NN.png from eight headings 10 deg above and one from overhead, the camera 1.2x its size off;
                // shotsOnly=true: then done)
                if (ctx.Param("shots") == "true")
                {
                    yield return Wait.Frames(10);
                    {
                        var obj = new StringBuilder("# the craft's meshes in its root part's frame (m)\n");
                        int vBase = 1;
                        Transform rt0 = v.rootPart.transform;
                        foreach (Part q in v.parts)
                            foreach (MeshFilter mf in q.GetComponentsInChildren<MeshFilter>())
                            {
                                Mesh m = mf.sharedMesh;
                                if (m == null || !m.isReadable)
                                    continue;
                                obj.AppendLine($"o {q.partInfo.name}/{mf.name}");
                                foreach (Vector3 p in m.vertices)
                                {
                                    Vector3 w = rt0.InverseTransformPoint(mf.transform.TransformPoint(p));
                                    obj.AppendLine(FormattableString.Invariant($"v {w.x:F4} {w.y:F4} {w.z:F4}"));
                                }
                                int[] tri = m.triangles;
                                for (int t = 0; t + 2 < tri.Length; t += 3)
                                    obj.AppendLine($"f {tri[t] + vBase} {tri[t + 1] + vBase} {tri[t + 2] + vBase}");
                                vBase += m.vertexCount;
                            }
                        File.WriteAllText(Path.Combine(ctx.ResultsDir, "mesh.obj"), obj.ToString());
                        ctx.Record("mesh", $"{vBase - 1} vertices written; the root's up {rt0.InverseTransformDirection(v.upAxis):F2}, " +
                                           $"its forward {rt0.InverseTransformDirection(v.ReferenceTransform.up):F2}");
                    }
                    GameEvents.onHideUI.Fire();
                    FlightCamera cam = FlightCamera.fetch;
                    cam.setModeImmediate(FlightCamera.Modes.FREE);
                    cam.minPitch = -0.5f;
                    var rb = new Bounds(v.rootPart.transform.position, Vector3.zero);
                    foreach (Part q in v.parts)
                        foreach (Renderer r in q.GetComponentsInChildren<Renderer>())
                            rb.Encapsulate(r.bounds);
                    float size = (float)ctx.ParamDouble("shotSize", rb.size.magnitude);
                    cam.maxDistance = Mathf.Max(cam.maxDistance, 3 * size);
                    var views = Enumerable.Range(0, 8).Select(i => (hdg: i * 45f, pitch: 10f)).Concat(new[] { (hdg: 0f, pitch: 80f) }).ToList();
                    for (int i = 0; i < views.Count; i++)
                    {
                        for (int k = 0; k < 15; k++)
                        {
                            cam.SetDistanceImmediate(1.2f * size);
                            cam.camHdg = views[i].hdg * Mathf.Deg2Rad;
                            cam.camPitch = views[i].pitch * Mathf.Deg2Rad;
                            yield return null;
                        }
                        ScreenCapture.CaptureScreenshot(Path.Combine(ctx.ResultsDir, $"shot_{i:00}.png"));
                        yield return Wait.Frames(5);
                    }
                    GameEvents.onShowUI.Fire();
                    ctx.Record("shots", $"{views.Count} views at {1.2f * size:F0} m");
                    if (ctx.Param("shotsOnly") == "true")
                        yield break;
                }
                yield return Wait.Seconds(settleSec);
                Parts("after 5 s");
                ctx.Record("on rails", $"{FlightGlobals.ActiveVessel.packed} after {settleSec:F0} s");
                v = FlightGlobals.ActiveVessel;
                // (mass=t: the root part's LiquidFuel set so the craft weighs that, its tank's dry mass counted: a real
                // ship's displacement; com=F+U: the root part's centre of mass F m forward of its origin (a Spine's: its
                // axis at mid-length) and U m above it, the real ship's LCG and KG, in the part's own axes (along its
                // length; its section's vertical). Both before it goes on the water)
                Vector3? hCom = null;
                if (ctx.Param("mass") != null)
                {
                    PartResource lfm = v.rootPart.Resources.Get("LiquidFuel");
                    // (a hull of several parts: every part's fuel scaled alike to the load, as a one-part hull's fills it
                    // by volume; com= then puts the vessel's CoM where it says)
                    var lfs = v.parts.Select(q => q.Resources.Get("LiquidFuel")).Where(r => r != null).ToList();
                    if (lfs.Count > 1)
                    {
                        double fuel = lfs.Sum(r => r.amount * r.info.density), dry = v.GetTotalMass() - fuel;
                        double k = Math.Max(0, ctx.ParamDouble("mass", 0) - dry) / Math.Max(1e-9, fuel);
                        foreach (PartResource r in lfs)
                        {
                            r.maxAmount = Math.Max(r.maxAmount, r.amount * k);
                            r.amount *= k;
                        }
                        lfm = null;
                    }
                    if (lfm != null)
                    {
                        double other = v.GetTotalMass() - lfm.amount * lfm.info.density;
                        lfm.maxAmount = Math.Max(lfm.maxAmount, (ctx.ParamDouble("mass", 0) - other) / lfm.info.density);
                        lfm.amount = Math.Max(0, (ctx.ParamDouble("mass", 0) - other) / lfm.info.density);
                    }
                    yield return Wait.Frames(2);
                    ctx.Record("mass", $"{v.GetTotalMass():F1} t (the root's LiquidFuel {lfm?.amount:F0})");
                    double massSet = ctx.ParamDouble("mass", 0);
                    Assert.True(Math.Abs(v.GetTotalMass() / massSet - 1) < 0.005, $"the craft weighs mass= ({v.GetTotalMass():F1} t of {massSet:F1})");
                }
                if (ctx.Param("com") != null)
                {
                    double[] c = ctx.ParamList("com", "").Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
                    Transform rt = v.rootPart.transform;
                    Vector3 lf = rt.InverseTransformDirection(Vector3.ProjectOnPlane(v.ReferenceTransform.up, v.upAxis).normalized);
                    Vector3 lu = rt.InverseTransformDirection(v.upAxis);
                    Vector3 along = new Vector3(0, Math.Sign(lf.y), 0);
                    // (vertAxis=x|-x|z|-z: the section's vertical in the root's axes, as built (a round hull may lie on its side on
                    // the runway when this is set); else the root axis nearest the up now)
                    Vector3 vert = VertAxis(ctx) ?? (Math.Abs(lu.x) > Math.Abs(lu.z) ? new Vector3(Math.Sign(lu.x), 0, 0) : new Vector3(0, 0, Math.Sign(lu.z)));
                    hCom = along * (float)(c[0] + ctx.ParamDouble("comFrom", 0)) + vert * (float)c[1];
                    if (v.parts.Count > 1)
                    {
                        // (several parts: the root's CoM where the vessel's comes out at that point, comFrom m along the
                        // root's axis from its origin to the hull's middle, the one-part hull's origin)
                        double mRoot = v.rootPart.mass + v.rootPart.GetResourceMass();
                        Vector3 sum = Vector3.zero;
                        foreach (Part q in v.parts)
                            if (q != v.rootPart && q.Rigidbody != null)
                                sum += q.Rigidbody.worldCenterOfMass * (q.mass + q.GetResourceMass());
                        Vector3 cw = ((float)v.GetTotalMass() * rt.TransformPoint(hCom.Value) - sum) / (float)mRoot;
                        hCom = rt.InverseTransformPoint(cw);
                    }
                    v.rootPart.CoMOffset = hCom.Value;
                    v.rootPart.Rigidbody.centerOfMass = hCom.Value;
                    ctx.Record("com", $"{hCom.Value:F2} in the root's frame (its forward {lf:F2}, up {lu:F2})");
                }
                string said = null;
                // (the frames from the button's press to 5 s on the water: its parts' water model made as they come in,
                // or ahead of time, PartHydrodynamics.PrewarmVessel)
                var watch = new GameObject("FARTestFrameWatch").AddComponent<FrameWatch>();
                // (the cheats as the test wants them again: PhysicsRangeExtender changes them while a vessel loads,
                // FarWaterTools.KeepCheats)
                FarWaterTools.KeepCheats(v);
                // (stiffen=true: every joint rigid and autostrutted to the heaviest part, as a player stiffens a big ship)
                if (ctx.Param("stiffen") == "true")
                {
                    foreach (Part q in v.parts)
                    {
                        q.rigidAttachment = true;
                        q.autoStrutMode = Part.AutoStrutMode.Heaviest;
                    }
                    v.CycleAllAutoStrut();
                    yield return Wait.Frames(5);
                    ctx.Record("stiffened", $"{v.parts.Count} parts rigid, autostrutted to the heaviest");
                }
                UnityEngine.Object.Destroy(packedGo);
                yield return FarWaterTools.PutOnWater(s => said = s);
                Parts("placed");
                v = FlightGlobals.ActiveVessel;
                for (double tw = Planetarium.GetUniversalTime(); Planetarium.GetUniversalTime() - tw < 5;)
                {
                    yield return new WaitForFixedUpdate();
                    FarWaterTools.KeepCheats(FlightGlobals.ActiveVessel);
                    FarWaterTools.PlaceLog(FlightGlobals.ActiveVessel, Planetarium.GetUniversalTime() - tw, "settling");
                }
                UnityEngine.Object.Destroy(watch.gameObject);
                ctx.Record("contact frames", $"worst {watch.Worst * 1000:F0} ms, {watch.Over50} over 50 ms ({watch.Frames} frames, {watch.Total:F1} s)");
                Parts("5 s on the water");
                ctx.Record("on the water", $"{said}; {v.situation}, {v.srfSpeed:F2} m/s, mass {v.GetTotalMass():F2} t, {v.parts.Count} parts; " +
                                           $"cheats {(CheatOptions.NoCrashDamage ? "no crash damage" : "none")}{(CheatOptions.UnbreakableJoints ? ", unbreakable joints" : "")}, " +
                                           $"{FarWaterTools.UnbreakableJoints(v)} joints unbreakable");
                // (a craft that came apart getting there: the runs would time a piece of it; the flight log says why)
                if (v.parts.Count != partsAtStart)
                    ctx.Record("flight log", string.Join(" | ", FlightLogger.eventLog.Skip(Math.Max(0, FlightLogger.eventLog.Count - 60))));
                Assert.True(v.parts.Count == partsAtStart, $"the craft whole on the water ({v.parts.Count} of its {partsAtStart} parts)");
                ControlAlongThrust(ctx, v);

                // (record=true: a video, frames/NNNNN.jpg at 1/30 s of game time each, the camera camAngle deg aft of
                // abeam, camPitch deg down, camDistance m off, the UI hidden)
                if (ctx.Param("record") == "true")
                {
                    FlightCamera cam = FlightCamera.fetch;
                    cam.setModeImmediate(FlightCamera.Modes.FREE);   // (AUTO turns to chase its velocity as it speeds up, the pitch drifting)
                    cam.minPitch = -0.5f;
                    cam.minDistance = Mathf.Min(cam.minDistance, 5f);   // (a big craft's is ~its size: the close views)
                    cam.SetDistanceImmediate((float)ctx.ParamDouble("camDistance", 40));
                    float camPitch = (float)(ctx.ParamDouble("camPitch", 25) * Mathf.Deg2Rad);
                    Vector3 up0 = v.upAxis, h0 = Vector3.ProjectOnPlane(v.ReferenceTransform.up, up0).normalized;
                    Vector3 look = Quaternion.AngleAxis((float)ctx.ParamDouble("camAngle", 135), up0) * Vector3.Cross(up0, h0).normalized;
                    float a0 = 0, a1 = 0;
                    for (int pass = 0; pass < 2; pass++)
                    {
                        for (int i = 0; i < 10; i++)
                        {
                            cam.camHdg = pass * 0.5f;
                            cam.camPitch = camPitch;
                            yield return null;
                        }
                        float a = Vector3.SignedAngle(look, Vector3.ProjectOnPlane(cam.transform.forward, up0).normalized, up0) * Mathf.Deg2Rad;
                        if (pass == 0) a0 = a;
                        else a1 = a;
                    }
                    float slope = Mathf.DeltaAngle(a0 * Mathf.Rad2Deg, a1 * Mathf.Rad2Deg) * Mathf.Deg2Rad / 0.5f;
                    cam.camHdg = Math.Abs(slope) > 0.2f ? -a0 / slope : 0;
                    cam.camPitch = camPitch;
                    GameEvents.onHideUI.Fire();
                    string frames = Path.Combine(ctx.ResultsDir, "frames");
                    Directory.CreateDirectory(frames);
                    recorderGo = new GameObject("JetRunRecorder");
                    var rec = recorderGo.AddComponent<PlaningVideoTests.Recorder>();
                    rec.Dir = frames;
                    Time.captureFramerate = Math.Max(1, (int)ctx.ParamDouble("fps", 30));   // (fewer: a quicker run, a choppier video)

                    // (views=cycle: the camera cycles every viewSec (default 7) through the first view, the same turned 180 deg
                    // about the craft, high over the stern looking down, and low straight on from the stern, each
                    // aimed at a point that far behind the craft along its course (back x camDistance): the quarter
                    // views put the craft to one side and its wake across the frame, the top view over the stern;
                    // each switch's frame in frames/views.txt)
                    // (views=demo: instead, low from astern at the waterline looking at the stern, low off the starboard
                    // bow looking back at it, and high ahead of the bow looking down along the deck: the waterline's
                    // foam and splash at the hull, the bow wave, the wake behind)
                    string views = ctx.Param("views");
                    // (views=hou: the Houdini FLIP renders' two cameras (D:/claude-scratch/hou/bow/render_bow.py), front then
                    // quarter each viewSec, set outright every frame about the stem at the waterline in the sea's level frame:
                    // the same shots of the same hulls, side by side with the FLIP runs)
                    if (views == "hou")
                    {
                        anchorGo = new GameObject("JetRunHouCamera");
                        var hc = anchorGo.AddComponent<HouCamera>();
                        hc.Vessel = v;
                        hc.Init();
                        ctx.Record("hou camera", hc.Found ? $"stem at the waterline {hc.StemAhead:F1} m ahead of the CoM" : "no stem found: about the CoM");
                        var log = new StringBuilder();
                        string logPath = Path.Combine(frames, "views.txt");
                        setView = i =>
                        {
                            hc.View = i % HouCamera.Views.Length;
                            log.AppendLine($"{rec.Frame} {HouCamera.Views[hc.View].name}");
                            File.WriteAllText(logPath, log.ToString());
                        };
                        setView(0);
                    }
                    // (views=deck: one view, from ~12 m over the stern looking aft along the wake, its pivot on the sea
                    // 1.25 camDistance behind the CoM: a passenger's view of the wake off a ferry's stern; camDistance ~115)
                    else if (views == "cycle" || views == "demo" || views == "deck" || views == "bow")
                    {
                        float dist0 = (float)ctx.ParamDouble("camDistance", 40), pitch0 = camPitch * Mathf.Rad2Deg;
                        Vector3 bowQuarter = Quaternion.AngleAxis(-30, up0) * -h0;   // (looking back at the bow from ahead, off its starboard side)
                        var cycle = views == "deck"
                            ? new (string name, Vector3 look, float pitch, float dist, float back)[] { ("aft-deck", -h0, 6f, 1f, 1.25f) }
                            : views == "demo"
                            ? new (string name, Vector3 look, float pitch, float dist, float back)[]
                            {
                                ("stern-low", h0, 2f, 0.2f, 0.25f),
                                ("bow-low", bowQuarter, 5f, 0.17f, -0.25f),
                                ("top-bow", -h0, 55f, 0.5f, -0.1f),
                            }
                            // (views=bow: the bow wave alone: from dead ahead looking straight aft along the hull, then from ahead
                            // off the starboard bow, above it and low)
                            : views == "bow"
                            ? new (string name, Vector3 look, float pitch, float dist, float back)[]
                            {
                                ("bow-front", -h0, 10f, 0.08f, -0.3f),
                                ("bow-high", bowQuarter, 28f, 0.3f, -0.3f),
                                ("bow-low", bowQuarter, 6f, 0.2f, -0.3f),
                            }
                            : new (string name, Vector3 look, float pitch, float dist, float back)[]
                            {
                                ("quarter", look, pitch0, 1f, 0.3f),
                                ("quarter-opposite", -look, pitch0, 1f, 0.3f),   // (the first view turned 180 deg about the craft)
                                ("top-stern", h0, 62f, 1.1f, 0.3f),
                                ("stern", h0, 9f, 0.9f, 0f),
                            };
                        anchorGo = new GameObject("JetRunCameraAnchor");
                        var anchor = anchorGo.AddComponent<CameraAnchor>();
                        anchor.Vessel = v;
                        anchor.Heading = h0;
                        cam.SetTargetTransform(anchorGo.transform);
                        var log = new StringBuilder();
                        string logPath = Path.Combine(frames, "views.txt");
                        // (each view turns with the course: in a turn it keeps its place about the craft and the wake behind)
                        int current = 0;
                        float wantDist = dist0 * cycle[0].dist;
                        aimView = course =>
                        {
                            var c = cycle[current % cycle.Length];
                            float turned = course.sqrMagnitude > 0 ? Vector3.SignedAngle(h0, course, up0) : 0;
                            float delta = (Vector3.SignedAngle(look, c.look, up0) + turned) * Mathf.Deg2Rad;
                            cam.camHdg = Math.Abs(slope) > 0.2f ? (delta - a0) / slope : 0;
                            // (and its distance held: once set, it came out 7-10 m in some runs, 26 in others, the same view)
                            if (Math.Abs(cam.Distance - wantDist) > 0.5f)
                                cam.SetDistanceImmediate(wantDist);
                        };
                        // (where the last view's camera and its pivot ended up, about the CoM: m ahead, to starboard, up)
                        string Where(Vector3 p)
                        {
                            Vector3 r = p - v.CoM, side = Vector3.Cross(up0, h0).normalized;
                            return $"{Vector3.Dot(r, h0):F0}/{Vector3.Dot(r, -side):F0}/{Vector3.Dot(r, up0):F0}";
                        }
                        setView = i =>
                        {
                            if (i > 0)
                                log.AppendLine($"  (camera at {Where(cam.transform.position)}, pivot {Where(cam.GetPivot().position)}, target {Where(anchorGo.transform.position)}; distance {cam.Distance:F0})");
                            current = i;
                            var c = cycle[i % cycle.Length];
                            Vector3 vel = Vector3.ProjectOnPlane(v.srf_velocity, up0);
                            aimView(vel.magnitude > 1 ? vel.normalized : Vector3.zero);
                            cam.camPitch = c.pitch * Mathf.Deg2Rad;
                            cam.minDistance = Mathf.Min(cam.minDistance, 5f);
                            wantDist = dist0 * c.dist;
                            cam.SetDistanceImmediate(wantDist);
                            anchor.Back = c.back * dist0;
                            anchor.Height = views == "deck" ? 0f : (views == "demo" || views == "bow") && c.pitch < 20 ? 1.5f : float.NaN;   // (the low views: 1.5 m above the sea)
                            log.AppendLine($"{rec.Frame} {c.name}");
                            File.WriteAllText(logPath, log.ToString());
                        };
                        setView(0);
                    }
                }

                // (hyperWarp=N: physics hyper-warp at N x, physics accuracy kept)
                if (hyper)
                    TestWarp.Hyper(ctx, true);
                if (physDt > 0)
                {
                    Time.fixedDeltaTime = physDt;
                    ctx.Record("physics step", $"{physDt * 1000:F1} ms");
                }
                var fixedWait = new WaitForFixedUpdate();
                double viewSec = ctx.ParamDouble("viewSec", 7), nextView = Planetarium.GetUniversalTime() + viewSec;
                int viewIdx = 1;
                // (restSec=S: first S s adrift with the engines off, the camera cycling: the hull's own heave and roll at the waterline)
                double restSec = ctx.ParamDouble("restSec", 0);
                if (restSec > 0)
                {
                    double tr = Planetarium.GetUniversalTime();
                    ctx.Record("rest", $"{restSec:F0} s adrift from frame {(recorderGo != null ? recorderGo.GetComponent<PlaningVideoTests.Recorder>().Frame : -1)}");
                    // (its heave and rocking once a second: a hull at rest should settle)
                    var motion = new List<string>();
                    double nextMotion = 0;
                    while (Planetarium.GetUniversalTime() - tr < restSec)
                    {
                        yield return fixedWait;
                        double tm = Planetarium.GetUniversalTime() - tr;
                        if (tm >= nextMotion)
                        {
                            motion.Add($"{tm:F0}s {v.verticalSpeed:+0.00;-0.00} m/s {v.angularVelocity.magnitude * Mathf.Rad2Deg:F2} deg/s");
                            nextMotion += 1;
                        }
                        if (setView != null && Planetarium.GetUniversalTime() >= nextView)
                        {
                            setView(viewIdx++);
                            nextView += viewSec;
                        }
                    }
                    ctx.Record("rest motion", string.Join(", ", motion));
                }

                var engines = v.parts.SelectMany(q => q.Modules.GetModules<ModuleEngines>()).ToList();
                foreach (ModuleEngines e in engines)
                    e.Activate();
                // (the generators feeding electric propellers)
                var generators = v.parts.SelectMany(q => q.Modules.GetModules<ModuleResourceConverter>()).ToList();
                foreach (ModuleResourceConverter c in generators)
                    c.StartResourceConverter();
                // (infiniteEC=true: the cheat's infinite electricity, electric propellers' thrust free of their
                // generators' air and fuel)
                if (ctx.Param("infiniteEC") == "true")
                    CheatOptions.InfiniteElectricity = true;
                Ctrl.Attach();
                // (throttle=X: the throttle the runs go at, default 1)
                Ctrl.SetThrottle((float)ctx.ParamDouble("throttle", 1));
                // (power=kW: a real ship's propulsion as a test harness, no engine parts: a push along its heading at its
                // CoM of eta (default 0.65, the propulsive efficiency) x power x throttle / V, at most bollard kN (default
                // 0.1 kN a kW); com= above, held each step)
                double hPower = ctx.ParamDouble("power", 0) * ctx.ParamDouble("throttle", 1), hEta = ctx.ParamDouble("eta", 0.65);
                double hBollard = ctx.ParamDouble("bollard", 0.1 * hPower);
                double HarnessThrust(double V) => hPower > 0 ? Math.Min(hBollard, hEta * hPower / Math.Max(0.1, V)) : 0;
                // (helm=false: no helmsman. Else with power= it holds its first heading as a helmsman would with the
                // rudder: a yaw acceleration of -(helmK err + helmD rate) (defaults 0.05 1/s2, 0.3 1/s) on each
                // rigidbody about the vessel's CoM, no side force. A bare hull, no rudder or skeg, yaws off course)
                // (helm=true: the helmsman without power=, for a craft on its own engines)
                bool helm = (hPower > 0 && ctx.Param("helm") != "false") || ctx.Param("helm") == "true";
                double helmK = ctx.ParamDouble("helmK", 0.05), helmD = ctx.ParamDouble("helmD", 0.3);
                Vector3 helmRef = Vector3.zero;
                double helmMax = 0;
                void Harness()
                {
                    if (hCom != null)
                        v.rootPart.Rigidbody.centerOfMass = hCom.Value;
                    if (hPower <= 0 && !helm)
                        return;
                    Vector3 hd = Vector3.ProjectOnPlane(v.ReferenceTransform.up, v.upAxis).normalized;
                    if (hPower > 0)
                        v.rootPart.Rigidbody.AddForceAtPosition(hd * (float)HarnessThrust((v.rootPart.Rigidbody.velocity + (Vector3)Krakensbane.GetFrameVelocity()).magnitude),
                                                                v.CoM, ForceMode.Force);
                    if (!helm)
                        return;
                    if (helmRef == Vector3.zero)
                        helmRef = hd;
                    Vector3 upH = v.upAxis;
                    double err = Vector3.SignedAngle(Vector3.ProjectOnPlane(helmRef, upH), hd, upH) * Math.PI / 180;
                    double rate = Vector3.Dot(v.rootPart.Rigidbody.angularVelocity, upH);
                    float acc = (float)-(helmK * err + helmD * rate);
                    // (as a moment: each rigidbody's own turn and its mass's about the CoM, so a hull of several parts turns as one)
                    Vector3 com = v.CoM;
                    foreach (Rigidbody rb in v.parts.Where(q => q.rb != null).Select(q => q.rb).Distinct())
                    {
                        Vector3 r = Vector3.ProjectOnPlane(rb.worldCenterOfMass - com, upH);
                        rb.AddTorque(upH * acc, ForceMode.Acceleration);
                        rb.AddForce(Vector3.Cross(upH * acc, r), ForceMode.Acceleration);
                    }
                    helmMax = Math.Max(helmMax, Math.Abs(err) * 180 / Math.PI);
                }
                if (hPower > 0 || hCom != null)
                    ctx.Record("harness", $"power {hPower:F0} kW, eta {hEta:F2}, bollard {hBollard:F0} kN; CoM {(hCom != null ? hCom.Value.ToString("F2") : "the craft's")}");
                // (heels=A+B+..: at rest, held at each heel (deg, + to starboard) for heelSec (default 20) s, its heave free:
                // the water's roll moment about the CoM over the last half -> GZ (m) in heel.csv; and the closed meshes'
                // pressure moment taken again about each rigidbody's CoM now, against the one they stored)
                if (ctx.Param("heels") != null)
                {
                    double[] heels = ctx.ParamList("heels", "").Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
                    double heelSec = ctx.ParamDouble("heelSec", 20);
                    Vector3 up = v.upAxis, hh = Vector3.ProjectOnPlane(v.ReferenceTransform.up, up).normalized;
                    Transform rt = v.rootPart.transform;
                    // the root level: its forward along hh, its section's up (the snapped vert of com=) up
                    Vector3 lu0 = rt.InverseTransformDirection(up);
                    Vector3 vertL = VertAxis(ctx) ?? (Math.Abs(lu0.x) > Math.Abs(lu0.z) ? new Vector3(Math.Sign(lu0.x), 0, 0) : new Vector3(0, 0, Math.Sign(lu0.z)));
                    Vector3 fwdL = new Vector3(0, Math.Sign(rt.InverseTransformDirection(hh).y), 0);
                    Quaternion local = Quaternion.LookRotation(Vector3.Cross(fwdL, vertL), vertL);   // (local +z: fwd x vert, +y: vert)
                    Quaternion level = Quaternion.LookRotation(Vector3.Cross(hh, up), up) * Quaternion.Inverse(local);
                    var hulls = v.parts.Select(q => (q, hq: q.Modules.GetModule<FARAeroComponents.FARAeroPartModule>()?.Hydrodynamics))
                                 .Where(e => e.hq != null && e.q.rb != null).ToList();
                    var hcsv = new StringBuilder("heel_deg,roll_now_deg,M_roll_kNm,GZ_m,hs_stored_kNm,hs_about_com_kNm,alt_m,com_local," +
                                                  "side_kN,momentum_side_kN,crossflow_side_kN,impact_side_kN,friction_side_kN,hydrostatic_side_kN\n");
                    // (heelSpeed=V: held at each heel going ahead at V m/s along its heading, not at rest: the water's side
                    // force with the heel at speed, + to starboard)
                    double heelSpeed = ctx.ParamDouble("heelSpeed", 0);
                    Vector3 sideAxis = Vector3.Cross(up, hh).normalized;
                    var fw = new WaitForFixedUpdate();
                    double weight = v.GetTotalMass() * FlightGlobals.getGeeForceAtPosition(v.CoM).magnitude;
                    foreach (double heel in heels)
                    {
                        Quaternion want = Quaternion.AngleAxis((float)heel, hh) * level;
                        double sm = 0, ss = 0, sc = 0, sa = 0;
                        Vector3 sAll = Vector3.zero, sMom = Vector3.zero, sCf = Vector3.zero, sImp = Vector3.zero, sFr = Vector3.zero, sHs = Vector3.zero;
                        int n = 0;
                        double ts = Planetarium.GetUniversalTime();
                        while (Planetarium.GetUniversalTime() - ts < heelSec)
                        {
                            Harness();
                            v.SetRotation(want);
                            Vector3 vv = v.srf_velocity;
                            RigidVessel.Set(v, Vector3.Project(vv, up) + hh * (float)heelSpeed, Vector3.zero);
                            yield return fw;
                            if (Planetarium.GetUniversalTime() - ts < heelSec / 2)
                                continue;
                            Vector3 com = RigidVessel.CoM(v), m = Vector3.zero, stored = Vector3.zero, again = Vector3.zero;
                            foreach (var (q, hq) in hulls)
                            {
                                Vector3 c = q.rb.worldCenterOfMass;
                                m += hq.LastTorque + hq.LastHydrostaticTorque + Vector3.Cross(c - com, hq.LastForce + hq.LastHydrostaticForce);
                                for (int i = 0; i < hq.HsForces.Count; i++)
                                {
                                    stored += hq.HsTorques[i];
                                    again += Vector3.Cross(hq.HsPoints[i] - c, hq.HsForces[i]);
                                }
                            }
                            // (the roll moment that rights it: about -hh for a starboard heel)
                            sm += -Vector3.Dot(m, hh);
                            ss += -Vector3.Dot(stored, hh) * 0.001;
                            sa += -Vector3.Dot(again, hh) * 0.001;
                            sc += v.altitude;
                            foreach (var (q, hq) in hulls)
                            {
                                sAll += hq.LastForce + hq.LastHydrostaticForce;
                                sMom += hq.LastMomentumForce;
                                sCf += hq.LastCrossflowForce;
                                sImp += hq.LastImpactForce;
                                sFr += hq.LastFrictionForce;
                                sHs += hq.LastHydrostaticForce;
                            }
                            n++;
                        }
                        double M = sm / Math.Max(1, n);
                        double rollNow = Vector3.SignedAngle(Vector3.ProjectOnPlane(up, hh), Vector3.ProjectOnPlane(v.rootPart.transform.TransformDirection(vertL), hh), hh);
                        // (each closed mesh's pressure forces at its faces, in the root's frame, for the first heel: hs.csv)
                        if (heel == heels[0])
                        {
                            var fcsv = new StringBuilder("part,x,y,z,fx,fy,fz\n");
                            foreach (var (q, hq) in hulls)
                                for (int i = 0; i < hq.HsForces.Count; i++)
                                {
                                    Vector3 p = rt.InverseTransformPoint(hq.HsPoints[i]), f = rt.InverseTransformDirection(hq.HsForces[i]);
                                    fcsv.AppendLine(FormattableString.Invariant($"{q.partInfo.name},{p.x:F4},{p.y:F4},{p.z:F4},{f.x:G6},{f.y:G6},{f.z:G6}"));
                                }
                            File.WriteAllText(Path.Combine(ctx.ResultsDir, "hs.csv"), fcsv.ToString());
                            // (and each face's dryness as the water model last had it: FAR's mesh, the part's frame -> dry.csv)
                            var bf = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
                            var dcsv = new StringBuilder("part,face,x,y,z,nx,ny,nz,area,dry,depth\n");
                            foreach (var (q, hq) in hulls)
                            {
                                var t = hq.GetType();
                                var lv = (Vector3[])t.GetField("localVerts", bf).GetValue(hq);
                                var tr = (int[])t.GetField("tris", bf).GetValue(hq);
                                int cs = (int)t.GetField("capStart", bf).GetValue(hq);
                                var dw = (float[])t.GetField("dryWeights", bf).GetValue(hq);
                                var dp = (float[])t.GetField("depths", bf).GetValue(hq);
                                ctx.Record($"dry {q.partInfo.name}", $"{tr.Length / 3} faces, {cs} before the caps; dryWeights {(dw == null ? "null" : dw.Length.ToString())}");
                                for (int k = 0; k < tr.Length / 3; k++)
                                {
                                    Vector3 a = lv[tr[3 * k]], b = lv[tr[3 * k + 1]], c = lv[tr[3 * k + 2]];
                                    Vector3 nn = Vector3.Cross(b - a, c - a);
                                    float area = 0.5f * nn.magnitude;
                                    nn = nn.normalized;
                                    Vector3 ce = (a + b + c) / 3;
                                    float dd = dw != null && k < dw.Length ? dw[k] : -1;
                                    float dpt = dp.Length > tr[3 * k] ? (dp[tr[3 * k]] + dp[tr[3 * k + 1]] + dp[tr[3 * k + 2]]) / 3 : float.NaN;
                                    if (dpt <= 0 && dd <= 0)
                                        continue;
                                    dcsv.AppendLine(FormattableString.Invariant($"{q.partInfo.name},{k},{ce.x:F3},{ce.y:F3},{ce.z:F3},{nn.x:F3},{nn.y:F3},{nn.z:F3},{area:G5},{dd:G4},{dpt:G4}"));
                                }
                            }
                            File.WriteAllText(Path.Combine(ctx.ResultsDir, "dry.csv"), dcsv.ToString());
                            // (the root's mesh colliders as they are, its frame: colliders.obj, one object each)
                            var cobj = new StringBuilder();
                            int cb = 1;
                            foreach (MeshCollider mc in v.rootPart.GetComponentsInChildren<MeshCollider>(true))
                            {
                                Mesh cm = mc.sharedMesh;
                                if (cm == null || !cm.isReadable)
                                    continue;
                                cobj.AppendLine($"o {mc.name} convex={mc.convex}");
                                foreach (Vector3 p in cm.vertices)
                                {
                                    Vector3 w = rt.InverseTransformPoint(mc.transform.TransformPoint(p));
                                    cobj.AppendLine(FormattableString.Invariant($"v {w.x:F4} {w.y:F4} {w.z:F4}"));
                                }
                                int[] ctri = cm.triangles;
                                for (int k = 0; k + 2 < ctri.Length; k += 3)
                                    cobj.AppendLine($"f {ctri[k] + cb} {ctri[k + 1] + cb} {ctri[k + 2] + cb}");
                                cb += cm.vertexCount;
                            }
                            File.WriteAllText(Path.Combine(ctx.ResultsDir, "colliders.obj"), cobj.ToString());
                        }
                        hcsv.AppendLine(string.Join(",", F(heel), F(rollNow), F(M), F(M / weight), F(ss / Math.Max(1, n)), F(sa / Math.Max(1, n)),
                                                    F(sc / Math.Max(1, n)), $"\"{rt.InverseTransformPoint(v.rootPart.rb.worldCenterOfMass):F3}\"",
                                                    F(Vector3.Dot(sAll, sideAxis) / Math.Max(1, n)), F(Vector3.Dot(sMom, sideAxis) / Math.Max(1, n)),
                                                    F(Vector3.Dot(sCf, sideAxis) / Math.Max(1, n)), F(Vector3.Dot(sImp, sideAxis) / Math.Max(1, n)),
                                                    F(Vector3.Dot(sFr, sideAxis) / Math.Max(1, n)), F(Vector3.Dot(sHs, sideAxis) / Math.Max(1, n))));
                        ctx.Record($"heel {heel:+0.0;-0.0}", $"righting {M:F0} kN m, GZ {M / weight:F3} m; pressure moment stored {ss / Math.Max(1, n):F0}, about the CoM now {sa / Math.Max(1, n):F0} kN m");
                    }
                    File.WriteAllText(Path.Combine(ctx.ResultsDir, "heel.csv"), hcsv.ToString());
                    yield break;
                }
                // (startSpeed=V: set going at V m/s along its heading at once, not accelerated from rest: quick looks at speed)
                double startSpeed = ctx.ParamDouble("startSpeed", 0);
                if (startSpeed > 0)
                {
                    Vector3 hd = Vector3.ProjectOnPlane(v.ReferenceTransform.up, v.upAxis).normalized;
                    Vector3 sv = v.srf_velocity;
                    v.ChangeWorldVelocity(hd * (float)startSpeed - Vector3.ProjectOnPlane(sv, v.upAxis));
                    ctx.Record("start speed", $"{startSpeed:F1} m/s");
                }
                bool reported = false;
                var csv = new StringBuilder("t,pitch_in,V_ms,trim_deg,roll_deg,thrust_kN,water_fwd_kN,momentum_fwd_kN,friction_fwd_kN,impact_fwd_kN,crossflow_fwd_kN,hydrostatic_fwd_kN,foil_fwd_kN,water_up_kN," +
                                            "wing_fwd_kN,voxel_fwd_kN,gravity_fwd_kN,ma_fwd_kN,residual_kN,alt_m,vs_ms,heading_deg,drift_deg," +
                                            "wave_fwd_kN,w_plan,c_lb,rw_kN,rtr_kN,rform_kN,form_L,form_B,form_T,form_vol,form_Cp,form_iE,form_AT,drift_rb_deg,lat,lon," +
                                            "water_stbd_kN,momentum_stbd_kN,friction_stbd_kN,impact_stbd_kN,crossflow_stbd_kN,hydrostatic_stbd_kN,wave_stbd_kN," +
                                            "foil_stbd_kN,voxel_stbd_kN,thrust_stbd_kN,gravity_stbd_kN,ma_stbd_kN,residual_stbd_kN," +
                                            "root_submerged,root_shielded,splashed,terrain_m\n");
                Vector3 velWas = v.srf_velocity;
                double t0 = Planetarium.GetUniversalTime();
                // (the water model's time per physics step over the run, and the frame time: hydro=false runs it without)
                if (ctx.Param("hydro") != null)
                    FARDebugValues.hydrodynamics = ctx.Param("hydro") != "false";
                FARAeroComponents.PartHydrodynamics.ResetProfile();
                // (dryCheck=true: DryFaces checked against its uncached way every recompute, the faces they differ on counted)
                FARAeroComponents.PartHydrodynamics.DryCheck = ctx.Param("dryCheck") == "true";
                FARAeroComponents.PartHydrodynamics.ProfileDryMismatches = 0;
                int profFrames0 = Time.frameCount;
                float profWall0 = Time.realtimeSinceStartup;
                long harnessTicks = 0, harnessAt = 0;   // (this loop's own time between its steps)
                // (turnAfter=S: after S s, yaw at turnYaw (default 1: right; -1 left) and the engines on the inside of the
                // turn limited to turnThrust % (default 100: the rudder alone) for the rest of the run: its wake bends behind it)
                double turnAfter = ctx.ParamDouble("turnAfter", double.NaN), turnHdg = double.NaN, turned = 0, hdgWas = 0;
                Vector3 hRef = Vector3.ProjectOnPlane(v.ReferenceTransform.up, v.upAxis).normalized;
                double Heading() => Vector3.SignedAngle(Vector3.ProjectOnPlane(hRef, v.upAxis), Vector3.ProjectOnPlane(v.ReferenceTransform.up, v.upAxis), v.upAxis);
                // its drift (sideslip): the heading's angle from its course, + nose right of it (none when barely moving)
                double Drift()
                {
                    Vector3 course = Vector3.ProjectOnPlane(v.srf_velocity, v.upAxis);
                    return course.magnitude < 1 ? 0 : Vector3.SignedAngle(course, Vector3.ProjectOnPlane(v.ReferenceTransform.up, v.upAxis), v.upAxis);
                }
                // (the same from the root's rigidbody velocity as the water model takes it: rb.velocity + Krakensbane's)
                double DriftRb()
                {
                    Vector3 course = Vector3.ProjectOnPlane(v.rootPart.rb.velocity + (Vector3)Krakensbane.GetFrameVelocity(), v.upAxis);
                    return course.magnitude < 1 ? 0 : Vector3.SignedAngle(course, Vector3.ProjectOnPlane(v.ReferenceTransform.up, v.upAxis), v.upAxis);
                }
                double driftMax = 0;
                // (speeds=A+B+..: instead of the pitches, one phase per speed (m/s), the stick level: set going at it and held
                // there every step, the camera's views restarted; each phase's first frame in frames/speeds.txt. For demos
                // of what changes with speed, e.g. the bow wave)
                double[] holdSpeeds = ctx.Param("speeds") != null
                    ? ctx.ParamList("speeds", "").Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray() : null;
                var phases = holdSpeeds != null ? holdSpeeds.Select(s => (pin: 0.0, hold: s)).ToArray() : pitches.Select(p => (pin: p, hold: 0.0)).ToArray();
                bool restrain = ctx.Param("restrain") == "true";
                // (trims=A+B+..: with speeds, captive: each speed held at each trim (deg, bow up) in turn, heave free, as a
                // tank's fixed-trim tow; restrained (restrain=true) besides. Each phase records its water's pitching moment)
                double[] holdTrims = holdSpeeds != null && ctx.Param("trims") != null
                    ? ctx.ParamList("trims", "").Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray() : null;
                var trimOf = new List<double>();
                if (holdTrims != null)
                {
                    phases = holdSpeeds.SelectMany(s => holdTrims.Select(_ => (pin: 0.0, hold: s))).ToArray();
                    trimOf.AddRange(holdSpeeds.SelectMany(_ => holdTrims));
                    restrain = true;
                }
                // (each phase's means over its last 10 s, or its last half if shorter)
                double window = Math.Min(10, phaseSec / 2);
                // (strips=true: each held phase's hull strips at its end, bow first: x from the first strip's fore end (m),
                // wetted width (mm), velocity into the water (m/s), load (N), s where separated)
                bool dumpStrips = ctx.Param("strips") == "true";
                if (dumpStrips)
                    FARAeroComponents.PartHydrodynamics.RecordStrips = true;
                int phaseNo = 0;
                var speedLog = new StringBuilder();
                // (each phase's last 10 s, for the tests' checks: ctx.Values["phases"])
                var phaseMeans = new List<PhaseMean>();
                ctx.Values["phases"] = phaseMeans;
                foreach (var (pin, hold) in phases)
                {
                    Ctrl.Pitch = (float)pin;
                    double ts = Planetarium.GetUniversalTime(), vMax = 0;
                    double heldTrim = phaseNo < trimOf.Count ? trimOf[phaseNo] : double.NaN;
                    phaseNo++;
                    var pm = new PhaseMean { Hold = hold, Pitch = pin, HeldTrim = heldTrim };
                    double hdgWin = double.NaN;
                    string atMax = "";
                    if (hold > 0)
                    {
                        if (setView != null)
                        {
                            setView(0);
                            viewIdx = 1;
                            nextView = ts + viewSec;
                        }
                        if (recorderGo != null)
                        {
                            speedLog.AppendLine($"{recorderGo.GetComponent<PlaningVideoTests.Recorder>().Frame} {hold:F1}");
                            File.WriteAllText(Path.Combine(ctx.ResultsDir, "frames", "speeds.txt"), speedLog.ToString());
                        }
                    }
                    while (Planetarium.GetUniversalTime() - ts < phaseSec)
                    {
                        if (harnessAt != 0)
                            harnessTicks += System.Diagnostics.Stopwatch.GetTimestamp() - harnessAt;
                        yield return fixedWait;
                        harnessAt = System.Diagnostics.Stopwatch.GetTimestamp();
                        if (physDt > 0 && Time.fixedDeltaTime != physDt)
                            Time.fixedDeltaTime = physDt;
                        FarWaterTools.KeepCheats(v);
                        Harness();
                        if (hold > 0)
                        {
                            Vector3 hd = Vector3.ProjectOnPlane(v.ReferenceTransform.up, v.upAxis).normalized;
                            // (the root's rigidbody: srf_velocity is refreshed once a frame, and a slow frame holds several
                            // physics steps: corrected against it each step, the speed overshoots to a multiple of the hold)
                            Vector3 rv = v.rootPart.Rigidbody.velocity + (Vector3)Krakensbane.GetFrameVelocity();
                            v.ChangeWorldVelocity(hd * (float)hold - Vector3.ProjectOnPlane(rv, v.upAxis));
                            if (restrain)
                            {
                                // (restrain=true: as a tow tank holds its model, free to trim and heave only: its turn
                                // about the vertical and its roll taken off each step, their angles brought back to the
                                // start heading and level in 0.2 s; its sway is the hold's)
                                Vector3 vUp = v.upAxis, side = Vector3.Cross(vUp, hd).normalized;
                                if (Vector3.Dot(side, v.ReferenceTransform.right) < 0)
                                    side = -side;
                                float yawErr = Vector3.SignedAngle(Vector3.ProjectOnPlane(hRef, vUp), hd, vUp) * Mathf.Deg2Rad;
                                float rollErr = Vector3.SignedAngle(side, Vector3.ProjectOnPlane(v.ReferenceTransform.right, hd), hd) * Mathf.Deg2Rad;
                                // (a held trim: its pitch too, to the trim in 0.2 s; about Cross(up, forward) a positive turn
                                // takes the bow down)
                                Vector3 pitchAxis = Vector3.Cross(vUp, hd).normalized;
                                Vector3 pitchRate = Vector3.zero;
                                if (!double.IsNaN(heldTrim))
                                {
                                    double trimNow = Math.Asin(Mathf.Clamp(Vector3.Dot(v.ReferenceTransform.up, vUp), -1, 1));
                                    pitchRate = pitchAxis * (float)(5 * (trimNow - heldTrim * Math.PI / 180));
                                }
                                foreach (Part q in v.parts)
                                    if (q.Rigidbody != null)
                                        q.Rigidbody.angularVelocity = (double.IsNaN(heldTrim) ? Vector3.Project(q.Rigidbody.angularVelocity, side) : pitchRate) -
                                                                      5 * (yawErr * vUp + rollErr * hd);
                            }
                        }
                        if (!double.IsNaN(turnAfter) && double.IsNaN(turnHdg) && Planetarium.GetUniversalTime() - t0 >= turnAfter)
                        {
                            float yaw = (float)ctx.ParamDouble("turnYaw", 1), inner = (float)ctx.ParamDouble("turnThrust", 100);
                            Ctrl.Yaw = yaw;
                            foreach (ModuleEngines e in engines)
                            {
                                float side = Vector3.Dot(e.part.transform.position - v.CoM, v.ReferenceTransform.right);
                                if (inner < 100 && Math.Abs(side) > 0.2f && Math.Sign(side) == Math.Sign(yaw))
                                {
                                    limits.Add((e, e.thrustPercentage));
                                    e.thrustPercentage = inner;
                                }
                            }
                            turnHdg = hdgWas = Heading();
                            ctx.Record("turn", $"at t {Planetarium.GetUniversalTime() - t0:F1} s, {v.srfSpeed:F1} m/s: yaw {yaw:+0.0;-0.0}, {limits.Count} engines inside the turn at {inner:F0} %");
                        }
                        if (!double.IsNaN(turnHdg))
                        {
                            double hNow = Heading();
                            driftMax = Math.Max(driftMax, Math.Abs(Drift()));
                            turned += Mathf.DeltaAngle((float)hdgWas, (float)hNow);   // (past 180 deg too)
                            hdgWas = hNow;
                        }
                        if (setView != null && Planetarium.GetUniversalTime() >= nextView)
                        {
                            setView(viewIdx++);
                            nextView += viewSec;
                        }
                        else if (aimView != null)
                        {
                            Vector3 vel = Vector3.ProjectOnPlane(v.srf_velocity, v.upAxis);
                            if (vel.magnitude > 1)
                                aimView(vel.normalized);
                        }
                        // (the root's rigidbody velocity: srf_velocity is a frame old under several physics steps a frame)
                        Vector3 rvel = v.rootPart.Rigidbody.velocity + (Vector3)Krakensbane.GetFrameVelocity();
                        Vector3 up = v.upAxis, dir = rvel.normalized;
                        double V = rvel.magnitude;
                        double trim = Math.Asin(Mathf.Clamp(Vector3.Dot(v.ReferenceTransform.up, up), -1, 1)) * 180 / Math.PI;
                        double roll = Math.Asin(Mathf.Clamp(Vector3.Dot(v.ReferenceTransform.right, up), -1, 1)) * 180 / Math.PI;
                        double thrust = engines.Sum(e => e.finalThrust) + HarnessThrust(V);
                        Vector3 wave = Vector3.zero;
                        object hullR = null;
                        Vector3 all = Vector3.zero, mom = Vector3.zero, fr = Vector3.zero, imp = Vector3.zero, cf = Vector3.zero, hs = Vector3.zero, foil = Vector3.zero;
                        var parts = new List<string>();
                        foreach (Part q in v.parts)
                        {
                            var hq = q.Modules.GetModule<FARAeroComponents.FARAeroPartModule>()?.Hydrodynamics;
                            var w = q.Modules.GetModule<ferram4.FARWingAerodynamicModel>();
                            Vector3 wf = w != null && q.submergedPortion > 0 ? w.worldSpaceForce : Vector3.zero;   // (its air and water both: FAR weights the water by its submerged share)
                            if (hq != null)
                            {
                                all += hq.LastForce + hq.LastHydrostaticForce;
                                mom += hq.LastMomentumForce; fr += hq.LastFrictionForce; imp += hq.LastImpactForce; cf += hq.LastCrossflowForce;
                                hs += hq.LastHydrostaticForce;
                                wave += hq.LastWaveForce;
                                hullR = hullR ?? hq.Hull;
                            }
                            foil += wf;
                            if (hq != null && (hq.LastForce + hq.LastHydrostaticForce).sqrMagnitude > 1e-4 || wf.sqrMagnitude > 1e-4)
                                parts.Add($"{q.partInfo.name} sub {q.submergedPortion:F2}{(hq != null ? $" owns {hq.OwnsBuoyancy} open {hq.OpenShare:F2} cap {hq.CapArea:F2} vol {hq.MeshVolume:F2}" : "")}: fwd {Vector3.Dot((hq?.LastForce ?? Vector3.zero) + (hq?.LastHydrostaticForce ?? Vector3.zero), dir):+0.0;-0.0} " +
                                          $"(mom {Vector3.Dot(hq?.LastMomentumForce ?? Vector3.zero, dir):+0.0;-0.0}, imp {Vector3.Dot(hq?.LastImpactForce ?? Vector3.zero, dir):+0.0;-0.0}, hs {Vector3.Dot(hq?.LastHydrostaticForce ?? Vector3.zero, dir):+0.0;-0.0}" +
                                          $"{(wf != Vector3.zero ? $", foil {Vector3.Dot(wf, dir):+0.0;-0.0}" : "")}) up {Vector3.Dot((hq?.LastForce ?? Vector3.zero) + (hq?.LastHydrostaticForce ?? Vector3.zero) + wf, up):F1}");
                        }
                        double t = Planetarium.GetUniversalTime() - t0;
                        // (once, 8 s in: each engine's thrust, its push along the craft's forward axis (+1: straight
                        // ahead), its thrust's depth; the electric charge left and the generators' state)
                        if (!reported && t >= 8)
                        {
                            reported = true;
                            double ec = v.parts.Sum(q => q.Resources.Contains("ElectricCharge") ? q.Resources["ElectricCharge"].amount : 0);
                            ctx.Record("engines", string.Join("; ", engines.Select(e =>
                            {
                                var tts = e.thrustTransforms.Where(x => x).ToList();
                                Vector3 push = tts.Aggregate(Vector3.zero, (a, x) => a - x.forward);
                                double depth = tts.Count > 0 ? tts.Average(x => FlightGlobals.getAltitudeAtPos(x.position)) : double.NaN;
                                return $"{e.part.partInfo.name} {e.finalThrust:F0} kN fwd {Vector3.Dot(push.normalized, v.ReferenceTransform.up):+0.00;-0.00} (its own up {Vector3.Dot(push.normalized, e.part.transform.up):+0.00;-0.00}) at {depth:F1} m ({e.status})";
                            })) + $"; EC {ec:F0}; generators: {string.Join(", ", generators.Select(c => c.status))}");
                        }
                        // the balance along its course: its mass times its acceleration against every force known
                        Vector3 wing = Vector3.zero, voxel = Vector3.zero;
                        foreach (Part q in v.parts)
                        {
                            var w = q.Modules.GetModule<ferram4.FARWingAerodynamicModel>();
                            if (w != null)
                                wing += w.worldSpaceForce;
                            var am = q.Modules.GetModule<FARAeroComponents.FARAeroPartModule>();
                            if (am != null)
                                voxel += am.worldSpaceAeroForce;
                        }
                        Vector3 thrustV = Vector3.zero;
                        foreach (ModuleEngines e in engines)
                            foreach (Transform tt in e.thrustTransforms.Where(x => x))
                                thrustV += -tt.forward * (e.finalThrust / Math.Max(1, e.thrustTransforms.Count));
                        thrustV += Vector3.ProjectOnPlane(v.ReferenceTransform.up, up).normalized * (float)HarnessThrust(V);
                        double dt = Math.Max(1e-3, TimeWarp.fixedDeltaTime);
                        Vector3 acc = (rvel - velWas) / (float)dt;
                        velWas = rvel;
                        double mass = v.GetTotalMass();
                        double g = Vector3.Dot((Vector3)FlightGlobals.getGeeForceAtPosition(v.CoM), dir) * mass;
                        double ma = Vector3.Dot(acc, dir) * mass;
                        double known = Vector3.Dot(thrustV + all + wing + voxel, dir) + g;
                        Vector3 sd = Vector3.Cross(up, dir).normalized;
                        double gs = Vector3.Dot((Vector3)FlightGlobals.getGeeForceAtPosition(v.CoM), sd) * mass, mas = Vector3.Dot(acc, sd) * mass;
                        csv.AppendLine(string.Join(",", F(t), F(pin), F(V), F(trim), F(roll), F(thrust), F(Vector3.Dot(all + foil, dir)), F(Vector3.Dot(mom, dir)),
                                                   F(Vector3.Dot(fr, dir)), F(Vector3.Dot(imp, dir)), F(Vector3.Dot(cf, dir)), F(Vector3.Dot(hs, dir)),
                                                   F(Vector3.Dot(foil, dir)), F(Vector3.Dot(all + foil, up)),
                                                   F(Vector3.Dot(wing, dir)), F(Vector3.Dot(voxel, dir)), F(g), F(ma), F(ma - known), F(v.altitude), F(v.verticalSpeed), F(Heading()), F(Drift()),
                                                   F(Vector3.Dot(wave, dir)), string.Join(",", new[] { "PlaningWeight", "CLb", "Rw", "Rtr", "Rform", "FormL", "FormB", "FormT", "FormVol", "FormCp", "FormIE", "FormAT" }
                                                       .Select((n, i) => { var fi = hullR?.GetType().GetField(n); double x = fi != null ? (double)fi.GetValue(hullR) : double.NaN; return F(i >= 2 && i <= 4 ? x * 0.001 : x); })), F(DriftRb()), v.latitude.ToString("F7", CultureInfo.InvariantCulture), v.longitude.ToString("F7", CultureInfo.InvariantCulture),
                                                   // (across its course, + to starboard: what pushes it sideways)
                                                   F(Vector3.Dot(all + foil, sd)), F(Vector3.Dot(mom, sd)), F(Vector3.Dot(fr, sd)), F(Vector3.Dot(imp, sd)), F(Vector3.Dot(cf, sd)),
                                                   F(Vector3.Dot(hs, sd)), F(Vector3.Dot(wave, sd)), F(Vector3.Dot(foil, sd)), F(Vector3.Dot(voxel, sd)), F(Vector3.Dot(thrustV, sd)),
                                                   F(gs), F(mas), F(mas - (Vector3.Dot(thrustV + all + wing + voxel, sd) + gs)),
                                                   // (KSP's own idea of the root's water: the water model runs only while it has some)
                                                   F(v.rootPart.submergedPortion), v.rootPart.ShieldedFromAirstream ? "1" : "0", v.Splashed ? "1" : "0", F(v.terrainAltitude)));
                        if (Planetarium.GetUniversalTime() - ts >= phaseSec - window)
                        {
                            if (double.IsNaN(hdgWin))
                                hdgWin = Heading();
                            // (the water's pitching moment about the vessel's CoM, bow up: each part's own torque and its
                            // force's about the CoM; r x F about Cross(up, forward) is bow down)
                            // (the CoM from the rigidbodies now: the vessel's is a physics step old, 0.15 m along the
                            // course at 7.5 m/s, a false moment of the lift times it)
                            Vector3 mHs = Vector3.zero, mDyn = Vector3.zero, comNow = Vector3.zero;
                            float mNow = 0;
                            foreach (Part q in v.parts)
                                if (q.Rigidbody != null && (q.physicalSignificance == Part.PhysicalSignificance.FULL || q == v.rootPart))
                                {
                                    comNow += q.Rigidbody.worldCenterOfMass * q.Rigidbody.mass;
                                    mNow += q.Rigidbody.mass;
                                }
                            comNow = mNow > 0 ? comNow / mNow : v.CoM;
                            foreach (Part q in v.parts)
                            {
                                var hq = q.Modules.GetModule<FARAeroComponents.FARAeroPartModule>()?.Hydrodynamics;
                                if (hq == null || q.Rigidbody == null)
                                    continue;
                                Vector3 r = q.Rigidbody.worldCenterOfMass - comNow;
                                mHs += hq.LastHydrostaticTorque + Vector3.Cross(r, hq.LastHydrostaticForce);
                                mDyn += hq.LastTorque + Vector3.Cross(r, hq.LastForce);
                            }
                            pm.MomentHs += -Vector3.Dot(mHs, sd);
                            pm.MomentDyn += -Vector3.Dot(mDyn, sd);
                            pm.Lift += Vector3.Dot(all + foil, up);
                            pm.Alt += v.altitude;
                            pm.N++;
                            pm.V += V;
                            pm.Water += -Vector3.Dot(all + foil, dir);
                            // (the static pressure's part along the course: none in steady water, only the heave's swing)
                            pm.WaterNoStatic += -Vector3.Dot(all + foil - hs, dir);
                            pm.Thrust += Vector3.Dot(thrustV, dir);
                            pm.Residual += ma - known;
                            pm.Drift += Drift();
                            pm.Roll += roll;
                            pm.Trim += trim;
                        }
                        if (V > vMax)
                        {
                            vMax = V;
                            atMax = $"t {t:F1}: {V:F1} m/s, trim {trim:F1} deg, thrust {thrust:F1} kN; water along its course {Vector3.Dot(all + foil, dir):+0.0;-0.0} kN " +
                                    $"(momentum {Vector3.Dot(mom, dir):+0.0;-0.0}, friction {Vector3.Dot(fr, dir):+0.0;-0.0}, impact {Vector3.Dot(imp, dir):+0.0;-0.0}, " +
                                    $"crossflow {Vector3.Dot(cf, dir):+0.0;-0.0}, hydrostatic {Vector3.Dot(hs, dir):+0.0;-0.0}, foils {Vector3.Dot(foil, dir):+0.0;-0.0}), " +
                                    $"up {Vector3.Dot(all + foil, up):F1} kN; parts: {string.Join("; ", parts)}";
                        }
                    }
                    ctx.Record($"pitch {pin:+0.0;-0.0}", $"{v.srfSpeed:F1} m/s at the end; fastest {atMax}");
                    pm.Finish();
                    if (!double.IsNaN(hdgWin))
                        pm.Turn = Mathf.DeltaAngle((float)hdgWin, (float)Heading());
                    phaseMeans.Add(pm);
                    if (hold > 0 && dumpStrips)
                    {
                        var sdata = v.rootPart.Modules.GetModule<FARAeroComponents.FARAeroPartModule>()?.Hydrodynamics?.LastStripData;
                        if (sdata != null)
                            ctx.Record($"strips {hold:0.0#} m/s{(double.IsNaN(heldTrim) ? "" : $" {heldTrim:0.0#} deg")}",
                                       string.Join(" ", sdata.Select(q => $"{q.x:F2}:{q.width * 1000:F0}/{q.v:F2}/{q.load:F0}{(q.separated ? "s" : "")}")));
                    }
                    if (hold > 0)
                        ctx.Record($"held {hold:0.0#} m/s", $"trim {pm.Trim:F2} deg{(double.IsNaN(heldTrim) ? "" : $" (held at {heldTrim:0.0#})")}, CoM at {pm.Alt * 1000:F0} mm, " +
                                                            $"lift {pm.Lift * 1000:F1} N, drag {pm.WaterNoStatic * 1000:F1} N, moment bow up {(pm.MomentHs + pm.MomentDyn) * 1000:F2} N m " +
                                                            $"(hydrostatic {pm.MomentHs * 1000:F2}, dynamic {pm.MomentDyn * 1000:F2})");
                }
                {
                    double tick = 1000.0 / System.Diagnostics.Stopwatch.Frequency;
                    long steps = Math.Max(1, FARAeroComponents.PartHydrodynamics.ProfileSteps);
                    double wall = Time.realtimeSinceStartup - profWall0;
                    ctx.Record("frame", $"{wall * 1000 / Math.Max(1, Time.frameCount - profFrames0):F1} ms a frame ({Time.frameCount - profFrames0} frames, {wall:F1} s); hydrodynamics {FARDebugValues.hydrodynamics}; " +
                                        $"the test's own {harnessTicks * tick / Math.Max(1, Time.frameCount - profFrames0):F1} ms of it");
                    ctx.Record("water model", $"{(FARAeroComponents.PartHydrodynamics.ProfileGatherTicks + FARAeroComponents.PartHydrodynamics.ProfileSolveTicks) * tick / steps:F2} ms a step: " +
                                              $"gather {FARAeroComponents.PartHydrodynamics.ProfileGatherTicks * tick / steps:F2} ms, " +
                                              $"solve {FARAeroComponents.PartHydrodynamics.ProfileSolveTicks * tick / steps:F2} ms (lee {FARAeroComponents.PartHydrodynamics.ProfileLeeTicks * tick / steps:F2} ms, " +
                                              $"{FARAeroComponents.PartHydrodynamics.ProfileLeeRays / steps} rays; pieces {FARAeroComponents.PartHydrodynamics.ProfilePieceTicks * tick / steps:F2} ms; " +
                                              $"strips and impact {FARAeroComponents.PartHydrodynamics.ProfileImpactTicks * tick / steps:F2} ms), " +
                                              $"contacts {FARAeroComponents.PartHydrodynamics.ProfileContactTicks * tick / steps:F2} ms, mesh {FARAeroComponents.PartHydrodynamics.ProfileMeshTicks * tick / steps:F2} ms; " +
                                              $"{FARAeroComponents.PartHydrodynamics.ProfilePolygons / steps} polygons, {FARAeroComponents.PartHydrodynamics.ProfileTrianglesTested / steps} triangles tested; " +
                                              $"{FARAeroComponents.PartHydrodynamics.ProfileShadowBuilds} closed-in rebuilds ({FARAeroComponents.PartHydrodynamics.ProfileShadowTicks * tick:F0} ms all); {steps} steps");
                    {
                        // (FAR's step for every vessel, a frame: its aero and water, the water's share, its parts' water
                        // models readied ahead, the joints' damping; the vessels and hulls solved)
                        int frames = Math.Max(1, Time.frameCount - profFrames0);
                        ctx.Record("FAR a frame", $"{FARAeroComponents.PartHydrodynamics.ProfileVesselTicks * tick / frames:F2} ms aero and water, " +
                                                  $"water {FARAeroComponents.PartHydrodynamics.ProfileVesselWaterTicks * tick / frames:F2} ms, " +
                                                  $"prewarm {FARAeroComponents.PartHydrodynamics.ProfilePrewarmTicks * tick / frames:F2} ms, " +
                                                  $"joint damping {FARAeroComponents.PartHydrodynamics.ProfileDampTicks * tick / frames:F2} ms; " +
                                                  $"{(double)FARAeroComponents.PartHydrodynamics.ProfileVesselSteps / frames:F1} vessels, " +
                                                  $"{(double)FARAeroComponents.PartHydrodynamics.ProfileSteps / frames:F1} wet, " +
                                                  $"{(double)FARAeroComponents.PartHydrodynamics.ProfileHulls / Math.Max(1, FARAeroComponents.PartHydrodynamics.ProfileSteps):F1} hulls each");
                    }
                    long dryRuns = Math.Max(1, FARAeroComponents.PartHydrodynamics.ProfileDryRuns);
                    ctx.Record("dry faces", $"{FARAeroComponents.PartHydrodynamics.ProfileDryRuns} recomputes ({FARAeroComponents.PartHydrodynamics.ProfileDryRuns / wall:F1} a second), " +
                                            $"{FARAeroComponents.PartHydrodynamics.ProfileDryTicks * tick / dryRuns:F1} ms each, at most {FARAeroComponents.PartHydrodynamics.ProfileDryMaxTicks * tick:F1} ms in a step, " +
                                            $"{FARAeroComponents.PartHydrodynamics.ProfileDryTicks * tick / steps:F2} ms a step; each: {FARAeroComponents.PartHydrodynamics.ProfileDryFaces / dryRuns} faces, " +
                                            $"{FARAeroComponents.PartHydrodynamics.ProfileDryHemiRays / dryRuns} rays over them, {FARAeroComponents.PartHydrodynamics.ProfileDryOpenRays / dryRuns} open-surface rays; FAR's new meshes the same as before {FARAeroComponents.PartHydrodynamics.ProfileMeshSame} times" +
                                            (FARAeroComponents.PartHydrodynamics.DryCheck ? $"; checked against the uncached way: {FARAeroComponents.PartHydrodynamics.ProfileDryMismatches} of {FARAeroComponents.PartHydrodynamics.ProfileDryFaces} faces differ" : ""));
                }
                if (helm)
                    ctx.Record("helm", $"held its heading to {helmMax:F1} deg (K {helmK}, D {helmD})");
                if (!double.IsNaN(turnHdg))
                    ctx.Record("turned", $"{turned:+0.0;-0.0} deg since the turn began, {v.srfSpeed:F1} m/s at the end; drift {Drift():+0.0;-0.0} deg at the end, up to {driftMax:F1} deg");
                File.WriteAllText(Path.Combine(ctx.ResultsDir, "jetboat.csv"), csv.ToString());

                // (stopSec=S: then the engines cut, the rudder centred, and S s more (the camera still cycling) as it comes
                // to rest and its wake runs on without it; stopBrake=B m/s^2 more deceleration while it still moves (a
                // sea anchor's stand-in: a heavy hull alone coasts on for a minute), default 0)
                double stopSec = ctx.ParamDouble("stopSec", 0);
                if (stopSec > 0)
                {
                    Ctrl.SetThrottle(0);
                    Ctrl.Yaw = 0;
                    Ctrl.Pitch = 0;
                    foreach (ModuleEngines e in engines)
                        e.Shutdown();
                    double brake = ctx.ParamDouble("stopBrake", 0), tStop = Planetarium.GetUniversalTime(), stoppedAt = double.NaN, nextLog = 0;
                    var speeds = new List<string>();
                    // (its heave and pitch as it comes to rest, twice a second for 12 s: what the wave sim takes as its push)
                    var motion = new List<string>();
                    double nextMotion = 0, altWas = v.altitude;
                    ctx.Record("stop", $"at t {tStop - t0:F1} s, {v.srfSpeed:F1} m/s, EC {v.parts.Sum(q => q.Resources.Contains("ElectricCharge") ? q.Resources["ElectricCharge"].amount : 0):F0}, frame {(recorderGo != null ? recorderGo.GetComponent<PlaningVideoTests.Recorder>().Frame : -1)}");
                    while (Planetarium.GetUniversalTime() - tStop < stopSec)
                    {
                        yield return fixedWait;
                        double ts = Planetarium.GetUniversalTime() - tStop;
                        // (the root's rigidbody: srf_velocity is only refreshed once a frame, several physics steps under hyper-warp)
                        Vector3 vel = Vector3.ProjectOnPlane(v.rootPart.Rigidbody.velocity + (Vector3)Krakensbane.GetFrameVelocity(), v.upAxis);
                        if (brake > 0 && vel.magnitude > 0.05f)
                            v.ChangeWorldVelocity(-vel.normalized * Mathf.Min(vel.magnitude, (float)(brake * TimeWarp.fixedDeltaTime)));
                        if (double.IsNaN(stoppedAt) && vel.magnitude < 0.3f)
                            stoppedAt = ts;
                        if (ts >= nextLog)
                        {
                            speeds.Add($"{ts:F0}s {vel.magnitude:F1}");
                            nextLog += 2;
                        }
                        if (ts >= nextMotion && ts < 12)
                        {
                            Vector3 w = v.angularVelocity;
                            motion.Add($"{ts:F1}s {vel.magnitude:F1} m/s vs {v.verticalSpeed:+0.00;-0.00} pitch {w.x * Mathf.Rad2Deg:+0.0;-0.0} roll {w.y * Mathf.Rad2Deg:+0.0;-0.0} deg/s");
                            nextMotion += 0.5;
                        }
                        if (setView != null && Planetarium.GetUniversalTime() >= nextView)
                        {
                            setView(viewIdx++);
                            nextView += viewSec;
                        }
                    }
                    ctx.Record("stop motion", string.Join(", ", motion));
                    ctx.Record("stopped", $"{(double.IsNaN(stoppedAt) ? "still moving" : $"under 0.3 m/s {stoppedAt:F1} s after the stop")}, {v.srfSpeed:F2} m/s at the end; m/s: {string.Join(", ", speeds)}");
                }
            }
            finally
            {
                FARAeroComponents.PartHydrodynamics.RecordStrips = false;
                if (physDt > 0)
                    Time.fixedDeltaTime = dtWas;
                if (packedGo != null)
                    UnityEngine.Object.Destroy(packedGo);
                if (recorderGo != null)
                {
                    UnityEngine.Object.Destroy(recorderGo);
                    Time.captureFramerate = 0;
                    GameEvents.onShowUI.Fire();
                }
                if (anchorGo != null)
                {
                    if (FlightGlobals.ActiveVessel != null)
                        FlightCamera.fetch.SetTargetVessel(FlightGlobals.ActiveVessel);
                    UnityEngine.Object.Destroy(anchorGo);
                }
                if (hyper)
                    TestWarp.Hyper(ctx, false);
                foreach (var (e, was) in limits)
                    if (e != null)
                        e.thrustPercentage = was;
                Ctrl.Pitch = 0;
                Ctrl.Yaw = 0;
                Ctrl.SetThrottle(0);
                CheatOptions.InfiniteElectricity = ecWas;
                FARDebugValues.hydrodynamics = hydroWas;
                FARDebugValues.allowStructuralFailures = failuresWas;
                WaterParams.Restore();
            }
        }

        /// <summary>The clock moved on to when the sun stands highest over the water site, hour by hour over a day, the
        /// active vessel held on rails meanwhile: for demos lit from above. Or, given sunElevation (deg), to the morning
        /// before that when the sun stands that high (its hour angle taken as 90 deg less the height: the site's on the
        /// equator, the axis untilted).</summary>
        internal static IEnumerator Noon(TestContext ctx)
        {
            Vessel nv = FlightGlobals.ActiveVessel;
            nv.GoOnRails();
            CelestialBody nb = nv.mainBody;
            (double lat, double lon) = FarWaterTools.WaterSite(nb);
            double day = nb.solarDayLength > 0 ? nb.solarDayLength : nb.rotationPeriod;
            double ut0 = Planetarium.GetUniversalTime(), bestUt = ut0, bestEl = -90;
            for (int hh = 0; hh < 48; hh++)
            {
                Planetarium.SetUniversalTime(ut0 + hh * day / 48);
                yield return Wait.Frames(2);
                Vector3d upAt = nb.GetSurfaceNVector(lat, lon);
                double el = 90 - Vector3d.Angle(upAt, (Planetarium.fetch.Sun.position - nb.position).normalized);
                if (el > bestEl)
                {
                    bestEl = el;
                    bestUt = Planetarium.GetUniversalTime();
                }
            }
            double target = ctx.ParamDouble("sunElevation", double.NaN);
            if (!double.IsNaN(target) && target < bestEl)
                bestUt -= (bestEl - target) / 360 * day;
            Planetarium.SetUniversalTime(bestUt);
            yield return Wait.Frames(2);
            Vector3d upNow = nb.GetSurfaceNVector(lat, lon);
            bestEl = 90 - Vector3d.Angle(upNow, (Planetarium.fetch.Sun.position - nb.position).normalized);
            ctx.Record("time of day", $"UT {bestUt:F0} s: the sun {bestEl:F0} deg up at {lat:F2} N {lon:F2} E");
        }

        private static string F(double x) => x.ToString("G5", CultureInfo.InvariantCulture);

        // vertAxis= as a root-frame vector, or null
        private static Vector3? VertAxis(TestContext ctx)
        {
            switch (ctx.Param("vertAxis"))
            {
                case "x": return new Vector3(1, 0, 0);
                case "-x": return new Vector3(-1, 0, 0);
                case "z": return new Vector3(0, 0, 1);
                case "-z": return new Vector3(0, 0, -1);
                default: return null;
            }
        }

        /// <summary>The recording camera's target: Back m behind the vessel's centre of mass along its course (its
        /// heading at the start until it makes way), kept level with it.</summary>
        internal class CameraAnchor : MonoBehaviour
        {
            public Vessel Vessel;
            public Vector3 Heading;
            public float Back;
            public float Height = float.NaN;   // (m above the sea, if set: a low camera kept out of the water)

            private void Update()   // (after physics, before the camera's LateUpdate)
            {
                if (Vessel == null)
                    return;
                Vector3 up = Vessel.upAxis, vel = Vector3.ProjectOnPlane(Vessel.srf_velocity, up);
                Vector3 h = vel.magnitude > 1 ? vel.normalized : Vector3.ProjectOnPlane(Heading, up).normalized;
                transform.position = Vessel.CoM - h * Back;
                if (!float.IsNaN(Height))
                    transform.position += up * (Height - (float)FlightGlobals.getAltitudeAtPos(transform.position, Vessel.mainBody));
                transform.rotation = Vessel.transform.rotation;
            }
        }

        // the Houdini FLIP renders' cameras (render_bow.py VIEWS, Bonnie's tank: its scale 1): position and look-at point,
        // m ahead of the stem at the waterline, up from the sea, to starboard; vertical field of view. Set after the
        // flight camera has placed itself each frame
        [DefaultExecutionOrder(32000)]
        internal class HouCamera : MonoBehaviour
        {
            public static readonly (string name, Vector3 pos, Vector3 look, float vfov)[] Views =
            {
                ("hou-front", new Vector3(34, 7, 0), new Vector3(-12, 0, 0), 40f),
                ("hou-quarter", new Vector3(14, 9, 26), new Vector3(-10, 0, 2), 45f),
            };

            public Vessel Vessel;
            public int View;
            public bool Found;
            public float StemAhead;
            private Vector3 stemLocal;   // (the stem at the waterline, in the vessel's frame)

            private Vector3 Ahead => Vector3.ProjectOnPlane(Vessel.ReferenceTransform.up, Vessel.upAxis).normalized;

            private Vector3 OnSea(Vector3 p) => p - Vessel.upAxis * (float)FlightGlobals.getAltitudeAtPos(p, Vessel.mainBody);

            // (the stem: the craft's first surface met by a line along the sea from far ahead, through its CoM)
            public void Init()
            {
                Vector3 f = Ahead, sea = OnSea(Vessel.CoM);
                float best = float.MaxValue;
                foreach (RaycastHit h in Physics.RaycastAll(sea + f * 300, -f, 600, 1 << 0, QueryTriggerInteraction.Ignore))
                {
                    Part p = h.collider != null ? h.collider.GetComponentInParent<Part>() : null;
                    if (p == null || p.vessel != Vessel || h.distance >= best)
                        continue;
                    best = h.distance;
                    stemLocal = Vessel.ReferenceTransform.InverseTransformPoint(h.point);
                    Found = true;
                }
                if (!Found)
                    stemLocal = Vessel.ReferenceTransform.InverseTransformPoint(Vessel.CoM);
                StemAhead = Vector3.Dot(Vessel.ReferenceTransform.TransformPoint(stemLocal) - Vessel.CoM, f);
            }

            private void LateUpdate()
            {
                FlightCamera fc = FlightCamera.fetch;
                if (Vessel == null || fc == null)
                    return;
                Vector3 up = Vessel.upAxis, f = Ahead, s = Vector3.Cross(up, f).normalized;
                Vector3 stem = OnSea(Vessel.ReferenceTransform.TransformPoint(stemLocal));
                var c = Views[View];
                Vector3 Pt(Vector3 q) => stem + f * q.x + up * q.y + s * q.z;
                Vector3 pos = Pt(c.pos);
                Quaternion rot = Quaternion.LookRotation(Pt(c.look) - pos, up);
                fc.transform.SetPositionAndRotation(pos, rot);
                if (fc.cameras != null)
                    foreach (Camera cam in fc.cameras)
                        if (cam != null)
                        {
                            cam.transform.SetPositionAndRotation(pos, rot);
                            cam.fieldOfView = c.vfov;
                        }
                if (fc.mainCamera != null)
                {
                    fc.mainCamera.transform.SetPositionAndRotation(pos, rot);
                    fc.mainCamera.fieldOfView = c.vfov;
                }
                // (the sky and the sun: the scaled-space camera turned alike)
                if (ScaledCamera.Instance != null && ScaledCamera.Instance.cam != null)
                {
                    ScaledCamera.Instance.cam.transform.rotation = rot;
                    ScaledCamera.Instance.cam.fieldOfView = c.vfov;
                }
            }
        }
    }
}
