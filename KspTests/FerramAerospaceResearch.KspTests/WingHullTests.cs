using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Text;
using ferram4;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.FARGUI.FAREditorGUI;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using KspTest;
using UnityEngine;
using static FerramAerospaceResearch.KspTests.Refl;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// WingHull: issue 203's craft, a twin with only stock and Breaking Ground parts (CI's game has that expansion). Its
    /// Breaking Ground parts are its own (the lift fan's rotors and blades, the servos, hinges, grip pads and KAL-1000
    /// controllers); its Making History panels are ProceduralParts structural parts of their models' boxes, and the
    /// fan's tube a hollow cylinder of its size (a thin open shroud, 1.875 m, 0.625 long). Its mid-wing deltas lie under
    /// a G-32W hinge, which shares their voxels; its canards sit beside the main wing's leading-edge strips.
    /// </summary>
    public static class WingHullTests
    {
        private const string Twin = "WingHull";

        /// <summary>
        /// The mid-wing deltas (the delta wings on the G-32W hinges) are not shielded by the plate on them: with
        /// FARDebugValues.wingSharedVoxels the faces of the voxels they share with it count, and most of their exposure
        /// is those; without, only the voxels they own, under a fifth of it. Switched back on, the same again: a
        /// voxelization's exposure, not the last one's.
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Sph, Craft = Twin, CraftDir = "SPH", TimeoutSec = 900)]
        public static IEnumerator WingHull_PanelsUnderPartsOnThemLift(TestContext ctx)
        {
            yield return Far.WaitForEditorVoxels(300);
            yield return Far.Settled("the craft");
            ModelOption shared = ModelOptions.All.First(o => o.Name == nameof(FARDebugValues.wingSharedVoxels));
            bool was = shared.Value;
            try
            {
                if (!was)
                {
                    shared.Switch(true);
                    yield return Revoxelize("shared voxels on");
                }

                List<FARWingAerodynamicModel> deltas = MidWingDeltas();
                Assert.Equal(4, deltas.Count, "the mid-wing deltas on the G-32W hinges");
                double[] on = deltas.Select(ShieldExposure).ToArray();
                double[] own = deltas.Select(OwnExposure).ToArray();
                for (int i = 0; i < deltas.Count; i++)
                {
                    FARWingAerodynamicModel w = deltas[i];
                    ctx.Record($"delta{i}_on", on[i]);
                    ctx.Record($"delta{i}_own", own[i]);
                    Assert.False(w.isShielded, $"mid-wing delta {i} shielded under the plate on it (exposure {on[i]:F3} m2 of {w.S:F2})");
                    Assert.True(on[i] >= 0.3 * w.S, $"mid-wing delta {i}: exposure {on[i]:F3} m2, at least 0.3 of its {w.S:F2} m2");
                    Assert.True(on[i] - own[i] >= 0.25 * w.S,
                                $"mid-wing delta {i}: the voxels it shares with the plate count ({on[i]:F3} m2, {own[i]:F3} of its own)");
                }

                ctx.Step("shared voxels off");
                shared.Switch(false);
                yield return Revoxelize("shared voxels off");
                double[] off = deltas.Select(ShieldExposure).ToArray();
                for (int i = 0; i < deltas.Count; i++)
                {
                    ctx.Record($"delta{i}_off", off[i]);
                    Assert.Near(OwnExposure(deltas[i]), off[i], 1e-9, $"mid-wing delta {i}: off, its own voxels' exposure only");
                }

                Assert.True(off.Sum() < 0.5 * on.Sum(),
                            $"the plate takes the deltas' voxels: exposure {off.Sum():F3} m2 off, {on.Sum():F3} on (the case the option is for)");

                ctx.Step("shared voxels on again");
                shared.Switch(true);
                yield return Revoxelize("shared voxels on again");
                for (int i = 0; i < deltas.Count; i++)
                    Assert.Near(on[i], ShieldExposure(deltas[i]), 1e-6, $"mid-wing delta {i}: on again, as the first time");
            }
            finally
            {
                shared.Switch(was);
            }
        }

        /// <summary>
        /// The canards (all-moving, 2.2 m2) beside the main wing's leading-edge strips (0.95 m2, which hang from them) are
        /// on no wing and keep their own aspect ratio, the same each side (FARDebugValues.modelFixes: WingGroup.RidesOn
        /// and a control-surface wing of the surfaces on no wing). The old behaviour put them on the main wing.
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Sph, Craft = Twin, CraftDir = "SPH", TimeoutSec = 900)]
        public static IEnumerator WingHull_CanardsAreNotOnTheWing(TestContext ctx)
        {
            yield return Far.WaitForEditorVoxels(300);
            yield return Far.Settled("the craft");
            ModelOption fixes = ModelOptions.All.First(o => o.Name == nameof(FARDebugValues.modelFixes));
            bool was = fixes.Value;
            try
            {
                fixes.Switch(true);
                yield return Wait.Seconds(1);
                List<FARControllableSurface> canards = EditorLogic.fetch.ship.parts.Where(p => p.partInfo.name == "CanardController")
                                                                  .Select(p => p.FindModuleImplementing<FARControllableSurface>()).ToList();
                Assert.Equal(2, canards.Count, "the canards");
                foreach (FARControllableSurface c in canards)
                    c.WingInteraction.ResolveWingGroup();
                for (int i = 0; i < canards.Count; i++)
                {
                    ctx.Record($"canard{i}_AR", canards[i].EffectiveAR);
                    Assert.True(Get(canards[i].WingInteraction, "hostWing") == null, $"canard {i} on no wing");
                    Assert.True(canards[i].WingInteraction.WingKey == null, $"canard {i} keeps its own aspect ratio");
                }

                Assert.Near(canards[0].EffectiveAR, canards[1].EffectiveAR, 0.01 * canards[0].EffectiveAR, "the canards' aspect ratios, each side");

                ctx.Step("fixes off");
                fixes.Switch(false);
                yield return Wait.Seconds(1);
                foreach (FARControllableSurface c in canards)
                    c.WingInteraction.ResolveWingGroup();
                Assert.True(canards.Any(c => Get(c.WingInteraction, "hostWing") != null),
                            "fixes off: a canard on the main wing again, by the strip beside it (the case the fix is for)");
            }
            finally
            {
                fixes.Switch(was);
            }
        }

        /// <summary>
        /// The hull plates (control surfaces with no control range under the hull: shielded at rest, never deflected out of
        /// the cover) give the editor no lift and no reference area with the old-model fixes (InstantConditionSim.Counts),
        /// as in flight, where a shielded surface gives no force. Off, they count as every control surface did.
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Sph, Craft = Twin, CraftDir = "SPH", TimeoutSec = 900)]
        public static IEnumerator WingHull_HullPlatesGiveNoEditorLift(TestContext ctx)
        {
            yield return Far.WaitForEditorVoxels(300);
            yield return Far.Settled("the craft");
            ModelOption fixes = ModelOptions.All.First(o => o.Name == nameof(FARDebugValues.modelFixes));
            bool was = fixes.Value;
            try
            {
                fixes.Switch(true);
                yield return Wait.Seconds(1);
                List<FARControllableSurface> surfaces = EditorLogic.SortedShipList.Select(p => p.FindModuleImplementing<FARControllableSurface>())
                                                                   .Where(c => c != null).ToList();
                List<FARControllableSurface> plates = surfaces.Where(c => c.AlwaysShielded).ToList();
                ctx.Record("surfaces", surfaces.Count);
                ctx.Record("plates", plates.Count);
                Assert.True(plates.Count >= 20, $"the hull plates: {plates.Count} of {surfaces.Count} control surfaces always shielded");
                foreach (FARControllableSurface c in plates)
                {
                    Assert.Equal(0.0, c.MaxControlDeflection, $"{c.part.partInfo.title}: a hull plate, no deflection");
                    Assert.False(InstantConditionSim.Counts(c), $"{c.part.partInfo.title}: a hull plate, out of the editor's sums");
                }
                foreach (FARControllableSurface c in surfaces.Where(c => c.MaxControlDeflection > 5))
                    Assert.False(c.AlwaysShielded, $"{c.part.partInfo.title}: deflects {c.MaxControlDeflection:F0} deg, can come out of a cover");

                double plateArea = plates.Sum(c => c.S);
                double areaOn = RefArea();
                double liftOn = Far.Instant(4, 0.3).Cl * areaOn;

                ctx.Step("fixes off");
                fixes.Switch(false);
                yield return Wait.Seconds(1);
                foreach (FARControllableSurface c in plates)
                    Assert.True(InstantConditionSim.Counts(c), $"fixes off: {c.part.partInfo.title} counted, as every control surface");
                double areaOff = RefArea();
                double liftOff = Far.Instant(4, 0.3).Cl * areaOff;
                ctx.Record("plateArea", plateArea);
                ctx.Record("areaOn", areaOn);
                ctx.Record("areaOff", areaOff);
                ctx.Record("liftOn", liftOn);
                ctx.Record("liftOff", liftOff);
                Assert.Near(plateArea, areaOff - areaOn, 1e-6, "the plates' area out of the reference area");
                Assert.True(liftOff - liftOn > 0.05 * liftOn,
                            $"the plates' lift out of the craft's: Cl*S {liftOn:F2} with the fixes, {liftOff:F2} without");
            }
            finally
            {
                fixes.Switch(was);
            }
        }

        // a servo's angle and a rotor's rpm now (currentAngle and currentRPM are set only for the part's window)
        private static float ServoAngle(Expansions.Serenity.ModuleRoboticRotationServo s) =>
            (float)typeof(Expansions.Serenity.BaseServo).GetMethod("currentTransformAngle", BindingFlags.Instance | BindingFlags.NonPublic)
                                                         .Invoke(s, null);

        // a servo at an angle (a mirrored servo reads its angle the other way)
        private static bool AtAngle(Expansions.Serenity.ModuleRoboticRotationServo s, float angle) =>
            Mathf.Abs(Mathf.DeltaAngle(s.mirrorRotation ? -ServoAngle(s) : ServoAngle(s), angle)) < 2;

        /// <summary>
        /// The craft hovers, flown the Halcyon's way, and its lift fan lifts once its doors open. The fan: two
        /// counter-rotating EM-16 rotors, 16 medium propeller blades each, in an open tube through the hull, doors over and
        /// louvres under it on servos. Breaking Ground blades keep stock aero and have no voxels; with
        /// FARDebugValues.buriedStockSurfaces a blade inside the craft's filled voxels is shielded and gives nothing. As
        /// built (the Halcyon's cruise pose, its VTOL Transition sequence at the end) the doors are shut and the blades
        /// shielded, turning or not: issue 203's phantom drag. Stopped in the hover pose (the sequence's start: doors -90
        /// deg, louvres -137 and 177, the nacelles' rotation servos turning the jets 75 deg down), each blade is on its
        /// own: those in the tube are shielded. Turning there (capped at 420 rpm, the KAL "Thrust Controller" turning the
        /// throttle into the rotors' torque: none at idle, all from half throttle), some blades are outside the craft and
        /// so none is shielded (StockRotors); each rotor's blades push up, as much as with the option off. That is
        /// measured on the runway, the tanks full (fan and jets lift less than the craft's weight) and the wheels braked,
        /// with the jets dry at 80 % throttle, where their pitching moment about the CoM matches the fan's (at less the
        /// fan, ahead of the CoM, stands the craft on its tail, and the tail strike bounces it about; at full throttle the
        /// jets, aft, tip it onto its nose). Then, the rotors stopped and the throttle closed again, the tanks drained to
        /// half and the brakes let go, the throttle is stepped up to 80 %: the craft lifts off the runway near level.
        /// Params fuel (each tank's fill at lift-off, default half), rpm, afterburner, ramp (throttle per second),
        /// throttle (where it stops).
        /// Records the fan's and the jets' lift and pitching moments.
        /// </summary>
        /// <summary>
        /// The craft on the sea with the water model on, floating on its hull plates (its always-shielded surfaces marked
        /// so, as a player does with their toggle): the plates' wet faces worked out
        /// against the whole vessel's meshes (PartHydrodynamics.VesselMeshes, one BVH per vessel), and the craft splashed,
        /// whole and at rest after 8 s.
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Flight, Craft = Twin, CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 900)]
        public static IEnumerator WingHull_FloatsOnItsHullPlates(TestContext ctx)
        {
            ModelOption fixes = ModelOptions.All.First(o => o.Name == nameof(FARDebugValues.modelFixes));
            bool fixesWas = fixes.Value;
            try
            {
                WaterParams.Apply(ctx);
                if (!fixesWas)
                    Far.SetModelOption(fixes.Name, true);
                using IDisposable cheats = FarWaterTools.TestCheats(ctx);
                Vessel v = FlightGlobals.ActiveVessel;
                int parts = v.parts.Count;
                List<FARControllableSurface> shielded = v.parts.Select(p => p.FindModuleImplementing<FARControllableSurface>())
                                                         .Where(c => c != null && c.AlwaysShielded).ToList();
                foreach (FARControllableSurface c in shielded)
                    c.hullPlate = true;
                string said = null;
                yield return FarWaterTools.PutOnWater(s => said = s);
                yield return Wait.GameSeconds(8);
                v = FlightGlobals.ActiveVessel;
                List<FARWingAerodynamicModel> plates = v.parts.SelectMany(p => p.Modules.OfType<FARWingAerodynamicModel>())
                                                       .Where(w => w.IsHullPlate).ToList();
                int wet = plates.Count(w => w.part.submergedPortion > 0);
                ctx.Record("on the water", $"{said}; {v.situation}, {v.srfSpeed:F2} m/s, {v.parts.Count} of {parts} parts; " +
                                           $"{wet} of {plates.Count} hull plates wet");
                Assert.True(plates.Count >= 20, $"its hull plates with the water model on ({plates.Count})");
                Assert.True(v.situation == Vessel.Situations.SPLASHED, $"splashed ({v.situation})");
                Assert.Equal(parts, v.parts.Count, "whole");
                Assert.True(wet > 0, "floating on its hull plates");
                Assert.True(v.srfSpeed < 1, $"at rest ({v.srfSpeed:F2} m/s)");
            }
            finally
            {
                WaterParams.Restore();
                if (!fixesWas)
                    Far.SetModelOption(nameof(FARDebugValues.modelFixes), false);
            }
        }

        [UITest(Kind = "Check", StartsAt = StartState.Flight, Craft = Twin, CraftDir = "SPH", LaunchSite = "Runway", TimeoutSec = 900)]
        public static IEnumerator WingHull_Hovers(TestContext ctx)
        {
            ModelOption buried = ModelOptions.All.First(o => o.Name == nameof(FARDebugValues.buriedStockSurfaces));
            bool was = buried.Value, power = CheatOptions.InfiniteElectricity, fuel = CheatOptions.InfinitePropellant;
            CheatOptions.InfiniteElectricity = true;
            CheatOptions.InfinitePropellant = true;
            try
            {
                Vessel v = FlightGlobals.ActiveVessel;
                if (!was)
                    Far.SetModelOption(buried.Name, true);
                yield return FlightVoxels(v, "as built, buried surfaces shielded");
                List<Expansions.Serenity.ModuleRoboticServoRotor> rotors = v.parts.Where(p => p.partInfo.name == "rotor.01")
                    .Select(p => p.FindModuleImplementing<Expansions.Serenity.ModuleRoboticServoRotor>()).ToList();
                Assert.Equal(2, rotors.Count, "the lift fan's rotors");
                var blades = rotors.ToDictionary(r => r, r => r.part.children.Where(c => c.partInfo.name == "mediumPropeller")
                                                              .Select(c => c.FindModuleImplementing<ModuleControlSurface>()).ToList());
                List<ModuleControlSurface> allBlades = blades.Values.SelectMany(b => b).ToList();
                Assert.Equal(32, allBlades.Count, "the lift fan's blades");
                Func<int> shielded = () => allBlades.Count(b => b.part.ShieldedFromAirstream);
                Assert.True(ThrustController(v).controllerEnabled, "the KAL Thrust Controller enabled");
                Dictionary<Expansions.Serenity.ModuleRoboticRotationServo, float> pose = FanDoors(v);
                Assert.Equal(6, pose.Count, "the fan's door and louvre servos");
                // the nacelles' servos: the jets' mounts down 75 deg, the intakes' hinges to 0
                foreach (Part p in v.parts.Where(p => p.parent?.partInfo.name == "nacelleBody" && p.partInfo.name == "rotoServo.02"))
                    pose[p.FindModuleImplementing<Expansions.Serenity.ModuleRoboticRotationServo>()] = 75;
                Assert.Equal(8, pose.Count, "the hover pose's servos: the fan's 6 and the jets' mounts");
                List<Expansions.Serenity.ModuleRoboticServoHinge> intakes = v.parts
                    .Where(p => p.parent?.partInfo.name == "nacelleBody" && p.partInfo.name == "hinge.01.s")
                    .Select(p => p.FindModuleImplementing<Expansions.Serenity.ModuleRoboticServoHinge>()).ToList();
                Assert.Equal(2, intakes.Count, "the intakes' hinges");
                List<Part> jetParts = v.parts.Where(p => p.partInfo.name == "turboJet").ToList();
                Assert.Equal(2, jetParts.Count, "the jets");
                bool wet = ctx.ParamBool("afterburner", false);
                float rpm = ctx.ParamFloat("rpm", 420);
                float ramp = ctx.ParamFloat("ramp", 1), cap = ctx.ParamFloat("throttle", 0.8f);
                double fill = ctx.ParamDouble("fuel", 0.5);
                ctx.Record("setting", $"jets {(wet ? "with afterburners" : "dry")}, rotors capped at {rpm:F0} rpm, throttle up {ramp:P1}/s to {cap:P0}, " +
                                      $"tanks {fill:P0} full at lift-off");
                string mode = wet ? "Wet" : "Dry";
                ModuleEngines[] jets = jetParts.Select(p => p.FindModulesImplementing<ModuleEngines>().First(e => e.engineID == mode))
                                               .ToArray();
                double Weight() => v.totalMass * FlightGlobals.getGeeForceAtPosition(v.CoMD).magnitude;
                ctx.Record("weightFull", $"{Weight():F1} kN ({v.totalMass:F2} t)");

                int shut = shielded();
                ctx.Record("shieldedShut", shut);
                Assert.Equal(allBlades.Count, shut, "blades shielded with the doors shut");

                ctx.Step("rotors spun up, doors shut");
                SpinRotors(v, rotors, rpm);
                yield return Wait.Until(() => rotors.All(r => Mathf.Abs(Rpm(r)) >= 0.9f * rpm), 60, $"the rotors at {rpm:F0} rpm", shot: false);
                ctx.Record("rpmShut", string.Join(", ", rotors.Select(r => Rpm(r).ToString("F0"))));
                yield return Wait.Seconds(2);
                int spunShut = shielded();
                ctx.Record("shieldedSpunShut", spunShut);
                Assert.Equal(allBlades.Count, spunShut, "blades shielded with the doors shut, the rotors turning");
                // the rotors' own brakes (the wheels' are on from here to lift-off: SpinRotors)
                SpinRotors(v, rotors, 0);
                foreach (Expansions.Serenity.ModuleRoboticServoRotor r in rotors)
                    r.BrakeAction(new KSPActionParam(KSPActionGroup.Brakes, KSPActionType.Activate));
                yield return Wait.Until(() => rotors.All(r => Mathf.Abs(Rpm(r)) < 1), 60, "the rotors stopped", shot: false,
                                        detail: () => string.Join("\n", rotors.Select(RotorState)) + $"\ncraft {v.srfSpeed:F2} m/s, {v.situation}");

                ctx.Step("hover pose, rotors stopped");
                // the nacelles' servos faster than saved (the jets' mounts 4 deg/s, the intakes' hinges 1: the Halcyon's
                // in-flight transition), the hover pose in seconds rather than 20
                foreach (Part p in v.parts.Where(p => p.parent?.partInfo.name == "nacelleBody" &&
                                                      (p.partInfo.name == "rotoServo.02" || p.partInfo.name == "hinge.01.s")))
                    SetTraverseVelocity(p.FindModuleImplementing<Expansions.Serenity.BaseServo>(), NacelleServoSpeed);
                MoveServos(pose);
                foreach (Expansions.Serenity.ModuleRoboticServoHinge h in intakes)
                {
                    h.servoIsLocked = false;
                    h.servoMotorIsEngaged = true;
                    h.targetAngle = 0;
                }
                yield return Wait.Until(() => pose.All(d => AtAngle(d.Key, d.Value)), 60, "the hover pose", shot: false);
                // the doors and the stopped blades moved: the craft voxelized again once they are still
                yield return Wait.Seconds(3);
                yield return FlightVoxels(v, "the hover pose");
                yield return Snap.Shot(ctx, "hover-pose");
                int stopped = shielded();
                ctx.Record("shieldedStopped", stopped);
                Assert.True(stopped > 0 && stopped < allBlades.Count,
                            $"stopped, each blade on its own: those in the tube shielded ({stopped} of {allBlades.Count})");

                ctx.Step("fan and jets on the runway");
                double lat0 = v.latitude, lon0 = v.longitude;
                float pitchGround = Pitch(v);
                // the rotors' torque the Thrust Controller's again, their brakes off
                ThrustController(v).controllerEnabled = true;
                foreach (Expansions.Serenity.ModuleRoboticServoRotor r in rotors)
                {
                    r.BrakeAction(new KSPActionParam(KSPActionGroup.Brakes, KSPActionType.Deactivate));
                    r.servoIsLocked = false;
                    r.servoMotorIsEngaged = true;
                    r.rpmLimit = rpm;
                    r.OnModifyServo();
                }
                v.ActionGroups.SetGroup(KSPActionGroup.SAS, true);
                foreach (ModuleEngines e in jets)
                {
                    e.Activate();
                    MultiModeEngine mm = e.part.FindModuleImplementing<MultiModeEngine>();
                    if (mm != null && mm.runningPrimary == wet)
                        mm.ToggleMode();
                }
                Ctrl.SetThrottle(cap);
                yield return Wait.Until(() => rotors.All(r => Mathf.Abs(Rpm(r)) >= 0.9f * rpm), 60,
                                        $"the rotors at {rpm:F0} rpm, the doors open", shot: false);
                yield return Wait.Until(() => jets.All(e => Mathf.Abs(e.currentThrottle - e.requestedThrottle) < 0.02f), 30,
                                        "the jets spooled up", shot: false);
                yield return Wait.Seconds(1);
                ctx.Record("rpmOpen", string.Join(", ", rotors.Select(r => Rpm(r).ToString("F0"))));
                int spunOpen = shielded();
                ctx.Record("shieldedSpunOpen", spunOpen);
                Assert.Equal(0, spunOpen, "blades shielded with the doors open, the rotors turning");
                double[] on = new double[2];
                yield return Average(v, rotors, blades, on);
                ctx.Record("thrustOn", $"{on[0]:F2} + {on[1]:F2} kN");
                for (int i = 0; i < 2; i++)
                    Assert.True(on[i] > 0, $"rotor {i}'s blades push up ({on[i]:F2} kN)");
                Far.SetModelOption(buried.Name, false);
                yield return FlightVoxels(v, "buried surfaces not shielded");
                double[] off = new double[2];
                yield return Average(v, rotors, blades, off);
                ctx.Record("thrustOff", $"{off[0]:F2} + {off[1]:F2} kN");
                Assert.Near(off[0] + off[1], on[0] + on[1], 0.05 * (off[0] + off[1]),
                            "the fan's thrust with buried surfaces shielded, as without (the doors open)");
                Far.SetModelOption(buried.Name, true);
                yield return FlightVoxels(v, "buried surfaces shielded again");
                float pitchHeld = Mathf.DeltaAngle(pitchGround, Pitch(v));
                ctx.Record("onTheRunway", $"moved {Drift(v, lat0, lon0):F2} m, pitch {pitchHeld:+0.0;-0.0} deg, {v.srfSpeed:F2} m/s");
                Assert.True(Mathf.Abs(pitchHeld) < 5, $"the craft level on its wheels, fan and jets running (pitch {pitchHeld:F1} deg)");

                ctx.Step("throttle up");
                // as from the hover pose: the rotors braked to a stop, the jets still holding the nose down, then the
                // throttle closed and the Thrust Controller given the rotors back
                SpinRotors(v, rotors, 0);
                foreach (Expansions.Serenity.ModuleRoboticServoRotor r in rotors)
                    r.BrakeAction(new KSPActionParam(KSPActionGroup.Brakes, KSPActionType.Activate));
                yield return Wait.Until(() => rotors.All(r => Mathf.Abs(Rpm(r)) < 1), 60, "the rotors stopped again", shot: false,
                                        detail: () => string.Join("\n", rotors.Select(RotorState)) + $"\ncraft {v.srfSpeed:F2} m/s, {v.situation}");
                Ctrl.SetThrottle(0f);
                yield return Wait.Until(() => jets.All(e => e.finalThrust < 1), 30, "the jets spooled down", shot: false);
                ThrustController(v).controllerEnabled = true;
                foreach (Expansions.Serenity.ModuleRoboticServoRotor r in rotors)
                {
                    r.BrakeAction(new KSPActionParam(KSPActionGroup.Brakes, KSPActionType.Deactivate));
                    r.servoIsLocked = false;
                    r.servoMotorIsEngaged = true;
                    r.rpmLimit = rpm;
                    r.OnModifyServo();
                }
                // the tanks' fill (the craft as saved is full: too heavy to lift), the wheels' brakes let go
                foreach (PartResource r in v.parts.SelectMany(p => p.Resources))
                    if (r.resourceName != "ElectricCharge" && r.resourceName != "IntakeAir")
                        r.amount = fill * r.maxAmount;
                yield return new WaitForFixedUpdate();
                yield return new WaitForFixedUpdate();
                double weight = Weight();
                ctx.Record("weight", $"{weight:F1} kN ({v.totalMass:F2} t, tanks {fill:P0} full)");
                double alt0 = v.radarAltitude;
                float pitch0 = Pitch(v);
                foreach (ModuleWheels.ModuleWheelBrakes b in v.parts.SelectMany(p => p.Modules.OfType<ModuleWheels.ModuleWheelBrakes>()))
                    b.BrakeAction(new KSPActionParam(KSPActionGroup.Brakes, KSPActionType.Deactivate));
                var csv = new StringBuilder("t,throttle,torquePct,rpm,shielded,heightM,landed,pitchDeg,vsMs,fanKN,jetsKN,weightKN,fanPitchKNm,jetsPitchKNm\n");
                double maxGain = 0, fan = 0, jet = 0, fanM = 0, jetM = 0;
                string end = "full throttle, still down";
                float t0 = Time.time, nextRow = 0, throttle = 0, maxTorque = 0;
                int shieldedNow = 0;
                while (Time.time - t0 < cap / ramp + 15)
                {
                    throttle = Mathf.Min(cap, ramp * (Time.time - t0));
                    Ctrl.SetThrottle(throttle);
                    yield return new WaitForFixedUpdate();
                    if (jets.Any(e => e == null || e.part == null || e.part.vessel != v))
                    {
                        end = "a jet lost";
                        break;
                    }
                    Vector3 up = FlightGlobals.getUpAxis(v.mainBody, v.CoMD);
                    // pitching moments about the centre of mass, nose up positive (the craft's right is its pitch axis)
                    Vector3 com = v.CoM, axis = -v.ReferenceTransform.right;
                    fan = 0;
                    fanM = 0;
                    foreach (ModuleControlSurface b in allBlades)
                    {
                        Vector3 force = b.liftForce + b.dragForce;
                        fan += Vector3.Dot(force, up);
                        fanM += Vector3.Dot(Vector3.Cross(b.part.transform.position - com, force), axis);
                    }
                    jet = 0;
                    jetM = 0;
                    foreach (ModuleEngines e in jets)
                        foreach (Transform t in e.thrustTransforms)
                        {
                            Vector3 force = -t.forward * (e.finalThrust / e.thrustTransforms.Count);
                            jet += Vector3.Dot(force, up);
                            jetM += Vector3.Dot(Vector3.Cross(t.position - com, force), axis);
                        }
                    double gain = v.radarAltitude - alt0;
                    maxGain = Math.Max(maxGain, gain);
                    float pitch = Pitch(v);
                    float torque = rotors.Average(r => r.servoMotorLimit);
                    maxTorque = Mathf.Max(maxTorque, torque);
                    shieldedNow = shielded();
                    if (Time.time - t0 >= nextRow)
                    {
                        nextRow += 0.25f;
                        csv.AppendLine(string.Join(",", new object[]
                        {
                            F(Time.time - t0), F(throttle), F(torque), F(rotors.Average(r => Mathf.Abs(Rpm(r)))), shieldedNow, F(gain), v.Landed,
                            F(pitch), F(v.verticalSpeed), F(fan), F(jet), F(weight), F(fanM), F(jetM),
                        }));
                    }
                    if (Mathf.Abs(Mathf.DeltaAngle(pitch, pitch0)) > 30)
                    {
                        end = $"pitched {pitch - pitch0:F0} deg";
                        break;
                    }
                    if (maxGain > 3 && !v.Landed)
                    {
                        end = "lifted off";
                        break;
                    }
                }

                float pitchOff = Mathf.DeltaAngle(pitch0, Pitch(v));
                Ctrl.SetThrottle(0f);
                System.IO.File.WriteAllText(System.IO.Path.Combine(ctx.ResultsDir, "hover.csv"), csv.ToString());
                ctx.Record("end", $"{end} at {Time.time - t0:F1} s, throttle {throttle:P0}: {maxGain:F2} m up, pitch {pitchOff:F1} deg from {pitch0:F1}");
                ctx.Record("lift", $"fan {fan:F1} kN + jets {jet:F1} kN up = {fan + jet:F1} kN, weight {weight:F1}");
                ctx.Record("pitchMoment", $"fan {fanM:F0} kNm, jets {jetM:F0} kNm (nose up +)");
                ctx.Record("rotors", $"torque limit {rotors.Average(r => r.servoMotorLimit):F0} % (max {maxTorque:F0}), " +
                                     $"{rotors.Average(r => Mathf.Abs(Rpm(r))):F0} rpm, {shieldedNow} of {allBlades.Count} blades shielded");
                ctx.Record("jets", string.Join(", ", jets.Where(e => e != null).Select(e => $"{e.finalThrust:F1} kN of {e.maxThrust:F0}")));
                yield return Snap.Shot(ctx, "end");
                Assert.True(maxTorque > 0, "the Thrust Controller gives the rotors torque with the throttle");
                Assert.True(end == "lifted off", $"the craft lifts off ({end}): fan {fan:F1} + jets {jet:F1} kN against {weight:F1} kN");
                Assert.Equal(0, shieldedNow, "the fan's blades shielded at lift-off");
                Assert.True(Mathf.Abs(pitchOff) < 10, $"the craft lifts off near level (pitch {pitchOff:F1} deg from on the runway)");
            }
            finally
            {
                Far.SetModelOption(buried.Name, was);
                Ctrl.SetThrottle(0f);
                CheatOptions.InfiniteElectricity = power;
                CheatOptions.InfinitePropellant = fuel;
                if (FlightGlobals.ActiveVessel is Vessel av)
                    foreach (Expansions.Serenity.ModuleRoboticController c in av.parts.SelectMany(
                                 p => p.Modules.OfType<Expansions.Serenity.ModuleRoboticController>()))
                        if (c.Fields.GetValue("displayName") as string == "Thrust Controller")
                            c.controllerEnabled = true;
            }
        }

        // the nose's pitch above the horizon
        private static float Pitch(Vessel v) => 90 - Vector3.Angle(v.ReferenceTransform.up, FlightGlobals.getUpAxis(v.mainBody, v.CoMD));

        private static string F(double x) => x.ToString("F3", System.Globalization.CultureInfo.InvariantCulture);

        // the fan's top doors' and louvres' servos (the craft has 12 more of the same part)
        private static readonly HashSet<uint> FanDoorIds = new HashSet<uint>
        {
            4293709394, 4294012958, 4289515170, 4288831662, 4289514924, 4288831478,
        };

        // the fan's doors' and louvres' servos (on the tube, and the inner louvres on the outer ones), by angle open
        private static Dictionary<Expansions.Serenity.ModuleRoboticRotationServo, float> FanDoors(Vessel v)
        {
            var doors = new Dictionary<Expansions.Serenity.ModuleRoboticRotationServo, float>();
            foreach (Part p in v.parts.Where(p => p.partInfo.name == "rotoServo.00" && FanDoorIds.Contains(p.craftID)))
            {
                var s = p.FindModuleImplementing<Expansions.Serenity.ModuleRoboticRotationServo>();
                if (p.parent?.partInfo.name == "rotoServo.00")
                    doors[s] = 177;
                else if (p.parent?.FindModuleImplementing<Expansions.Serenity.ModuleRoboticRotationServo>() == null &&
                         p.children.Any(c => c.partInfo.name == "rotoServo.00"))
                    doors[s] = -137;
                else if (p.children.Any(c => c.partInfo.name == "proceduralStructural"))
                    doors[s] = -90;
            }

            return doors;
        }

        // servos sent to their angles
        // the nacelles' servos' speed in the hover pose test (deg/s; the parts allow 1 to 180)
        private const float NacelleServoSpeed = 30;

        // a servo's speed (deg/s), as set from its part's window
        private static void SetTraverseVelocity(Expansions.Serenity.BaseServo s, float degPerSec)
        {
            s.Fields["traverseVelocity"].SetValue(degPerSec, s);
            s.GetType().GetMethod("ModifyTraverseLimits", BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic)
             ?.Invoke(s, new object[] { null });
        }

        private static void MoveServos(Dictionary<Expansions.Serenity.ModuleRoboticRotationServo, float> angles)
        {
            foreach (KeyValuePair<Expansions.Serenity.ModuleRoboticRotationServo, float> d in angles)
            {
                d.Key.servoIsLocked = false;
                d.Key.servoMotorIsEngaged = true;
                d.Key.targetAngle = d.Value;
            }
        }

        // the rotors driven directly: the KAL Thrust Controller (the throttle as the rotors' torque) switched off, their
        // own brakes released to spin (their brake action is in no action group on this craft). The wheels braked by
        // their own action (in Custom06 on this craft, as on the Halcyon, not Brakes): the fan's thrust rolled the craft
        // off the runway, and on the grass its blades windmilled
        private static void SpinRotors(Vessel v, List<Expansions.Serenity.ModuleRoboticServoRotor> rotors, float rpm)
        {
            ThrustController(v).controllerEnabled = false;
            foreach (Expansions.Serenity.ModuleRoboticServoRotor r in rotors)
            {
                if (rpm > 0)
                    r.BrakeAction(new KSPActionParam(KSPActionGroup.Brakes, KSPActionType.Deactivate));
                r.servoIsLocked = false;
                r.servoMotorIsEngaged = true;
                r.servoMotorLimit = rpm > 0 ? 100 : 0;
                r.rpmLimit = rpm;
                r.OnModifyServo(); // the drive's torque and speed, as a change from the part's window or a controller sets them
            }

            foreach (ModuleWheels.ModuleWheelBrakes b in v.parts.SelectMany(p => p.Modules.OfType<ModuleWheels.ModuleWheelBrakes>()))
                b.BrakeAction(new KSPActionParam(KSPActionGroup.Brakes, KSPActionType.Activate));
        }

        // the KAL controller that turns the throttle into the lift fan's torque
        private static Expansions.Serenity.ModuleRoboticController ThrustController(Vessel v) =>
            v.parts.SelectMany(p => p.Modules.OfType<Expansions.Serenity.ModuleRoboticController>())
             .Single(m => m.Fields.GetValue("displayName") as string == "Thrust Controller");

        private static float Rpm(Expansions.Serenity.ModuleRoboticServoRotor r) => (float)Get(r, "transformRateOfMotion");




        // the craft's distance along the ground (m) from where it stood at lat0, lon0
        private static double Drift(Vessel v, double lat0, double lon0)
        {
            double r = v.mainBody.Radius + v.altitude;
            double north = (v.latitude - lat0) * Mathf.Deg2Rad * r;
            double dLon = (v.longitude - lon0 + 540) % 360 - 180; // in doubles: a float longitude is a metre coarse
            double east = dLon * Mathf.Deg2Rad * r * Math.Cos(lat0 * Mathf.Deg2Rad);
            return Math.Sqrt(north * north + east * east);
        }

        // a rotor's drive and brake, for a rotor that does not stop
        private static string RotorState(Expansions.Serenity.ModuleRoboticServoRotor r) =>
            $"rotor {r.part.persistentId}: {Rpm(r):F1} rpm (currentRPM {r.currentRPM:F1}), braking {Get(r, "brakingMode")} " +
            $"(servoIsBraking {Get(r, "servoIsBraking")}, {r.brakePercentage:F0} % of {r.brakeTorque:F1}, torque {Get(r, "brakingTorque")}), " +
            $"motor engaged {r.servoMotorIsEngaged} at {r.servoMotorLimit:F0} %, rpmLimit {r.rpmLimit:F0}, locked {r.servoIsLocked}";

        // the fan's thrust up (kN) by rotor: its blades' stock lift and drag along the local vertical
        private static double[] FanThrust(Vessel v, List<Expansions.Serenity.ModuleRoboticServoRotor> rotors,
                                          Dictionary<Expansions.Serenity.ModuleRoboticServoRotor, List<ModuleControlSurface>> blades)
        {
            Vector3 up = FlightGlobals.getUpAxis(v.mainBody, v.CoMD);
            return rotors.Select(r => (double)blades[r].Sum(b => Vector3.Dot(b.liftForce + b.dragForce, up))).ToArray();
        }

        // the fan's thrust averaged over 50 physics steps, into sum
        private static IEnumerator Average(Vessel v, List<Expansions.Serenity.ModuleRoboticServoRotor> rotors,
                                           Dictionary<Expansions.Serenity.ModuleRoboticServoRotor, List<ModuleControlSurface>> blades,
                                           double[] sum)
        {
            const int steps = 50;
            sum[0] = sum[1] = 0;
            var step = new WaitForFixedUpdate();
            for (int i = 0; i < steps; i++)
            {
                yield return step;
                double[] t = FanThrust(v, rotors, blades);
                sum[0] += t[0] / steps;
                sum[1] += t[1] / steps;
            }
        }

        /// <summary>The flying vessel voxelized again (an option's change asks for it), then the main thread's results</summary>
        private static IEnumerator FlightVoxels(Vessel v, string what)
        {
            FARVesselAero va = v.GetComponent<FARVesselAero>();
            yield return Wait.Until(() => va.VehicleAero != null && !va.VehicleAero.Voxelizing && va.HasValidVoxelizationCurrently(), 120,
                                    $"the craft voxelized ({what})", shot: false);
            yield return Wait.Seconds(1);
        }

        // the wing area the editor's sim takes its coefficients over
        private static double RefArea() =>
            EditorLogic.SortedShipList.Select(p => p.FindModuleImplementing<FARWingAerodynamicModel>())
                       .Where(w => w != null && InstantConditionSim.Counts(w)).Sum(w => w.S);

        // the delta wings on the G-32W hinges
        private static List<FARWingAerodynamicModel> MidWingDeltas() =>
            EditorLogic.fetch.ship.parts.Where(p => p.partInfo.name == "delta.small" && p.parent != null &&
                                                    p.parent.partInfo.name == "hinge.04")
                       .Select(p => p.FindModuleImplementing<FARWingAerodynamicModel>()).ToList();

        // the less exposed face's area the shielding uses, and that of the voxels the panel owns
        private static double ShieldExposure(FARWingAerodynamicModel w) => (double)Get(w, "NUFAR_shieldExposedFactor");
        private static double OwnExposure(FARWingAerodynamicModel w) => (double)Get(w, "NUFAR_areaExposedFactor");

        /// <summary>The craft voxelized again after an option's change: the voxelization done, then 5 s for the wings</summary>
        private static IEnumerator Revoxelize(string what)
        {
            VehicleAerodynamics v = Far.EditorVehicle;
            EditorGUI.RequestUpdateVoxel();
            yield return Wait.Until(() => !Far.Editor.VoxelizationUpdateQueued, 60, $"voxelize queued ({what})", shot: false);
            yield return Wait.Until(() => !v.Voxelizing, 300, $"voxelization ({what})", shot: false);
            yield return Far.WaitForEditorVoxels(300);
            yield return Wait.Seconds(5);
        }
    }
}
