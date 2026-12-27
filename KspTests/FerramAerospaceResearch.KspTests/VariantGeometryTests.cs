using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.FARPartGeometry;
using KspTest;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// Part variants and mesh switches turn meshes' objects on and off (ModulePartVariants' GAMEOBJECTS, B9PartSwitch's
    /// subtypes). FAR's voxel model, and so its drag, lift and the parts' exposed area for heating, is of the meshes shown:
    /// after a switch it is the model FAR builds from the part's meshes read again. A user's RP-1 entry: ReStock's 1.25 m
    /// antenna's other variant and the MG02 magnetometer's inactive subtypes, retracted behind a heat shield, still took
    /// the airstream and overheated.
    /// </summary>
    public static class VariantGeometryTests
    {
        private const string Mainsail = "liquidEngineMainsail.v2";   // variants Full (cowls), Mid, Bare (truss and engine)

        // crafts/: the stock Kerbal X, its launch clamps taken off and its Mainsail the current part (liquidEngine1-2 has
        // no variants); Kerbal X HGA and 88-88, its dish antenna the 1.25 m one and the Communotron 88-88

        /// <summary>
        /// The Kerbal X's Mainsail switched Bare, Full and Bare again as its part menu does (RefreshVariant, then the
        /// editor's undo backup, which fires the ship modified event): each time the voxel model's volume and the drag at
        /// Mach 0.3 are those FAR has with the engine's meshes read again, and the Full engine's cowls are more volume
        /// than the Bare one's truss.
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Vab, Craft = "Kerbal X Unclamped", TimeoutSec = 900)]
        public static IEnumerator Editor_VariantSwitchIsTheVoxelModel(TestContext ctx)
        {
            yield return Far.WaitForEditorVoxels();
            Part engine = EditorLogic.fetch.ship.parts.FirstOrDefault(p => p.partInfo.name == Mainsail);
            Assert.NotNull(engine, "the Kerbal X's Mainsail");
            var variants = engine.FindModuleImplementing<ModulePartVariants>();
            var geometry = engine.FindModuleImplementing<GeometryPartModule>();
            string was = variants.SelectedVariant.Name;
            ctx.Record("saved", was);
            var failures = new List<string>();
            var volume = new Dictionary<string, double>();
            try
            {
                foreach (string name in new[] { "Bare", "Full", "Bare" })
                {
                    ctx.Step($"{name} from the part menu");
                    variants.SetVariant(name);
                    EditorLogic.fetch.SetBackup();
                    yield return Far.Revoxelize($"the {name} Mainsail");
                    double switched = Far.Volume(Far.EditorVehicle), cdSwitched = Far.Instant(0, 0.3).Cd;

                    geometry.RebuildAllMeshData();
                    yield return Far.Revoxelize($"the {name} Mainsail's meshes read again");
                    double rebuilt = Far.Volume(Far.EditorVehicle), cdRebuilt = Far.Instant(0, 0.3).Cd;
                    ctx.Record($"{name}{volume.Count}", $"switched {switched:F3} m3, Cd {cdSwitched:F5}; meshes read again {rebuilt:F3} m3, Cd {cdRebuilt:F5}");
                    volume[name] = rebuilt;
                    if (Math.Abs(switched - rebuilt) > 0.002 * rebuilt)
                        failures.Add($"{name}: voxel volume {switched:F3} m3 after the switch, {rebuilt:F3} with the meshes read again");
                    if (Math.Abs(cdSwitched - cdRebuilt) > 0.002 * cdRebuilt)
                        failures.Add($"{name}: Cd {cdSwitched:F5} after the switch, {cdRebuilt:F5} with the meshes read again");
                }
            }
            finally
            {
                variants.SetVariant(was);
                EditorLogic.fetch.SetBackup();
            }

            Assert.True(volume["Full"] > volume["Bare"] + 0.5, $"the Full Mainsail's cowls are more volume than the Bare one ({volume["Full"]:F3} against {volume["Bare"]:F3} m3)");
            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }

        /// <summary>
        /// The Kerbal X on the pad, its Mainsail as saved: the voxel model is the one FAR builds with the engine's meshes
        /// read again (the variant applied on load before or after FAR first reads them).
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Flight, Craft = "Kerbal X Unclamped", CraftDir = "VAB", TimeoutSec = 900)]
        public static IEnumerator Flight_LoadedVariantIsTheVoxelModel(TestContext ctx)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            FARVesselAero aero = v.GetComponent<FARVesselAero>();
            Part engine = v.parts.FirstOrDefault(p => p.partInfo.name == Mainsail);
            Assert.NotNull(engine, "the Kerbal X's Mainsail");
            ctx.Record("variant", engine.FindModuleImplementing<ModulePartVariants>().SelectedVariant.Name);
            yield return Voxelized(aero, "the Kerbal X on the pad");
            double loaded = Far.Volume(aero.VehicleAero);
            double rebuilt = 0;
            yield return ReadAgain(aero, engine, "the Mainsail", x => rebuilt = x);
            ctx.Record("volume", $"loaded {loaded:F3} m3, the engine's meshes read again {rebuilt:F3} m3");
            Assert.True(Math.Abs(loaded - rebuilt) <= 0.001 * rebuilt,
                        $"the voxel model as loaded is the one with the engine's meshes read again ({loaded:F3} against {rebuilt:F3} m3)");
        }

        /// <summary>
        /// The Kerbal X's dish antenna (Communotron DTS-M1) extended and retracted on the pad: the voxel model follows it
        /// (more volume extended), and is each time the one FAR builds with the antenna's meshes read again: a retracted
        /// antenna is no longer where it was extended.
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Flight, Craft = "Kerbal X Unclamped", CraftDir = "VAB", TimeoutSec = 900)]
        public static IEnumerator Flight_RetractedDishIsTheVoxelModel(TestContext ctx) => Retracted(ctx, "mediumDishAntenna");

        /// <summary>
        /// As Flight_RetractedDishIsTheVoxelModel, the dish the Communotron 88-88, its dish a skinned mesh (as ReStock's
        /// radial 1.25 m antenna's): baked once and then only moved, it kept the pose it was read in, extended or retracted
        /// (FARDebugValues.modelFixes: read again).
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Flight, Craft = "Kerbal X 88-88", CraftDir = "VAB", TimeoutSec = 900)]
        public static IEnumerator Flight_RetractedSkinnedDishIsTheVoxelModel(TestContext ctx) => Retracted(ctx, "commDish");

        /// <summary>
        /// As Flight_RetractedDishIsTheVoxelModel, the part the Magnetometer Boom (a folding boom, as RP-1's MG02 Helium
        /// Magnetometer's): retracted, no boom is left where it was extended.
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Flight, Craft = "Kerbal X Magnetometer", CraftDir = "VAB", TimeoutSec = 900)]
        public static IEnumerator Flight_RetractedBoomIsTheVoxelModel(TestContext ctx) => Retracted(ctx, "Magnetometer", "boom");

        /// <summary>
        /// As Flight_RetractedBoomIsTheVoxelModel, the boom deployed as Kerbalism's experiments deploy theirs (RP-1's MG02
        /// and MG03 among them): the one module naming its animation names it in anim_deploy, and plays it once forward or
        /// back. FAR didn't look at anim_deploy, and the boom never moved in the voxels (FARDebugValues.modelFixes: it does).
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Flight, Craft = "Kerbal X Magnetometer", CraftDir = "VAB", TimeoutSec = 900)]
        public static IEnumerator Flight_KerbalismBoomIsTheVoxelModel(TestContext ctx)
        {
            const string animation = "Deploy";
            Part part = FlightGlobals.ActiveVessel.parts.FirstOrDefault(p => p.partInfo.name == "Magnetometer");
            Assert.NotNull(part, "the Kerbal X's Magnetometer Boom");
            part.RemoveModule(part.FindModuleImplementing<ModuleDeployablePart>());
            var experiment = (AnimDeployExperiment)part.AddModule(nameof(AnimDeployExperiment), true);
            experiment.anim_deploy = animation;
            // FAR finds a part's animations as it starts: again, the stock module gone
            Reflect.Call(part.FindModuleImplementing<GeometryPartModule>(), "GetAnimations");
            UnityEngine.Animation anim = part.FindModelAnimators(animation)[0];
            bool deployed = false;
            return Retracted(ctx, part, "boom", extend =>
            {
                if (extend == deployed)
                    return Wait.Frames(1);
                deployed = extend;
                return KerbalismPlay(anim, animation, extend);
            });
        }

        // as Kerbalism's Animator.Play: from the start (or the end), once
        private static IEnumerator KerbalismPlay(UnityEngine.Animation anim, string name, bool forward)
        {
            UnityEngine.AnimationState state = anim[name];
            state.normalizedTime = forward ? 0f : 1f;
            state.speed = forward ? 1f : -1f;
            state.wrapMode = UnityEngine.WrapMode.Once;
            anim.Play(name);
            yield return Wait.Until(() => !anim.IsPlaying(name), 60, $"the boom's {name} played", shot: false);
        }

        private static IEnumerator Retracted(TestContext ctx, string partName, string what = "dish")
        {
            Part part = FlightGlobals.ActiveVessel.parts.FirstOrDefault(p => p.partInfo.name == partName);
            Assert.NotNull(part, $"the Kerbal X's {what} ({partName})");
            var deploy = part.FindModuleImplementing<ModuleDeployablePart>();
            return Retracted(ctx, part, what, extend =>
            {
                if (extend)
                    deploy.Extend();
                else if (deploy.deployState != ModuleDeployablePart.DeployState.RETRACTED)
                    deploy.Retract();
                ModuleDeployablePart.DeployState want = extend ? ModuleDeployablePart.DeployState.EXTENDED : ModuleDeployablePart.DeployState.RETRACTED;
                return Wait.Until(() => deploy.deployState == want, 60, $"the {what} {(extend ? "extended" : "retracted")}", shot: false);
            });
        }

        /// <summary>
        /// The part retracted, extended and retracted again (move): each time the voxel model (the vessel's volume, the
        /// part's projected area, which its drag and its heating's exposed area come from) is the one FAR builds with the
        /// part's meshes read again, and extended the part is more area.
        /// </summary>
        private static IEnumerator Retracted(TestContext ctx, Part part, string what, Func<bool, IEnumerator> move)
        {
            FARVesselAero aero = part.vessel.GetComponent<FARVesselAero>();
            FARAeroPartModule partAero = part.FindModuleImplementing<FARAeroPartModule>();
            yield return Voxelized(aero, "the Kerbal X on the pad");
            var failures = new List<string>();
            var areas = new Dictionary<string, double>();
            int step = 0;
            foreach (bool extend in new[] { false, true, false })
            {
                string name = extend ? "extended" : "retracted";
                ctx.Step($"The {what} {name}");
                yield return move(extend);
                // FAR looks at the animations every 30 physics steps, and once more after one stops; then its voxelization
                yield return Wait.Seconds(3);
                yield return Voxelized(aero, $"the Kerbal X, its {what} {name}");
                double now = Far.Volume(aero.VehicleAero), area = partAero.ProjectedAreas.totalArea, rebuilt = 0;
                yield return ReadAgain(aero, part, $"the {name} {what}", x => rebuilt = x);
                double areaRebuilt = partAero.ProjectedAreas.totalArea;
                ctx.Record($"{name}{step++}", $"{now:F3} m3, {what} {area:F4} m2; the {what}'s meshes read again {rebuilt:F3} m3, {areaRebuilt:F4} m2");
                if (Math.Abs(now - rebuilt) > 0.001 * rebuilt)
                    failures.Add($"{name}: voxel volume {now:F3} m3, {rebuilt:F3} with the {what}'s meshes read again");
                // (the area after a move: as loaded, before any, a part's area is off its meshes read again by up to a tenth,
                // the Magnetometer Boom's, the volume not)
                if (step > 1 && Math.Abs(area - areaRebuilt) > 0.02 * areaRebuilt + 0.002)
                    failures.Add($"{name}: the {what}'s projected area {area:F4} m2, {areaRebuilt:F4} with its meshes read again");
                if (!areas.ContainsKey(name))
                    areas[name] = areaRebuilt;
            }

            Assert.True(areas["extended"] > 1.05 * areas["retracted"], $"the extended {what} is more area ({areas["extended"]:F4} against {areas["retracted"]:F4} m2)");
            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }

        /// <summary>
        /// ReStock's 1.25 m antenna (the stock HighGainAntenna, its dish Axial or Radial: two meshes, one shown) on the
        /// Kerbal X in place of its dish. Each variant set in the VAB and launched: in the VAB, as loaded on the pad, and
        /// extended and retracted there, the voxel model is the one FAR builds with the antenna's meshes read again.
        /// </summary>
        // (explicit: ReStock is a large download for a CI instance; Flight_RetractedSkinnedDishIsTheVoxelModel is the stock case)
        [UITest(Kind = "Check", Explicit = true, Mods = "ReStock", StartsAt = StartState.Vab, Craft = "Kerbal X HGA", TimeoutSec = 1800)]
        public static IEnumerator ReStock_AntennaVariantsAreTheVoxelModel(TestContext ctx)
        {
            var failures = new List<string>();
            void Check(string what, double now, double rebuilt)
            {
                ctx.Record(what, $"{now:F3} m3, the antenna's meshes read again {rebuilt:F3} m3");
                if (Math.Abs(now - rebuilt) > 0.001 * rebuilt)
                    failures.Add($"{what}: voxel volume {now:F3} m3, {rebuilt:F3} with the antenna's meshes read again");
            }

            foreach (string variant in new[] { "Axial", "Radial" })
            {
                ctx.Step($"{variant} in the VAB");
                if (!HighLogic.LoadedSceneIsEditor)
                    yield return Nav.RevertToEditor(ctx);
                yield return Far.WaitForEditorVoxels();
                Part antenna = EditorLogic.fetch.ship.parts.FirstOrDefault(p => p.partInfo.name == "HighGainAntenna");
                Assert.NotNull(antenna, "the 1.25 m antenna");
                var variants = antenna.FindModuleImplementing<ModulePartVariants>();
                Assert.NotNull(variants, "ReStock's variants on the 1.25 m antenna");
                variants.SetVariant(variant);
                EditorLogic.fetch.SetBackup();
                yield return Far.Revoxelize($"the {variant} antenna");
                double editor = Far.Volume(Far.EditorVehicle);
                antenna.FindModuleImplementing<GeometryPartModule>().RebuildAllMeshData();
                yield return Far.Revoxelize($"the {variant} antenna's meshes read again");
                Check($"{variant}Vab", editor, Far.Volume(Far.EditorVehicle));

                ctx.Step($"{variant} on the pad");
                yield return Nav.Launch(ctx);
                Vessel v = FlightGlobals.ActiveVessel;
                FARVesselAero aero = v.GetComponent<FARVesselAero>();
                antenna = v.parts.FirstOrDefault(p => p.partInfo.name == "HighGainAntenna");
                Assert.NotNull(antenna, "the 1.25 m antenna on the pad");
                Assert.Equal(variant, antenna.FindModuleImplementing<ModulePartVariants>().SelectedVariant.Name, "the variant launched");
                var deploy = antenna.FindModuleImplementing<ModuleDeployableAntenna>();
                ctx.Record($"{variant}Skinned", string.Join(", ", antenna.FindModelComponents<UnityEngine.SkinnedMeshRenderer>()
                                                                        .Where(r => r.gameObject.activeInHierarchy).Select(r => r.name)));
                yield return Voxelized(aero, "the Kerbal X on the pad");
                double now = Far.Volume(aero.VehicleAero), rebuilt = 0;
                yield return ReadAgain(aero, antenna, "the antenna", x => rebuilt = x);
                Check($"{variant}Loaded", now, rebuilt);
                double retracted = rebuilt;
                foreach (bool extend in new[] { true, false })
                {
                    string name = extend ? "extended" : "retracted";
                    if (extend)
                        deploy.Extend();
                    else
                        deploy.Retract();
                    ModuleDeployablePart.DeployState want = extend ? ModuleDeployablePart.DeployState.EXTENDED : ModuleDeployablePart.DeployState.RETRACTED;
                    yield return Wait.Until(() => deploy.deployState == want, 60, $"the antenna {name}", shot: false);
                    yield return Wait.Seconds(3);
                    yield return Voxelized(aero, $"the Kerbal X, its antenna {name}");
                    now = Far.Volume(aero.VehicleAero);
                    yield return ReadAgain(aero, antenna, $"the {name} antenna", x => rebuilt = x);
                    Check($"{variant}{(extend ? "Extended" : "Retracted")}", now, rebuilt);
                    if (extend)
                        ctx.Record($"{variant}Deployed", $"{rebuilt - retracted:F3} m3 more extended");
                }
            }

            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }

        private static IEnumerator ReadAgain(FARVesselAero aero, Part p, string what, Action<double> got)
        {
            p.FindModuleImplementing<GeometryPartModule>().RebuildAllMeshData();
            aero.RequestUpdateVoxel(false);
            yield return Wait.Frames(5);
            yield return Voxelized(aero, $"{what}'s meshes read again");
            got(Far.Volume(aero.VehicleAero));
        }

        private static IEnumerator Voxelized(FARVesselAero aero, string what)
        {
            yield return Wait.Seconds(1);
            yield return Wait.Until(() => !Refl.Get<bool>(aero, "_updateQueued") && aero.VehicleAero != null && !aero.VehicleAero.Voxelizing &&
                                          aero.VehicleAero.GetCrossSectionAreas()?.Length > 0, 120, what, shot: false);
            yield return Wait.Frames(5);
        }
    }

    /// <summary>A Kerbalism experiment's deploy animation, for VariantGeometryTests.Flight_KerbalismBoomIsTheVoxelModel</summary>
    public class AnimDeployExperiment : PartModule
    {
        [KSPField]
        public string anim_deploy = string.Empty;
    }
}
