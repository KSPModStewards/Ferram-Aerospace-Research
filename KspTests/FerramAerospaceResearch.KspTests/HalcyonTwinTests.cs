using System.Collections;
using System.Collections.Generic;
using System.Linq;
using ferram4;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.FARGUI.FAREditorGUI;
using KspTest;
using static FerramAerospaceResearch.KspTests.Refl;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// Issue 203's YMRV-19A Halcyon, its DLC parts (Breaking Ground's hinges, servos, rotors, propellers and grip pads,
    /// Making History's panels and tube) made ProceduralParts structural parts of their models' boxes (the craft's
    /// "Stock" twin). Its mid-wing deltas lie under a G-32W hinge, whose stand-in shares their voxels; its canards sit
    /// beside the main wing's leading-edge strips.
    /// </summary>
    public static class HalcyonTwinTests
    {
        private const string Twin = "YMRV-19A Halcyon Stock";

        /// <summary>
        /// The mid-wing deltas (the delta wings on the hinge stand-ins) are not shielded by the plate on them: with
        /// FARDebugValues.wingSharedVoxels the faces of the voxels they share with it count, and most of their exposure
        /// is those; without, only the voxels they own, under a fifth of it. Switched back on, the same again: a
        /// voxelization's exposure, not the last one's.
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Sph, Craft = Twin, CraftDir = "SPH", TimeoutSec = 900)]
        public static IEnumerator Halcyon_PanelsUnderPartsOnThemLift(TestContext ctx)
        {
            yield return Far.WaitForEditorVoxels(300);
            yield return Far.Settled("the Halcyon twin");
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
                Assert.Equal(4, deltas.Count, "the mid-wing deltas on the hinge stand-ins");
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
        public static IEnumerator Halcyon_CanardsAreNotOnTheWing(TestContext ctx)
        {
            yield return Far.WaitForEditorVoxels(300);
            yield return Far.Settled("the Halcyon twin");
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

        // the delta wings whose parent is a ProceduralParts stand-in (the G-32W hinges)
        private static List<FARWingAerodynamicModel> MidWingDeltas() =>
            EditorLogic.fetch.ship.parts.Where(p => p.partInfo.name == "delta.small" && p.parent != null &&
                                                    p.parent.partInfo.name == "proceduralStructural")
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
