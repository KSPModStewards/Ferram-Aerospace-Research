using System;
using System.Collections;
using System.Linq;
using KspTest;
using UnityEngine;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// Builds the Mk3 stack of the Orbiter's Mk3 build (crafts/Orbiter Mk3 Stack.craft, scratch mk3_stack.py): each part's
    /// bounds in the editor unscaled, then every part TweakScaled to the param "scale" (m, the Mk3's 3.75 by default)
    /// root first, the bounds again, and the craft saved to the param "out" (the save's Ships/SPH by default).
    /// </summary>
    public static class OrbiterMk3Probe
    {
        [UITest(Kind = "Measure", Explicit = true, Requires = "Scale", Mods = RealAircraftTests.Mods + ";TweakScaleRescaled", StartsAt = StartState.Sph,
                Craft = "Orbiter Mk3 Stack", CraftDir = "SPH", TimeoutSec = 900)]
        public static IEnumerator OrbiterMk3_BuildStack(TestContext ctx)
        {
            yield return Far.WaitForEditorVoxels();
            yield return Far.Settled("the Mk3 stack");
            float scale = float.Parse(ctx.Param("scale", "3.75"), System.Globalization.CultureInfo.InvariantCulture);
            Record(ctx, "unscaled");
            foreach (Part p in EditorLogic.fetch.ship.parts.ToList())
            {
                PartModule ts = p.Modules.Contains("TweakScale") ? p.Modules["TweakScale"] : null;
                Assert.NotNull(ts, $"TweakScale on {p.partInfo.name}");
                float unit = (float)Reflect.Get(ts, "guiDefaultScale");
                ctx.Record("tweakscale " + p.partInfo.name, $"default {unit}, free {Reflect.Get(ts, "isFreeScale")}");
                yield return InteropTests.SetTweakScale(p, ts, scale / unit);
                yield return Wait.Frames(5);
            }
            yield return Wait.Frames(10);
            yield return Far.WaitForEditorVoxels();
            Record(ctx, "scaled");
            string path = ctx.Param("out", System.IO.Path.Combine(ctx.SaveDir, "Ships", "SPH", "Orbiter Mk3 Stack Scaled.craft"));
            EditorLogic.fetch.ship.shipName = "Orbiter Mk3 Stack Scaled";
            EditorLogic.fetch.ship.SaveShip().Save(path);
            ctx.Record("saved", path);
        }

        private static void Record(TestContext ctx, string tag)
        {
            foreach (Part p in EditorLogic.fetch.ship.parts)
            {
                Bounds b = default;
                bool any = false;
                foreach (Renderer r in p.GetComponentsInChildren<Renderer>())
                {
                    if (!r.enabled || !(r is MeshRenderer || r is SkinnedMeshRenderer) || r.GetComponentInParent<Part>() != p)
                        continue;
                    if (!any) b = r.bounds;
                    else b.Encapsulate(r.bounds);
                    any = true;
                }
                PartModule ts = p.Modules.Contains("TweakScale") ? p.Modules["TweakScale"] : null;
                string f = ts == null ? "-" : $"{Reflect.Get(ts, "currentScaleFactor")}";
                ctx.Record($"{tag} {p.partInfo.name}",
                           $"pos {p.transform.position.ToString("F4")}, bounds min {b.min.ToString("F4")} max {b.max.ToString("F4")}, " +
                           $"size {b.size.ToString("F4")}, scale {f}, mass {p.mass:F3} t, resources " +
                           string.Join(" ", p.Resources.Cast<PartResource>().Select(x => $"{x.resourceName} {x.maxAmount:F0}")));
            }
            Vector3 root = EditorLogic.RootPart.transform.position;
            ctx.Record($"{tag} root", $"root at {root.ToString("F4")}");
        }
    }
}
