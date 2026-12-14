using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using ferram4;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using KspTest;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// The high-lift 737's wing as FAR links it: each wing part's neighbours ahead and behind (FARWingInteraction's lists,
    /// with their influence), then at each flap setting and two angles each surface's lift and what it took from the
    /// parts ahead (effective upstream chord, area, angle, influence, covered span). Explicit: an investigation.
    /// </summary>
    public static class HighLiftProbe
    {
        private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        private const BindingFlags All = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic;

        private static object Get(object o, string member)
        {
            for (Type t = o?.GetType(); t != null; t = t.BaseType)
            {
                FieldInfo f = t.GetField(member, All | BindingFlags.DeclaredOnly);
                if (f != null)
                    return f.GetValue(o);
                PropertyInfo pr = t.GetProperty(member, All | BindingFlags.DeclaredOnly);
                if (pr != null)
                    return pr.GetValue(o, null);
            }
            return null;
        }

        private static double Num(object o, string member)
        {
            object v = Get(o, member);
            return v == null ? double.NaN : Convert.ToDouble(v, Inv);
        }

        private static string F(double v) => v.ToString("G4", Inv);

        private static string Tag(FARWingAerodynamicModel w)
        {
            string kind = w.part.partInfo.name.Split('.').Last();
            UnityEngine.Vector3 p = EditorLogic.RootPart.transform.InverseTransformPoint(w.part.transform.position);
            string role = w is FARControllableSurface c ? (c.isFlap ? "flap" : c.isSpoiler ? "spoiler" : "ctrl") : "panel";
            return string.Format(Inv, "{0}#{1}({2} x{3:F1})", kind, w.part.craftID % 100000, role, p.x);
        }

        private static string List(object wi, string list, string influence)
        {
            var ws = Get(wi, list) as List<FARWingAerodynamicModel>;
            var inf = Get(wi, influence) as List<double>;
            if (ws == null || ws.Count == 0)
                return "-";
            return string.Join(" ", ws.Select((w, i) => (w ? Tag(w) : "null") + "=" + (inf != null && i < inf.Count ? F(inf[i]) : "?")));
        }

        /// <summary>
        /// Pictures of the high-lift 737's right wing (param crafts: craft names in Ships/SPH, "+" between; the HL craft by
        /// default): the plan view, then the wing's panels and surfaces close up from above, behind, below and two
        /// quarters.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Sph,
                Craft = RealAircraftTests.B737HighLift, CraftDir = "SPH", TimeoutSec = 900)]
        public static IEnumerator HighLift_WingShots(TestContext ctx)
        {
            const string rightWing = "TypeA_4100000002+TypeA_4100000004+TypeA_4173780001+TypeB_4173780005+TypeB_4293011896+TypeB_4293010342+" +
                                     "TypeB_4173780003+TypeB_4173780007";
            string[] crafts = ctx.ParamList("crafts", RealAircraftTests.B737HighLift);
            for (int c = 0; c < crafts.Length; c++)
            {
                string tag = "c" + c;
                if (c > 0)
                    yield return Nav.LoadCraft(ctx, ctx.CraftPath(crafts[c], "SPH"));
                yield return Far.WaitForEditorVoxels(300);
                yield return Wait.Seconds(3);
                ctx.Step(crafts[c]);
                // the main gear against the inboard flap: each mesh's extent in the flap's frame (x out along the hinge,
                // y forward of it, z the panel's normal), from its renderer bounds' corners
                Part flap = EditorLogic.fetch.ship.parts.FirstOrDefault(p => p.craftID == 4173780005u);
                if (flap != null)
                {
                    var sb = new StringBuilder();
                    foreach (Part g in EditorLogic.fetch.ship.parts.Where(p => p.partInfo.name == "KF-ALG-Medium" &&
                                                                         flap.transform.InverseTransformPoint(p.transform.position).x > -5))
                        foreach (UnityEngine.Renderer r in g.GetComponentsInChildren<UnityEngine.Renderer>().Where(r => r.enabled))
                        {
                            UnityEngine.Bounds bb = r.bounds;
                            var lo = new UnityEngine.Vector3(float.MaxValue, float.MaxValue, float.MaxValue);
                            UnityEngine.Vector3 hi = -lo;
                            for (int k = 0; k < 8; k++)
                            {
                                UnityEngine.Vector3 corner = bb.center + UnityEngine.Vector3.Scale(bb.extents,
                                    new UnityEngine.Vector3((k & 1) == 0 ? -1 : 1, (k & 2) == 0 ? -1 : 1, (k & 4) == 0 ? -1 : 1));
                                UnityEngine.Vector3 l = flap.transform.InverseTransformPoint(corner);
                                lo = UnityEngine.Vector3.Min(lo, l);
                                hi = UnityEngine.Vector3.Max(hi, l);
                            }
                            sb.AppendLine(string.Format(Inv, "{0} {1}: x {2:F2}..{3:F2}, y {4:F2}..{5:F2}, z {6:F2}..{7:F2}", g.craftID, r.name,
                                                        lo.x, hi.x, lo.y, hi.y, lo.z, hi.z));
                        }
                    File.WriteAllText(Path.Combine(ctx.ResultsDir, tag + "-gear.txt"), sb.ToString());
                }
                yield return EditorShots.Views(ctx, tag, new[] { "plan" }, true);
                foreach (string view in new[] { "top", "rear", "bottom", "quarter", "quarterlow" })
                {
                    var q = new System.Collections.Specialized.NameValueCollection
                    {
                        { "match", rightWing }, { "view", view }, { "scenery", "off" }, { "name", $"{tag}-wing-{view}" }
                    };
                    yield return KspTest.CloseupCommands.Closeup(ctx, q, new Dictionary<string, object>());
                }
            }
        }

        [UITest(Kind = "Measure", Explicit = true, Requires = "AJE", Mods = RealAircraftTests.Mods, StartsAt = StartState.Sph,
                Craft = RealAircraftTests.B737HighLift, CraftDir = "SPH", TimeoutSec = 900)]
        public static IEnumerator HighLift_WingLinks(TestContext ctx)
        {
            yield return Far.WaitForEditorVoxels(300);
            yield return Far.Settled("the high-lift 737");
            var wings = ((List<FARWingAerodynamicModel>)Get(Far.EditorSim, "_wingAerodynamicModel")).Where(w => w && w.part).ToList();
            // the right wing and the tail, ordered along the span
            var right = wings.Where(w => EditorLogic.RootPart.transform.InverseTransformPoint(w.part.transform.position).x > -0.01)
                             .OrderBy(w => EditorLogic.RootPart.transform.InverseTransformPoint(w.part.transform.position).z).ToList();

            var links = new StringBuilder("part,S,MAC,b_2,shielded,forward,backward,left,right\n");
            foreach (FARWingAerodynamicModel w in right)
            {
                object wi = Get(w, "wingInteraction");
                links.Append(string.Join(",", Tag(w), F(w.S), F(w.MAC_actual), F(w.b_2_actual), w.isShielded ? 1 : 0,
                                         List(wi, "nearbyWingModulesForwardList", "nearbyWingModulesForwardInfluence"),
                                         List(wi, "nearbyWingModulesBackwardList", "nearbyWingModulesBackwardInfluence"),
                                         List(wi, "nearbyWingModulesLeftwardList", "nearbyWingModulesLeftwardInfluence"),
                                         List(wi, "nearbyWingModulesRightwardList", "nearbyWingModulesRightwardInfluence"))).Append('\n');
            }
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "hl-links.csv"), links.ToString());

            // ExposureSmallSrfAlongSpan's forward rays, replayed: 5 origins along the span from the root chord's middle,
            // 0.7 MAC behind it, cast forward one MAC; every hit
            var rays = new StringBuilder();
            UnityEngine.Transform rootT = EditorLogic.RootPart.transform;
            foreach (FARWingAerodynamicModel w in right.Where(w => w is FARControllableSurface))
            {
                object wi = Get(w, "wingInteraction");
                var mid = (UnityEngine.Vector3)Get(wi, "rootChordMidPt");
                float mac = (float)w.MAC_actual, b2 = (float)w.b_2_actual;
                UnityEngine.Transform pt = w.part.partTransform;
                UnityEngine.Vector3 start = mid - mac * 0.7f * pt.up;
                rays.AppendLine(string.Format(Inv, "{0}: rootChordMidPt {1} (craft), MAC {2:F3}, b_2 {3:F3}, up {4}, right {5}", Tag(w),
                                              rootT.InverseTransformPoint(mid).ToString("F2"), mac, b2,
                                              rootT.InverseTransformDirection(pt.up).ToString("F2"), rootT.InverseTransformDirection(pt.right).ToString("F2")));
                for (int i = 0; i < 5; i++)
                {
                    UnityEngine.Vector3 origin = start + pt.right * (b2 * (i * 0.2f - 0.4f));
                    UnityEngine.RaycastHit[] hits = UnityEngine.Physics.RaycastAll(origin, pt.up, 3 * mac, FARAeroUtil.RaycastMask);
                    rays.AppendLine(string.Format(Inv, "  ray {0} from {1}: {2}", i, rootT.InverseTransformPoint(origin).ToString("F2"),
                                                  hits.Length == 0 ? "no hits" : string.Join("; ", hits.OrderBy(h => h.distance).Select(h =>
                                                  {
                                                      Part p = h.collider ? h.collider.GetComponentInParent<Part>() : null;
                                                      return string.Format(Inv, "{0} at {1:F2} m ({2})", p ? p.partInfo.name.Split('.').Last() + "#" + p.craftID % 100000 : "?",
                                                                           h.distance, h.collider ? h.collider.name : "-");
                                                  }))));
                }
            }
            // the wing panels' colliders: their bounds in the root part's frame, and B9's widths as loaded
            foreach (FARWingAerodynamicModel w in right.Where(w => !(w is FARControllableSurface)))
            {
                PartModule b9 = w.part.Modules.Cast<PartModule>().FirstOrDefault(m => m.moduleName == "WingProcedural");
                rays.AppendLine(string.Format(Inv, "{0}: B9 base width root {1:F3} tip {2:F3}, trailing edge {3:F3} / {4:F3}", Tag(w),
                                              Num(b9, "sharedBaseWidthRoot"), Num(b9, "sharedBaseWidthTip"),
                                              Num(b9, "sharedEdgeWidthTrailingRoot"), Num(b9, "sharedEdgeWidthTrailingTip")));
                foreach (UnityEngine.Collider c in w.part.GetComponentsInChildren<UnityEngine.Collider>())
                    rays.AppendLine(string.Format(Inv, "  collider {0} ({1}, enabled {2}, layer {3}): bounds min {4} max {5}", c.name,
                                                  c.GetType().Name, c.enabled, c.gameObject.layer,
                                                  rootT.InverseTransformPoint(c.bounds.min).ToString("F2"),
                                                  rootT.InverseTransformPoint(c.bounds.max).ToString("F2")));
            }
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "hl-rays.txt"), rays.ToString());

            var forces = new StringBuilder("flaps,alpha,simCl,simCd,part,Cl,ClS,upMAC,upArea,upAoAdeg,upInfluence,coveredB2,coveredArea,flapDefl\n");
            var summary = new StringBuilder();
            foreach (int flaps in new[] { 0, 1, 2, 3 })
                foreach (double alpha in new[] { 0.0, 8.0 })
                {
                    var input = new InstantConditionSimInput(alpha, 0, 0, 0, 0, 0, 0.2, 0, flaps, false);
                    Far.EditorSim.GetClCdCmSteady(input, out InstantConditionSimOutput o, true, true);
                    summary.AppendLine(string.Format(Inv, "flaps {0} alpha {1}: CL {2:F4} CD {3:F4} (wing CL {4:F4}, body CL {5:F4})", flaps, alpha, o.Cl, o.Cd, o.WingCl, o.BodyCl));
                    foreach (FARWingAerodynamicModel w in right)
                    {
                        object sc = Get(w, "_scratch");
                        object wi = Get(w, "wingInteraction");
                        object wsc = Get(wi, "_scratch");
                        double defl = w is FARControllableSurface ? Num(Get(w, "_ctrlScratch"), "AoAdesiredFlap") : 0;
                        forces.Append(string.Join(",", flaps, F(alpha), F(o.Cl), F(o.Cd), Tag(w), F(Num(sc, "Cl")), F(Num(sc, "Cl") * w.S),
                                                  F(Num(wsc, "EffectiveUpstreamMAC")), F(Num(wsc, "EffectiveUpstreamArea")),
                                                  F(Num(wsc, "EffectiveUpstreamAoA") * 180 / Math.PI), F(Num(wsc, "EffectiveUpstreamInfluence")),
                                                  F(Num(wsc, "CoveredUpstreamb_2")), F(Num(wsc, "CoveredUpstreamArea")), F(defl))).Append('\n');
                    }
                }
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "hl-forces.csv"), forces.ToString());
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "hl-summary.txt"), summary.ToString());
            ctx.Step(summary.ToString());
        }
    }
}
