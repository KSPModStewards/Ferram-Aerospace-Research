using System;
using System.Collections;
using System.Linq;
using System.Reflection;
using FerramAerospaceResearch;
using FerramAerospaceResearch;
using KspTest;
using UnityEngine;
using Object = UnityEngine.Object;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// What an RP-1 install offers for a Saturn V of RO parts: the loaded parts whose name or title matches the param
    /// "match" ('|' between, case-insensitive), each with its modules, bulkhead profiles, attach nodes and resources; for
    /// the parts named in "dump" ('|' between), every module's KSPFields with their values and, for ROTanks' modules,
    /// the shape options (cores, noses, mounts) its definitions list.
    /// </summary>
    public static class SaturnRoProbe
    {
        /// <summary>
        /// The RO Saturn V's F-1s on the pad, lit with the infinite propellant cheat (as RealSaturnVRo_Ascent): each
        /// engine's state (ignited, flameout, status, throttles, thrust, propellants) at once and after 1 and 3 s.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = "RP-1", Mods = RealAircraftTests.RoMods, StartsAt = StartState.Flight,
                Craft = RealAircraftTests.SaturnVRo, CraftDir = "VAB", LaunchSite = "LaunchPad", TimeoutSec = 900)]
        public static IEnumerator SaturnRo_Engines(TestContext ctx)
        {
            bool saved = CheatOptions.InfinitePropellant;
            CheatOptions.InfinitePropellant = ctx.ParamBool("infinite", true);
            try
            {
                yield return Wait.Seconds(3);
                Vessel v = FlightGlobals.ActiveVessel;
                var engines = v.parts.Where(p => p.partInfo.name == "ROE-F1").SelectMany(p => p.Modules.OfType<ModuleEngines>()).ToList();
                foreach (ModuleEngines e in engines)
                {
                    if (!e.EngineIgnited) e.Activate();
                    if (ctx.ParamBool("instant", true))
                        e.GetType().GetField("instantThrottle", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public)?.SetValue(e, true);
                }
                double throttle = ctx.ParamDouble("throttle", 0.05);
                // as RealAircraftTests.EngineAt: the main throttle, and each engine's actual throttle put there
                Ctrl.Set(throttle: (float)throttle);
                FarFlightProbe.SetEngineThrottle(FlightGlobals.ActiveVessel, throttle);
                foreach (double t in new[] { 0.0, 1.0, 3.0 })
                {
                    if (t > 0) yield return Wait.Seconds(t == 1 ? 1 : 2);
                    int i = 0;
                    foreach (ModuleEngines e in engines)
                        ctx.Record($"t{t} engine {i++}",
                                   $"{e.GetType().Name} ignited {e.EngineIgnited} flameout {e.flameout} shutdown {e.engineShutdown} status '{e.status}' " +
                                   $"throttle req {e.requestedThrottle:F2} cur {e.currentThrottle:F2} min {e.minThrust:F0} max {e.maxThrust:F0} " +
                                   $"final {e.finalThrust:F0} kN; " +
                                   string.Join(" ", e.propellants.Select(pr => $"{pr.name} avail {pr.totalResourceAvailable:F0} deprived {pr.isDeprived}")) +
                                   "; " + string.Join(" ", new[] { "ignited", "ignitions", "propellantStatus", "ullage", "pressureFed" }
                                                                .Select(f => $"{f}={e.Fields[f]?.GetValue(e) ?? e.GetType().GetField(f)?.GetValue(e)}")));
                }
            }
            finally
            {
                CheatOptions.InfinitePropellant = saved;
            }
        }

        /// <summary>
        /// FAR's view of the RO Saturn V (param "craft", RealAircraftTests.SaturnVRo): each part's geometry (its meshes,
        /// by transform, and their bounds) and the voxel model drawn (the parts and the VAB hidden), whole and close at
        /// the S-IVB's interstage, the S-II's foot and the base.
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = "RP-1", Mods = RealAircraftTests.RoMods, StartsAt = StartState.Vab,
                Craft = RealAircraftTests.SaturnVRo, CraftDir = "VAB", TimeoutSec = 1800)]
        public static IEnumerator SaturnRo_Voxels(TestContext ctx)
        {
            bool savedBells = FARDebugValues.rocketBellPlume;
            FARDebugValues.rocketBellPlume = ctx.ParamBool("rocketBells", savedBells);
            yield return Far.WaitForEditorVoxels();
            yield return Far.Revoxelize("the RO Saturn V");
            yield return Wait.Seconds(3);
            yield return Far.WaitForEditorVoxels();
            var all = new Bounds(EditorLogic.RootPart.transform.position, Vector3.zero);
            foreach (Part p in EditorLogic.fetch.ship.parts)
            {
                var g = p.FindModuleImplementing<FerramAerospaceResearch.FARPartGeometry.GeometryPartModule>();
                if (g == null) { ctx.Record("geometry " + p.partInfo.name + " " + p.persistentId, "no GeometryPartModule"); continue; }
                Bounds wb = new Bounds(p.transform.TransformPoint(g.localMeshBounds.center), Vector3.zero);
                wb.Encapsulate(p.transform.TransformPoint(g.localMeshBounds.min));
                wb.Encapsulate(p.transform.TransformPoint(g.localMeshBounds.max));
                all.Encapsulate(wb);
                var meshes = g.meshDataList ?? new System.Collections.Generic.List<FerramAerospaceResearch.FARPartGeometry.GeometryMesh>();
                ctx.Record("geometry " + p.partInfo.name + " " + p.persistentId,
                           $"ready {g.Ready}, {meshes.Count} meshes, bounds {wb.min.ToString("F2")}..{wb.max.ToString("F2")}; renderers " +
                           p.GetComponentsInChildren<Renderer>().Count(rd => rd.GetComponentInParent<Part>() == p) +
                           " (enabled " + p.GetComponentsInChildren<Renderer>().Count(rd => rd.enabled && rd.GetComponentInParent<Part>() == p) + "); " +
                           string.Join(", ", meshes.Take(40).Select(m => $"{m.meshTransform?.name}{(m.valid ? "" : "(invalid)")}{(m.gameObjectActiveInHierarchy ? "" : "(inactive)")}")));
            }
            object gui = typeof(FerramAerospaceResearch.FARGUI.FAREditorGUI.EditorGUI).GetProperty("Instance").GetValue(null);
            gui.GetType().GetMethod("ShowVoxels", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(gui, null);
            yield return Wait.Seconds(2);
            GameEvents.onHideUI.Fire();
            // everything off but FAR's debug voxel mesh (a "DebugVoxelMesh" GameObject)
            var hidden = Object.FindObjectsOfType<Renderer>()
                               .Where(rd => rd.enabled && !rd.GetComponentsInParent<Transform>(true).Any(t => t.name == "DebugVoxelMesh"))
                               .ToList();
            foreach (Renderer rd in hidden) rd.enabled = false;
            ctx.Record("renderers left", string.Join(", ", Object.FindObjectsOfType<Renderer>().Where(rd => rd.enabled).Select(rd => rd.transform.root.name + "/" + rd.name).Distinct().Take(20)));
            foreach ((string tag, float lo, float hi, string view) in new[] { ("whole", 0f, 1f, "side"), ("sivb", 0.5f, 0.68f, "quarter"),
                                                                           ("sii", 0.12f, 0.3f, "quarter"), ("base", -0.02f, 0.12f, "quarter"),
                                                                           ("base-below", -0.02f, 0.12f, "nose") })
            {
                var part = new Bounds(new Vector3(all.center.x, Mathf.Lerp(all.min.y, all.max.y, (lo + hi) / 2), all.center.z),
                                      new Vector3(all.size.x, all.size.y * (hi - lo), all.size.z));
                Nav.EditorCamera(view, part, view == "nose" ? -60 : 10, 0.85, 20);
                yield return Wait.Seconds(1);
                yield return Snap.Shot(ctx, $"voxels-{tag}");
            }
            foreach (Renderer rd in hidden) if (rd != null) rd.enabled = true;
            GameEvents.onShowUI.Fire();
            FARDebugValues.rocketBellPlume = savedBells;
        }

        /// <summary>
        /// Builds the Saturn V of RO parts from the draft (scratch saturn_ro.py, crafts/Saturn V RO Draft.craft): once the
        /// ROTanks parts have built their models, every stack joint snapped to its nodes from the root out, the four
        /// outboard F-1s set about the centre one (param "r", m, 4.62), each part's bounds and its ROTanks fields recorded,
        /// screenshots from several sides, and the craft saved (param "out") as param "name".
        /// </summary>
        [UITest(Kind = "Measure", Explicit = true, Requires = "RP-1", Mods = RealAircraftTests.RoMods, StartsAt = StartState.Vab,
                Craft = "Saturn V RO Draft", CraftDir = "VAB", TimeoutSec = 1800)]
        public static IEnumerator SaturnRo_Build(TestContext ctx)
        {
            yield return Wait.Frames(60);
            yield return Wait.Seconds(3);
            Part root = EditorLogic.RootPart;
            // the stack from the root out: each stack-attached child moved (its subtree with it) onto its parent's node
            var queue = new System.Collections.Generic.Queue<Part>();
            queue.Enqueue(root);
            while (queue.Count > 0)
            {
                Part p = queue.Dequeue();
                foreach (Part c in p.children)
                {
                    AttachNode pn = p.FindAttachNodeByPart(c), cn = c.FindAttachNodeByPart(p);
                    if (pn != null && cn != null)
                    {
                        Vector3 delta = p.transform.TransformPoint(pn.position) - c.transform.TransformPoint(cn.position);
                        c.transform.position += delta;
                        ctx.Record("snap " + c.partInfo.name + " " + c.persistentId, $"moved {delta.ToString("F3")} onto {p.partInfo.name}'s {pn.id}");
                    }
                    queue.Enqueue(c);
                }
            }
            // the outboard F-1s about the centre one, at 45 deg off the axes
            Part centre = root.children.FirstOrDefault(c => c.partInfo.name == "ROE-F1" && root.FindAttachNodeByPart(c) != null);
            var outboard = root.children.Where(c => c.partInfo.name == "ROE-F1" && c != centre).ToList();
            float r = float.Parse(ctx.Param("r", "4.62"), System.Globalization.CultureInfo.InvariantCulture);
            for (int i = 0; i < outboard.Count && centre != null; ++i)
            {
                double a = (45 + 90 * i) * Mathf.Deg2Rad;
                outboard[i].transform.position = centre.transform.position + new Vector3((float)(r * Math.Cos(a)), 0, (float)(r * Math.Sin(a)));
                outboard[i].transform.rotation = centre.transform.rotation;
            }
            // the S-IC's tank filled for the F-1s (RealFuels' ModuleFuelTanks.ConfigureFor, its "configure for" button): RF
            // engines flame out with no propellant to draw, infinite propellant or not
            PartModule tanks = root.Modules.Contains("ModuleFuelTanks") ? root.Modules["ModuleFuelTanks"] : null;
            if (tanks != null && centre != null)
            {
                tanks.GetType().GetMethod("ConfigureFor", new[] { typeof(Part) })?.Invoke(tanks, new object[] { centre });
                ctx.Record("S-IC tank", string.Join(" ", root.Resources.Cast<PartResource>().Select(x => $"{x.resourceName} {x.amount:F0}/{x.maxAmount:F0}")));
            }
            foreach (Part p in EditorLogic.fetch.ship.parts)
                if (p.parent != null)
                {
                    p.attPos0 = p.transform.localPosition;
                    p.attRotation0 = p.transform.localRotation;
                    p.attPos = Vector3.zero;
                    p.attRotation = Quaternion.identity;
                }
            yield return Wait.Frames(10);
            var all = new Bounds(root.transform.position, Vector3.zero);
            foreach (Part p in EditorLogic.fetch.ship.parts)
            {
                Bounds b = default;
                bool any = false;
                foreach (Renderer rd in p.GetComponentsInChildren<Renderer>())
                {
                    if (!rd.enabled || !(rd is MeshRenderer || rd is SkinnedMeshRenderer) || rd.GetComponentInParent<Part>() != p) continue;
                    if (!any) b = rd.bounds;
                    else b.Encapsulate(rd.bounds);
                    any = true;
                }
                if (any) all.Encapsulate(b);
                string ro = "";
                PartModule m = p.Modules.Contains("ModuleROTank") ? p.Modules["ModuleROTank"] : null;
                if (m != null)
                    ro = string.Join(" ", new[] { "currentVariant", "currentCore", "currentDiameter", "currentVScale", "totalTankLength" }
                                              .Select(f => $"{f}={m.Fields[f]?.GetValue(m)}"));
                ctx.Record($"part {p.partInfo.name} {p.persistentId}",
                           $"pos {p.transform.position.ToString("F3")} bounds {b.min.ToString("F3")}..{b.max.ToString("F3")} size {b.size.ToString("F3")} " +
                           $"mass {p.mass:F2}+{p.GetResourceMass():F2} t; nodes " +
                           string.Join(" ", p.attachNodes.Select(n => $"{n.id}@{p.transform.TransformPoint(n.position).ToString("F3")}")) + " " + ro);
            }
            ctx.Record("craft bounds", $"{all.min.ToString("F3")}..{all.max.ToString("F3")} size {all.size.ToString("F3")}");
            string name = ctx.Param("name", "Saturn V RO FAR");
            EditorLogic.fetch.ship.shipName = name;
            string path = ctx.Param("out", System.IO.Path.Combine(ctx.SaveDir, "Ships", "VAB", name + ".craft"));
            EditorLogic.fetch.ship.SaveShip().Save(path);
            ctx.Record("saved", path);
            GameEvents.onHideUI.Fire();
            // the VAB's building hides a 111 m rocket from any distance it fits in: its renderers off for the pictures
            var hidden = Object.FindObjectsOfType<Renderer>().Where(rd => rd.enabled && rd.GetComponentInParent<Part>() == null).ToList();
            foreach (Renderer rd in hidden) rd.enabled = false;
            foreach ((string view, double above) in new[] { ("side", 0.0), ("quarter", 10.0), ("rear", 10.0), ("nose", -60.0) })
            {
                Nav.EditorCamera(view, all, above, 0.85, 20);
                yield return Wait.Seconds(1);
                yield return Snap.Shot(ctx, $"saturn-ro-{view}");
            }
            // the base and the top, close
            foreach ((string tag, float lo, float hi) in new[] { ("base", 0f, 0.18f), ("top", 0.72f, 1f) })
            {
                var part = new Bounds(new Vector3(all.center.x, Mathf.Lerp(all.min.y, all.max.y, (lo + hi) / 2), all.center.z),
                                      new Vector3(all.size.x, all.size.y * (hi - lo), all.size.z));
                Nav.EditorCamera("quarter", part, 10, 0.85, 20);
                yield return Wait.Seconds(1);
                yield return Snap.Shot(ctx, $"saturn-ro-{tag}");
            }
            foreach (Renderer rd in hidden) if (rd != null) rd.enabled = true;
            GameEvents.onShowUI.Fire();
        }

        [UITest(Kind = "Measure", Explicit = true, Requires = "RP-1", Mods = RealAircraftTests.RoMods, StartsAt = StartState.SpaceCenter,
                TimeoutSec = 1800)]
        public static IEnumerator SaturnRo_Parts(TestContext ctx)
        {
            yield return Wait.Frames(10);
            string[] match = ctx.Param("match", "F-1|F1|J-2|J2|Apollo|LES|Saturn|ROTank|ROT-|Fairing|Interstage|Adapter")
                                .ToLowerInvariant().Split('|');
            foreach (AvailablePart ap in PartLoader.LoadedPartsList.OrderBy(p => p.name))
            {
                string key = (ap.name + " " + ap.title).ToLowerInvariant();
                if (!match.Any(m => key.Contains(m)))
                    continue;
                Part p = ap.partPrefab;
                ctx.Record("part " + ap.name,
                           $"{ap.title} | {ap.bulkheadProfiles} | modules " + string.Join(",", p.Modules.Cast<PartModule>().Select(m => m.moduleName)) +
                           " | nodes " + string.Join(" ", p.attachNodes.Select(n => $"{n.id}@{n.position.ToString("F3")}")) +
                           " | res " + string.Join(" ", p.Resources.Cast<PartResource>().Select(r => $"{r.resourceName}:{r.maxAmount:F0}")) +
                           $" | rescale {p.rescaleFactor} mass {p.mass:F3}");
            }
            foreach (string name in ctx.Param("dump", "").Split(new[] { '|' }, StringSplitOptions.RemoveEmptyEntries))
            {
                AvailablePart ap = PartLoader.getPartInfoByName(name.Trim());
                if (ap == null)
                {
                    ctx.Record("dump " + name, "no such part");
                    continue;
                }
                int i = 0;
                foreach (PartModule m in ap.partPrefab.Modules)
                {
                    string fields = string.Join("; ", m.Fields.Cast<BaseField>().Select(f =>
                    {
                        object v;
                        try { v = f.GetValue(m); } catch (Exception e) { v = e.GetType().Name; }
                        return $"{f.name}{(f.isPersistant ? "*" : "")}={v}";
                    }));
                    ctx.Record($"dump {name} {i++} {m.moduleName}", fields);
                    // ROLib's model definitions: the module's lists of model options (cores, noses, mounts, ...)
                    foreach (FieldInfo fi in m.GetType().GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic))
                    {
                        object v = fi.GetValue(m);
                        if (v == null) continue;
                        Type t = v.GetType();
                        PropertyInfo defs = t.GetProperty("optionsCache") ?? null;
                        FieldInfo opts = t.GetField("optionsCache", BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic) ??
                                         t.GetField("modelData", BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
                        if (opts == null) continue;
                        object list = opts.GetValue(v);
                        if (list is IEnumerable e)
                        {
                            var names = e.Cast<object>().Select(o =>
                            {
                                object def = o.GetType().GetField("definition")?.GetValue(o) ?? o;
                                object n = def.GetType().GetField("name")?.GetValue(def);
                                object h = def.GetType().GetField("height")?.GetValue(def);
                                object d = def.GetType().GetField("diameter")?.GetValue(def);
                                return $"{n}(h {h}, d {d})";
                            });
                            ctx.Record($"options {name} {fi.Name}", string.Join(", ", names));
                        }
                    }
                }
            }
        }
    }
}
