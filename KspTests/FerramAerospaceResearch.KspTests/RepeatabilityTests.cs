using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.FARGUI.FAREditorGUI;
using FerramAerospaceResearch.FARPartGeometry;
using KspTest;
using UnityEngine;
using static FerramAerospaceResearch.KspTests.Refl;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// The same craft gives the same numbers every time FAR voxelizes it (issue 198: the editor's Mach 1 wave drag area
    /// changed when a craft was only moved, since moving it voxelizes it again). Two things made it change: a voxel two
    /// parts reach into went to whichever part's shell thread wrote it first or last, and FAR's list of aero sections
    /// kept one section of an earlier, longer model, whose forces were summed with the new ones.
    /// </summary>
    public static class RepeatabilityTests
    {
        /// <summary>
        /// The Aeris 4A's voxel shells built on one thread and on FAR's shell threads, and its filled models built on the
        /// shell threads again and again: every voxel has the same part in all of them. Its control surfaces and RCS
        /// thrusters share voxels at equal priority, and its tanks, fuselage and gear bays share voxels at the default one;
        /// on master such a voxel went to whichever claim the threads happened to make first (or last).
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Sph, Craft = Far.Plane, TimeoutSec = 900)]
        public static IEnumerator Editor_VoxelOwnersDoNotDependOnThreads(TestContext ctx)
        {
            yield return Far.WaitForEditorVoxels();
            yield return Far.Settled(Far.Plane);
            var modules = new List<GeometryPartModule>(Get<List<GeometryPartModule>>(Far.Editor, "_currentGeometryModules"));
            int count = FARSettingsScenarioModule.VoxelSettings.numVoxelsControllableVessel;
            Assert.True(modules.Count > 10, $"the plane's geometry modules ({modules.Count})");

            ctx.Step("The shells: on one thread and on the shell threads");
            // the shells alone: the interior fill sweeps the grid once on one thread and in two halves, from either end,
            // on two, so a filled model's inside differs between the two by design
            Part[] reference = Owners(VehicleVoxel.CreateNewVoxel(modules, count, false, false), out int[] size);
            int voxels = reference.Count(p => p != null);
            ctx.Record("grid", $"{size[0]} x {size[1]} x {size[2]}, {voxels} shell voxels with a part, " +
                               $"{Environment.ProcessorCount - 1} shell threads");
            Assert.True(voxels > 1000, $"the one-thread shell has the plane in it ({voxels} voxels)");
            for (int run = 0; run < 3; run++)
            {
                Part[] threaded = Owners(VehicleVoxel.CreateNewVoxel(modules, count, true, false), out int[] threadedSize);
                AssertSameOwners(ctx, reference, size, threaded, threadedSize, $"threaded shell {run}", "the one-thread shell");
                yield return null;
            }

            ctx.Step("Filled models on the shell threads, against each other");
            Part[] filled = Owners(VehicleVoxel.CreateNewVoxel(modules, count), out int[] filledSize);
            for (int run = 1; run < 4; run++)
            {
                Part[] again = Owners(VehicleVoxel.CreateNewVoxel(modules, count), out int[] againSize);
                AssertSameOwners(ctx, filled, filledSize, again, againSize, $"filled model {run}", "the first");
                yield return null;
            }
        }

        private static void AssertSameOwners(TestContext ctx, Part[] reference, int[] size, Part[] other, int[] otherSize, string what, string against)
        {
            Assert.True(otherSize.SequenceEqual(size), $"{what} has the grid of {against}");
            var moved = new Dictionary<string, int>();
            for (int n = 0; n < reference.Length; n++)
                if (!ReferenceEquals(reference[n], other[n]))
                {
                    string key = $"{Name(reference[n])} -> {Name(other[n])}";
                    moved.TryGetValue(key, out int c);
                    moved[key] = c + 1;
                }

            int differ = moved.Values.Sum();
            ctx.Record(what.Replace(' ', '_'), differ == 0
                                                   ? $"every voxel's part as in {against}"
                                                   : $"{differ} voxels with another part than in {against}: " +
                                                     string.Join(", ", moved.OrderByDescending(kv => kv.Value).Take(8).Select(kv => $"{kv.Key} {kv.Value}")));
            Assert.Equal(0, differ, $"voxels whose part differs between {what} and {against}");
        }

        /// <summary>
        /// The Aeris 4A voxelized again where it is, then moved about the SPH (as in the issue) and voxelized there: the
        /// Mach 1 wave drag area the Transonic Design tab shows, the static analysis's Cd at Mach 0.5 and 1, and every
        /// part's voxels, the same each time (moved: within float noise). Then with fewer voxels, so the model has fewer
        /// sections than the list FAR keeps them in: that list, and the one it swaps with, hold the new sections and no
        /// more, and the numbers hold steady. On master the leftover section of the longer model was summed with the new
        /// ones in one of the two lists, so the numbers alternated between voxelizations (3-4% for a lone Mk1 Inline
        /// Cockpit at 100000 voxels), and the shared voxels gave the plane's wave drag a 0.14% jitter.
        /// </summary>
        [UITest(Kind = "Check", StartsAt = StartState.Sph, Craft = Far.Plane, TimeoutSec = 1200)]
        public static IEnumerator Editor_VoxelizingAgainGivesTheSameAnswer(TestContext ctx)
        {
            FARVoxelSettings settings = FARSettingsScenarioModule.VoxelSettings;
            int voxelCount = settings.numVoxelsControllableVessel;
            Transform root = null;
            Vector3 home = Vector3.zero;
            try
            {
                yield return Far.WaitForEditorVoxels();
                yield return Far.Settled(Far.Plane);
                root = EditorLogic.RootPart.transform;
                home = root.position;

                ctx.Step("Voxelized again where it is");
                Answer first = null;
                for (int run = 0; run < 4; run++)
                {
                    yield return Far.Revoxelize(Far.Plane);
                    Answer a = Measure();
                    ctx.Record($"inPlace{run}", a.ToString());
                    AssertSectionsCoverTheModel(Far.EditorVehicle, $"voxelization {run} in place");
                    if (first == null)
                    {
                        first = a;
                        continue;
                    }

                    Assert.Equal(first.Owners, a.Owners, $"every part's voxels, voxelization {run} in place against the first");
                    a.AssertNear(first, 1e-12, $"voxelization {run} in place against the first");
                }

                ctx.Step("Moved about the SPH");
                Vector3[] offsets = { new Vector3(2.1f, 0.7f, -1.3f), new Vector3(-1.7f, 2.9f, 0.4f), new Vector3(0.3f, -0.8f, 2.6f), new Vector3(-2.8f, 1.5f, -2.2f) };
                for (int n = 0; n < offsets.Length; n++)
                {
                    root.position = home + offsets[n];
                    yield return Far.Revoxelize(Far.Plane);
                    Answer a = Measure();
                    ctx.Record($"moved{n}", $"by {offsets[n]:F1}: {a}");
                    a.AssertNear(first, 1e-4, $"moved by {offsets[n]:F1} against where it started");
                }

                root.position = home;

                ctx.Step("Fewer voxels: fewer sections than FAR's lists held");
                int before = Far.EditorVehicle.GetCrossSectionAreas().Length;
                settings.numVoxelsControllableVessel = voxelCount * 2 / 5;
                VehicleVoxel.VoxelSetup();
                Answer coarse = null;
                for (int run = 0; run < 4; run++)
                {
                    yield return Far.Revoxelize(Far.Plane);
                    Answer a = Measure();
                    VehicleAerodynamics v = Far.EditorVehicle;
                    ctx.Record($"coarse{run}", $"{v.GetCrossSectionAreas().Length} sections (were {before}): {a}");
                    Assert.True(v.GetCrossSectionAreas().Length < before,
                                $"fewer sections with fewer voxels ({v.GetCrossSectionAreas().Length}, were {before})");
                    // the first coarse voxelization swapped out the list of the last fine one: both lists are of this
                    // model from the second on
                    if (run > 0)
                        AssertSectionsCoverTheModel(v, $"coarse voxelization {run}");
                    if (coarse == null)
                    {
                        coarse = a;
                        continue;
                    }

                    Assert.Equal(coarse.Owners, a.Owners, $"every part's voxels, coarse voxelization {run} against the first");
                    a.AssertNear(coarse, 1e-12, $"coarse voxelization {run} against the first");
                }
            }
            finally
            {
                if (root != null)
                    root.position = home;
                if (settings.numVoxelsControllableVessel != voxelCount)
                {
                    settings.numVoxelsControllableVessel = voxelCount;
                    VehicleVoxel.VoxelSetup();
                    EditorGUI.RequestUpdateVoxel();
                }
            }
        }

        private class Answer
        {
            public double Wave, Cd05, Cd10;
            public string Owners;

            // the coefficients to float precision at best: each section's force is a float, and its double axial force
            // differs ~1e-12 between identical voxelizations, so a force on a rounding edge moves a float step (the Mach 1
            // Cd 1e-9 apart, 2026-12-10). The wave drag area is double from the voxels throughout
            private const double CoefficientRel = 1e-7;

            public void AssertNear(Answer o, double rel, string what)
            {
                double cRel = Math.Max(rel, CoefficientRel);
                Assert.Near(o.Wave, Wave, rel * Math.Abs(o.Wave), "Mach 1 wave drag area, " + what);
                Assert.Near(o.Cd05, Cd05, cRel * Math.Abs(o.Cd05), "Cd at Mach 0.5, " + what);
                Assert.Near(o.Cd10, Cd10, cRel * Math.Abs(o.Cd10), "Cd at Mach 1, " + what);
            }

            public override string ToString() => $"wave drag area {Wave:R} m2, Cd {Cd05:R} at Mach 0.5, {Cd10:R} at Mach 1; voxels {Owners}";
        }

        private static Answer Measure()
        {
            VehicleAerodynamics v = Far.EditorVehicle;
            // the Transonic Design tab's: the editor works it out as the voxelization completes, from the sections just
            // built (calling UpdateSonicDragArea now would sum the list FAR swapped them for since)
            return new Answer
            {
                Wave = v.SonicDragArea, Cd05 = Far.Instant(0, 0.5).Cd, Cd10 = Far.Instant(0, 1.0).Cd, Owners = PartVoxels(v)
            };
        }

        /// <summary>Each part's exposed voxel count over the model's cross-sections, by the part's place in the craft.</summary>
        private static string PartVoxels(VehicleAerodynamics v)
        {
            var sections = Get<VoxelCrossSection[]>(v, "_vehicleCrossSection");
            int first = Get<int>(v, "firstSection"), count = Get<int>(v, "validSectionCount");
            List<Part> parts = EditorLogic.fetch.ship.parts;
            var sums = new SortedDictionary<int, double>();
            for (int i = first; i < first + count; i++)
                foreach (KeyValuePair<Part, VoxelCrossSection.SideAreaValues> kv in sections[i].partSideAreaValues)
                {
                    int key = kv.Key == null ? -1 : parts.IndexOf(kv.Key);
                    sums.TryGetValue(key, out double s);
                    sums[key] = s + kv.Value.exposedAreaCount;
                }

            return string.Join(" ", sums.Select(kv => $"{kv.Key}:{kv.Value:F0}"));
        }

        /// <summary>
        /// Both of FAR's aero section lists (the one built last and the one it swapped out) hold one section per cross-section
        /// of the model, each merged section counting the cross-sections merged into it, and no section left over.
        /// </summary>
        private static void AssertSectionsCoverTheModel(VehicleAerodynamics v, string what)
        {
            // the sections run over the cross-sections from front to back, both ends included
            int crossSections = v.GetCrossSectionAreas().Length + 1;
            foreach (string list in new[] { "_newAeroSections", "_currentAeroSections" })
            {
                List<FARAeroSection> sections = Get<List<FARAeroSection>>(v, list);
                int covered = sections.Sum(s => (int)Get<float>(s, "mergeFactor") + 1);
                Assert.Equal(crossSections, covered,
                             $"cross-sections the {sections.Count} aero sections in {list} cover, {what} (one per cross-section, none left over)");
            }
        }

        private static readonly MethodInfo PartAt =
            typeof(VehicleVoxel).GetMethod("GetPartAtVoxelPos", BindingFlags.Instance | BindingFlags.NonPublic, null,
                                           new[] { typeof(int), typeof(int), typeof(int) }, null);

        /// <summary>Every voxel's part, the model's chunks given back after.</summary>
        private static Part[] Owners(VehicleVoxel voxel, out int[] size)
        {
            try
            {
                int nx = Get<int>(voxel, "xCellLength"), ny = Get<int>(voxel, "yCellLength"), nz = Get<int>(voxel, "zCellLength");
                size = new[] { nx, ny, nz };
                var at = (Func<int, int, int, Part>)Delegate.CreateDelegate(typeof(Func<int, int, int, Part>), voxel, PartAt);
                var owners = new Part[nx * ny * nz];
                for (int i = 0; i < nx; i++)
                    for (int j = 0; j < ny; j++)
                        for (int k = 0; k < nz; k++)
                            owners[(i * ny + j) * nz + k] = at(i, j, k);
                return owners;
            }
            finally
            {
                voxel.CleanupVoxel();
            }
        }

        private static string Name(Part p) => p == null ? "none" : $"{p.partInfo.name}#{EditorLogic.fetch.ship.parts.IndexOf(p)}";
    }
}
