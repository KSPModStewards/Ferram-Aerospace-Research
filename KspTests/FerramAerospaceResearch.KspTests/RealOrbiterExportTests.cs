using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using FerramAerospaceResearch.FARGUI.FAREditorGUI;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using KspTest;
using UnityEngine;

namespace FerramAerospaceResearch.KspTests
{
    public static partial class RealAircraftTests
    {
        /// <summary>The Coefficient Export tab's inputs, from the top (the altitude's is not there without viscous).</summary>
        private static readonly string[] ExportInputs = { "mach", "alpha", "beta", "pitch", "yaw", "roll" };

        private static readonly string[] ExportedForces = { "CX", "CY", "CZ", "CMX", "CMY", "CMZ" };

        /// <summary>
        /// The Coefficient Export tab on the Orbiter, used as a player does: its ranges typed in, its button pressed, the
        /// numbers read from the CSV files it writes. Those are in body axes, as the flight data is, so they go beside it
        /// on the real reference area alone: the side force with sideslip (RealOrbiter_Sideslip's STS flight values) and
        /// the normal and axial forces along STS-4's entry (RealOrbiter_Entry's; the flight trimmed, the craft's surfaces
        /// neutral: from Mach 5 up, as below Mach 3 the neutral craft lifts 1.3 times the trimmed flight).
        /// Checked: every row is the solver's at its inputs; the side force is equal and opposite either side; the normal
        /// force is within 25% of the flight's, the side force within a factor of 2; each control input turns the craft its
        /// own way. The side force's limits are wide as they are for the export, not FAR's model, which gives 1.13 to 1.45
        /// times the flight's: in wind axes instead it would be 0.2 times the flight's at Mach 10, of the other sign.
        /// </summary>
        [UITest(Kind = "Check", Requires = Requires, Mods = Mods, StartsAt = StartState.Sph, Craft = Orbiter, CraftDir = "SPH",
                TimeoutSec = 1800)]
        public static IEnumerator RealOrbiter_CoefficientExport(TestContext ctx)
        {
            Aircraft a = RealAircraftData.Orbiter;
            var r = new Report(ctx, a, "export");
            var rows = new List<Dictionary<string, double>>();
            SaveSettings();
            try
            {
                yield return Far.WaitForEditorVoxels();
                ApplyModelParams(ctx);
                r.Line("model", ModelLine());
                yield return Far.Revoxelize(a.Name);
                yield return EditorWindow.OpenWindow("FAREditorModeExport");
                EditorWindow.ResetConditions();
                yield return EditorWindow.Inviscid();
                object tab = Refl.Get(Far.Editor, "_coefficientExport");
                foreach (string input in ExportInputs)
                    EditorWindow.Remember(Refl.Get(tab, input), "min", "max", "count");

                ctx.Step("The side force with sideslip");
                foreach ((double mach, double aoa, double refCYb) in OrbiterSideslip)
                {
                    const double beta = 5;
                    string name = $"M{F(mach)} {F(aoa)} deg";
                    yield return Export(ctx, r, "sideslip " + name, rows,
                                        ("mach", mach, mach, 1), ("alpha", aoa, aoa, 1), ("beta", -beta, beta, 3));
                    double left = rows[0]["CY"], none = rows[1]["CY"], right = rows[2]["CY"];
                    double cyb = (right - left) / (2 * beta * Mathf.Deg2Rad) * rows[0]["Sref_m2"] / a.SrefM2;
                    r.Line(name, $"CYb {Vs(cyb, refCYb)} /rad");
                    r.Row("sideslip", "mach,aoaDeg,CYb,refCYb", mach, aoa, cyb, refCYb);
                    Assert.Near(none, (left + right) / 2, 0.025 * Math.Abs(right - left) + 1e-4,
                                $"{name}: the side force equal and opposite either side of none");
                    Assert.InRange(0.5, 2, cyb / refCYb, $"{name}: CYb over the flight's");
                }

                ctx.Step("The normal and axial forces along the entry");
                foreach (EntryPoint p in a.Entry.Where(p => p.Mach >= 5))
                {
                    yield return Export(ctx, r, "entry " + p.Name, rows, ("mach", p.Mach, p.Mach, 1), ("alpha", p.AoADeg, p.AoADeg, 1));
                    double toReal = rows[0]["Sref_m2"] / a.SrefM2;
                    double cn = -rows[0]["CZ"] * toReal, ca = -rows[0]["CX"] * toReal;
                    double refCn = BodyN(p.RefCL, p.RefCD, p.AoADeg), refCa = BodyA(p.RefCL, p.RefCD, p.AoADeg);
                    r.Line(p.Name, $"CN {Vs(cn, refCn)}, CA {Vs(ca, refCa)}");
                    r.Row("entry", "mach,aoaDeg,CN,refCN,CA,refCA", p.Mach, p.AoADeg, cn, refCn, ca, refCa);
                    Assert.InRange(0.75, 1.25, cn / refCn, $"{p.Name}: CN over the flight's");
                }

                ctx.Step("The control inputs");
                yield return Export(ctx, r, "controls", rows, ("mach", 0.5, 0.5, 1), ("alpha", 5, 5, 1), ("pitch", -1, 1, 3),
                                    ("yaw", -1, 1, 3), ("roll", -1, 1, 3));
                foreach ((string input, string moment, string way) in new[]
                         {
                             ("pitch", "CMY", "nose up"), ("yaw", "CMZ", "nose right"), ("roll", "CMX", "right wing down")
                         })
                {
                    // the other two inputs at none
                    double[] m = rows.Where(row => new[] { "pitch", "yaw", "roll" }.All(i => i == input || row[i] == 0))
                                     .OrderBy(row => row[input]).Select(row => row[moment]).ToArray();
                    r.Line(input, $"{moment} {F(m[0])}, {F(m[1])}, {F(m[2])} at {input} -1, 0, 1");
                    Assert.True(m[0] < m[1] - 1e-4 && m[1] < m[2] - 1e-4,
                                $"{input} input turns the craft {way} ({moment} {m[0]:G4}, {m[1]:G4}, {m[2]:G4} at -1, 0, 1)");
                }

                ctx.Step("Every input at once");
                yield return Export(ctx, r, "every input", rows, ("mach", 0.6, 5, 3), ("alpha", -10, 40, 3), ("beta", -10, 10, 3),
                                    ("pitch", -1, 1, 3), ("yaw", -1, 1, 3), ("roll", -1, 1, 3));
            }
            finally
            {
                EditorWindow.CloseWindow();
                RestoreModelSettings();
                r.Write();
            }
        }

        /// <summary>
        /// An export from the tab shown, its ranges (low, high, points) typed in, an input not given held at 0. Its file is
        /// moved to the results and its rows, by column, put in rows: as many as the ranges have combinations, each the
        /// solver's.
        /// </summary>
        private static IEnumerator Export(
            TestContext ctx,
            Report r,
            string name,
            List<Dictionary<string, double>> rows,
            params (string input, double low, double high, int points)[] ranges
        )
        {
            int expected = 1;
            for (int i = 0; i < ExportInputs.Length; i++)
            {
                (string _, double low, double high, int points) =
                    ranges.Append((ExportInputs[i], 0, 0, 1)).First(range => range.Item1 == ExportInputs[i]);
                expected *= points;
                string[] typed = { low.ToString("R", Inv), high.ToString("R", Inv), points.ToString(Inv) };
                for (int field = 0; field < typed.Length; field++)
                    yield return Imgui.SetTextNth(3 * i + field, typed[field], EditorWindow.Window);
            }

            CoefficientExportSim sim = Refl.Get<EditorSimManager>(Far.Editor, "_simManager").CoefficientExport;
            yield return Imgui.Click(EditorWindow.L("FAREditorExportButton"), EditorWindow.Window);
            yield return Wait.Until(() => !sim.IsRunning, 300, $"the export of {name}", shot: false);

            string file = Path.Combine(ctx.ResultsDir, name + ".csv");
            File.Move(Refl.Get<string>(Refl.Get<CoefficientExportGUI>(Far.Editor, "_coefficientExport"), "path"), file);
            string[][] lines = File.ReadAllLines(file).Select(line => line.Split(',')).ToArray();
            Assert.Equal(CoefficientExportSim.Header, string.Join(",", lines[0]), $"{name}: the file's columns");
            Assert.Equal(expected, lines.Length - 1, $"{name}: the file's rows");
            rows.Clear();
            foreach (string[] line in lines.Skip(1))
            {
                rows.Add(Enumerable.Range(0, line.Length).Where(i => line[i] != "")
                                   .ToDictionary(i => lines[0][i], i => double.Parse(line[i], Inv)));
                RowIsTheSolvers(r, rows[rows.Count - 1], $"{name} row {rows.Count}");
            }
        }

        /// <summary>
        /// A row's body-axis forces and moments, taken along the wind axes, are the solver's, and so are its reference
        /// values. The solver's own go in the results, unrounded.
        /// </summary>
        private static void RowIsTheSolvers(Report r, Dictionary<string, double> row, string what)
        {
            var input = new InstantConditionSimInput
            {
                alpha = row["alpha_deg"], beta = row["beta_deg"], machNumber = row["mach"],
                pitchValue = row["pitch"], yawValue = row["yaw"], rollValue = row["roll"]
            };
            InstantConditionSimOutput solver = default;
            for (int pass = 0; pass < 8; pass++)   // as the export: a wing reads its neighbours as the solve before left them
                Far.EditorSim.GetClCdCmSteady(input, out solver, true, true);
            r.Row("solver", "row,Cl,Cd,Cy,Cm,Cn,C_roll,Area,MAC,Span",
                  new object[] { what }.Concat(new[]
                  {
                      solver.Cl, solver.Cd, solver.Cy, solver.Cm, solver.Cn, solver.C_roll, solver.Area, solver.MAC, solver.Span
                  }.Select(value => value.ToString("R", Inv))).ToArray());

            double sa = Math.Sin(input.alpha * Math.PI / 180), ca = Math.Cos(input.alpha * Math.PI / 180);
            double sb = Math.Sin(input.beta * Math.PI / 180), cb = Math.Cos(input.beta * Math.PI / 180);
            double x = row["CX"], y = row["CY"], z = row["CZ"];
            const double tol = 1e-5;   // the file has 7 digits
            foreach (string column in ExportedForces)
                Assert.True(!double.IsNaN(row[column]) && !double.IsInfinity(row[column]), $"{what}: a finite {column}");
            Assert.Near(solver.Cd, -(x * ca * cb + y * sb + z * sa * cb), tol, $"{what}: the solver's drag");
            Assert.Near(solver.Cl, x * sa - z * ca, tol, $"{what}: the solver's lift");
            Assert.Near(solver.Cy, -x * ca * sb + y * cb - z * sa * sb, tol, $"{what}: the solver's side force");

            Assert.Near(solver.Area, row["Sref_m2"], tol * solver.Area, $"{what}: the solver's area");
            Assert.Near(solver.MAC, row["cref_m"], tol * solver.MAC, $"{what}: the solver's chord");
            Assert.Near(solver.Span, row["bref_m"], tol * solver.Span, $"{what}: the solver's span");
            double l = row["CMX"] * solver.Span, m = row["CMY"] * solver.MAC, n = row["CMZ"] * solver.Span;
            Assert.Near(solver.C_roll, (l * ca * cb + m * sb + n * sa * cb) / solver.Span, tol, $"{what}: the solver's roll moment");
            Assert.Near(solver.Cm, (-l * ca * sb + m * cb - n * sa * sb) / solver.MAC, tol, $"{what}: the solver's pitch moment");
            Assert.Near(solver.Cn, (n * ca - l * sa) / solver.Span, tol, $"{what}: the solver's yaw moment");
        }
    }
}
