using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using FerramAerospaceResearch.FARAeroComponents;
using KspTest;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// The bottom pressures the hull model puts on each part over a run (PartHydrodynamics.LastStripPressure: a strip's
    /// load over its wetted width and length; LastImpactPressure: a face's stagnation pressure), for a bottom-strength
    /// threshold: each part's highest, its highest held for HoldSec (a skin fails under a load held, not one step's
    /// spike), and the speed at each. Sample once a physics step; Write records the worst parts and writes
    /// pressure.csv (per part) and pressure-t.csv (the vessel's highest, every 0.1 s).
    /// </summary>
    internal class BottomPressure
    {
        public const double HoldSec = 0.2;

        private class Rec
        {
            public string Name;
            public double Strip, StripAt, StripV, Impact, ImpactAt, ImpactV, Held, HeldAt, HeldV, Mean, MeanAt, MeanV, MeanHeld, MeanHeldV, FailedAt = double.NaN, FailedV, Flood;
            public readonly Queue<(double t, double p)> MeanWindow = new Queue<(double, double)>();
            public readonly Queue<(double t, double p)> Window = new Queue<(double, double)>();
        }

        private readonly Dictionary<Part, Rec> recs = new Dictionary<Part, Rec>();
        private readonly StringBuilder series = new StringBuilder("t,speed,strip_kPa,impact_kPa,mean_kPa,scoop_kN,flood_m3,failed,strip_part,impact_part\n");
        private double nextRow;

        private static string F(double x) => x.ToString("G5", CultureInfo.InvariantCulture);

        public void Sample(IEnumerable<Part> parts, double t, double speed)
        {
            double sMax = 0, iMax = 0, fSum = 0, aSum = 0, scoop = 0, flood = 0;
            int failed = 0;
            string sPart = "", iPart = "";
            foreach (Part p in parts)
            {
                if (p == null)
                    continue;
                PartHydrodynamics hd = p.Modules.GetModule<FARAeroPartModule>()?.Hydrodynamics;
                if (hd == null)
                    continue;
                if (!recs.TryGetValue(p, out Rec r))
                    recs[p] = r = new Rec { Name = $"{p.partInfo.name}#{p.persistentId}" };
                double ps = hd.LastStripPressure, pi = hd.LastImpactPressure;
                scoop += hd.LastScoopForce.magnitude;
                flood += hd.State.FloodVolume;
                r.Flood = Math.Max(r.Flood, hd.State.FloodVolume);
                if (hd.State.BottomFailed)
                {
                    failed++;
                    if (double.IsNaN(r.FailedAt))
                    {
                        r.FailedAt = t;
                        r.FailedV = speed;
                    }
                }
                // (its mean: its momentum and crossflow loads over its wetted area)
                double load = (hd.LastMomentumForce + hd.LastCrossflowForce).magnitude * 1000;
                double pm = hd.LastWettedArea > 0.05 ? load / hd.LastWettedArea : 0;
                if (hd.LastWettedArea > 0.05)
                {
                    fSum += load;
                    aSum += hd.LastWettedArea;
                }
                if (pm > r.Mean)
                {
                    r.Mean = pm;
                    r.MeanAt = t;
                    r.MeanV = speed;
                }
                r.MeanWindow.Enqueue((t, pm));
                while (r.MeanWindow.Count > 0 && r.MeanWindow.Peek().t < t - HoldSec)
                    r.MeanWindow.Dequeue();
                if (r.MeanWindow.Count > 0 && t - r.MeanWindow.Peek().t >= HoldSec * 0.9)
                {
                    double held = r.MeanWindow.Min(w => w.p);
                    if (held > r.MeanHeld)
                    {
                        r.MeanHeld = held;
                        r.MeanHeldV = speed;
                    }
                }
                if (ps > r.Strip)
                {
                    r.Strip = ps;
                    r.StripAt = t;
                    r.StripV = speed;
                }
                if (pi > r.Impact)
                {
                    r.Impact = pi;
                    r.ImpactAt = t;
                    r.ImpactV = speed;
                }
                // (held: the least strip pressure over the last HoldSec, once the window spans it)
                r.Window.Enqueue((t, ps));
                while (r.Window.Count > 0 && r.Window.Peek().t < t - HoldSec)
                    r.Window.Dequeue();
                if (r.Window.Count > 0 && t - r.Window.Peek().t >= HoldSec * 0.9)
                {
                    double held = r.Window.Min(w => w.p);
                    if (held > r.Held)
                    {
                        r.Held = held;
                        r.HeldAt = t;
                        r.HeldV = speed;
                    }
                }
                if (ps > sMax)
                {
                    sMax = ps;
                    sPart = r.Name;
                }
                if (pi > iMax)
                {
                    iMax = pi;
                    iPart = r.Name;
                }
            }
            if (t >= nextRow)
            {
                nextRow = t + 0.1;
                series.AppendLine(string.Join(",", F(t), F(speed), F(sMax / 1000), F(iMax / 1000), F(aSum > 0 ? fSum / aSum / 1000 : 0), F(scoop), F(flood), failed.ToString(), sPart, iPart));
            }
        }

        public void Write(TestContext ctx)
        {
            var rows = recs.Values.Where(r => r.Strip > 0 || r.Impact > 0).OrderByDescending(r => r.MeanHeld).ToList();
            var csv = new StringBuilder("part,failed_t,failed_v,flood_m3,mean_kPa,mean_t,mean_v,mean_held_kPa,mean_held_v,strip_kPa,strip_t,strip_v,held_kPa,held_t,held_v,impact_kPa,impact_t,impact_v\n");
            foreach (Rec r in rows)
                csv.AppendLine(string.Join(",", r.Name, F(r.FailedAt), F(r.FailedV), F(r.Flood), F(r.Mean / 1000), F(r.MeanAt), F(r.MeanV), F(r.MeanHeld / 1000), F(r.MeanHeldV), F(r.Strip / 1000), F(r.StripAt), F(r.StripV), F(r.Held / 1000), F(r.HeldAt), F(r.HeldV),
                                           F(r.Impact / 1000), F(r.ImpactAt), F(r.ImpactV)));
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "pressure.csv"), csv.ToString());
            File.WriteAllText(Path.Combine(ctx.ResultsDir, "pressure-t.csv"), series.ToString());
            ctx.Record("bottom pressure", rows.Count == 0
                ? "none"
                : string.Join("; ", rows.Take(5).Select(r =>
                    FormattableString.Invariant($"{r.Name}{(double.IsNaN(r.FailedAt) ? "" : $" failed at {r.FailedAt:F2} s, {r.FailedV:F0} m/s, flooded {r.Flood:F1} m3;")} mean held {r.MeanHeld / 1000:F0} kPa at {r.MeanHeldV:F0} m/s, mean peak {r.Mean / 1000:F0} at {r.MeanV:F0}; strip held {r.Held / 1000:F0} kPa at {r.HeldV:F0} m/s, peak {r.Strip / 1000:F0} at {r.StripV:F0}, impact {r.Impact / 1000:F0} at {r.ImpactV:F0}"))));
        }
    }
}
