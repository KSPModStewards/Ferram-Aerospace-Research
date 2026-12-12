/*
Ferram Aerospace Research
=========================
Per-call mutable state extracted from FARWingInteraction for thread safety.

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.
 */

// ReSharper disable once CheckNamespace
namespace ferram4
{
    /// <summary>
    /// Per-call mutable state of <see cref="FARWingInteraction"/>.
    /// One instance is allocated per (thread x wing) on the parallel path.
    ///
    /// The neighbour-wing lists (<c>nearbyWingModulesForwardList</c> etc.) remain on the
    /// <see cref="FARWingInteraction"/> instance - they are populated by
    /// <c>UpdateWingInteraction</c> outside the per-call hot path and are read-only here.
    /// </summary>
    public sealed class WingInteractionScratch
    {
        // Set by UpdateOrientationForInteractionCore
        public double ARFactor = 1.0;
        public bool HasWingsUpstream;

        // Accumulated by CalculateEffectsOfUpstreamWingCore
        public double EffectiveUpstreamMAC;
        public double EffectiveUpstreamb_2;
        public double EffectiveUpstreamArea;
        // the span and area of the wings ahead that this surface lies behind, summed over them (linear flap lift)
        public double CoveredUpstreamb_2;
        public double CoveredUpstreamArea;
        public double EffectiveUpstreamLiftSlope;
        public double EffectiveUpstreamStall;
        public double EffectiveUpstreamCosSweepAngle;
        public double EffectiveUpstreamAoAMax;
        public double EffectiveUpstreamAoA;
        public double EffectiveUpstreamCd0;
        public double EffectiveUpstreamInfluence;

        /// <summary>The number of values <see cref="State" /> writes.</summary>
        public const int StateLength = 14;

        /// <summary>
        /// Every field into buf from k on, or with load, set from there (see WingScratch.State); returns the index after
        /// the last.
        /// </summary>
        public int State(double[] buf, int k, bool load)
        {
            k = WingScratch.X(buf, k, ref ARFactor, load);
            { double v = HasWingsUpstream ? 1 : 0; k = WingScratch.X(buf, k, ref v, load); HasWingsUpstream = v != 0; }
            k = WingScratch.X(buf, k, ref EffectiveUpstreamMAC, load);
            k = WingScratch.X(buf, k, ref EffectiveUpstreamb_2, load);
            k = WingScratch.X(buf, k, ref EffectiveUpstreamArea, load);
            k = WingScratch.X(buf, k, ref CoveredUpstreamb_2, load);
            k = WingScratch.X(buf, k, ref CoveredUpstreamArea, load);
            k = WingScratch.X(buf, k, ref EffectiveUpstreamLiftSlope, load);
            k = WingScratch.X(buf, k, ref EffectiveUpstreamStall, load);
            k = WingScratch.X(buf, k, ref EffectiveUpstreamCosSweepAngle, load);
            k = WingScratch.X(buf, k, ref EffectiveUpstreamAoAMax, load);
            k = WingScratch.X(buf, k, ref EffectiveUpstreamAoA, load);
            k = WingScratch.X(buf, k, ref EffectiveUpstreamCd0, load);
            k = WingScratch.X(buf, k, ref EffectiveUpstreamInfluence, load);
            return k;
        }


        /// <summary>Every field back to the value a new scratch has: the fixed state a flight prediction starts from.</summary>
        public void Reset()
        {
            ARFactor = 1.0;
            HasWingsUpstream = false;
            EffectiveUpstreamMAC = EffectiveUpstreamb_2 = EffectiveUpstreamArea = 0;
            CoveredUpstreamb_2 = CoveredUpstreamArea = 0;
            EffectiveUpstreamLiftSlope = EffectiveUpstreamStall = EffectiveUpstreamCosSweepAngle = 0;
            EffectiveUpstreamAoAMax = EffectiveUpstreamAoA = EffectiveUpstreamCd0 = EffectiveUpstreamInfluence = 0;
        }
    }
}
