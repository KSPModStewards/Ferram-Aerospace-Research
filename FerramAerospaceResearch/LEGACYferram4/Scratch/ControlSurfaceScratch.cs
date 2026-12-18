/*
Ferram Aerospace Research
=========================
Per-call mutable state extracted from FARControllableSurface for thread safety.

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.
 */

using UnityEngine;

// ReSharper disable once CheckNamespace
namespace ferram4
{
    /// <summary>
    /// Per-call mutable state of <see cref="FARControllableSurface"/>: the control-surface
    /// specific scratch fields (the base wing state is the wing's own <see cref="WingScratch"/>).
    /// One instance is allocated per (slot, control surface).
    ///
    /// The original <see cref="FARControllableSurface"/> animates
    /// <c>movableSection.localRotation</c> (a Unity Transform) inside
    /// <c>DeflectionAnimation</c>. The parallel path uses
    /// <see cref="ControlSurfaceScratch.deflectedNormal"/> directly without touching the
    /// Transform - the animation is purely cosmetic and unsafe to run off the main
    /// thread.
    /// </summary>
    public sealed class ControlSurfaceScratch
    {
        // Blended deflection state (linear/exponential ramps in flight; forced to
        // desired value in editor sim via SetControlStateEditor).
        public double AoAcurrentControl;
        public double AoAcurrentFlap;
        public double AoAoffset;
        public double AoAdesiredControl;
        public double AoAdesiredFlap;

        // Deflected surface normal, used by FARControllableSurface.CalculateAoA in place
        // of part_transform.forward. Vector3d and initialised to forward to match the
        // instance-field default it backs.
        public Vector3d deflectedNormal = Vector3d.forward;

        // Cache of previous AoAoffset to skip Transform animation on tiny changes
        public double lastAoAoffset;

        // Control-effectiveness factors recomputed from part geometry each call
        public double PitchLocation;
        public double YawLocation;
        public double RollLocation;
        public double BrakeRudderLocation;
        public double BrakeRudderSide;
        public double AoAsign = 1.0;

        // Flap/spoiler control mapping
        public int flapLocation;
        public int spoilerLocation;

        // Shielded state: CheckShielded rewrites it from the deflection every trim step, and the solve
        // reads it (SetState, wing interaction) to decide whether to skip the surface. It must be
        // per-thread on the parallel path or those reads race. Seeded from the instance value.
        public bool IsShielded;

        // The surface's settings as a vessel snapshot captured them, for a snapshot prediction that deflects it for
        // control inputs of its own (FARControllableSurface.ApplySnapshotControls); null otherwise.
        public ControlSurfaceSettings Settings;

        /// <summary>The number of values <see cref="State" /> writes.</summary>
        public const int StateLength = 18;

        /// <summary>
        /// Every value a later call can read (all but the settings, fixed for a call) into buf from k on, or with load,
        /// set from there (see WingScratch.State); returns the index after the last.
        /// </summary>
        public int State(double[] buf, int k, bool load)
        {
            k = WingScratch.X(buf, k, ref AoAcurrentControl, load);
            k = WingScratch.X(buf, k, ref AoAcurrentFlap, load);
            k = WingScratch.X(buf, k, ref AoAoffset, load);
            k = WingScratch.X(buf, k, ref AoAdesiredControl, load);
            k = WingScratch.X(buf, k, ref AoAdesiredFlap, load);
            k = WingScratch.V(buf, k, ref deflectedNormal, load);
            k = WingScratch.X(buf, k, ref lastAoAoffset, load);
            k = WingScratch.X(buf, k, ref PitchLocation, load);
            k = WingScratch.X(buf, k, ref YawLocation, load);
            k = WingScratch.X(buf, k, ref RollLocation, load);
            k = WingScratch.X(buf, k, ref BrakeRudderLocation, load);
            k = WingScratch.X(buf, k, ref BrakeRudderSide, load);
            k = WingScratch.X(buf, k, ref AoAsign, load);
            { double v = flapLocation; k = WingScratch.X(buf, k, ref v, load); flapLocation = (int)v; }
            { double v = spoilerLocation; k = WingScratch.X(buf, k, ref v, load); spoilerLocation = (int)v; }
            { double v = IsShielded ? 1 : 0; k = WingScratch.X(buf, k, ref v, load); IsShielded = v != 0; }
            return k;
        }


        /// <summary>The deflection, control mapping and shielding of another slot (the flight's), for a prediction.</summary>
        public void CopyControlStateFrom(ControlSurfaceScratch src)
        {
            Settings = src.Settings;
            AoAcurrentControl = src.AoAcurrentControl;
            AoAcurrentFlap = src.AoAcurrentFlap;
            AoAoffset = src.AoAoffset;
            AoAdesiredControl = src.AoAdesiredControl;
            AoAdesiredFlap = src.AoAdesiredFlap;
            deflectedNormal = src.deflectedNormal;
            lastAoAoffset = src.lastAoAoffset;
            PitchLocation = src.PitchLocation;
            YawLocation = src.YawLocation;
            RollLocation = src.RollLocation;
            BrakeRudderLocation = src.BrakeRudderLocation;
            BrakeRudderSide = src.BrakeRudderSide;
            AoAsign = src.AoAsign;
            flapLocation = src.flapLocation;
            spoilerLocation = src.spoilerLocation;
            IsShielded = src.IsShielded;
        }
    }

    /// <summary>
    /// What FARControllableSurface's deflection for a control input reads from the part and the game besides its
    /// control mapping: the axis settings, the dynamic deflection settings, the fraction of the surface that moves, the
    /// body's sea-level density and the exposure the shielding check reads. Captured on the main thread with a vessel
    /// snapshot; never changed afterwards.
    /// </summary>
    public sealed class ControlSurfaceSettings
    {
        public float PitchAxis, YawAxis, RollAxis, BrakeRudder, MaxDeflect, PitchAxisDueToAoA, CtrlSurfFrac;
        public bool IsDynamicDeflection;
        // Whether flight moves the surface at all (FixedUpdate: a movable section, a controllable part).
        public bool Deflects;
        public float DynamicControlStartSpeed, Exponent, MinControl;
        public double AtmDensityASL;
        public double AreaExposedFactor, TotalExposedAreaFactor, S;
    }
}
