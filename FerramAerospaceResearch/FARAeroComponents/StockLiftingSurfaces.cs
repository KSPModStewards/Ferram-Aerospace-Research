/*
Ferram Aerospace Research
=========================
Stock lifting surfaces FAR leaves in place: their force in the editor's sums.

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.
 */

using System;
using System.Collections.Generic;
using System.Reflection;
using ferram4;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    /// <summary>
    ///     The stock lifting surfaces on a craft that FAR does not take over (ModuleLiftingSurface and its control
    ///     surface and airbrake subclasses: Breaking Ground's propeller, helicopter and fan blades, a kerbal in a seat,
    ///     mod parts that keep stock lift). Stock applies their lift and drag in flight on top of FAR's forces. A
    ///     snapshot of each surface, taken on the main thread, from which its force at any airflow is worked out as
    ///     stock's FixedUpdate works it out (ModuleLiftingSurface.GetLiftVector/GetDragVector and
    ///     ModuleControlSurface's split into a fixed and a deflected share), on any thread.
    /// </summary>
    internal sealed class StockLiftingSurfaces
    {
        internal sealed class Surface
        {
            public Part Part;
            public ModuleLiftingSurface Module;

            // world, at the snapshot: the lift axis (the transform axis times its sign) and the deflected share's
            public Vector3 LiftAxis, CtrlLiftAxis;

            // the share of the surface that deflects (ctrlSurfaceArea; 0 for a plain lifting surface)
            public float CtrlArea;

            // the deflected share's angle worked out on its own (deflected, or alwaysRecomputeLift); else stock gives
            // it the fixed share's (clamped one-sided for a surface not omnidirectional)
            public bool CtrlRecompute;

            public float Coeff;
            public bool Omnidirectional, PerpendicularOnly, InternalDrag;

            // an attach node with a part on it turns the surface off (nodeEnabled), or the part is shielded
            public bool Off;

            // world: where stock applies the lift and the drag
            public Vector3 LiftPoint, DragPoint;
            public ExactCurve Lift, LiftMach, Drag, DragMach;
        }

        private static readonly FieldInfo baseTransformField =
            typeof(ModuleLiftingSurface).GetField("baseTransform", BindingFlags.Instance | BindingFlags.NonPublic);

        private static readonly FieldInfo attachNodeField =
            typeof(ModuleLiftingSurface).GetField("attachNode", BindingFlags.Instance | BindingFlags.NonPublic);

        private static readonly FieldInfo ctrlSurfaceField =
            typeof(ModuleControlSurface).GetField("ctrlSurface", BindingFlags.Instance | BindingFlags.NonPublic);

        private static readonly FieldInfo deflectionField =
            typeof(ModuleControlSurface).GetField("deflection", BindingFlags.Instance | BindingFlags.NonPublic);

        // the thread-safe copies of the stock curves, by the curve they copy (main thread)
        private static readonly Dictionary<AnimationCurve, ExactCurve> curves = new Dictionary<AnimationCurve, ExactCurve>();

        public readonly Surface[] Surfaces;
        public readonly float LiftMultiplier, DragMultiplier;

        public static readonly StockLiftingSurfaces None = new StockLiftingSurfaces(new Surface[0]);

        private StockLiftingSurfaces(Surface[] surfaces)
        {
            Surfaces = surfaces;
            LiftMultiplier = PhysicsGlobals.LiftMultiplier;
            DragMultiplier = PhysicsGlobals.LiftDragMultiplier;
        }

        public bool Empty => Surfaces.Length == 0;

        /// <summary>Every stock lifting surface module on these parts (main thread).</summary>
        public static List<ModuleLiftingSurface> Find(IEnumerable<Part> parts)
        {
            var found = new List<ModuleLiftingSurface>();
            if (parts == null)
                return found;
            foreach (Part p in parts)
            {
                if (p == null)
                    continue;
                foreach (PartModule m in p.Modules)
                    if (m is ModuleLiftingSurface s)
                        found.Add(s);
            }

            return found;
        }

        /// <summary>The surfaces' geometry and coefficients as they are now (main thread).</summary>
        public static StockLiftingSurfaces Capture(List<ModuleLiftingSurface> modules)
        {
            if (modules == null || modules.Count == 0)
                return None;
            var list = new List<Surface>(modules.Count);
            foreach (ModuleLiftingSurface m in modules)
            {
                if (m == null || m.part == null)
                    continue;
                var t = baseTransformField?.GetValue(m) as Transform;
                if (t == null)
                    t = m.transform;
                Vector3 axis = m.transformDir == ModuleLiftingSurface.TransformDir.Z ? t.forward :
                               m.transformDir == ModuleLiftingSurface.TransformDir.Y ? t.up : t.right;
                axis *= m.transformSign;
                var s = new Surface
                {
                    Part = m.part,
                    Module = m,
                    LiftAxis = axis,
                    CtrlLiftAxis = axis,
                    Coeff = m.deflectionLiftCoeff,
                    Omnidirectional = m.omnidirectional,
                    PerpendicularOnly = m.perpendicularOnly,
                    InternalDrag = m.useInternalDragModel,
                    Off = m.part.ShieldedFromAirstream,
                    LiftPoint = m.part.partTransform.TransformPoint(m.part.CoLOffset),
                    DragPoint = m.part.partTransform.TransformPoint(m.part.CoPOffset),
                    Lift = Copy(m.liftCurve),
                    LiftMach = Copy(m.liftMachCurve),
                    Drag = Copy(m.dragCurve),
                    DragMach = Copy(m.dragMachCurve),
                };
                if (m.nodeEnabled && attachNodeField?.GetValue(m) is AttachNode node && node.attachedPart != null)
                    s.Off = true;
                if (m is ModuleControlSurface c)
                {
                    s.CtrlArea = c.ctrlSurfaceArea;
                    // the deflected share's axis turned by the deflection it holds (in the editor the deploy
                    // angle stock sets there; in flight the control's and the deploy angle's)
                    if (ctrlSurfaceField?.GetValue(c) is Transform && deflectionField?.GetValue(c) is float deflection)
                    {
                        s.CtrlLiftAxis = Quaternion.AngleAxis(deflection, t.rotation * Vector3.right) * axis;
                        // stock: when its section is at neutral (no deflection) and not alwaysRecomputeLift
                        s.CtrlRecompute = c.alwaysRecomputeLift || deflection != 0;
                    }
                    else
                    {
                        s.CtrlRecompute = true;
                    }
                }

                list.Add(s);
            }

            return list.Count == 0 ? None : new StockLiftingSurfaces(list.ToArray());
        }

        private static ExactCurve Copy(FloatCurve curve)
        {
            AnimationCurve c = curve?.Curve;
            if (c == null)
                return null;
            if (curves.TryGetValue(c, out ExactCurve copy) && copy.Matches(c))
                return copy;
            copy = new ExactCurve(c);
            curves[c] = copy;
            return copy;
        }

        private static float Eval(ExactCurve c, float t) => c == null ? 0 : c.Evaluate(t);

        /// <summary>
        ///     The surface's lift and drag (kN, world, the snapshot's axes) in air moving the part along velDir
        ///     (normalized, the part's own direction of motion) at dynamic pressure q (Pa) and Mach: stock's FixedUpdate.
        ///     Any thread.
        /// </summary>
        public void Force(Surface s, Vector3 velDir, double q, float mach, out Vector3 lift, out Vector3 drag)
        {
            lift = drag = Vector3.zero;
            if (s.Off || s.Coeff == 0)
                return;
            float liftDot = Vector3.Dot(velDir, s.LiftAxis);
            float absDot = s.Omnidirectional ? Mathf.Abs(liftDot) : Mathf.Clamp01(liftDot);
            float fixedShare = 1 - s.CtrlArea;
            if (fixedShare != 0)
            {
                lift += Lift(s, s.LiftAxis, velDir, liftDot, absDot, q, mach) * fixedShare;
                if (s.InternalDrag)
                    drag += Drag(s, velDir, absDot, q, mach) * fixedShare;
            }

            if (s.CtrlArea != 0)
            {
                // deflected, the absolute dot, omnidirectional or not, as stock does; undeflected the fixed share's
                float ctrlDot = s.CtrlRecompute ? Vector3.Dot(velDir, s.CtrlLiftAxis) : liftDot;
                float ctrlAbs = s.CtrlRecompute ? Mathf.Abs(ctrlDot) : absDot;
                lift += Lift(s, s.CtrlLiftAxis, velDir, ctrlDot, ctrlAbs, q, mach) * s.CtrlArea;
                if (s.InternalDrag)
                    drag += Drag(s, velDir, ctrlAbs, q, mach) * s.CtrlArea;
            }
        }

        private Vector3 Lift(Surface s, Vector3 axis, Vector3 velDir, float liftDot, float absDot, double q, float mach)
        {
            float scalar = Mathf.Sign(liftDot) * Eval(s.Lift, absDot) * Eval(s.LiftMach, mach) * s.Coeff;
            if (scalar == 0 || float.IsNaN(scalar))
                return Vector3.zero;
            scalar = (float)(q * (LiftMultiplier * scalar));
            Vector3 force = -axis * scalar;
            return s.PerpendicularOnly ? Vector3.ProjectOnPlane(force, -velDir) : force;
        }

        private Vector3 Drag(Surface s, Vector3 velDir, float absDot, double q, float mach)
        {
            float scalar = Eval(s.Drag, absDot) * Eval(s.DragMach, mach) * s.Coeff;
            if (scalar == 0 || float.IsNaN(scalar))
                return Vector3.zero;
            return -velDir * (float)(q * (scalar * DragMultiplier));
        }

        /// <summary>
        ///     The stock surfaces' force in flight (kN, world) as stock last applied it, each at its point (main thread).
        ///     Airbrakes (ModuleAeroSurface) are left out when FAR's part module already counts them.
        /// </summary>
        public static void AddFlightForces(List<ModuleLiftingSurface> modules, FARCenterQuery center, bool skipAirbrakes)
        {
            if (modules == null)
                return;
            foreach (ModuleLiftingSurface m in modules)
            {
                if (m == null || m.part == null || skipAirbrakes && m is ModuleAeroSurface || m.part.ShieldedFromAirstream)
                    continue;
                if (m.liftForce == Vector3.zero && m.dragForce == Vector3.zero)
                    continue;
                center.AddForce(m.part.partTransform.TransformPoint(m.part.CoLOffset), m.liftForce);
                center.AddForce(m.part.partTransform.TransformPoint(m.part.CoPOffset), m.dragForce);
            }
        }
    }
}
