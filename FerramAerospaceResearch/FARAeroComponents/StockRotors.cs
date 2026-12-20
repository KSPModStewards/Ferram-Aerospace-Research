/*
Ferram Aerospace Research
=========================
Breaking Ground rotors and servos on a flying vessel, for the stock lifting surfaces FAR shields when buried.

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.
 */

using System;
using System.Collections.Generic;
using System.Reflection;
using Expansions.Serenity;
using KSPCommunityFixes;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    /// <summary>
    ///     A flying vessel's Breaking Ground robotics, for FARDebugValues.buriedStockSurfaces (a lift fan in a hull):
    ///     <list type="bullet">
    ///         <item>
    ///             a rotor's blades (stock lifting surfaces with no voxels) all sweep the same disc: while it turns, if the
    ///             voxel test leaves any of them outside the craft none is shielded; stopped, each is on its own
    ///         </item>
    ///         <item>
    ///             a servo that moved (fan doors opened, wings folded) and has stopped asks for a voxelization with the
    ///             meshes taken where they are now: otherwise the voxel model keeps the parts where they were at the first
    ///             voxelization. Only on a craft with such blades (a servo elsewhere changes nothing the option tests)
    ///         </item>
    ///     </list>
    ///     Main thread, each physics step (FARVesselAero.FixedUpdate).
    /// </summary>
    internal sealed class StockRotors
    {
        // a rotor turning faster than this (rpm) sweeps its blades round
        private const float TurningRpm = 5;

        // a servo still when its moving half stays this close to where it was when last counted moving, for this many
        // physics steps (a slow creep moves the mark on as it goes: it is never still for good, nor missed)
        private const float StillMetres = 0.01f, StillDegrees = 0.5f;
        private const int StillSteps = 25;

        // a stopped servo's parts this far from where the voxel model has them: voxelize again
        private const float MovedMetres = 0.02f, MovedDegrees = 1;

        private static readonly FieldInfo rateField =
            typeof(BaseServo).GetField("transformRateOfMotion", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public);

        private sealed class Rotor
        {
            public ModuleRoboticServoRotor Module;
            public readonly List<FARAeroPartModule> Blades = new List<FARAeroPartModule>();
        }

        // a servo's moving half on its base: the same whichever half the craft is attached by
        private sealed class Servo
        {
            public Part Part;
            public Transform Moving;
            public Vector3 Pos, MarkPos, VoxelPos;
            public Quaternion Rot, MarkRot, VoxelRot;
            public int Still;
        }

        private readonly List<Rotor> rotors = new List<Rotor>();
        private readonly List<Servo> servos = new List<Servo>();
        private Vessel builtFor;
        private int builtParts = -1;

        // the option was off: the voxel model may have the servos anywhere, so the first build after asks for new meshes
        private bool wasOff;

        /// <summary>
        ///     The rule applied, and whether a stopped servo moved its parts away from the voxel model's (voxelize again,
        ///     the meshes taken anew)
        /// </summary>
        public bool FixedUpdate(Vessel vessel)
        {
            if (!FARDebugValues.buriedStockSurfaces || vessel == null || !HighLogic.LoadedSceneIsFlight)
            {
                Release();
                return false;
            }

            bool refresh = false;
            if (vessel != builtFor || vessel.parts.Count != builtParts)
            {
                Build(vessel);
                refresh = wasOff && servos.Count > 0;
                wasOff = false;
            }

            foreach (Rotor r in rotors)
            {
                bool turning = r.Module != null && Math.Abs(Rpm(r.Module)) > TurningRpm;
                bool anyOutside = false;
                foreach (FARAeroPartModule b in r.Blades)
                    if (b != null && !b.StockSurfaceInside)
                        anyOutside = true;
                foreach (FARAeroPartModule b in r.Blades)
                    if (b != null)
                        b.SetStockRotorExposed(turning && anyOutside);
            }

            foreach (Servo s in servos)
            {
                if (s.Part == null || s.Moving == null)
                    continue;
                Pose(s, out s.Pos, out s.Rot);
                if (Apart(s.Pos, s.Rot, s.MarkPos, s.MarkRot, StillMetres, StillDegrees))
                {
                    s.MarkPos = s.Pos;
                    s.MarkRot = s.Rot;
                    s.Still = 0;
                }
                else if (++s.Still == StillSteps &&
                         Apart(s.Pos, s.Rot, s.VoxelPos, s.VoxelRot, MovedMetres, MovedDegrees))
                {
                    refresh = true;
                }
            }

            return refresh;
        }

        /// <summary>A voxelization taking the meshes where they are now: the servos' parts are where the model has them</summary>
        public void MarkVoxelized()
        {
            foreach (Servo s in servos)
            {
                s.VoxelPos = s.Pos;
                s.VoxelRot = s.Rot;
            }
        }

        private void Build(Vessel vessel)
        {
            Release();
            // the servos where the voxel model has them, kept across a rebuild (a part lost or added)
            var known = new Dictionary<Part, Servo>();
            foreach (Servo s in servos)
                if (s.Part != null)
                    known[s.Part] = s;
            servos.Clear();
            rotors.Clear();
            builtFor = vessel;
            builtParts = vessel.parts.Count;

            var byRotor = new Dictionary<Part, Rotor>();
            bool anyBlade = false;
            foreach (Part p in vessel.parts)
            {
                if (p == null)
                    continue;
                if (p.FindModuleImplementingFast<BaseServo>() is BaseServo servo && servo.MovingObject() is GameObject moving &&
                    (p.parent != null || p.children.Count > 0))
                {
                    var s = new Servo { Part = p, Moving = moving.transform };
                    Pose(s, out s.Pos, out s.Rot);
                    s.MarkPos = s.Pos;
                    s.MarkRot = s.Rot;
                    if (known.TryGetValue(p, out Servo old))
                    {
                        s.VoxelPos = old.VoxelPos;
                        s.VoxelRot = old.VoxelRot;
                    }
                    else
                    {
                        s.VoxelPos = s.Pos;
                        s.VoxelRot = s.Rot;
                    }

                    servos.Add(s);
                }

                // a stock lifting surface with no voxels of its own (the option's parts); a blade if under a rotor
                if (p.FindModuleImplementingFast<ModuleLiftingSurface>() == null ||
                    p.FindModuleImplementingFast<FARPartGeometry.GeometryPartModule>() != null ||
                    !(p.FindModuleImplementingFast<FARAeroPartModule>() is FARAeroPartModule aero))
                    continue;
                anyBlade = true;
                for (Part q = p.parent; q != null; q = q.parent)
                {
                    if (!(q.FindModuleImplementingFast<ModuleRoboticServoRotor>() is ModuleRoboticServoRotor rm))
                        continue;
                    if (!byRotor.TryGetValue(q, out Rotor r))
                    {
                        r = new Rotor { Module = rm };
                        byRotor[q] = r;
                        rotors.Add(r);
                    }

                    r.Blades.Add(aero);
                    break;
                }
            }

            // no such parts: no servo can change what the option tests, and none asks for a voxelization
            if (!anyBlade)
                servos.Clear();
        }

        // the blades back to the voxel test's answer alone
        private void Release()
        {
            foreach (Rotor r in rotors)
                foreach (FARAeroPartModule b in r.Blades)
                    if (b != null)
                        b.SetStockRotorExposed(false);
            if (!FARDebugValues.buriedStockSurfaces)
            {
                wasOff = true;
                rotors.Clear();
                servos.Clear();
                builtFor = null;
                builtParts = -1;
            }
        }

        private static float Rpm(ModuleRoboticServoRotor r) =>
            rateField != null ? (float)rateField.GetValue(r) : r.normalizedOutput * r.rpmLimit;

        // a servo's moving half on its base (the part's own transform)
        private static void Pose(Servo s, out Vector3 pos, out Quaternion rot)
        {
            Transform t = s.Part.transform;
            pos = t.InverseTransformPoint(s.Moving.position);
            rot = Quaternion.Inverse(t.rotation) * s.Moving.rotation;
        }

        private static bool Apart(Vector3 pos, Quaternion rot, Vector3 pos0, Quaternion rot0, float metres, float degrees) =>
            (pos - pos0).sqrMagnitude > metres * metres || Quaternion.Angle(rot, rot0) > degrees;
    }
}
