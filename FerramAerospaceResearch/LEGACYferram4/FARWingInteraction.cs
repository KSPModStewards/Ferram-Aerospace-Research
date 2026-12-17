/*
Ferram Aerospace Research v0.17.0.0 "Maxwell"
=========================
Aerodynamics model for Kerbal Space Program

Copyright 2022, Michael Ferrara, aka Ferram4

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   Ferram Aerospace Research is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with Ferram Aerospace Research.  If not, see <http://www.gnu.org/licenses/>.

   Serious thanks:		a.g., for tons of bugfixes and code-refactorings
				stupid_chris, for the RealChuteLite implementation
            			Taverius, for correcting a ton of incorrect values
				Tetryds, for finding lots of bugs and issues and not letting me get away with them, and work on example crafts
            			sarbian, for refactoring code for working with MechJeb, and the Module Manager updates
            			ialdabaoth (who is awesome), who originally created Module Manager
                        	Regex, for adding RPM support
				DaMichel, for some ferramGraph updates and some control surface-related features
            			Duxwing, for copy editing the readme

   CompatibilityChecker by Majiir, BSD 2-clause http://opensource.org/licenses/BSD-2-Clause

   Part.cfg changes powered by sarbian & ialdabaoth's ModuleManager plugin; used with permission
	http://forum.kerbalspaceprogram.com/threads/55219

   ModularFLightIntegrator by Sarbian, Starwaster and Ferram4, MIT: http://opensource.org/licenses/MIT
	http://forum.kerbalspaceprogram.com/threads/118088

   Toolbar integration powered by blizzy78's Toolbar plugin; used with permission
	http://forum.kerbalspaceprogram.com/threads/60863
 */

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using FerramAerospaceResearch;
using FerramAerospaceResearch.Threading;
using UnityEngine;

// ReSharper disable once CheckNamespace
namespace ferram4
{
    public class FARWingInteraction
    {
        private static readonly RaycastHitComparer _comparer = new RaycastHitComparer();


        private static FloatCurve wingCamberFactor;
        private static FloatCurve wingCamberMoment;

        // The camber curves as every slot evaluates them: exact copies any thread can evaluate (see ExactCurve).
        private static volatile ExactCurve wingCamberFactorExact;
        private static volatile ExactCurve wingCamberMomentExact;
        private static readonly object camberLock = new object();

        // the root mid-chord (part space) and side the rays start from: a procedural wing (B9) sets them as it builds
        // and edits its shape, after this was made, so they are taken again on every update
        private Vector3 rootChordMidLocal;
        private short srfAttachFlipped;

        private FARWingAerodynamicModel parentWingModule;
        private Part parentWingPart;
        private Vector3 rootChordMidPt;

        private List<FARWingAerodynamicModel> nearbyWingModulesForwardList = new List<FARWingAerodynamicModel>();
        private List<FARWingAerodynamicModel> nearbyWingModulesBackwardList = new List<FARWingAerodynamicModel>();
        private List<FARWingAerodynamicModel> nearbyWingModulesLeftwardList = new List<FARWingAerodynamicModel>();
        private List<FARWingAerodynamicModel> nearbyWingModulesRightwardList = new List<FARWingAerodynamicModel>();

        private List<double> nearbyWingModulesForwardInfluence = new List<double>();
        private List<double> nearbyWingModulesBackwardInfluence = new List<double>();
        private List<double> nearbyWingModulesLeftwardInfluence = new List<double>();
        private List<double> nearbyWingModulesRightwardInfluence = new List<double>();

        private double forwardExposure;
        private double backwardExposure;
        private double leftwardExposure;
        private double rightwardExposure;

        public FARWingInteraction(
            FARWingAerodynamicModel parentModule,
            Part parentPart,
            Vector3 rootChordMid,
            short srfAttachNegative
        )
        {
            parentWingModule = parentModule;
            parentWingPart = parentPart;
            rootChordMidLocal = rootChordMid;
            srfAttachFlipped = srfAttachNegative;

            GenerateCamberCurves();
        }

        /// <summary>Builds the camber curves and their exact copies once. Harmless to call again.</summary>
        public static void GenerateCamberCurves()
        {
            if (wingCamberMomentExact != null)
                return;
            lock (camberLock)
            {
                if (wingCamberMomentExact == null)
                    BuildCamberCurves();
            }
        }

        private static void BuildCamberCurves()
        {
            if (wingCamberFactor == null)
            {
                wingCamberFactor = new FloatCurve();
                wingCamberFactor.Add(0, 0);
                for (double i = 0.1; i <= 0.9; i += 0.1)
                {
                    double tmp = i * 2;
                    tmp--;
                    tmp = Math.Acos(tmp);

                    tmp -= Math.Sin(tmp);
                    tmp /= Math.PI;
                    tmp = 1 - tmp;

                    wingCamberFactor.Add((float)i, (float)tmp);
                }

                wingCamberFactor.Add(1, 1);
            }

            if (wingCamberMoment == null)
            {
                wingCamberMoment = new FloatCurve();
                for (double i = 0; i <= 1; i += 0.1)
                {
                    double tmp = i * 2;
                    tmp--;
                    tmp = Math.Acos(tmp);

                    tmp = (Math.Sin(2 * tmp) - 2 * Math.Sin(tmp)) / (8 * (Math.PI - tmp + Math.Sin(tmp)));

                    wingCamberMoment.Add((float)i, (float)tmp);
                }
            }

            wingCamberFactorExact = new ExactCurve(wingCamberFactor);
            wingCamberMomentExact = new ExactCurve(wingCamberMoment);
        }

        // Per-call mutable state lives in _scratch so multiple threads can evaluate
        // independent (Mach, altitude) cells against the same FARWingInteraction
        // instance using their own scratch. Thread-local so each worker in the parallel
        // sweep gets its own; the single-threaded paths use the calling (main) thread's.
        // Public properties delegate to scratch.
        // Per-thread-slot scratch (see SimThreadContext) - an array index is much cheaper than
        // ThreadLocal.Value under Mono. Each slot is single-threaded, so the lazy create is safe.
        private readonly WingInteractionScratch[] _scratchSlots =
            new WingInteractionScratch[SimThreadContext.MaxSlots];

        /// <summary>
        /// Puts the calling thread's slot (a prediction's) back to the fixed starting state. The wing's lift slope reads
        /// ARFactor before the orientation update refreshes it, so a stale slot would carry the last call into this one.
        /// </summary>
        internal void BeginPredictionState()
        {
            int s = SimThreadContext.Slot;
            WingInteractionScratch sc = _scratchSlots[s];
            if (sc == null)
                _scratchSlots[s] = new WingInteractionScratch();
            else
                sc.Reset();
        }

        internal WingInteractionScratch _scratch
        {
            get
            {
                int s = SimThreadContext.Slot;
                WingInteractionScratch sc = _scratchSlots[s];
                if (sc == null)
                {
                    sc = new WingInteractionScratch();
                    _scratchSlots[s] = sc;
                }

                return sc;
            }
        }

        public double EffectiveUpstreamMAC => _scratch.EffectiveUpstreamMAC;
        public double EffectiveUpstreamb_2 => _scratch.EffectiveUpstreamb_2;
        public double EffectiveUpstreamLiftSlope => _scratch.EffectiveUpstreamLiftSlope;
        public double EffectiveUpstreamArea => _scratch.EffectiveUpstreamArea;
        public double EffectiveUpstreamStall => _scratch.EffectiveUpstreamStall;
        public double EffectiveUpstreamCosSweepAngle => _scratch.EffectiveUpstreamCosSweepAngle;
        public double EffectiveUpstreamAoAMax => _scratch.EffectiveUpstreamAoAMax;
        public double EffectiveUpstreamAoA => _scratch.EffectiveUpstreamAoA;
        public double EffectiveUpstreamCd0 => _scratch.EffectiveUpstreamCd0;
        public double EffectiveUpstreamInfluence => _scratch.EffectiveUpstreamInfluence;
        public bool HasWingsUpstream => _scratch.HasWingsUpstream;

        /// <summary>
        ///     The mean chord of the wings right behind this one (a control surface behind its panel): each one's mean chord
        ///     by the share of this one's trailing edge it covers. Main thread (the lists change when the interactions update).
        /// </summary>
        /// <summary>
        ///     The chord of the wings in line with this one along the flow (each one's MAC by the share of this panel's
        ///     edge it covers, shielded ones apart): ahead, upstream as the flow comes (wingForwardDir, the flow's
        ///     component along the part's forward axis), and behind. A wing cut chordwise into panels - a wing and the
        ///     control surface on its trailing edge - is one section of their chords together. Any thread: the lists are
        ///     only read.
        /// </summary>
        internal void ChordsInLine(double wingForwardDir, out double ahead, out double behind)
        {
            bool fromFront = wingForwardDir > 0;
            ahead = ChordOf(fromFront ? nearbyWingModulesForwardList : nearbyWingModulesBackwardList,
                            fromFront ? nearbyWingModulesForwardInfluence : nearbyWingModulesBackwardInfluence);
            behind = ChordOf(fromFront ? nearbyWingModulesBackwardList : nearbyWingModulesForwardList,
                             fromFront ? nearbyWingModulesBackwardInfluence : nearbyWingModulesForwardInfluence);
        }

        private static double ChordOf(List<FARWingAerodynamicModel> wings, List<double> influence)
        {
            if (wings == null || influence == null)
                return 0;
            double chord = 0;
            for (int i = 0; i < wings.Count && i < influence.Count; i++)
            {
                FARWingAerodynamicModel w = wings[i];
                if (IsGone(w) || w.GetShielded())
                    continue;
                chord += influence[i] * w.MAC_actual;
            }

            return chord;
        }

        public double DownstreamChord()
        {
            double chord = 0;
            if (nearbyWingModulesBackwardList == null)
                return 0;
            for (int i = 0; i < nearbyWingModulesBackwardList.Count; i++)
                chord += nearbyWingModulesBackwardInfluence[i] * nearbyWingModulesBackwardList[i].MAC_actual;
            return chord;
        }

        /// <summary>
        ///     The thickness ratio of the section this wing is the back of: the wings right ahead of it (a control surface's
        ///     panel) by the share of its leading edge each covers, its own over the rest. Main thread.
        /// </summary>
        public double SectionThicknessRatio(double own)
        {
            if (nearbyWingModulesForwardList == null || nearbyWingModulesForwardInfluence == null)
                return own;
            double tc = 0, covered = 0;
            for (int i = 0; i < nearbyWingModulesForwardList.Count && i < nearbyWingModulesForwardInfluence.Count; i++)
            {
                FARWingAerodynamicModel w = nearbyWingModulesForwardList[i];
                if (w is null)
                    continue;
                double influence = nearbyWingModulesForwardInfluence[i];
                tc += influence * w.ThicknessRatio;
                covered += influence;
            }

            covered = covered.Clamp(0, 1);
            return covered > 0 ? tc + (1 - covered) * own : own;
        }

        /// <summary>The wings right behind this one, main thread.</summary>
        public List<FARWingAerodynamicModel> DownstreamWings => nearbyWingModulesBackwardList;

        /// <summary>
        ///     The wings whose state on the slot a force call of this one reads, added to into: the neighbours in the four
        ///     directions (CalculateEffectsOfUpstreamWing) and the wing whose downwash it takes (DownwashAngle). Everything
        ///     else it reads of other wings is their geometry.
        /// </summary>
        internal void AddStateSources(List<FARWingAerodynamicModel> into)
        {
            AddSources(into, nearbyWingModulesForwardList);
            AddSources(into, nearbyWingModulesBackwardList);
            AddSources(into, nearbyWingModulesLeftwardList);
            AddSources(into, nearbyWingModulesRightwardList);
            DownwashSource src = DownwashFrom();
            if (src != null)
                into.AddRange(src.Wings);
        }

        private static void AddSources(List<FARWingAerodynamicModel> into, List<FARWingAerodynamicModel> wings)
        {
            if (wings != null)
                into.AddRange(wings);
        }

        public double ARFactor => _scratch.ARFactor;

        // Set from the neighboring parts when the vessel changes (UpdateWingInteraction), not per evaluation, so
        // it is shared by every slot; in the scratch, slots other than 0 read the default of 1.
        public double ClInterferenceFactor { get; private set; } = 1;

        public void Destroy()
        {
            nearbyWingModulesForwardList = nearbyWingModulesBackwardList =
                                               nearbyWingModulesLeftwardList = nearbyWingModulesRightwardList = null;
            nearbyWingModulesForwardInfluence = nearbyWingModulesBackwardInfluence =
                                                    nearbyWingModulesLeftwardInfluence =
                                                        nearbyWingModulesRightwardInfluence = null;
            parentWingModule = null;
            parentWingPart = null;
        }

        /// <summary>
        ///     Called when plane is stopped to get rid of old wing interaction data
        /// </summary>
        public void ResetWingInteractions()
        {
            _scratch.EffectiveUpstreamLiftSlope = 0;
            _scratch.EffectiveUpstreamStall = 0;
            _scratch.EffectiveUpstreamCosSweepAngle = 0;
            _scratch.EffectiveUpstreamAoAMax = 0;
            _scratch.EffectiveUpstreamAoA = 0;
            _scratch.EffectiveUpstreamCd0 = 0;
            _scratch.EffectiveUpstreamInfluence = 0;
        }

        /// <summary>
        ///     Recalculates all nearby wings; call when vessel has changed shape
        /// </summary>
        /// <param name="VesselPartList">A list of all parts on this vessel</param>
        /// <param name="isSmallSrf">
        ///     If a part should be considered a small attachable surface, like an aileron, elevator, etc;
        ///     used to calculate nearby wings properly
        /// </param>
        public void UpdateWingInteraction(List<Part> VesselPartList, bool isSmallSrf)
        {
            float flt_MAC = (float)parentWingModule.MAC_actual;
            float flt_b_2 = (float)parentWingModule.b_2_actual;
            float flt_TaperRatio = (float)parentWingModule.TaperRatio;
            float flt_MidChordSweep = (float)parentWingModule.MidChordSweep;

            FARWingAerodynamicModel[] nearbyWingModulesForward;
            FARWingAerodynamicModel[] nearbyWingModulesBackward;
            FARWingAerodynamicModel[] nearbyWingModulesLeftward;
            FARWingAerodynamicModel[] nearbyWingModulesRightward;

            if (parentWingPart == null)
                return;

            rootChordMidLocal = parentWingModule.rootMidChordOffsetFromOrig;
            srfAttachFlipped = parentWingModule.srfAttachNegative;
            rootChordMidPt = parentWingPart.partTransform.position +
                             parentWingPart.partTransform.TransformDirection(rootChordMidLocal);

            Vector3 up = parentWingPart.partTransform.up;
            Vector3 right = parentWingPart.partTransform.right;
            if (isSmallSrf)
            {
                // a surface attached by its hinge (a control surface), with linear flap lift: rays along its span, so one
                // hung behind several wing panels finds all of them; else one ray from its middle, as before
                if (FARDebugValues.linearFlapLift)
                {
                    forwardExposure = ExposureSmallSrfAlongSpan(out nearbyWingModulesForward, up, VesselPartList, flt_MAC, flt_b_2);
                    backwardExposure = ExposureSmallSrfAlongSpan(out nearbyWingModulesBackward, -up, VesselPartList, flt_MAC, flt_b_2);
                }
                else
                {
                    forwardExposure = ExposureSmallSrf(out nearbyWingModulesForward, up, VesselPartList, flt_MAC, flt_MAC);

                    backwardExposure =
                        ExposureSmallSrf(out nearbyWingModulesBackward, -up, VesselPartList, flt_MAC, flt_MAC);
                }

                leftwardExposure =
                    ExposureSmallSrf(out nearbyWingModulesLeftward, -right, VesselPartList, flt_b_2, flt_MAC);

                rightwardExposure =
                    ExposureSmallSrf(out nearbyWingModulesRightward, right, VesselPartList, flt_b_2, flt_MAC);
            }
            else
            {
                forwardExposure = ExposureInChordDirection(out nearbyWingModulesForward,
                                                           up,
                                                           VesselPartList,
                                                           flt_b_2,
                                                           flt_MAC,
                                                           flt_MidChordSweep);

                backwardExposure = ExposureInChordDirection(out nearbyWingModulesBackward,
                                                            -up,
                                                            VesselPartList,
                                                            flt_b_2,
                                                            flt_MAC,
                                                            flt_MidChordSweep);

                leftwardExposure = ExposureInSpanDirection(out nearbyWingModulesLeftward,
                                                           -right,
                                                           VesselPartList,
                                                           flt_b_2,
                                                           flt_MAC,
                                                           flt_TaperRatio,
                                                           flt_MidChordSweep);

                rightwardExposure = ExposureInSpanDirection(out nearbyWingModulesRightward,
                                                            right,
                                                            VesselPartList,
                                                            flt_b_2,
                                                            flt_MAC,
                                                            flt_TaperRatio,
                                                            flt_MidChordSweep);
            }

            CompressArrayToList(nearbyWingModulesForward,
                                ref nearbyWingModulesForwardList,
                                ref nearbyWingModulesForwardInfluence);
            CompressArrayToList(nearbyWingModulesBackward,
                                ref nearbyWingModulesBackwardList,
                                ref nearbyWingModulesBackwardInfluence);
            CompressArrayToList(nearbyWingModulesLeftward,
                                ref nearbyWingModulesLeftwardList,
                                ref nearbyWingModulesLeftwardInfluence);
            CompressArrayToList(nearbyWingModulesRightward,
                                ref nearbyWingModulesRightwardList,
                                ref nearbyWingModulesRightwardInfluence);

            //This part handles effects of biplanes, triplanes, etc.
            double ClCdInterference = 0;
            Vector3 forward = parentWingPart.partTransform.forward;
            ClCdInterference += 0.5f * WingInterference(forward, VesselPartList, flt_b_2);
            ClCdInterference += 0.5f * WingInterference(-forward, VesselPartList, flt_b_2);

            ClInterferenceFactor = ClCdInterference;
            vesselParts = VesselPartList;
            InvalidateWingGroups(parentWingPart);
        }

        //This updates the interactions of all wings near this one; call this one when something changes rather than all of them at once
        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public HashSet<FARWingAerodynamicModel> UpdateNearbyWingInteractions(
        //     HashSet<FARWingAerodynamicModel> wingsHandled
        // )
        // {
        //     //Hashset to avoid repeating the same one affected

        //     foreach (FARWingAerodynamicModel w in nearbyWingModulesForwardList)
        //     {
        //         if (wingsHandled.Contains(w))
        //             continue;
        //         w.UpdateThisWingInteractions();
        //         wingsHandled.Add(w);
        //     }

        //     foreach (FARWingAerodynamicModel w in nearbyWingModulesBackwardList)
        //     {
        //         if (wingsHandled.Contains(w))
        //             continue;
        //         w.UpdateThisWingInteractions();
        //         wingsHandled.Add(w);
        //     }

        //     foreach (FARWingAerodynamicModel w in nearbyWingModulesRightwardList)
        //     {
        //         if (wingsHandled.Contains(w))
        //             continue;
        //         w.UpdateThisWingInteractions();
        //         wingsHandled.Add(w);
        //     }

        //     foreach (FARWingAerodynamicModel w in nearbyWingModulesLeftwardList)
        //     {
        //         if (wingsHandled.Contains(w))
        //             continue;
        //         w.UpdateThisWingInteractions();
        //         wingsHandled.Add(w);
        //     }

        //     return wingsHandled;
        // }

        /// <summary>
        ///     Finds every wing's group again, on every vessel: call when the model changes
        /// </summary>
        internal static void InvalidateWingGroups()
        {
            globalGeneration++;
            BumpLookups();
        }

        /// <summary>
        ///     Finds the groups of this part's vessel again: call when its shape, or which of its panels are shielded, may
        ///     have changed
        /// </summary>
        internal static void InvalidateWingGroups(Part part)
        {
            BumpLookups();
            if (part == null)
            {
                globalGeneration++;
                return;
            }

            int key = WingGroup.FrameOf(part).GetInstanceID();
            if (!vesselGenerations.TryGetValue(key, out int g) && vesselGenerations.Count > 4096)
                ForgetVessels();
            vesselGenerations[key] = g + 1;
        }

        // bumped whenever a panel's group, or what its group reads of the body, may have changed: a generation, a group
        // built, a vessel's planform sections made again (VehicleAerodynamics, on a voxelization's thread). The panels'
        // lookups below are kept for the frame they were made in while it holds
        private static int lookupStamp;

        internal static void BumpLookups() => Interlocked.Increment(ref lookupStamp);

        private static int LookupStamp => Volatile.Read(ref lookupStamp);

        // the groups' generation: one count for each vessel (by its root part), plus one for all of them
        private static int globalGeneration;
        private static readonly Dictionary<int, int> vesselGenerations = new Dictionary<int, int>();

        /// <summary>
        ///     Forgets the vessels' counts (kept by root part, which vessels come and go by): every generation from here
        ///     on is past all before, so no group built before is current
        /// </summary>
        internal static void ForgetVessels()
        {
            int most = 0;
            foreach (int g in vesselGenerations.Values)
                most = Math.Max(most, g);
            globalGeneration += most + 1;
            vesselGenerations.Clear();
            BumpLookups();
        }

        private static int GenerationOf(Part part)
        {
            if (part == null)
                return globalGeneration;
            vesselGenerations.TryGetValue(WingGroup.FrameOf(part).GetInstanceID(), out int g);
            return globalGeneration + g;
        }

        // whether a group was built for this part's vessel as it is now
        private static bool Current(WingGroup g, Part part) =>
            g != null && part != null && g.Frame == WingGroup.FrameOf(part) && g.Generation == GenerationOf(part);

        private void CompressArrayToList(
            FARWingAerodynamicModel[] arrayIn,
            ref List<FARWingAerodynamicModel> moduleList,
            ref List<double> associatedInfluences
        )
        {
            moduleList.Clear();
            associatedInfluences.Clear();
            double influencePerIndex = 1 / (double)arrayIn.Length;

            Vector3 forward = parentWingPart.partTransform.forward;
            foreach (FARWingAerodynamicModel w in arrayIn)
            {
                if (w is null)
                    continue;
                bool foundModule = false;
                double influence = influencePerIndex * Math.Abs(Vector3.Dot(forward, w.part.partTransform.forward));
                for (int j = 0; j < moduleList.Count; j++)
                {
                    if (moduleList[j] != w)
                        continue;
                    associatedInfluences[j] += influence;
                    foundModule = true;
                    break;
                }

                if (foundModule)
                    continue;

                moduleList.Add(w);
                associatedInfluences.Add(influence);
            }
        }

        private double WingInterference(Vector3 rayDirection, List<Part> PartList, float dist)
        {
            double interferenceValue = 1;

            var ray = new Ray
            {
                origin = parentWingModule.WingCentroid(),
                direction = rayDirection
            };


            var hit = new RaycastHit();

            bool gotSomething = false;

            hit.distance = 0;
            RaycastHit[] hits = Physics.RaycastAll(ray, dist, FARAeroUtil.RaycastMask);
            foreach (RaycastHit h in hits)
            {
                if (h.collider == null)
                    continue;
                foreach (Part p in PartList)
                {
                    if (p == null)
                        continue;

                    if (p == parentWingPart)
                        continue;

                    var w = p.GetComponent<FARWingAerodynamicModel>();

                    if (w != null)
                    {
                        Collider[] colliders = w.PartColliders;

                        // ReSharper disable once LoopCanBeConvertedToQuery -> closure
                        foreach (Collider collider in colliders)
                            if (h.collider == collider && h.distance > 0)
                            {
                                double tmp = h.distance / dist;
                                tmp = tmp.Clamp(0, 1);
                                double tmp2 =
                                    Math.Abs(Vector3.Dot(parentWingPart.partTransform.forward,
                                                         w.part.partTransform.forward));
                                tmp = 1 - (1 - tmp) * tmp2;
                                interferenceValue = Math.Min(tmp, interferenceValue);
                                gotSomething = true;

                                break;
                            }
                    }

                    if (gotSomething)
                        break;
                }
            }

            return interferenceValue;
        }

        private double ExposureInChordDirection(
            out FARWingAerodynamicModel[] nearbyWings,
            Vector3 rayDirection,
            List<Part> vesselPartList,
            float b_2,
            float MAC,
            float MidChordSweep
        )
        {
            var ray = new Ray {direction = rayDirection};

            nearbyWings = new FARWingAerodynamicModel[5];

            double exposure = 1;
            Vector3 partTransformRight = parentWingPart.partTransform.right;
            Vector3 partTransformUp = parentWingPart.partTransform.up;
            for (int i = 0; i < 5; i++)
            {
                //shift the raycast origin along the midchord line
                ray.origin = rootChordMidPt +
                             (float)(i * 0.2 + 0.1) *
                             -b_2 *
                             (partTransformRight * srfAttachFlipped +
                              partTransformUp * (float)Math.Tan(MidChordSweep * FARMathUtil.deg2rad));

                RaycastHit[] hits = Physics.RaycastAll(ray, MAC, FARAeroUtil.RaycastMask);

                nearbyWings[i] = ExposureHitDetectionAndWingDetection(hits, vesselPartList, ref exposure, 0.2);
            }

            return exposure;
        }

        private double ExposureInSpanDirection(
            out FARWingAerodynamicModel[] nearbyWings,
            Vector3 rayDirection,
            List<Part> vesselPartList,
            float b_2,
            float MAC,
            float TaperRatio,
            float MidChordSweep
        )
        {
            var ray = new Ray {direction = rayDirection};

            nearbyWings = new FARWingAerodynamicModel[5];

            double exposure = 1;

            Vector3 partTransformRight = parentWingPart.partTransform.right;
            Vector3 partTransformUp = parentWingPart.partTransform.up;
            for (int i = 0; i < 5; i++)
            {
                //shift the origin along the midchord line
                ray.origin = rootChordMidPt +
                             0.5f *
                             -b_2 *
                             (partTransformRight * srfAttachFlipped +
                              partTransformUp * (float)Math.Tan(MidChordSweep * FARMathUtil.deg2rad));

                float chord_length = 2 * MAC / (1 + TaperRatio); //first, calculate the root chord

                //determine the chord length based on how far down the span it is
                chord_length = chord_length * (1 - 0.5f) + TaperRatio * chord_length * 0.5f;

                ray.origin += chord_length * (-0.4f + 0.2f * i) * partTransformUp;

                RaycastHit[] hits = Physics.RaycastAll(ray, b_2, FARAeroUtil.RaycastMask);

                nearbyWings[i] = ExposureHitDetectionAndWingDetection(hits, vesselPartList, ref exposure, 0.2);
            }

            return exposure;
        }

        private double ExposureSmallSrf(
            out FARWingAerodynamicModel[] nearbyWings,
            Vector3 rayDirection,
            List<Part> vesselPartList,
            float rayCastDist,
            float MAC
        )
        {
            var ray = new Ray {direction = rayDirection};

            nearbyWings = new FARWingAerodynamicModel[1];

            double exposure = 1;
            ray.origin = rootChordMidPt - MAC * 0.7f * parentWingPart.partTransform.up;

            RaycastHit[] hits = Physics.RaycastAll(ray.origin, ray.direction, rayCastDist, FARAeroUtil.RaycastMask);

            nearbyWings[0] = ExposureHitDetectionAndWingDetection(hits, vesselPartList, ref exposure, 1);

            return exposure;
        }

        // ExposureSmallSrf's ray from five points along the surface's span (its middle at the part's origin): each a fifth
        private double ExposureSmallSrfAlongSpan(
            out FARWingAerodynamicModel[] nearbyWings,
            Vector3 rayDirection,
            List<Part> vesselPartList,
            float MAC,
            float b_2
        )
        {
            nearbyWings = new FARWingAerodynamicModel[5];
            double exposure = 1;
            Vector3 right = parentWingPart.partTransform.right;
            Vector3 start = rootChordMidPt - MAC * 0.7f * parentWingPart.partTransform.up;
            for (int i = 0; i < 5; i++)
            {
                Vector3 origin = start + right * (b_2 * (i * 0.2f - 0.4f));
                RaycastHit[] hits = Physics.RaycastAll(origin, rayDirection, MAC, FARAeroUtil.RaycastMask);
                nearbyWings[i] = ExposureHitDetectionAndWingDetection(hits, vesselPartList, ref exposure, 0.2);
            }

            return exposure;
        }

        private FARWingAerodynamicModel ExposureHitDetectionAndWingDetection(
            RaycastHit[] hits,
            List<Part> vesselPartList,
            ref double exposure,
            double exposureDecreasePerHit
        )
        {
            bool firstHit = true;
            double wingInteractionFactor = 0;

            FARWingAerodynamicModel wingHit = null;

            RaycastHit[] sortedHits = SortHitsByDistance(hits);
            foreach (RaycastHit h in sortedHits)
            {
                bool gotSomething = false;
                if (h.collider == null)
                    continue;
                foreach (Part p in vesselPartList)
                {
                    if (p == null || p == parentWingPart)
                        continue;

                    var farModule = p.GetComponent<FARPartModule>();

                    Collider[] colliders;

                    if (!(farModule is null))
                    {
                        colliders = farModule.PartColliders;
                        if (colliders == null)
                        {
                            farModule.TriggerPartColliderUpdate();
                            colliders = farModule.PartColliders;
                        }
                    }
                    else
                    {
                        colliders = new[] {p.collider};
                    }

                    // ReSharper disable once LoopCanBeConvertedToQuery -> closure
                    foreach (Collider collider in colliders)
                        if (h.collider == collider && h.distance > 0)
                        {
                            if (firstHit)
                            {
                                exposure -= exposureDecreasePerHit;
                                firstHit = false;
                            }

                            var hitModule = p.GetComponent<FARWingAerodynamicModel>();
                            if (hitModule != null)
                            {
                                double tmp =
                                    Math.Abs(Vector3.Dot(p.transform.forward, parentWingPart.partTransform.forward));
                                if (tmp > wingInteractionFactor + 0.01)
                                {
                                    wingInteractionFactor = tmp;
                                    wingHit = hitModule;
                                }
                            }

                            gotSomething = true;
                            break;
                        }

                    if (gotSomething)
                        break;
                }
            }

            return wingHit;
        }

        private static RaycastHit[] SortHitsByDistance(RaycastHit[] unsortedList)
        {
            List<RaycastHit> sortedHits = unsortedList.ToList();

            sortedHits.Sort(_comparer);

            return sortedHits.ToArray();
        }

        private bool DetermineWingsUpstream(double wingForwardDir, double wingRightwardDir)
        {
            if (wingForwardDir > 0)
            {
                if (nearbyWingModulesForwardList.Count > 0)
                    return true;
            }
            else
            {
                if (nearbyWingModulesBackwardList.Count > 0)
                    return true;
            }

            if (wingRightwardDir > 0)
            {
                if (nearbyWingModulesRightwardList.Count > 0)
                    return true;
            }
            else
            {
                if (nearbyWingModulesLeftwardList.Count > 0)
                    return true;
            }

            return false;
        }


        /// <summary>
        ///     Accounts for increments in lift due to camber changes from upstream wings, and returns changes for this wing part;
        ///     returns true if there are wings in front of it
        /// </summary>
        /// <param name="thisWingAoA">AoA of this wing in rad</param>
        /// <param name="thisWingMachNumber">Mach Number of this wing in rad</param>
        /// <param name="parallelInPlaneLocal">Local coordinate system (right, forward, ..)</param>
        /// <param name="ACweight">Weighting value for applying ACshift</param>
        /// <param name="ACshift">Value used to shift the wing AC due to interactive effects</param>
        /// <param name="ClIncrementFromRear">Increase in Cl due to this</param>
        /// <param name="ACshiftAoA">
        ///     With linear flap lift, the forward shift of the lift this surface makes at its own angle of attack (as
        ///     opposed to its deflection): the AC of a section a flap is part of is a quarter of the whole chord back
        /// </param>
        /// <returns></returns>
        public void CalculateEffectsOfUpstreamWing(
            double thisWingAoA,
            double thisWingMachNumber,
            Vector3d parallelInPlaneLocal,
            ref double ACweight,
            ref double ACshift,
            ref double ClIncrementFromRear,
            ref double ACshiftAoA
        )
        {
            double thisWingMAC = parentWingModule.GetMAC();
            double thisWingb_2 = parentWingModule.Getb_2();

            _scratch.EffectiveUpstreamMAC = 0;
            _scratch.EffectiveUpstreamb_2 = 0;
            _scratch.EffectiveUpstreamArea = 0;
            _scratch.CoveredUpstreamb_2 = 0;
            _scratch.CoveredUpstreamArea = 0;

            _scratch.EffectiveUpstreamLiftSlope = 0;
            _scratch.EffectiveUpstreamStall = 0;
            _scratch.EffectiveUpstreamCosSweepAngle = 0;
            _scratch.EffectiveUpstreamAoAMax = 0;
            _scratch.EffectiveUpstreamAoA = 0;
            _scratch.EffectiveUpstreamCd0 = 0;
            _scratch.EffectiveUpstreamInfluence = 0;

            double wingForwardDir = parallelInPlaneLocal.y;
            double wingRightwardDir = parallelInPlaneLocal.x * srfAttachFlipped;

            if (wingForwardDir > 0)
            {
                wingForwardDir *= wingForwardDir;
                UpdateUpstreamValuesFromWingModules(nearbyWingModulesForwardList,
                                                    nearbyWingModulesForwardInfluence,
                                                    wingForwardDir,
                                                    thisWingAoA);
            }
            else
            {
                wingForwardDir *= wingForwardDir;
                UpdateUpstreamValuesFromWingModules(nearbyWingModulesBackwardList,
                                                    nearbyWingModulesBackwardInfluence,
                                                    wingForwardDir,
                                                    thisWingAoA);
            }

            if (wingRightwardDir > 0)
            {
                wingRightwardDir *= wingRightwardDir;
                UpdateUpstreamValuesFromWingModules(nearbyWingModulesRightwardList,
                                                    nearbyWingModulesRightwardInfluence,
                                                    wingRightwardDir,
                                                    thisWingAoA);
            }
            else
            {
                wingRightwardDir *= wingRightwardDir;
                UpdateUpstreamValuesFromWingModules(nearbyWingModulesLeftwardList,
                                                    nearbyWingModulesLeftwardInfluence,
                                                    wingRightwardDir,
                                                    thisWingAoA);
            }

            double MachCoeff = (1 - thisWingMachNumber * thisWingMachNumber).Clamp(0, 1);

            if (MachCoeff.NearlyEqual(0))
                return;
            double flapRatio = (thisWingMAC / (thisWingMAC + EffectiveUpstreamMAC)).Clamp(0, 1);
            float flt_flapRatio = (float)flapRatio;
            //Flap Effectiveness Factor
            double flapFactor = wingCamberFactorExact.Evaluate(flt_flapRatio);
            //Change in moment due to change in lift from flap
            double dCm_dCl = wingCamberMomentExact.Evaluate(flt_flapRatio);

            // with linear flap lift, the wings ahead as this surface covers them, summed (it may lie behind several
            // panels); else their influence-weighted average, as before
            bool covered = FARDebugValues.linearFlapLift && _scratch.CoveredUpstreamb_2 > 0;
            double upstreamB2 = covered ? _scratch.CoveredUpstreamb_2 : EffectiveUpstreamb_2;
            double upstreamArea = covered ? _scratch.CoveredUpstreamArea : EffectiveUpstreamArea;
            //This accounts for the wing possibly having a longer span than the flap
            double WingFraction = covered ? 1 : (thisWingb_2 / upstreamB2).Clamp(0, 1);
            //This accounts for the flap possibly having a longer span than the wing it's attached to
            double FlapFraction = (upstreamB2 / thisWingb_2).Clamp(0, 1);

            // the deflection relative to the wing ahead; with linear flap lift its sine, as the lift of the flap's own
            // angle is (the increment is no longer scaled by sin AoA)
            double deflection = FARDebugValues.linearFlapLift ? Math.Sin(EffectiveUpstreamAoA) : EffectiveUpstreamAoA;
            //Lift created by the flap interaction
            double ClIncrement = flapFactor * EffectiveUpstreamLiftSlope * deflection;
            //Increase the Cl so that even though we're working with the flap's area, it accounts for the added lift across the entire object
            ClIncrement *= (parentWingModule.S * FlapFraction + upstreamArea * WingFraction) /
                           parentWingModule.S;

            // Total flap Cl for the purpose of applying ACshift, including the bit subtracted below
            ACweight = ClIncrement * MachCoeff;

            //Removing additional angle so that lift of the flap is calculated as lift at wing angle + lift due to flap interaction rather than being greater
            ClIncrement -= FlapFraction * EffectiveUpstreamLiftSlope * deflection;

            //Change in Cm with change in Cl
            ACshift = (dCm_dCl + 0.75 * (1 - flapRatio)) * (thisWingMAC + EffectiveUpstreamMAC);

            // a flap of chord c_f behind a wing of chord c_w is one section of chord c = c_w + c_f, its lift at angle of
            // attack at c / 4 from the leading edge. FAR gives each its share of that lift (c_w / c, c_f / c), the wing's
            // at its own quarter chord, c_w / 4; for the whole to act at c / 4 the flap's must act at (c + c_w) / 4: half
            // c_w ahead of the flap's own quarter chord, c_w + c_f / 4. Over the share of the flap that lies behind a
            // wing (EffectiveUpstreamMAC is the wings' chords times that share)
            if (FARDebugValues.linearFlapLift)
                ACshiftAoA = 0.5 * EffectiveUpstreamMAC;

            ClIncrementFromRear = ClIncrement * MachCoeff;
        }

        /// <summary>
        ///     Updates all FARWingInteraction orientation-based variables using the in-wing-plane velocity vector
        /// </summary>
        /// <param name="parallelInPlaneLocal">Normalized local velocity vector projected onto wing surface</param>
        public void UpdateOrientationForInteraction(Vector3d parallelInPlaneLocal)
        {
            double wingForwardDir = parallelInPlaneLocal.y;
            double wingRightwardDir = parallelInPlaneLocal.x * srfAttachFlipped;

            _scratch.ARFactor = CalculateARFactor(wingForwardDir, wingRightwardDir);
            _scratch.HasWingsUpstream = DetermineWingsUpstream(wingForwardDir, wingRightwardDir);
        }

        private void UpdateUpstreamValuesFromWingModules(
            List<FARWingAerodynamicModel> wingModules,
            List<double> associatedInfluences,
            double directionalInfluence,
            double thisWingAoA
        )
        {
            directionalInfluence = Math.Abs(directionalInfluence);

            // Only the flight and the serial editor tabs (slot 0, main thread) prune a destroyed neighbour from the
            // lists. Any other slot - a sweep worker, a prediction, possibly on another thread - reads the lists
            // other threads may be reading too, so it leaves them alone: it skips the destroyed neighbours and
            // scales the others' influence by 1 / their sum, which is what pruning does.
            bool prune = SimThreadContext.Slot == 0 && MainThread.IsMainThread;
            double influenceScale = prune ? 1 : LiveInfluenceScale(wingModules, associatedInfluences);

            for (int i = 0; i < wingModules.Count; i++)
            {
                FARWingAerodynamicModel wingModule = wingModules[i];

                if (prune)
                {
                    if (wingModule == null)
                    {
                        // A snapshot prediction on another thread may be reading the lists.
                        parentWingModule.BumpGeometryVersion();
                        HandleNullPart(wingModules, associatedInfluences, i);
                        parentWingModule.BumpGeometryVersion();
                        i--;
                        continue;
                    }
                }
                else if (IsGone(wingModule))
                {
                    continue;
                }

                double wingInfluenceFactor = prune
                                                 ? associatedInfluences[i] * directionalInfluence
                                                 : associatedInfluences[i] * influenceScale * directionalInfluence;

                if (wingModule.GetShielded())
                    continue;

                Vector3 wingForward = wingModule.SolveForward;
                Vector3 parentForward = parentWingModule.SolveForward;
                double tmp = Vector3.Dot(wingForward, parentForward);

                // the neighbour's values on this slot (its GetMAC, Getb_2, ... read the same scratch)
                WingScratch neighbour = wingModule._scratch;
                _scratch.EffectiveUpstreamMAC += neighbour.effective_MAC * wingInfluenceFactor;
                _scratch.EffectiveUpstreamb_2 += neighbour.effective_b_2 * wingInfluenceFactor;
                _scratch.EffectiveUpstreamArea += wingModule.S * wingInfluenceFactor;
                // the part of this neighbour's span (and so its area) this surface lies behind: the share of this
                // surface's span whose rays hit it, no more than the neighbour's own span
                double neighbourB2 = wingModule.b_2_actual;
                double covered = Math.Min(neighbourB2, wingInfluenceFactor * parentWingModule.b_2_actual);
                _scratch.CoveredUpstreamb_2 += covered;
                if (neighbourB2 > 0)
                    _scratch.CoveredUpstreamArea += wingModule.S * covered / neighbourB2;

                _scratch.EffectiveUpstreamLiftSlope += neighbour.rawLiftSlope * wingInfluenceFactor;
                _scratch.EffectiveUpstreamStall += neighbour.stall * wingInfluenceFactor;
                _scratch.EffectiveUpstreamCosSweepAngle += neighbour.cosSweepAngle * wingInfluenceFactor;
                _scratch.EffectiveUpstreamAoAMax += neighbour.rawAoAmax * wingInfluenceFactor;
                _scratch.EffectiveUpstreamCd0 += neighbour.zeroLiftCdIncrement * wingInfluenceFactor;
                _scratch.EffectiveUpstreamInfluence += wingInfluenceFactor;

                double wAoA = wingModule.CalculateAoA(wingModule.GetVelocity()) * Math.Sign(tmp);
                //First, make sure that the AoA are wrt the same direction; then account for any strange angling of the part that shouldn't be there
                tmp = (thisWingAoA - wAoA) * wingInfluenceFactor;

                _scratch.EffectiveUpstreamAoA += tmp;
            }
        }

        /// <summary>
        ///     A neighbour destroyed since the lists were built. Unity's destroyed-object check is a main-thread call;
        ///     off the main thread only a missing reference counts.
        /// </summary>
        private static bool IsGone(FARWingAerodynamicModel wingModule)
        {
            if (ReferenceEquals(wingModule, null))
                return true;
            // A snapshot prediction takes the wings captured with the snapshot, on whichever thread it runs.
            if (SimThreadContext.SnapshotStamp != 0)
                return !wingModule.CapturedForSolve;
            return MainThread.IsMainThread && wingModule == null;
        }

        /// <summary>
        ///     The factor pruning the destroyed neighbours would renormalize the rest by (1 / the sum of their
        ///     influences), or exactly 1 when none is destroyed.
        /// </summary>
        private static double LiveInfluenceScale(List<FARWingAerodynamicModel> wingModules, List<double> associatedInfluences)
        {
            bool anyGone = false;
            double sum = 0;
            for (int i = 0; i < wingModules.Count; i++)
                if (IsGone(wingModules[i]))
                    anyGone = true;
                else
                    sum += associatedInfluences[i];
            return anyGone ? 1 / sum : 1;
        }

        private static void HandleNullPart(
            List<FARWingAerodynamicModel> wingModules,
            List<double> associatedInfluences,
            int index
        )
        {
            wingModules.RemoveAt(index);
            associatedInfluences.RemoveAt(index);

            double influenceSum = associatedInfluences.Sum();
            influenceSum = 1 / influenceSum;

            for (int j = 0; j < associatedInfluences.Count; j++)
                associatedInfluences[j] *= influenceSum;
        }

        // a control surface: the wing it is on (the wing group its part touches), found again with the groups
        private WingGroup hostWing;
        private int hostGeneration = -1;
        private Transform hostFrame;

        /// <summary>
        ///     The wing group this control surface is on, if it is one: touching it, or touching a control surface on it (the
        ///     largest, if several)
        /// </summary>
        private bool FindHostWing()
        {
            Transform frame = parentWingPart == null ? null : WingGroup.FrameOf(parentWingPart);
            int generation = GenerationOf(parentWingPart);
            if (hostGeneration == generation && hostFrame == frame)
                return hostWing != null && hostWing.Frame != null;
            hostGeneration = generation;
            hostFrame = frame;
            hostWing = null;
            if (!(parentWingModule is FARControllableSurface) || vesselParts == null || parentWingPart == null ||
                parentWingModule.MAC_actual <= 0 || parentWingModule.b_2_actual <= 0)
                return false;

            var tested = new HashSet<WingGroup>();
            double best = 0;
            foreach (Part p in WingGroup.PartsNow(parentWingPart, vesselParts))
            {
                if (p == null || p == parentWingPart)
                    continue;
                FARWingAerodynamicModel w = WingGroup.WingOf(p);
                if (w == null || w is FARControllableSurface || w.ShieldedAtRest || w.WingInteraction == null)
                    continue;
                FARWingInteraction wi = w.WingInteraction;
                if (!Current(wi.wingGroup, p))
                    WingGroup.Build(w, vesselParts);
                WingGroup g = wi.wingGroup;
                if (g == null || g.Frame != frame || !tested.Add(g) || !g.Holds(parentWingModule))
                    continue;
                double area = g.Members.Sum(m => m.S);
                if (area > best)
                {
                    best = area;
                    hostWing = g;
                }
            }

            return hostWing != null;
        }

        // the wing this panel is part of, found again whenever its vessel's wings' neighbors have been
        private WingGroup wingGroup;
        private List<Part> vesselParts;

        // this panel as a wing group sees it (null: not made yet, or the part's shape changed since)
        private WingGroup.PanelShape panelCache;

        // this panel in its vessel's frame, made from panelCache, for the groups of one generation
        private WingGroup.Panel panel;
        private int panelGeneration;
        private Transform panelFrame;

        /// <summary>
        ///     The wing group this panel takes its aspect ratio from: the wing a control surface is on, else the panel's own
        ///     group; null when the panel keeps its own aspect ratio (a lone panel, a shielded one, or whole-wing aspect
        ///     ratios off)
        /// </summary>
        private WingGroup GroupForAR()
        {
            // finding a group reads part transforms and meshes, which only the main thread may: a sweep worker or an
            // off-thread prediction takes the group the main thread last found (ResolveWingGroup before either)
            if (!MainThread.IsMainThread)
                return arGroup;
            // a panel asks for its group several times a frame (its lift, its centre, the wing-body factor's lookups):
            // found once a frame while nothing has changed (lookupStamp)
            int frame = Time.frameCount, stamp = LookupStamp;
            if (arFrame == frame && arStamp == stamp)
                return arGroup;
            // the stamp as it was before the lookup: a change during it (a group built, another thread's planform) makes
            // the next call look again
            WingGroup g = FindGroupForAR();
            arFrame = frame;
            arStamp = stamp;
            return arGroup = g;
        }

        private int arFrame = -1, arStamp = -1;

        private WingGroup FindGroupForAR()
        {
            if (!FARDebugValues.wholeWingAspectRatio || parentWingPart == null || vesselParts == null)
                return null;
            // a control surface is part of the wing it is on, and takes that wing's aspect ratio
            if (parentWingModule is FARControllableSurface && FindHostWing() && AsWing(hostWing))
                return hostWing;
            if (!Current(wingGroup, parentWingPart))
                WingGroup.Build(parentWingModule, vesselParts);
            return AsWing(wingGroup) ? wingGroup : null;
        }

        // the group GroupForAR last found on the main thread, measured (AsWing), so other threads only read it
        private volatile WingGroup arGroup;

        /// <summary>
        ///     Finds this panel's group on the main thread for the threads that cannot: before a parallel sweep or a vessel
        ///     snapshot
        /// </summary>
        internal void ResolveWingGroup()
        {
            GroupForAR();
            DownwashFrom();
            StripFrom();
        }

        /// <summary>
        ///     The wing ahead of a tail panel, as downwash at the tail needs it (WingGroup.DownwashFor). Found on the main
        ///     thread; read by any
        /// </summary>
        internal sealed class DownwashSource
        {
            // each half's largest panel, whose angle of attack is the half's, and +-1 as its normal and the tail's agree
            public FARWingAerodynamicModel[] Wings;
            public double[] Signs;
            // d(eps)/d(alpha) at low speed (WingDownwash.LowSpeedGradient), and the wing and tail as the supersonic charts
            // read them: the halves' means, as the rest
            public double LowSpeedGradient;
            public WingDownwash.Planform Planform;
            // from the wing's centroid to the tail's, in the tail part's frame: the tail is behind the wing when this
            // points against the flight
            public Vector3 Offset;
            // the tail's arm and height and the wing's span (m), for the record
            public double Arm, Height, Span;
        }

        /// <summary>
        ///     The strip of body between a wing's root and the center, whose lift the panels carry (WingGroup.StripRoot):
        ///     its leading edge's middle and forward direction in the panel's centroid frame
        ///     (FARWingAerodynamicModel.LocalOfPoint), its chord and its share of the panels' lift. Main thread finds it.
        /// </summary>
        internal sealed class StripSource
        {
            public Vector3 LeadingEdge, Forward;
            public double Chord, Share;
            // the body's width at the wing's root (m) and the tangent of the wing's leading-edge sweep, for the
            // supersonic carry-over centre (WingAerodynamicCenter.CarryoverCenterFraction)
            public double BodyWidth, TanLE;
        }

        private volatile StripSource strip;
        private int stripGeneration = int.MinValue;
        private Transform stripFrame;

        /// <summary>The strip this panel's wing carries the lift of (its group's, a control surface's host's); null for none</summary>
        internal StripSource StripFrom()
        {
            if (!MainThread.IsMainThread)
                return strip;
            if (parentWingPart == null || vesselParts == null || !FARDebugValues.wholeWingAspectRatio)
                return strip = null;
            Transform frame = WingGroup.FrameOf(parentWingPart);
            int generation = GenerationOf(parentWingPart);
            if (generation == stripGeneration && frame == stripFrame)
                return strip;
            stripGeneration = generation;
            stripFrame = frame;
            WingGroup g = GroupForAR();
            if (g == null || !g.StripRoot(out Vector3 le, out Vector3 fwd, out double chord))
                return strip = null;
            return strip = new StripSource
            {
                LeadingEdge = parentWingModule.LocalOfPoint(frame.TransformPoint(le)),
                Forward = parentWingModule.LocalOfDirection(frame.TransformDirection(fwd)),
                Chord = chord,
                Share = g.StripShare,
                BodyWidth = g.StripBodyWidth,
                TanLE = double.IsNaN(g.ChartLeadingEdgeTan) ? Math.Abs(g.LeadingEdgeTan) : Math.Abs(g.ChartLeadingEdgeTan)
            };
        }

        private volatile DownwashSource downwash;
        private int downwashGeneration = int.MinValue;
        private Transform downwashFrame;

        /// <summary>
        ///     The wing this panel flies in the downwash of, found again with the vessel's groups; null for none, or with
        ///     whole-wing aspect ratios off (the groups it is found from) or downwash off (so that a prediction finds none
        ///     where the flight takes none)
        /// </summary>
        internal DownwashSource DownwashFrom()
        {
            if (!MainThread.IsMainThread)
                return downwash;
            if (parentWingPart == null || vesselParts == null || !FARDebugValues.wholeWingAspectRatio || !FARDebugValues.wingDownwash)
                return downwash = null;
            Transform frame = WingGroup.FrameOf(parentWingPart);
            int generation = GenerationOf(parentWingPart);
            if (generation == downwashGeneration && frame == downwashFrame)
                return downwash;
            downwashGeneration = generation;
            downwashFrame = frame;
            return downwash = WingGroup.DownwashFor(parentWingModule, vesselParts, GroupForAR());
        }

        /// <summary>
        ///     The downwash angle at this panel (rad), by which its angle of attack falls: d(eps)/d(alpha) at the Mach
        ///     (WingDownwash) times the angle of attack of the wing ahead, up to its stall. 0 with no wing ahead, or when
        ///     flying the other way (the tail ahead of the wing).
        /// </summary>
        /// <param name="velocityLocal">The panel's velocity through the air, in its part's frame</param>
        internal double DownwashAngle(Vector3 velocityLocal, double mach)
        {
            DownwashSource src = DownwashFrom();
            if (src == null || Vector3.Dot(src.Offset, velocityLocal) >= 0)
                return 0;
            // the halves' angle of attack, as the tail's normal has it
            double alpha = 0;
            int count = 0;
            for (int i = 0; i < src.Wings.Length; i++)
            {
                FARWingAerodynamicModel w = src.Wings[i];
                if (IsGone(w))
                    continue;
                double a = w.CalculateAoA(w.GetVelocity());
                double aoaMax = w.GetRawAoAmax();
                if (aoaMax > 0)
                    a = a.Clamp(-aoaMax, aoaMax);
                alpha += src.Signs[i] * a;
                count++;
            }

            if (count == 0)
                return 0;
            return WingDownwash.Gradient(src.LowSpeedGradient, mach, src.Planform) * alpha / count;
        }

        /// <summary>
        ///     The wing this panel takes its aspect ratio from (a control surface: the wing it is on), one object for every
        ///     panel of it; null when the panel keeps its own. For the editor's Components tab
        /// </summary>
        internal object WingKey => GroupForAR();

        /// <summary>
        ///     The effective aspect ratio of this panel. Panels that touch, in about the same plane, are one wing however it
        ///     was cut: along the span, along the chord, or overlapping. Each panel takes the aspect ratio of the whole wing
        ///     (WingGroup.AspectRatio), and a control surface that of the wing it is on. For a wing on a bare body it also
        ///     sets the whole wing's half-chord sweep and the factor for the lift of the body between the roots
        ///     (GroupTanSweep, BodyLiftFactor). A wing of one panel is a wing too when its root is on the body where it
        ///     meets its mirror image. Any other panel that touches no other keeps its own aspect ratio times ARFactor, as
        ///     before. With FARDebugValues.wholeWingAspectRatio off, every panel keeps its own (upstream's model).
        /// </summary>
        /// <param name="transformedAR">This panel's own aspect ratio (semispan over chord, along the flow)</param>
        /// <param name="bodyLiftFactor">For a wing on a bare body, its lift slope's factor for the body between the roots; else 1</param>
        /// <param name="groupTanSweep">For a wing on a bare body, the tangent of the whole wing's half-chord sweep, which
        ///     replaces the panel's own; else NaN (the panel's)</param>
        internal double SpanChainedAR(double transformedAR, out double bodyLiftFactor, out double groupTanSweep,
                                      out double groupTanSweepLE)
        {
            bodyLiftFactor = 1;
            groupTanSweep = double.NaN;
            groupTanSweepLE = double.NaN;
            WingGroup g = GroupForAR();
            if (g == null)
                return transformedAR * ARFactor;

            // the lift of the wing's planform: overlaps once, and the strip of body between the roots
            bodyLiftFactor = g.BodyLiftFactor;
            if (g.RootOnBody)
            {
                // the whole wing through the body: its sweep
                groupTanSweep = g.HalfChordTan;
                groupTanSweepLE = g.LeadingEdgeTan;
            }

            return g.AspectRatio();
        }

        /// <summary>
        ///     For a panel of a wing whose root is on a body (not an all-moving surface: a control surface on no wing), what
        ///     the supersonic wing-body interference needs (FARDebugValues.supersonicWingBody): the body's width at the root
        ///     (m), the span tip to tip across it (m), the root chord (m), the body's length behind the root (m), the area of
        ///     this side's panels (m^2), the wing's taper and the tangent of the root panel's leading-edge sweep (NaN for
        ///     none). False otherwise
        /// </summary>
        internal bool WingOnBody(out double bodyWidth, out double tipToTip, out double rootChord, out double afterbody,
                                 out double exposedArea, out double taper, out double rootTanLE)
        {
            bodyWidth = tipToTip = rootChord = afterbody = exposedArea = taper = 0;
            rootTanLE = double.NaN;
            WingGroup g = GroupForAR();
            if (g == null || !g.RootOnBody || !(g.StripChord > 0) || !(g.StripBodyWidth > 0))
                return false;
            // an all-moving tail is a control surface whose group is its own, not a wing's it is on
            if (parentWingModule is FARControllableSurface && g != hostWing)
                return false;
            bodyWidth = g.StripBodyWidth;
            tipToTip = g.TipToTip;
            rootChord = g.StripChord;
            afterbody = g.Afterbody;
            exposedArea = g.LiftArea + g.ControlArea;
            taper = double.IsNaN(g.Taper) ? 0 : g.Taper;
            rootTanLE = g.RootLeadingEdgeTan;
            return exposedArea > 0 && tipToTip > bodyWidth;
        }

        /// <summary>
        ///     The planform of the whole wing this panel is part of, for its aerodynamic centre (WingAerodynamicCenter): the
        ///     tangent of the leading-edge sweep and the taper of the trapezoid with its area, span, MAC and mid-chord line
        ///     (see WingGroup.ChartTaper). False when the panel is a wing of its own (SpanChainedAR keeps its own aspect
        ///     ratio): the panel's own planform then
        /// </summary>
        /// <summary>
        ///     The lifting planform's leading-edge sweep (tangent) for the supersonic edge, chines and strakes ahead of the
        ///     wing's root included (WingGroup.PlanformEdgeTan); NaN for none
        /// </summary>
        internal double PlanformEdgeTan()
        {
            bool main = MainThread.IsMainThread;
            int frame = main ? Time.frameCount : -1, stamp = LookupStamp;
            if (main && panelEdgeMemo.Frame == frame && panelEdgeMemo.Stamp == stamp)
                return panelEdgeMemo.Value;
            WingGroup g = GroupForAR();
            double tan = g == null || parentWingModule == null ? double.NaN : g.PlanformEdgeTan(parentWingModule.vessel);
            if (main)
                panelEdgeMemo = new FrameMemo(frame, stamp, tan);
            return tan;
        }

        // a value for the frame and lookup stamp it was found in, kept on the main thread only (a worker passes frame -1):
        // any pass there may keep it, a prediction's too, each finding the group's one value (the prediction tests leave
        // these out of the state a prediction must leave alone)
        private struct FrameMemo
        {
            public readonly int Frame, Stamp;
            public readonly double Value;

            public FrameMemo(int frame, int stamp, double value)
            {
                Frame = frame;
                Stamp = stamp;
                Value = value;
            }
        }

        // PlanformEdgeTan's and RootBodyFlatness's last values (as GroupForAR's group's)
        private FrameMemo panelEdgeMemo = new FrameMemo(-1, -1, double.NaN), panelFlatMemo = new FrameMemo(-1, -1, double.NaN);

        /// <summary>How flat the body is along this panel's wing's root (WingGroup.RootBodyFlatness); NaN for none</summary>
        internal double RootBodyFlatness()
        {
            bool main = MainThread.IsMainThread;
            int frame = main ? Time.frameCount : -1, stamp = LookupStamp;
            if (main && panelFlatMemo.Frame == frame && panelFlatMemo.Stamp == stamp)
                return panelFlatMemo.Value;
            WingGroup g = GroupForAR();
            double ratio = g == null || parentWingModule == null ? double.NaN : g.RootBodyFlatness(parentWingModule.vessel);
            if (main)
                panelFlatMemo = new FrameMemo(frame, stamp, ratio);
            return ratio;
        }

        internal bool GroupPlanform(out double tanLE, out double taper)
        {
            WingGroup g = GroupForAR();
            tanLE = g?.ChartLeadingEdgeTan ?? double.NaN;
            taper = g?.ChartTaper ?? double.NaN;
            return g != null && !double.IsNaN(tanLE) && !double.IsNaN(taper);
        }

        // whether a group is measured as a wing: several panels, or one with its root on the body its mirror meets it at
        // (the wing and its mirror are one wing through the body, its control surfaces on it). One panel on a nacelle is
        // the outer part of a wing that goes on past the nacelle, one against other panels part of a wing built of
        // layers: their own aspect ratio, as before
        private static bool AsWing(WingGroup g) =>
            g != null && g.PanelCount > 0 && g.Measure() && (g.Members.Count > 1 || g.RootOnBody && g.RootOnCenter);

        /// <summary>
        ///     Panels of one kind (wing panels, or control surfaces) that touch one another in about the same plane: one
        ///     wing. Shielded panels make no lift and are left out. Positions and directions are in Frame, the vessel's root
        ///     part, so that they hold as the vessel turns and moves.
        /// </summary>
        private sealed class WingGroup
        {
            // panels join while their normals are within 30 deg
            private const float MinCos = 0.866f;
            // a panel this much shorter across than along (its semispan over its chord) is a strip: one slice of a wing cut
            // finely where its outline bends, which joins the next along its length; or a boom built of a wing panel,
            // which touches a wing only at its end and is no part of it
            private const double SliverRatio = 0.08;
            // a control surface is on a wing when it meets the wing (or a control surface on it) along this share of its
            // span, as a flap hangs from its hinge; a stabilator touching an elevon at a corner, or a canard lying beside
            // a strake, is a wing of its own
            private const float HingeShare = 0.5f;

            // an outline's edges shorter than this (m) have no direction worth trusting
            private const float MinEdge = 1e-3f;

            internal static bool Sliver(FARWingAerodynamicModel w) => w.b_2_actual < SliverRatio * w.MAC_actual;

            // a wing part standing more than 60 deg out of the wing's plane (or shielded), which the wing hangs from, is a
            // body (BodyBeyond)
            private const float SkinCos = 0.5f;

            public sealed class Panel
            {
                public FARWingAerodynamicModel Wing;
                // the planform the wing's span and area are measured on, around it: FAR's four corners for a wing panel;
                // for a control surface hung from its leading edge, its model's outline (FAR keeps no shape for one, and
                // B9's surfaces on a swept hinge are sheared to streamwise side edges)
                public Vector3[] Corners;
                // the part's model seen from above its plane (convex hull), which touching is tested on
                public Vector3[] Outline;
                public Vector3 Center, Normal, Right;
                public float Chord;
                // the farthest corner of Outline from Center: a point farther than this plus a gap is not within the gap
                public float Radius;
                // the box around Outline, in the frame
                public Vector3 Min, Max;
            }

            /// <summary>
            ///     A panel's planform and model outline in its part's own frame, kept while the part's shape is the same: its
            ///     planform's numbers, and each mesh the outline was read from (a procedural wing's edited in place, a
            ///     variant's shown or hidden, a section moved by the part's animation). The meshes are read and their hull
            ///     found once, not on every rebuild of the groups
            /// </summary>
            internal sealed class PanelShape
            {
                public Vector3[] Corners, Outline;
                private double s, mac, b2, taper, sweep;
                private Vector3 rootMid;
                private int attach;
                private readonly List<MeshState> meshes = new List<MeshState>();

                private bool Fits(FARWingAerodynamicModel w) =>
                    s == w.S && mac == w.MAC_actual && b2 == w.b_2_actual && taper == w.TaperRatio &&
                    sweep == w.MidChordSweep && rootMid == w.rootMidChordOffsetFromOrig &&
                    attach == w.nonSideAttach * 2 + w.srfAttachNegative && MeshesHold(w.part);

                private bool MeshesHold(Part part)
                {
                    if (meshes.Count == 0)
                        return true;
                    Transform t = part.partTransform;
                    RestOf(part, out Transform section, out Matrix4x4 toRest);
                    foreach (MeshState m in meshes)
                        if (m.Filter == null || m.Filter.sharedMesh != m.Mesh || m.Mesh == null ||
                            m.Filter.gameObject.activeInHierarchy != m.Active || m.Mesh.bounds != m.Bounds ||
                            !Same(PoseOf(m.Filter, t, section, toRest), m.Pose))
                            return false;
                    return true;
                }

                private static bool Same(Matrix4x4 a, Matrix4x4 b)
                {
                    for (int i = 0; i < 16; i++)
                        if (Math.Abs(a[i] - b[i]) > 1e-4f)
                            return false;
                    return true;
                }

                public static PanelShape Of(FARWingAerodynamicModel w)
                {
                    PanelShape shape = w.WingInteraction.panelCache;
                    if (shape != null && shape.Fits(w))
                        return shape;
                    Transform t = w.part.partTransform;
                    shape = new PanelShape
                    {
                        s = w.S,
                        mac = w.MAC_actual,
                        b2 = w.b_2_actual,
                        taper = w.TaperRatio,
                        sweep = w.MidChordSweep,
                        rootMid = w.rootMidChordOffsetFromOrig,
                        attach = w.nonSideAttach * 2 + w.srfAttachNegative,
                        Corners = new Vector3[4]
                    };
                    w.PlanformCorners(shape.Corners);
                    for (int k = 0; k < 4; k++)
                        shape.Corners[k] = t.InverseTransformPoint(shape.Corners[k]);
                    shape.Outline = ModelOutline(w.part, t.forward, shape.meshes);
                    if (shape.Outline != null)
                        for (int k = 0; k < shape.Outline.Length; k++)
                            shape.Outline[k] = t.InverseTransformPoint(shape.Outline[k]);
                    w.WingInteraction.panelCache = shape;
                    return shape;
                }
            }

            // a mesh a panel's outline was read from, as it was then
            private struct MeshState
            {
                public MeshFilter Filter;
                public Mesh Mesh;
                public bool Active;
                public Bounds Bounds;
                // its vertices to the part's frame, at rest (see PoseOf)
                public Matrix4x4 Pose;
            }

            // a control surface's movable section and what takes it back to rest (identity: none, or not a surface)
            private static void RestOf(Part part, out Transform section, out Matrix4x4 toRest)
            {
                section = null;
                toRest = Matrix4x4.identity;
                FARControllableSurface surface = part.FindModuleImplementing<FARControllableSurface>();
                if (surface == null || !surface.RestTransform(out section, out toRest))
                {
                    section = null;
                    toRest = Matrix4x4.identity;
                }
            }

            // a mesh's vertices to its part's frame t, its control surface's section at rest: as the outline reads them
            private static Matrix4x4 PoseOf(MeshFilter mf, Transform t, Transform section, Matrix4x4 toRest)
            {
                Matrix4x4 world = mf.transform.localToWorldMatrix;
                if (section != null && mf.transform.IsChildOf(section))
                    world = toRest * world;
                return t.worldToLocalMatrix * world;
            }

            public readonly List<FARWingAerodynamicModel> Members = new List<FARWingAerodynamicModel>();
            private readonly List<Panel> panels = new List<Panel>();
            // shielded panels between the members: no lift, but wing between the panels on either side
            private readonly List<Panel> bridges = new List<Panel>();
            public int Generation;
            // the vessel's parts when the group was built: the panels between a root and its mirror are looked for there
            private List<Part> vesselParts;
            public Transform Frame;
            // the vessel's forward axis in Frame (FlowAxis)
            private Vector3 flow = Vector3.up;
            public int PanelCount => panels.Count;

            public static Transform FrameOf(Part part) =>
                part.localRoot != null ? part.localRoot.partTransform : part.partTransform;

            /// <summary>
            ///     A part's vessel's parts as they are now: a wing's own list can be an older one (the editor's is made anew
            ///     as the ship changes), and every group of a vessel looks at the same. In the editor the ship's own list,
            ///     not FARAeroUtil.AllEditorParts: that is kept once made, and made here it could miss parts still being
            ///     placed, which the wings' neighbor search would then go without
            /// </summary>
            public static List<Part> PartsNow(Part part, List<Part> kept)
            {
                if (HighLogic.LoadedSceneIsEditor)
                    return EditorLogic.fetch != null && EditorLogic.fetch.ship != null ? EditorLogic.fetch.ship.parts : kept;
                return part != null && part.vessel != null ? part.vessel.parts : kept;
            }

            // each part's wing module, null for none, by part: what modules a part has is set when it is made
            private static readonly Dictionary<int, FARWingAerodynamicModel> wingOf =
                new Dictionary<int, FARWingAerodynamicModel>();

            // the caches by part and by vessel hold parts, modules and transforms: let go with the scene, and in the
            // editor as the ship changes (a part picked up or an undo makes new ones). A change in the editor starts
            // the groups anew too: a procedural wing edited, or a variant picked, changes a panel's mesh alone
            static WingGroup()
            {
                GameEvents.onGameSceneLoadRequested.Add(_ =>
                {
                    ClearCaches();
                    ForgetVessels();
                });
                GameEvents.onEditorShipModified.Add(_ =>
                {
                    ClearCaches();
                    InvalidateWingGroups();
                });
            }

            private static void ClearCaches()
            {
                wingOf.Clear();
                flowAxes.Clear();
                boundsCorners.Clear();
            }

            /// <summary>A part's wing module (a control surface's too), null if it has none</summary>
            public static FARWingAerodynamicModel WingOf(Part p)
            {
                if (p == null)
                    return null;
                int key = p.GetInstanceID();
                if (wingOf.TryGetValue(key, out FARWingAerodynamicModel w))
                    return w;
                if (wingOf.Count > 8192)
                    wingOf.Clear();
                w = p.FindModuleImplementing<FARWingAerodynamicModel>();
                wingOf[key] = w;
                return w;
            }

            /// <summary>
            ///     Whether a panel counts as shielded for the wing's shape: covered by other parts as the voxels find it, at
            ///     rest. A control surface deflected out of its cover lifts again, but the wing's planform stays the same
            /// </summary>
            internal static bool Shielded(FARWingAerodynamicModel w) => w.ShieldedAtRest;
            public double B2, Area, ExposureMin, ExposureMax;
            // whether a body holds the wing's root, and then its span from tip to the mirror tip across that body (m)
            public bool RootOnBody;
            public double TipToTip;
            // whether that body is where the wing meets its mirror image (the fuselage on the centerline, not a nacelle
            // out on the wing): only then is a wing of one panel and its mirror one wing through the body
            public bool RootOnCenter;
            // whether the wing's lifting panels reach both sides of the centerline: one whole wing (see SpansCenterline)
            public bool Straddles;
            // the area of the control surfaces on this wing (m^2), and, for a wing on a bare body, of the strip of the
            // body between its root and the body's center at the root chord (m^2): both part of the wing's planform
            public double ControlArea, BodyStrip;
            private bool controlAreaFound;
            // the tangent of the whole wing's half-chord sweep, from its mid-chord line fitted across the span
            public double HalfChordTan;
            // and of its leading edge, the trapezoid's with that mid-chord line and the chords at its ends: an ogee or a
            // wing of chordwise strips lifts supersonic as that wing, not as each strip's own edge
            public double LeadingEdgeTan;
            // and its taper: that trapezoid's shorter end chord over its longer
            public double Taper = double.NaN;
            // the trapezoid DATCOM's aerodynamic-centre charts read the wing as: its area, span and mid-chord line, and the
            // taper that gives its MAC (WingAerodynamicCenter.TaperForMacRatio). The same as the one through the end chords
            // for a straight-tapered wing; an ogee's chord falls off from the root faster than its end chords say
            public double ChartTaper = double.NaN, ChartLeadingEdgeTan = double.NaN;
            // for a wing on a bare body, the strip of body between its root and the center's share of the lift its panels
            // carry, and its root chord (along FlowInPlane: its ends), across the flow (AcrossFlow) and the plane's height
            // (PlaneNormal) of its middle, in Frame (StripRoot)
            public double StripShare;
            // and the body's width at the wing's root (m): twice the root's distance from the body's center
            public double StripBodyWidth;
            // and the body's length behind the root's trailing edge (m), for the lift the wing carries onto it supersonic
            // (FARDebugValues.supersonicWingBody)
            public double Afterbody;
            // and the tangent of the leading edge's sweep of the panel at the root (the glove of a double delta), whose
            // loading the body's interference raises (FARDebugValues.supersonicWingBody)
            public double RootLeadingEdgeTan = double.NaN;

            // the root's foremost leading-edge corner, the flow's forward direction and the span's across it, in Frame
            // (PlanformEdgeTan); PlanForward zero when not measured
            public Vector3 PlanRootLE, PlanForward, PlanSpan;
            // PlanformEdgeTan's and RootBodyFlatness's last values with the body sections they were found on (VersionMemo)
            private volatile VersionMemo planformTanMemo, bodyFlatnessMemo;
            private float stripLo, stripHi, stripV, stripH;

            /// <summary>The root's chord along the flow (m), 0 when there is no strip. Call after Measure</summary>
            public double StripChord => StripShare > 0 ? stripHi - stripLo : 0;

            /// <summary>
            ///     For a wing on a bare body, the strip of body between its root and the center (whose lift the panels
            ///     carry, see BodyLiftFactor) as a wing of the root's chord: its leading edge's point midway across it, its
            ///     forward direction (Frame), and its chord. The forward way along the flow is the one the panels' own
            ///     forward (their part's up) points. False when there is no strip. Main thread; call after Measure.
            /// </summary>
            public bool StripRoot(out Vector3 leadingEdge, out Vector3 forward, out double chord)
            {
                leadingEdge = forward = Vector3.zero;
                chord = stripHi - stripLo;
                if (!RootOnBody || !(StripShare > 0) || !(chord > 0) || Frame == null || panels.Count == 0)
                    return false;
                Vector3 up = Frame.InverseTransformDirection(panels[0].Wing.part.partTransform.up);
                float sign = Vector3.Dot(up, FlowInPlane) >= 0 ? 1 : -1;
                forward = sign * FlowInPlane;
                leadingEdge = (sign > 0 ? stripHi : stripLo) * FlowInPlane + stripV * AcrossFlow + stripH * PlaneNormal;
                return true;
            }

            // in Frame: the planform's centroid (its MAC's mid-chord point), its plane's normal, the vessel's forward axis
            // in that plane and the axis across it; and its MAC (m)
            public Vector3 Centroid, PlaneNormal, FlowInPlane, AcrossFlow;
            public double Mac;

            /// <summary>The whole wing's span, tip to tip (m). Call after Measure.</summary>
            public double FullSpan => RootOnBody ? TipToTip : Straddles ? B2 : 2 * B2;

            /// <summary>
            ///     The wing a panel flies in the downwash of (DownwashSource), on the main thread: the largest wing ahead
            ///     of it, in about its plane, larger than the panel's own wing (ownArea), whose span covers it, and the
            ///     wing's mirror half when that is a group of its own (the halves either side of a fuselage): each half of
            ///     the tail sees both, so the two meet the same downwash with dihedral or anhedral too. A tail
            ///     behind its wing; a wing behind a canard or a strake of its own, a fin, or the wing a control surface
            ///     is on, has none. Null for none.
            /// </summary>
            public static DownwashSource DownwashFor(FARWingAerodynamicModel tail, List<Part> parts, WingGroup own)
            {
                if (tail == null || tail.part == null || !(tail.MAC_actual > 0))
                    return null;
                double ownArea = own != null ? own.Area + own.ControlArea : tail.S;
                parts = PartsNow(tail.part, parts);
                Transform frame = FrameOf(tail.part), t = tail.part.partTransform;
                Vector3 normal = frame.InverseTransformDirection(t.forward);
                Vector3 at = frame.InverseTransformPoint(tail.WingCentroid());
                var tested = new HashSet<WingGroup>();
                var ahead = new List<WingGroup>();
                double most = ownArea;
                foreach (Part p in parts)
                {
                    if (p == null || p == tail.part || FrameOf(p) != frame)
                        continue;
                    FARWingAerodynamicModel w = WingOf(p);
                    if (w == null || w is FARControllableSurface || w.ShieldedAtRest || w.WingInteraction == null)
                        continue;
                    if (!Current(w.WingInteraction.wingGroup, p))
                        Build(w, parts);
                    WingGroup g = w.WingInteraction.wingGroup;
                    if (g == null || !tested.Add(g) || g.Members.Contains(tail) || !AsWing(g))
                        continue;
                    if (tail is FARControllableSurface && g.Holds(tail))
                        continue;
                    if (Math.Abs(Vector3.Dot(normal, g.PlaneNormal)) < MinCos)
                        continue;
                    // inside the wing's span (the frame, the root part, on the centerline), and its leading edge a quarter
                    // of the wing's MAC or more behind the wing's trailing edge where it is across the flow: a flap or
                    // aileron on that edge the hinge test missed is no tail, however far the swept wing's edge lies
                    // behind the wing's centroid there
                    Vector3 d = at - g.Centroid;
                    double side = Math.Sign(Vector3.Dot(d, g.FlowInPlane));
                    if (side == 0 || Math.Abs(Vector3.Dot(at, g.AcrossFlow)) > 0.5 * g.FullSpan)
                        continue;
                    double gap = side * Vector3.Dot(at, g.FlowInPlane) - 0.5 * tail.MAC_actual -
                                 g.TrailingEdgeAt(Vector3.Dot(at, g.AcrossFlow), side);
                    if (!(gap >= 0.25 * g.Mac))
                        continue;
                    double area = g.Area + g.ControlArea;
                    if (area <= ownArea)
                        continue;
                    ahead.Add(g);
                    most = Math.Max(most, area);
                }

                // the largest, and its mirror half (within 10 % of its area)
                ahead.RemoveAll(g => g.Area + g.ControlArea < 0.9 * most);
                var wings = new List<FARWingAerodynamicModel>();
                var signs = new List<double>();
                double low = 0, arm = 0, height = 0, span = 0;
                Vector3 offset = Vector3.zero;
                var planform = new WingDownwash.Planform();
                // the tail as the supersonic charts read it: its own wing (the panel alone when it is none), its centroid,
                // semispan, leading edge's tangent, and its apex ahead of its centroid
                Vector3 tailAt = at;
                double tailSemiSpan = tail.b_2_actual, tailApexAhead = 0.5 * tail.MAC_actual, tailTanLE = 0;
                if (own != null && own.Measure() && own.AspectRatio() > 0)
                {
                    tailAt = own.Centroid;
                    tailSemiSpan = 0.5 * own.FullSpan;
                    Trapezoid(own.AspectRatio(), TaperOf(own), own.HalfChordTan, own.FullSpan, out tailApexAhead, out tailTanLE);
                }
                foreach (WingGroup g in ahead)
                {
                    // the wing's largest panel: its angle of attack is the wing's
                    FARWingAerodynamicModel largest = null;
                    foreach (FARWingAerodynamicModel m in g.Members)
                        if (!m.ShieldedAtRest && (largest == null || m.S > largest.S))
                            largest = m;
                    if (largest == null)
                        continue;
                    // the arm between the quarter-chord MAC points, a quarter of each MAC ahead of the centroids
                    Vector3 d = at - g.Centroid;
                    double gArm = Math.Abs(Vector3.Dot(d, g.FlowInPlane)) + 0.25 * (g.Mac - tail.MAC_actual);
                    double gHeight = Math.Abs(Vector3.Dot(d, g.PlaneNormal));
                    double gSpan = g.FullSpan, gAr = g.AspectRatio();
                    double taper = TaperOf(g);
                    wings.Add(largest);
                    signs.Add(Math.Sign(Vector3.Dot(t.forward, largest.part.partTransform.forward)));
                    low += WingDownwash.LowSpeedGradient(gAr, taper, WingDownwash.QuarterChordTan(g.HalfChordTan, gAr, taper),
                                                         gHeight / gSpan, gArm / gSpan);
                    arm += gArm;
                    height += gHeight;
                    span += gSpan;
                    offset += d;
                    // the supersonic charts' wing and tail: the tail's leading edge behind the wing's apex at its root and
                    // tip, its height (at its centroid) above the wing's plane
                    Trapezoid(gAr, taper, g.HalfChordTan, gSpan, out double wingApexAhead, out _);
                    Vector3 dt = tailAt - g.Centroid;
                    double rootX = Math.Abs(Vector3.Dot(dt, g.FlowInPlane)) - tailApexAhead + wingApexAhead;
                    planform.AspectRatio += gAr;
                    planform.Taper += taper;
                    planform.TanHalfChord += g.HalfChordTan;
                    planform.SemiSpan += 0.5 * gSpan;
                    planform.TailRootX += rootX;
                    planform.TailTipX += rootX + tailTanLE * tailSemiSpan;
                    planform.TailSpanRatio += tailSemiSpan / (0.5 * gSpan);
                    planform.HeightRatio += Math.Abs(Vector3.Dot(dt, g.PlaneNormal)) / (0.5 * gSpan);
                }

                int count = wings.Count;
                if (count == 0 || !(low > 0))
                    return null;
                planform.AspectRatio /= count;
                planform.Taper /= count;
                planform.TanHalfChord /= count;
                planform.SemiSpan /= count;
                planform.TailRootX /= count;
                planform.TailTipX /= count;
                planform.TailSpanRatio /= count;
                planform.HeightRatio /= count;
                return new DownwashSource
                {
                    Wings = wings.ToArray(),
                    Signs = signs.ToArray(),
                    LowSpeedGradient = low / count,
                    Planform = planform,
                    Offset = t.InverseTransformDirection(frame.TransformDirection(offset / count)),
                    Arm = arm / count,
                    Height = height / count,
                    Span = span / count
                };
            }

            /// <summary>
            ///     The wing's trailing edge at a station across the flow (v, along AcrossFlow): the farthest point of its
            ///     panels along the flow in the direction side (+-1, along FlowInPlane), times side. A station the
            ///     panels do not cover is taken on the other side of the centerline (the mirror half's tail over this
            ///     half), else at the nearer end of the span. Call after Measure.
            /// </summary>
            public double TrailingEdgeAt(double v, double side)
            {
                float vMin = float.MaxValue, vMax = float.MinValue;
                foreach (Panel p in panels)
                    foreach (Vector3 c in p.Corners)
                    {
                        float cv = Vector3.Dot(c, AcrossFlow);
                        vMin = Math.Min(vMin, cv);
                        vMax = Math.Max(vMax, cv);
                    }

                double at = v >= vMin && v <= vMax ? v : -v >= vMin && -v <= vMax ? -v : v < vMin ? vMin : vMax;
                double edge = double.NegativeInfinity;
                foreach (Panel p in panels)
                {
                    int n = p.Corners.Length;
                    for (int k = 0; k < n; k++)
                    {
                        Vector3 a = p.Corners[k], b = p.Corners[(k + 1) % n];
                        double va = Vector3.Dot(a, AcrossFlow), vb = Vector3.Dot(b, AcrossFlow);
                        if ((va - at) * (vb - at) > 0)
                            continue;
                        double ua = side * Vector3.Dot(a, FlowInPlane), ub = side * Vector3.Dot(b, FlowInPlane);
                        double u = Math.Abs(vb - va) < 1e-6 ? Math.Max(ua, ub) : ua + (at - va) / (vb - va) * (ub - ua);
                        edge = Math.Max(edge, u);
                    }
                }

                return edge;
            }

            // a group's taper as DATCOM's charts take it (ChartTaper), 1 when unmeasured
            private static double TaperOf(WingGroup g) =>
                double.IsNaN(g.ChartTaper) ? double.IsNaN(g.Taper) ? 1 : g.Taper : g.ChartTaper;

            /// <summary>
            ///     The whole wing as the trapezoid of its aspect ratio, taper, half-chord sweep and span: how far its apex
            ///     (the leading edge at the centerline) lies ahead of its centroid along the flow (m), and its leading
            ///     edge's tangent
            /// </summary>
            private static void Trapezoid(double ar, double taper, double tanHalf, double span, out double apexAhead,
                                          out double tanLE)
            {
                double cr = 2 * span / (ar * (1 + taper));
                tanLE = tanHalf + (1 - taper) / (1 + taper) * 2 / ar;
                double mac = 2.0 / 3 * cr * (1 + taper + taper * taper) / (1 + taper);
                double yMac = span / 6 * (1 + 2 * taper) / (1 + taper);
                apexAhead = yMac * tanLE + 0.5 * mac;
            }

            /// <summary>
            ///     For a wing on a bare body, how much more lift the wing makes than its own panels would alone: the wing and
            ///     the body together lift as the whole wing through the body (slender-body theory; the vortex lattice with the
            ///     body bridged and the NACA wing-body tests agree), so the panels carry the strip of body between the roots
            ///     too. Panels that overlap (layers stacked in about one plane) lift once over the area they share. 1 for a
            ///     wing of panels side by side. Call after Measure.
            /// </summary>
            public double BodyLiftFactor =>
                (LiftArea + ControlArea + (RootOnBody ? BodyStrip : 0)) / Math.Max(PanelArea + ControlArea, 1e-6);
            // the panels' own areas summed (m^2), and the part of it that lifts: less where panels overlap by more than
            // a joint's worth
            public double PanelArea, LiftArea;
            private bool measured;

            public static void Build(FARWingAerodynamicModel start, List<Part> parts)
            {
                BumpLookups();
                parts = PartsNow(start.part, parts);
                var g = new WingGroup { Generation = GenerationOf(start.part), Frame = FrameOf(start.part), vesselParts = parts };
                g.flow = FlowAxis(g.Frame, parts, g.Generation);
                Panel first = MakePanel(start, g.Frame);
                if (first == null || Shielded(start))
                {
                    g.Members.Add(start);
                    start.WingInteraction.wingGroup = g;
                    return;
                }

                bool control = start is FARControllableSurface;
                var candidates = new List<Panel>();
                // shielded panels: no lift, so no part of the panels' own area, but still wing between the panels on
                // either side (a strip under an engine pylon, shielded by the nacelle, cut the 737's wing in two there)
                var bridges = new List<Panel>();
                foreach (Part p in parts)
                {
                    if (p == null || p == start.part)
                        continue;
                    FARWingAerodynamicModel w = WingOf(p);
                    if (w == null || w.WingInteraction == null || w is FARControllableSurface != control)
                        continue;
                    if (FrameOf(p) != g.Frame)
                        continue;
                    // a wing of control surfaces (an all-moving tail of several) is of those on no wing: one on a wing is
                    // that wing's (GroupForAR), and no link from a canard beside its edge to the wing's elevons
                    if (control && FARDebugValues.modelFixes && w.WingInteraction.FindHostWing() && AsWing(w.WingInteraction.hostWing))
                        continue;
                    Panel c = MakePanel(w, g.Frame);
                    if (c != null)
                        (Shielded(w) ? bridges : candidates).Add(c);
                }

                // every panel reachable through touching panels; then through shielded ones too, but only across a break
                // along the span from a member the shielded ones are reached from, and on that member's side of the
                // centerline (see Bridged): the panels inside a fuselage join no wing to the one on its other side (that
                // wing is measured through the body, see Measure), where lifting panels across the centerline (a center
                // section, a belly under the body) make the two one wing
                g.panels.Add(first);
                var reached = new List<Panel> { first };

                for (int i = 0; i < reached.Count; i++)
                    for (int j = candidates.Count - 1; j >= 0; j--)
                        if (Linked(reached[i], candidates[j]))
                        {
                            g.panels.Add(candidates[j]);
                            reached.Add(candidates[j]);
                            candidates.RemoveAt(j);
                        }

                if (bridges.Count > 0)
                {
                    // the panels reached so far link to no other candidate (all were tested above): from them only the
                    // shielded panels. Each shielded panel reached keeps every member its chains of them start at, so a
                    // panel beyond it joins if it lies beyond from any of them (the left belly panel under a fuselage
                    // reaches the left wing past the left root, whichever side the root was reached from first); a
                    // shielded panel that gains one after its candidates were tried has them tried again
                    int linked = reached.Count;
                    var origins = new Dictionary<Panel, HashSet<Panel>>();
                    var tried = new HashSet<Panel>();
                    bool again = true;
                    while (again)
                    {
                        again = false;
                        for (int i = 0; i < reached.Count; i++)
                        {
                            Panel from = reached[i];
                            bool shielded = origins.TryGetValue(from, out HashSet<Panel> starts);
                            if (shielded)
                                tried.Add(from);
                            if (shielded || i >= linked)
                                for (int j = candidates.Count - 1; j >= 0; j--)
                                {
                                    Panel c = candidates[j];
                                    if (!Linked(from, c) || shielded && !g.BridgedFromAny(starts, from, c))
                                        continue;
                                    g.panels.Add(c);
                                    reached.Add(c);
                                    candidates.RemoveAt(j);
                                }

                            foreach (Panel b in bridges)
                            {
                                if (b == from || !Linked(from, b))
                                    continue;
                                if (!origins.TryGetValue(b, out HashSet<Panel> bStarts))
                                {
                                    origins[b] = bStarts = new HashSet<Panel>();
                                    g.bridges.Add(b);
                                    reached.Add(b);
                                }
                                int had = bStarts.Count;
                                if (shielded)
                                    bStarts.UnionWith(starts);
                                else
                                    bStarts.Add(from);
                                again |= bStarts.Count > had && tried.Contains(b);
                            }
                        }
                    }
                }

                foreach (Panel p in g.panels)
                {
                    g.Members.Add(p.Wing);
                    p.Wing.WingInteraction.wingGroup = g;
                }

                g.Straddles = g.SpansCenterline();
            }

            // how far past the centerline a wing's panels must reach to be across it (m): a root on it is not
            private const float CenterlineMargin = 0.05f;

            /// <summary>
            ///     Whether the members, lifting panels joined to each other, reach both sides of the vessel's centerline: the
            ///     plane between a part and its mirror image (of any member, or of a part it is symmetric with), across the
            ///     line between them. The wing spans it, one whole wing whichever parts it is made of (two mirror panels, a
            ///     single center panel, panels under a body). A wing with no mirror image anywhere (a lone fin) spans none
            /// </summary>
            private bool SpansCenterline()
            {
                foreach (Panel p in panels)
                    foreach (Part mirror in p.Wing.part.symmetryCounterparts)
                    {
                        if (mirror == null)
                            continue;
                        Vector3 a = Frame.InverseTransformPoint(p.Wing.part.partTransform.position);
                        Vector3 b = Frame.InverseTransformPoint(mirror.partTransform.position);
                        Vector3 across = a - b;
                        // mirror images at one point (two centre panels rooted on the centerline) show no direction
                        if (across.sqrMagnitude < 1e-4f)
                            continue;
                        across.Normalize();
                        float center = Vector3.Dot(0.5f * (a + b), across), lo = float.MaxValue, hi = float.MinValue;
                        foreach (Panel q in panels)
                        {
                            Range(q.Outline, across, out float min, out float max);
                            lo = Math.Min(lo, min - center);
                            hi = Math.Max(hi, max - center);
                        }
                        return lo < -CenterlineMargin && hi > CenterlineMargin;
                    }
                return false;
            }

            private bool BridgedFromAny(HashSet<Panel> members, Panel bridge, Panel c)
            {
                foreach (Panel m in members)
                    if (Bridged(m, bridge, c))
                        return true;
                return false;
            }

            /// <summary>
            ///     Whether a shielded panel (a strip under a nacelle or pylon) joins a member to a panel beyond it: the panel
            ///     lies past the shielded one along the member's span, and not across the vessel's centerline (through the
            ///     root part, the frame's origin) from the member, unless the member spans it. Not a tail or canard whose
            ///     root a plate inside the fuselage shares with the wing's, nor the wing on the other side of the fuselage
            /// </summary>
            private bool Bridged(Panel member, Panel bridge, Panel c)
            {
                Vector3 s = Vector3.Cross(member.Normal, Vector3.ProjectOnPlane(flow, member.Normal));
                if (s.sqrMagnitude < 1e-6f)
                    s = SpanAxis(member, out _);
                s.Normalize();
                float m = Vector3.Dot(member.Center, s), b = Vector3.Dot(bridge.Center, s), x = Vector3.Dot(c.Center, s);
                if ((b - m) * (x - b) <= 0)
                    return false;
                Range(member.Outline, s, out float lo, out float hi);
                // a root on the centerline is on its own side of it, and so is a panel centered on it
                return !(lo > -CenterlineMargin && x < -CenterlineMargin || hi < CenterlineMargin && x > CenterlineMargin);
            }

            public static Panel MakePanel(FARWingAerodynamicModel w, Transform frame)
            {
                if (w == null || w.WingInteraction == null || w.MAC_actual <= 0 || w.b_2_actual <= 0)
                    return null;
                // every group built in a generation sees the same panel: made once (a shape that changes starts a new
                // generation, see WingGroup's events)
                FARWingInteraction wi = w.WingInteraction;
                int generation = GenerationOf(w.part);
                if (wi.panel != null && wi.panelGeneration == generation && wi.panelFrame == frame)
                    return wi.panel;
                PanelShape shape = PanelShape.Of(w);
                Transform t = w.part.partTransform;
                var p = new Panel { Wing = w, Corners = new Vector3[4] };
                for (int k = 0; k < 4; k++)
                    p.Corners[k] = frame.InverseTransformPoint(t.TransformPoint(shape.Corners[k]));
                p.Normal = frame.InverseTransformDirection(t.forward);
                p.Right = frame.InverseTransformDirection(t.right);
                p.Chord = (float)w.MAC_actual;
                Vector3[] outline = null;
                if (shape.Outline != null)
                {
                    outline = new Vector3[shape.Outline.Length];
                    for (int k = 0; k < outline.Length; k++)
                        outline[k] = frame.InverseTransformPoint(t.TransformPoint(shape.Outline[k]));
                }
                p.Outline = outline ?? p.Corners;
                if (outline != null && w.nonSideAttach > 0 && outline.Length >= 3)
                    p.Corners = outline;
                p.Center = Vector3.zero;
                foreach (Vector3 c in p.Outline)
                    p.Center += c;
                p.Center /= p.Outline.Length;
                p.Min = p.Max = p.Outline[0];
                foreach (Vector3 c in p.Outline)
                {
                    p.Radius = Math.Max(p.Radius, (c - p.Center).magnitude);
                    p.Min = Vector3.Min(p.Min, c);
                    p.Max = Vector3.Max(p.Max, c);
                }
                wi.panel = p;
                wi.panelGeneration = generation;
                wi.panelFrame = frame;
                return p;
            }

            /// <summary>
            ///     The convex hull of a part's model meshes projected on its plane (world): what the panel covers as the
            ///     player sees it. FAR's planform for a stock part can fall short of the mesh, and a stock wing's collider is
            ///     a simpler shape than its mesh; either can leave a gap between panels that overlap. Null without a readable
            ///     mesh. The meshes read go in meshes, as they are.
            /// </summary>
            private static Vector3[] ModelOutline(Part part, Vector3 normal, List<MeshState> meshes)
            {
                Transform t = part.partTransform;
                Vector3 origin = t.position, e1 = t.right, e2 = Vector3.Cross(normal, e1).normalized;
                // a control surface's movable section at rest: its outline must not follow its deflection
                RestOf(part, out Transform section, out Matrix4x4 toRest);
                bool atRest = section != null;
                var points = new List<Vector2>();
                foreach (MeshFilter mf in part.FindModelComponents<MeshFilter>())
                {
                    if (mf == null || mf.sharedMesh == null || !mf.sharedMesh.isReadable)
                        continue;
                    meshes.Add(new MeshState
                    {
                        Filter = mf,
                        Mesh = mf.sharedMesh,
                        Active = mf.gameObject.activeInHierarchy,
                        Bounds = mf.sharedMesh.bounds,
                        Pose = PoseOf(mf, t, section, toRest)
                    });
                    bool moves = atRest && mf.transform.IsChildOf(section);
                    foreach (Vector3 v in mf.sharedMesh.vertices)
                    {
                        Vector3 world = mf.transform.TransformPoint(v);
                        if (moves)
                            world = toRest.MultiplyPoint3x4(world);
                        Vector3 d = world - origin;
                        points.Add(new Vector2(Vector3.Dot(d, e1), Vector3.Dot(d, e2)));
                    }
                }

                if (points.Count < 3)
                    return null;
                List<Vector2> hull = ConvexHull(points);
                // corners within a millimeter of the last kept one go: the edge between them points wherever rounding
                // takes it, and one pointing the wrong way puts points inside the outline outside it (see WithinGap)
                for (int i = hull.Count - 1; i > 0; i--)
                    if ((hull[i] - hull[i - 1]).sqrMagnitude <= MinEdge * MinEdge)
                        hull.RemoveAt(i);
                while (hull.Count > 1 && (hull[0] - hull[hull.Count - 1]).sqrMagnitude <= MinEdge * MinEdge)
                    hull.RemoveAt(hull.Count - 1);
                if (hull.Count < 3)
                    return null;
                var outline = new Vector3[hull.Count];
                for (int i = 0; i < hull.Count; i++)
                    outline[i] = origin + hull[i].x * e1 + hull[i].y * e2;
                return outline;
            }

            /// <summary>Andrew's monotone chain: the convex hull, counterclockwise</summary>
            private static List<Vector2> ConvexHull(List<Vector2> points)
            {
                points.Sort((a, b) => a.x != b.x ? a.x.CompareTo(b.x) : a.y.CompareTo(b.y));
                var hull = new List<Vector2>(2 * points.Count);

                float Cross(Vector2 o, Vector2 a, Vector2 b) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);

                foreach (Vector2 p in points)
                {
                    while (hull.Count >= 2 && Cross(hull[hull.Count - 2], hull[hull.Count - 1], p) <= 0)
                        hull.RemoveAt(hull.Count - 1);
                    hull.Add(p);
                }

                int lower = hull.Count + 1;
                for (int i = points.Count - 2; i >= 0; i--)
                {
                    while (hull.Count >= lower && Cross(hull[hull.Count - 2], hull[hull.Count - 1], points[i]) <= 0)
                        hull.RemoveAt(hull.Count - 1);
                    hull.Add(points[i]);
                }

                hull.RemoveAt(hull.Count - 1);
                return hull;
            }

            /// <summary>Whether two panels are one wing: they touch, and a strip among them (see Sliver) along its length</summary>
            private static bool Linked(Panel a, Panel b) => Touch(a, b) && Lengthwise(a, b) && Lengthwise(b, a);

            /// <summary>
            ///     Whether a panel meets another along its length: any panel but a strip; a strip in contact over half its
            ///     chord (a slice beside the next), not at its end (a boom from a wing's trailing edge to a tail)
            /// </summary>
            private static bool Lengthwise(Panel strip, Panel other)
            {
                if (!Sliver(strip.Wing))
                    return true;
                Vector3 chordwise = Vector3.Cross(strip.Normal, SpanAxis(strip, out _)).normalized;
                return Contact(strip, other, chordwise) >= 0.5f * strip.Chord;
            }

            /// <summary>
            ///     Whether a control surface hangs from this wing (see Hinged), its hinge along any of its panels together:
            ///     an elevon behind a wing cut in segments across it, a rudder on a fin and the piece above it
            /// </summary>
            public bool Touches(Panel surface)
            {
                Vector3 span = SpanAxis(surface, out float length);
                var lo = new List<float>();
                var hi = new List<float>();
                foreach (Panel p in panels)
                    if (Touch(p, surface) && ContactRange(surface, p, span, out float min, out float max))
                    {
                        lo.Add(min);
                        hi.Add(max);
                    }
                return MergedLength(lo, hi) >= HingeShare * length;
            }

            // a control surface only beside another on the wing (Joined, not hanging from it) is on the wing when it is no more
            // than this many times the other's area: an aileron outboard of a flap; not an all-moving canard beside a
            // leading-edge strip (the WingHull test craft's, 2.3 times its strip's, which hangs from it)
            private const double RideAreaRatio = 1.5;

            /// <summary>Whether a control surface joined beside another on the wing is part of it (see RideAreaRatio)</summary>
            private static bool RidesOn(Panel surface, Panel on) =>
                !FARDebugValues.modelFixes || surface.Wing.S <= RideAreaRatio * on.Wing.S;

            /// <summary>
            ///     Whether a control surface hangs from a panel: they touch, along at least HingeShare of the surface's span
            ///     (its extent along its own span axis), as a flap meets the wing at its hinge or lies over its trailing
            ///     edge. Touching at a corner, or along the surface's root or tip, is not hanging from it.
            /// </summary>
            private static bool Hinged(Panel surface, Panel p)
            {
                if (!Touch(p, surface))
                    return false;
                Vector3 span = SpanAxis(surface, out float length);
                return Contact(surface, p, span) >= HingeShare * length;
            }

            /// <summary>
            ///     A panel's span axis in its plane, and its outline's length along it: of the part's right and chordwise
            ///     axes, the one along which the outline is about FAR's span for it (a part can be placed turned on its
            ///     wing, its right axis along the chord)
            /// </summary>
            private static Vector3 SpanAxis(Panel p, out float length)
            {
                Vector3 chordwise = Vector3.Cross(p.Normal, p.Right).normalized;
                Range(p.Outline, p.Right, out float r0, out float r1);
                Range(p.Outline, chordwise, out float c0, out float c1);
                float b2 = (float)p.Wing.b_2_actual;
                bool right = Math.Abs(r1 - r0 - b2) <= Math.Abs(c1 - c0 - b2);
                length = right ? r1 - r0 : c1 - c0;
                return right ? p.Right : chordwise;
            }

            /// <summary>
            ///     Whether two control surfaces meet along an edge (an aileron outboard of a flap, elevons built end to end
            ///     into a strake): in contact, along their span or their chord, over at least half the shorter chord; not
            ///     at a corner (a stabilator behind an elevon)
            /// </summary>
            private static bool Joined(Panel a, Panel b)
            {
                if (!Touch(a, b))
                    return false;
                Vector3 span = SpanAxis(a, out _), chordwise = Vector3.Cross(a.Normal, span).normalized;
                return Math.Max(Contact(a, b, span), Contact(a, b, chordwise)) >= 0.5f * Math.Min(a.Chord, b.Chord);
            }

            /// <summary>
            ///     How far along axis two touching panels are in contact: the extent along it of the points on either's
            ///     outline (corners and points along the edges) that lie over the other's outline or within a small gap of
            ///     it, at about its height
            /// </summary>
            private static float Contact(Panel a, Panel b, Vector3 axis) =>
                ContactRange(a, b, axis, out float min, out float max) ? max - min : 0;

            /// <summary>Where along axis two touching panels are in contact (see Contact); false if nowhere</summary>
            private static bool ContactRange(Panel a, Panel b, Vector3 axis, out float min, out float max)
            {
                const float gap = 0.05f;
                float height = 0.2f + 0.25f * Math.Min(a.Chord, b.Chord);
                float lo = float.MaxValue, hi = float.MinValue;

                void Near(Panel from, Panel to)
                {
                    // as in Steps: an edge passing farther from to's center than its farthest corner and the gap has none
                    float reach = to.Radius + gap + 1e-3f;
                    Vector3[] o = from.Outline;
                    for (int i = 0; i < o.Length; i++)
                    {
                        Vector3 p0 = o[i], p1 = o[(i + 1) % o.Length];
                        Vector3 e0 = Vector3.ProjectOnPlane(p0 - to.Center, to.Normal), e = Vector3.ProjectOnPlane(p1 - p0, to.Normal);
                        float t = Mathf.Clamp01(-Vector3.Dot(e0, e) / Mathf.Max(e.sqrMagnitude, 1e-8f));
                        if ((e0 + t * e).sqrMagnitude > reach * reach)
                            continue;
                        for (int k = 0; k < 8; k++)
                        {
                            Vector3 q = Vector3.Lerp(p0, p1, 0.125f * k);
                            float h = Vector3.Dot(q - to.Center, to.Normal);
                            if (Math.Abs(h) > height || !WithinGap(q - h * to.Normal, to, gap))
                                continue;
                            float x = Vector3.Dot(q, axis);
                            lo = Math.Min(lo, x);
                            hi = Math.Max(hi, x);
                        }
                    }
                }

                Near(a, b);
                Near(b, a);
                min = lo;
                max = hi;
                return hi > lo;
            }

            /// <summary>
            ///     Whether two panels touch: about parallel, and their parts' outlines meeting, within a small gap across
            ///     and a small step in height. Panels that overlap at about one height touch; so do panels that meet at a
            ///     bend (dihedral), measured where they meet; a layer stacked above or below another does not.
            /// </summary>
            private static bool Touch(Panel a, Panel b)
            {
                if (Math.Abs(Vector3.Dot(a.Normal, b.Normal)) < MinCos)
                    return false;
                float chord = Math.Min(a.Chord, b.Chord);
                float height = 0.2f + 0.25f * chord;
                const float gap = 0.05f;

                // overlapping in a's plane, centers at about one height
                Vector3 d = b.Center - a.Center;
                if (Math.Abs(Vector3.Dot(d, a.Normal)) <= height && Math.Abs(Vector3.Dot(d, b.Normal)) <= height &&
                    !Separated(a.Outline, a, b, gap) && !Separated(b.Outline, a, b, gap))
                    return true;

                // meeting at an edge or a corner, at about one height there: a point of one's outline within the gap of
                // the other's and that height of its plane, so not when the centers are farther apart than both reaches
                // and those
                float apart = a.Radius + b.Radius + gap + height;
                if (d.sqrMagnitude > apart * apart)
                    return false;
                // nor when their boxes are farther apart than those along any axis (such a point is within gap and
                // height of the other's outline, so within that of its box)
                float margin = gap + height;
                if (a.Min.x - margin > b.Max.x || b.Min.x - margin > a.Max.x || a.Min.y - margin > b.Max.y ||
                    b.Min.y - margin > a.Max.y || a.Min.z - margin > b.Max.z || b.Min.z - margin > a.Max.z)
                    return false;
                return Steps(a, b, gap, height) || Steps(b, a, gap, height);
            }

            /// <summary>
            ///     Whether a point on a's outline (its corners and points along its edges) lies over b's outline, within gap
            ///     of it, and within height above or below b's plane
            /// </summary>
            private static bool Steps(Panel a, Panel b, float gap, float height)
            {
                // a millimeter more: rounding never skips an edge with a point just within the gap
                float reach = b.Radius + gap + 1e-3f;
                Vector3[] o = a.Outline;
                for (int i = 0; i < o.Length; i++)
                {
                    Vector3 p0 = o[i], p1 = o[(i + 1) % o.Length];
                    // the edge seen in b's plane: no point of it within gap of b's outline when it passes farther than
                    // that from b's center than b's farthest corner
                    Vector3 e0 = Vector3.ProjectOnPlane(p0 - b.Center, b.Normal), e = Vector3.ProjectOnPlane(p1 - p0, b.Normal);
                    float t = Mathf.Clamp01(-Vector3.Dot(e0, e) / Mathf.Max(e.sqrMagnitude, 1e-8f));
                    if ((e0 + t * e).sqrMagnitude > reach * reach)
                        continue;
                    for (int k = 0; k < 4; k++)
                    {
                        Vector3 q = Vector3.Lerp(p0, p1, 0.25f * k);
                        float h = Vector3.Dot(q - b.Center, b.Normal);
                        if (Math.Abs(h) <= height && WithinGap(q - h * b.Normal, b, gap))
                            return true;
                    }
                }

                return false;
            }

            /// <summary>Whether a point in b's plane lies over b's outline or within gap of it</summary>
            private static bool WithinGap(Vector3 q, Panel b, float gap)
            {
                float reach = b.Radius + gap;
                if ((q - b.Center).sqrMagnitude > reach * reach)
                    return false;
                Vector3[] o = b.Outline;
                bool left = false, right = false;
                for (int i = 0; i < o.Length; i++)
                {
                    Vector3 p0 = o[i], edge = o[(i + 1) % o.Length] - p0;
                    // inside a convex outline the point is on the same side of every edge, whichever way it runs; an
                    // edge too short to have a direction (a repeated corner, a delta wing's tip) has no side
                    if (edge.sqrMagnitude > MinEdge * MinEdge)
                    {
                        float side = Vector3.Dot(Vector3.Cross(edge, q - p0), b.Normal);
                        left |= side > 0;
                        right |= side < 0;
                    }
                }

                if (!(left && right))
                    return true;
                // outside: within gap of an edge
                for (int i = 0; i < o.Length; i++)
                {
                    Vector3 p0 = o[i], edge = o[(i + 1) % o.Length] - p0;
                    float t = Mathf.Clamp01(Vector3.Dot(q - p0, edge) / Mathf.Max(edge.sqrMagnitude, 1e-8f));
                    if ((p0 + t * edge - q).sqrMagnitude <= gap * gap)
                        return true;
                }

                return false;
            }

            private static bool Separated(Vector3[] edges, Panel a, Panel b, float gap)
            {
                for (int i = 0; i < edges.Length; i++)
                {
                    Vector3 edge = edges[(i + 1) % edges.Length] - edges[i];
                    Vector3 axis = Vector3.Cross(a.Normal, edge);
                    if (axis.sqrMagnitude < 1e-8f)
                        continue;
                    axis.Normalize();
                    Range(a.Outline, axis, out float aMin, out float aMax);
                    Range(b.Outline, axis, out float bMin, out float bMax);
                    if (bMin - aMax > gap || aMin - bMax > gap)
                        return true;
                }

                return false;
            }

            private static void Range(Vector3[] corners, Vector3 axis, out float min, out float max)
            {
                min = max = Vector3.Dot(corners[0], axis);
                for (int i = 1; i < corners.Length; i++)
                {
                    float x = Vector3.Dot(corners[i], axis);
                    if (x < min)
                        min = x;
                    else if (x > max)
                        max = x;
                }
            }

            /// <summary>
            ///     The vessel's forward axis in Frame: of the root part's axes, the one most of the vessel's wing area has its
            ///     chord along (each wing part's up, along which FAR takes the panel's own chord), up when it is one of them. A
            ///     craft's parts sit square to it, so a root part placed turned (a probe core on its side) still has the
            ///     forward axis among its own, where its up would measure the span along the chord. The vote is the whole
            ///     vessel's, not one wing's: a panel turned to make a shape (a tailplane built of a panel on its side) has its
            ///     chord across the flow
            /// </summary>
            private static Vector3 FlowAxis(Transform frame, List<Part> parts, int generation)
            {
                // one vote for every group of the vessel built in a generation
                int key = frame.GetInstanceID();
                if (flowAxes.TryGetValue(key, out FlowVote vote) && vote.Generation == generation && vote.Parts == parts)
                    return vote.Axis;
                if (flowAxes.Count > 256)
                    flowAxes.Clear();
                Vector3 axis = VoteFlowAxis(frame, parts);
                flowAxes[key] = new FlowVote { Generation = generation, Parts = parts, Axis = axis };
                return axis;
            }

            private sealed class FlowVote
            {
                public int Generation;
                public List<Part> Parts;
                public Vector3 Axis;
            }

            // each frame's forward axis, by its instance id
            private static readonly Dictionary<int, FlowVote> flowAxes = new Dictionary<int, FlowVote>();

            private static Vector3 VoteFlowAxis(Transform frame, List<Part> parts)
            {
                // either way along an axis: a mirrored panel's chord can point aft
                Vector3 chord = Vector3.zero;
                foreach (Part p in parts)
                {
                    if (p == null || FrameOf(p) != frame)
                        continue;
                    FARWingAerodynamicModel w = WingOf(p);
                    if (w == null || w is FARControllableSurface)
                        continue;
                    Transform t = p.partTransform;
                    Vector3 c = frame.InverseTransformDirection(Vector3.ProjectOnPlane(t.up, t.forward)).normalized;
                    chord += (float)w.S * new Vector3(Math.Abs(c.x), Math.Abs(c.y), Math.Abs(c.z));
                }

                Vector3 best = Vector3.up;
                float most = chord.y;
                if (chord.x > most + 1e-3f * chord.magnitude)
                {
                    best = Vector3.right;
                    most = chord.x;
                }

                if (chord.z > most + 1e-3f * chord.magnitude)
                    best = Vector3.forward;
                return best;
            }

            /// <summary>
            ///     The wing's semispan across the flow, its area (overlaps counted once), and the exposures of its two
            ///     ends; false if the flow is about normal to the wing, or the frame is gone. The flow is the vessel's
            ///     forward axis (see FlowAxis), not the airflow of the moment: a wing's planform is its shape, and measured
            ///     along the airflow its root and span moved with sideslip (a fin's with the angle of attack), so its aspect
            ///     ratio did in flight. A shielded panel between the members is wing too: its width is in the span, its
            ///     planform in the area. Measured once.
            /// </summary>
            public bool Measure()
            {
                if (Frame == null)
                    return false;
                if (measured)
                    return true;
                Vector3 n = panels[0].Normal;
                Vector3 f = Vector3.ProjectOnPlane(flow, n);
                if (f.sqrMagnitude < 1e-6f)
                    return false;
                f.Normalize();
                Vector3 s = Vector3.Cross(n, f).normalized;

                // the planforms in (along the flow, across it): the members, then the shielded panels between them
                int count = panels.Count, all = count + bridges.Count;
                var u = new float[all][];
                var v = new float[all][];
                var stations = new List<float>(4 * all);
                double trapezoidArea = 0, farArea = 0;
                for (int i = 0; i < all; i++)
                {
                    Panel p = i < count ? panels[i] : bridges[i - count];
                    int corners = p.Corners.Length;
                    u[i] = new float[corners];
                    v[i] = new float[corners];
                    for (int k = 0; k < corners; k++)
                    {
                        u[i][k] = Vector3.Dot(p.Corners[k], f);
                        v[i][k] = Vector3.Dot(p.Corners[k], s);
                        if (i < count)
                            stations.Add(v[i][k]);
                    }

                    if (i >= count)
                        continue;
                    double a = 0;
                    for (int k = 0; k < corners; k++)
                        a += u[i][k] * v[i][(k + 1) % corners] - u[i][(k + 1) % corners] * v[i][k];
                    trapezoidArea += Math.Abs(0.5 * a);
                    farArea += p.Wing.S;
                }

                stations.Sort();
                float vMin = stations[0], vMax = stations[stations.Count - 1];
                // where a shielded panel ends between the members' ends
                for (int i = count; i < all; i++)
                    foreach (float at in v[i])
                        if (at > vMin && at < vMax)
                            stations.Add(at);
                stations.Sort();

                var lo = new List<float>(all);
                var hi = new List<float>(all);

                // the chord panels from..to cover together at a station across the flow
                double ChordAt(float at, int from, int to)
                {
                    lo.Clear();
                    hi.Clear();
                    for (int i = from; i < to; i++)
                    {
                        float min = float.MaxValue, max = float.MinValue;
                        int corners = v[i].Length;
                        for (int k = 0; k < corners; k++)
                        {
                            int k2 = (k + 1) % corners;
                            float v1 = v[i][k], v2 = v[i][k2];
                            if ((v1 - at) * (v2 - at) > 0 || v1 == v2)
                                continue;
                            float x = u[i][k] + (at - v1) / (v2 - v1) * (u[i][k2] - u[i][k]);
                            min = Math.Min(min, x);
                            max = Math.Max(max, x);
                        }

                        if (max > min)
                        {
                            lo.Add(min);
                            hi.Add(max);
                        }
                    }

                    return MergedLength(lo, hi);
                }

                // the chord the panels cover together at stations across the flow; where no member reaches, a shielded
                // panel's. The end chords are read a little inboard of each end (1 % of the span): the panels' edges there
                // differ by millimetres, and a sample in such a sliver read one small panel's chord as the whole wing's
                // (Concorde's root chord 3.3 m for 25.8 m, its leading edge 52 deg for 66, as the joints happened to flex
                // when it was measured)
                double span = 0, area = 0, areaChord = 0, memberArea = 0, chordAtMin = 0, chordAtMax = 0;
                float endIn = 0.01f * (vMax - vMin);
                bool minSet = false;
                double firstChord = 0, lastChord = 0;
                double sw = 0, swv = 0, swu = 0, swvv = 0, swvu = 0;
                for (int j = 1; j < stations.Count; j++)
                {
                    float w = stations[j] - stations[j - 1];
                    if (w < 1e-4f)
                        continue;
                    const int steps = 4;
                    for (int q = 0; q < steps; q++)
                    {
                        float at = stations[j - 1] + (q + 0.5f) * w / steps;
                        double chord = ChordAt(at, 0, count);
                        if (chord > 0)
                            memberArea += chord * w / steps;
                        else
                            chord = ChordAt(at, count, all);
                        if (chord <= 0)
                            continue;
                        if (span <= 0)
                            firstChord = chord;
                        lastChord = chord;
                        //(FARDebugValues.modelFixes: the end chords 1 % in from the ends; off the first and last)
                        if (!FARDebugValues.modelFixes || at - vMin >= endIn && vMax - at >= endIn)
                        {
                            if (!minSet)
                                chordAtMin = chord;
                            minSet = true;
                            chordAtMax = chord;
                        }
                        span += w / steps;
                        area += chord * w / steps;
                        areaChord += chord * chord * w / steps;
                        // the mid-chord line, fitted across the span weighted by chord
                        double mid = 0.5 * (lo.Min() + hi.Max()), wt = chord * w / steps;
                        sw += wt;
                        swv += wt * at;
                        swu += wt * mid;
                        swvv += wt * at * at;
                        swvu += wt * at * mid;
                    }
                }

                // (not a number when a panel's own geometry is not: the panels keep their own aspect ratios, as before)
                if (!(span > 0) || !(area > 0) || double.IsNaN(trapezoidArea))
                    return false;
                if (!minSet)
                {
                    // no sample inboard of both ends (a sliver of a wing): its ends as they are
                    chordAtMin = firstChord;
                    chordAtMax = lastChord;
                }
                double det = sw * swvv - swv * swv;
                HalfChordTan = det > 1e-9 ? Math.Abs((sw * swvu - swv * swu) / det) : 0;
                // the leading edge of the trapezoid with that mid-chord line and the end chords
                LeadingEdgeTan = HalfChordTan + Math.Abs(chordAtMin - chordAtMax) / (2 * span);
                double longer = Math.Max(chordAtMin, chordAtMax);
                Taper = longer > 0 ? Math.Min(chordAtMin, chordAtMax) / longer : double.NaN;
                // MAC (the chord-weighted chord) over the mean chord
                ChartTaper = WingAerodynamicCenter.TaperForMacRatio(areaChord * span / (area * area));
                ChartLeadingEdgeTan = HalfChordTan + area / (span * span) * (1 - ChartTaper) / (1 + ChartTaper);
                // where the planform lies, for the downwash behind it (DownwashFor): its centroid (the MAC's mid-chord
                // point, on the panels' mean plane), its MAC and its axes
                double height = 0;
                foreach (Panel p in panels)
                    height += Vector3.Dot(p.Center, n);
                height /= panels.Count;
                Centroid = (float)(swu / sw) * f + (float)(swv / sw) * s + (float)height * n;
                Mac = areaChord / area;
                PlaneNormal = n;
                FlowInPlane = f;
                AcrossFlow = s;
                // the share of the members' planforms that overlaps: FAR's trapezoids of panels that only abut can overlap
                // a little at the joint, so the first 3 % counts as abutting, not stacked
                double overlap = Math.Max(0, 1 - memberArea / Math.Max(trapezoidArea, 1e-6) - 0.03);
                // in FAR's panel areas (a control surface's outline is its mesh's, not FAR's planform)
                area *= farArea / Math.Max(trapezoidArea, 1e-6);
                B2 = span;
                Area = area;
                PanelArea = farArea;
                LiftArea = farArea * (1 - overlap);
                ExposureMin = EndExposure(u, v, vMin, -s, -vMin, span, f, s, n, out Part bodyMin);
                ExposureMax = EndExposure(u, v, vMax, s, vMax, span, f, s, n, out Part bodyMax);
                // the root is the end a body holds (the one farther from it, when a pod also holds the tip); the mirror
                // wing's tip lies as far beyond the body's center
                RootOnBody = false;
                RootOnCenter = false;
                TipToTip = span;
                BodyStrip = 0;
                Afterbody = 0;
                RootLeadingEdgeTan = double.NaN;
                if (!controlAreaFound)
                {
                    controlAreaFound = true;
                    ControlArea = FindControlArea();
                }

                if (!Straddles && (bodyMin != null || bodyMax != null))
                {
                    float mid = 0.5f * (vMin + vMax);
                    float cMin = BodyCenter(bodyMin, s, mid), cMax = BodyCenter(bodyMax, s, mid);
                    bool rootAtMin = Math.Abs(cMin - mid) >= Math.Abs(cMax - mid);
                    float c = rootAtMin ? cMin : cMax;
                    double tipToTip = 2 * Math.Abs((rootAtMin ? vMax : vMin) - c);
                    if (tipToTip > span && !LiftingBetween(rootAtMin ? vMin : vMax, c, n, f, s, u, v))
                    {
                        RootOnBody = true;
                        // ...and the body reaches the root (a panel out on the wing can hang from a part on the centerline)
                        float rootEnd = rootAtMin ? vMin : vMax;
                        RootOnCenter = MirrorMeetsAt(c, s, tipToTip) &&
                                       Reach(rootAtMin ? bodyMin : bodyMax, c, f, s, n) >= Math.Abs(rootEnd - c) - (0.05 * tipToTip + 0.1);
                        TipToTip = tipToTip;
                        double strip = RootStrip(rootAtMin ? bodyMin : bodyMax, c, f, s, n, u, v);
                        BodyStrip = strip > 0 ? strip : (rootAtMin ? chordAtMin : chordAtMax) * (0.5 * tipToTip - span);
                        // the strip's share of the lift the panels carry (BodyLiftFactor), and where it is: the root
                        // chord's ends along the flow just inboard of the root's end, midway from the root to the body's
                        // center across it, on the panels' plane (StripRoot)
                        StripShare = BodyStrip / Math.Max(LiftArea + ControlArea + BodyStrip, 1e-6);
                        ChordAt(rootAtMin ? vMin + endIn : vMax - endIn, 0, count);
                        if (lo.Count > 0)
                        {
                            stripLo = lo.Min();
                            stripHi = hi.Max();
                        }
                        else
                            StripShare = 0;
                        stripV = 0.5f * (rootEnd + c);
                        StripBodyWidth = 2 * Math.Abs(rootEnd - c);
                        stripH = (float)height;
                        if (StripShare > 0)
                        {
                            Afterbody = AfterbodyLength(rootAtMin ? bodyMin : bodyMax, c, f, s, n);
                            RootLeadingEdgeTan = RootPanelLeadingEdgeTan(c, f, u, v, count);
                            MeasurePlanformRoot(c, f, s, u, v, count);
                        }
                    }
                }
                measured = true;
                return true;
            }

            /// <summary>
            ///     Where a body's center lies across the flow: its part's position; for a skin (a wing part, see BodyBeyond),
            ///     which sits off center on the side of the fuselage it makes, where the wing meets its mirror image
            /// </summary>
            private float BodyCenter(Part body, Vector3 s, float none)
            {
                if (body == null)
                    return none;
                if (WingOf(body) != null && MirrorCenter(s, out float center))
                    return center;
                return Vector3.Dot(Frame.InverseTransformPoint(body.partTransform.position), s);
            }

            /// <summary>
            ///     Whether c (across the flow) is about midway between the wing and its mirror image, its panels' symmetry
            ///     counterparts in about the same plane; true for a wing without one
            /// </summary>
            private bool MirrorMeetsAt(float c, Vector3 s, double tipToTip) =>
                !MirrorCenter(s, out float center) || Math.Abs(center - c) <= 0.05 * tipToTip + 0.1;

            /// <summary>
            ///     Where (across the flow) the wing and its mirror image meet: midway between its panels and their symmetry
            ///     counterparts in about the same plane; false for a wing without one
            /// </summary>
            private bool MirrorCenter(Vector3 s, out float center)
            {
                float sum = 0;
                int count = 0;
                foreach (Panel p in panels)
                    foreach (Part mirror in p.Wing.part.symmetryCounterparts)
                    {
                        if (mirror == null)
                            continue;
                        Vector3 normal = Frame.InverseTransformDirection(mirror.partTransform.forward);
                        if (Math.Abs(Vector3.Dot(normal, p.Normal)) < MinCos)
                            continue;
                        sum += 0.5f * Vector3.Dot(Frame.InverseTransformPoint(p.Wing.part.partTransform.position) +
                                                  Frame.InverseTransformPoint(mirror.partTransform.position), s);
                        count++;
                    }

                center = count > 0 ? sum / count : 0;
                return count > 0;
            }

            /// <summary>
            ///     The strip of body between the wing's root and the body's center c, following the wing's inboard edge
            ///     (m^2): each panel whose end nearest c lies at the wing's root, or meets there the body at the root or a
            ///     body joined to it through parts that are not wings, has its chord at that end that far from c, and at
            ///     each point along the flow the nearest of those counts: the fuselage at a strake's root, and the engines
            ///     beside it at the root of the wing behind. A body meets the end when it reaches out to it, beside its
            ///     chord and in its plane, however the panel is attached (not a panel further out on the same fuselage).
            ///     0 if no panel counts.
            /// </summary>
            private double RootStrip(Part rootBody, float c, Vector3 f, Vector3 s, Vector3 n, float[][] u, float[][] v)
            {
                if (rootBody == null)
                    return 0;
                HashSet<Part> bodies = BodiesJoined(rootBody);
                float near = 0.02f * (float)B2 + 0.05f;
                var lo = new List<float>();
                var hi = new List<float>();
                var dist = new List<float>();
                var inner = new float[panels.Count];
                float root = float.MaxValue;
                for (int i = 0; i < panels.Count; i++)
                {
                    inner[i] = float.MaxValue;
                    for (int k = 0; k < v[i].Length; k++)
                        inner[i] = Math.Min(inner[i], Math.Abs(v[i][k] - c));
                    root = Math.Min(root, inner[i]);
                }

                var boxes = new List<Box>();
                foreach (Part body in bodies)
                    boxes.Add(BoxOf(body, f, s, n));
                for (int i = 0; i < panels.Count; i++)
                {
                    float d = inner[i];
                    // the chord at that end: the two corners nearest c, which stay the root edge in sideslip
                    var order = new int[v[i].Length];
                    for (int k = 0; k < order.Length; k++)
                        order[k] = k;
                    int row = i;
                    Array.Sort(order, (x, y) => Math.Abs(v[row][x] - c).CompareTo(Math.Abs(v[row][y] - c)));
                    float a = Math.Min(u[i][order[0]], u[i][order[1]]), b = Math.Max(u[i][order[0]], u[i][order[1]]);
                    // at the root, or met at that end by a body
                    bool held = d - root < near;
                    if (!held)
                    {
                        float side = Math.Sign(v[i][order[0]] - c);
                        float h = 0.5f * Vector3.Dot(panels[i].Corners[order[0]] + panels[i].Corners[order[1]], n);
                        foreach (Box box in boxes)
                            if (box.Meets(c, side, d, a, b, h, near))
                            {
                                held = true;
                                break;
                            }
                    }

                    if (held && b - a > 1e-3f)
                    {
                        lo.Add(a);
                        hi.Add(b);
                        dist.Add(d);
                    }
                }

                // the nearest edge's distance from c, integrated along the flow over the chords
                var cuts = new List<float>(lo);
                cuts.AddRange(hi);
                cuts.Sort();
                double area = 0;
                for (int j = 1; j < cuts.Count; j++)
                {
                    float mid = 0.5f * (cuts[j - 1] + cuts[j]), d = float.MaxValue;
                    for (int i = 0; i < lo.Count; i++)
                        if (lo[i] <= mid && mid <= hi[i])
                            d = Math.Min(d, dist[i]);
                    if (d < float.MaxValue)
                        area += d * (cuts[j] - cuts[j - 1]);
                }

                return area;
            }

            /// <summary>
            ///     How far a part's model reaches from c across the flow (m): its box (BoxOf), so the answer does not depend
            ///     on how the vessel sits in the world; 0 without a mesh
            /// </summary>
            private float Reach(Part p, float c, Vector3 f, Vector3 s, Vector3 n)
            {
                Box box = BoxOf(p, f, s, n);
                return box.VMax < box.VMin ? 0 : Math.Max(Math.Abs(box.VMax - c), Math.Abs(c - box.VMin));
            }

            /// <summary>
            ///     How far the body holding the root reaches aft of the root's trailing edge along the flow (m): the parts
            ///     joined to it that are not wings and lie across the center c, their boxes (BoxOf). Call from Measure
            /// </summary>
            private double AfterbodyLength(Part rootBody, float c, Vector3 f, Vector3 s, Vector3 n)
            {
                if (rootBody == null || panels.Count == 0 || !(stripHi > stripLo))
                    return 0;
                Vector3 up = Frame.InverseTransformDirection(panels[0].Wing.part.partTransform.up);
                bool forwardIsF = Vector3.Dot(up, f) >= 0;
                float te = forwardIsF ? stripLo : stripHi, end = te;
                foreach (Part body in BodiesJoined(rootBody))
                {
                    Box box = BoxOf(body, f, s, n);
                    if (box.VMax < box.VMin || box.VMin > c || box.VMax < c)
                        continue;
                    end = forwardIsF ? Math.Min(end, box.UMin) : Math.Max(end, box.UMax);
                }

                return Math.Abs(te - end);
            }

            /// <summary>
            ///     The tangent of the leading edge's sweep of the member panel nearest the center c: the line from its
            ///     root end's foremost corner to its other end's. NaN for none. Call from Measure
            /// </summary>
            private double RootPanelLeadingEdgeTan(float c, Vector3 f, float[][] u, float[][] v, int count)
            {
                if (count == 0 || panels.Count == 0)
                    return double.NaN;
                Vector3 up = Frame.InverseTransformDirection(panels[0].Wing.part.partTransform.up);
                float fwd = Vector3.Dot(up, f) >= 0 ? 1 : -1;
                int root = -1;
                float nearest = float.MaxValue;
                for (int i = 0; i < count; i++)
                    for (int k = 0; k < v[i].Length; k++)
                        if (Math.Abs(v[i][k] - c) < nearest)
                        {
                            nearest = Math.Abs(v[i][k] - c);
                            root = i;
                        }
                if (root < 0)
                    return double.NaN;
                float[] pu = u[root], pv = v[root];
                float lo = float.MaxValue, hi = float.MinValue;
                for (int k = 0; k < pv.Length; k++)
                {
                    float d = Math.Abs(pv[k] - c);
                    lo = Math.Min(lo, d);
                    hi = Math.Max(hi, d);
                }
                if (!(hi - lo > 1e-3f))
                    return double.NaN;
                // the foremost corner at each end (the corners within a quarter of the span of that end)
                float mid = 0.5f * (lo + hi), rootLe = float.MinValue, tipLe = float.MinValue;
                for (int k = 0; k < pv.Length; k++)
                {
                    float x = fwd * pu[k];
                    if (Math.Abs(pv[k] - c) < mid)
                        rootLe = Math.Max(rootLe, x);
                    else
                        tipLe = Math.Max(tipLe, x);
                }
                return Math.Abs(rootLe - tipLe) / (hi - lo);
            }

            /// <summary>
            ///     The root's foremost leading-edge corner among the members' (those within a quarter of the span of the
            ///     root's end), the forward direction along the flow and the span's: PlanformEdgeTan's. Call from Measure
            /// </summary>
            private void MeasurePlanformRoot(float c, Vector3 f, Vector3 s, float[][] u, float[][] v, int count)
            {
                PlanForward = Vector3.zero;
                if (count == 0 || panels.Count == 0)
                    return;
                Vector3 up = Frame.InverseTransformDirection(panels[0].Wing.part.partTransform.up);
                float fwd = Vector3.Dot(up, f) >= 0 ? 1 : -1;
                float lo = float.MaxValue, hi = float.MinValue;
                for (int i = 0; i < count; i++)
                    foreach (float at in v[i])
                    {
                        lo = Math.Min(lo, Math.Abs(at - c));
                        hi = Math.Max(hi, Math.Abs(at - c));
                    }
                if (!(hi - lo > 1e-3f))
                    return;
                float near = lo + 0.25f * (hi - lo), best = float.MinValue;
                for (int i = 0; i < count; i++)
                    for (int k = 0; k < v[i].Length; k++)
                        if (Math.Abs(v[i][k] - c) <= near && fwd * u[i][k] > best)
                        {
                            best = fwd * u[i][k];
                            PlanRootLE = panels[i].Corners[k];
                        }
                if (best == float.MinValue)
                    return;
                PlanForward = fwd * f;
                PlanSpan = s;
                planformTanMemo = null;
                bodyFlatnessMemo = null;
            }

            /// <summary>
            ///     The tangent of the lifting planform's leading-edge sweep for the supersonic edge (FARDebugValues.planformEdge):
            ///     the wing's own (LeadingEdgeTan) when the body ahead of its root is round; past a flat body running on from it
            ///     (a chine or strake, VehicleAerodynamics.FlatPlanformAhead), the edge from that flat body's foremost section on
            ///     the centerline to the tip: LeadingEdgeTan plus how much farther forward that is than the wing's own edge
            ///     carried in to the centre, over the tip's distance from it. The YF-12A's chines run 13 m ahead of its wing's
            ///     root, its 57 deg edge 71 deg so (an ogee, whose edge stays subsonic to Mach 3). NaN when not measured, or
            ///     no flat body reaches farther forward than the wing's own edge
            /// </summary>
            internal double PlanformEdgeTan(Vessel vessel)
            {
                if (!RootOnBody || PlanForward == Vector3.zero || vessel == null || Frame == null || double.IsNaN(LeadingEdgeTan))
                    return double.NaN;
                FerramAerospaceResearch.FARAeroComponents.VehicleAerodynamics aero =
                    vessel.GetComponent<FerramAerospaceResearch.FARAeroComponents.FARVesselAero>()?.VehicleAero;
                if (aero == null)
                    return double.NaN;
                object version = aero.PlanformVersion;
                VersionMemo memo = planformTanMemo;
                if (memo != null && ReferenceEquals(memo.Version, version))
                    return memo.Value;
                double tan = double.NaN;
                Transform vt = vessel.vesselTransform;
                double rootSpan = 0.5 * StripBodyWidth, tipSpan = 0.5 * TipToTip;
                if (vt == null || !(tipSpan > rootSpan) || !(rootSpan > 0))
                    return (planformTanMemo = new VersionMemo(version, tan)).Value;
                Vector3 root = vt.InverseTransformPoint(Frame.TransformPoint(PlanRootLE));
                Vector3 forward = vt.InverseTransformDirection(Frame.TransformDirection(PlanForward));
                Vector3 span = vt.InverseTransformDirection(Frame.TransformDirection(PlanSpan));
                // a chine at least a quarter of the root's distance from the centre to each side
                double ahead = aero.FlatPlanformAhead(root, forward, span, 0.25 * rootSpan);
                double extra = ahead - LeadingEdgeTan * rootSpan;
                if (extra > 0)
                    tan = LeadingEdgeTan + extra / tipSpan;
                return (planformTanMemo = new VersionMemo(version, tan)).Value;
            }

            // a value found for a planform version (VehicleAerodynamics.PlanformVersion): one object, written whole, so a
            // thread reading it sees the version and its value together (two fields let another thread see the version
            // before the value). Any pass may keep it, the flight's, a prediction's or a sweep worker's: each finds the same
            // value for a version (the prediction tests leave these memos out of the state a prediction must leave alone)
            private sealed class VersionMemo
            {
                public readonly object Version;
                public readonly double Value;

                public VersionMemo(object version, double value)
                {
                    Version = version;
                    Value = value;
                }
            }

            /// <summary>
            ///     How flat the body is along the wing's root (FARDebugValues.flatBodyWing): its sections' breadth across the
            ///     span over their depth, the median from the root's leading edge back one root chord
            ///     (VehicleAerodynamics.BodyFlatnessAlong). The XB-70A's main wing sits on its duct box, about 1.9; a round
            ///     fuselage 1. NaN when not measured
            /// </summary>
            internal double RootBodyFlatness(Vessel vessel)
            {
                if (!RootOnBody || PlanForward == Vector3.zero || vessel == null || Frame == null || !(StripChord > 0))
                    return double.NaN;
                FerramAerospaceResearch.FARAeroComponents.VehicleAerodynamics aero =
                    vessel.GetComponent<FerramAerospaceResearch.FARAeroComponents.FARVesselAero>()?.VehicleAero;
                if (aero == null)
                    return double.NaN;
                object version = aero.PlanformVersion;
                VersionMemo memo = bodyFlatnessMemo;
                if (memo != null && ReferenceEquals(memo.Version, version))
                    return memo.Value;
                Transform vt = vessel.vesselTransform;
                if (vt == null)
                    return (bodyFlatnessMemo = new VersionMemo(version, double.NaN)).Value;
                Vector3 root = vt.InverseTransformPoint(Frame.TransformPoint(PlanRootLE));
                Vector3 forward = vt.InverseTransformDirection(Frame.TransformDirection(PlanForward));
                Vector3 span = vt.InverseTransformDirection(Frame.TransformDirection(PlanSpan));
                double ratio = aero.BodyFlatnessAlong(root, forward, span, StripChord);
                return (bodyFlatnessMemo = new VersionMemo(version, ratio)).Value;
            }

            /// <summary>A part's model's extent in the wing's frame: along the flow (u), across it (v), along the normal (h)</summary>
            private struct Box
            {
                public float UMin, UMax, VMin, VMax, HMin, HMax;

                /// <summary>
                ///     Whether the box reaches out from c on that side to a panel end d from c, over the middle of the end's
                ///     chord a..b along the flow and at the end's height h
                /// </summary>
                public bool Meets(float c, float side, float d, float a, float b, float h, float near)
                {
                    float reach = side > 0 ? VMax - c : c - VMin;
                    float trim = 0.25f * (b - a);
                    return reach >= d - near && UMax > a + trim && UMin < b - trim && HMin <= h + near && HMax >= h - near;
                }
            }

            /// <summary>A part's model's bounds in the wing's frame: its meshes' bounds in their own frames, turned with it</summary>
            private Box BoxOf(Part p, Vector3 f, Vector3 s, Vector3 n)
            {
                var box = new Box
                {
                    UMin = float.MaxValue,
                    UMax = float.MinValue,
                    VMin = float.MaxValue,
                    VMax = float.MinValue,
                    HMin = float.MaxValue,
                    HMax = float.MinValue
                };
                foreach (Vector3 q in BoundsCorners(p, Frame).Points)
                {
                    float x = Vector3.Dot(q, f), y = Vector3.Dot(q, s), z = Vector3.Dot(q, n);
                    box.UMin = Math.Min(box.UMin, x);
                    box.UMax = Math.Max(box.UMax, x);
                    box.VMin = Math.Min(box.VMin, y);
                    box.VMax = Math.Max(box.VMax, y);
                    box.HMin = Math.Min(box.HMin, z);
                    box.HMax = Math.Max(box.HMax, z);
                }

                return box;
            }

            private sealed class Corners8
            {
                public Vector3[] Points;
                public int Generation;
                public Transform Frame;
                // a sphere around Points (Radius negative: no points)
                public Vector3 Center;
                public float Radius;
            }

            // each part's mesh-bounds corners in a frame, kept for the generation (by part instance id)
            private static readonly Dictionary<int, Corners8> boundsCorners = new Dictionary<int, Corners8>();

            /// <summary>The corners of the bounds of a part's model meshes, in frame</summary>
            private static Corners8 BoundsCorners(Part p, Transform frame)
            {
                int key = p.GetInstanceID(), generation = GenerationOf(p);
                if (boundsCorners.TryGetValue(key, out Corners8 kept) && kept.Generation == generation && kept.Frame == frame)
                    return kept;
                if (boundsCorners.Count > 4096)
                    boundsCorners.Clear();
                var points = new List<Vector3>();
                foreach (MeshFilter mf in p.FindModelComponents<MeshFilter>())
                {
                    if (mf == null || mf.sharedMesh == null)
                        continue;
                    Bounds b = mf.sharedMesh.bounds;
                    for (int k = 0; k < 8; k++)
                    {
                        Vector3 corner = b.center + Vector3.Scale(b.extents,
                                                                  new Vector3((k & 1) == 0 ? -1 : 1,
                                                                              (k & 2) == 0 ? -1 : 1,
                                                                              (k & 4) == 0 ? -1 : 1));
                        points.Add(frame.InverseTransformPoint(mf.transform.TransformPoint(corner)));
                    }
                }

                var corners = new Corners8 { Points = points.ToArray(), Generation = generation, Frame = frame, Radius = -1 };
                if (points.Count > 0)
                {
                    Vector3 min = points[0], max = points[0];
                    foreach (Vector3 q in points)
                    {
                        min = Vector3.Min(min, q);
                        max = Vector3.Max(max, q);
                    }

                    corners.Center = 0.5f * (min + max);
                    foreach (Vector3 q in points)
                        corners.Radius = Math.Max(corners.Radius, (q - corners.Center).magnitude);
                }

                boundsCorners[key] = corners;
                return corners;
            }

            /// <summary>A part that is not a wing and every such part joined to it through parts that are not wings</summary>
            private static HashSet<Part> BodiesJoined(Part body)
            {
                var set = new HashSet<Part> { body };
                var open = new Stack<Part>();
                open.Push(body);
                while (open.Count > 0)
                {
                    Part p = open.Pop();
                    foreach (Part next in p.children.Concat(new[] { p.parent }))
                        if (next != null && WingOf(next) == null && set.Add(next))
                            open.Push(next);
                }

                return set;
            }

            /// <summary>The area of the control surfaces on this wing that are not shielded at rest (m^2)</summary>
            private double FindControlArea()
            {
                double sum = 0;
                foreach (FARWingAerodynamicModel w in Controls())
                    if (!Shielded(w))
                        sum += w.S;
                return sum;
            }

            /// <summary>Whether a control surface is on this wing</summary>
            public bool Holds(FARWingAerodynamicModel surface) => Controls().Contains(surface);

            private HashSet<FARWingAerodynamicModel> controls;

            /// <summary>
            ///     The control surfaces on this wing, in its frame: those touching its panels, and those touching one of them
            ///     (a flap behind a spoiler, an aileron outboard of a flap); shielded ones too (a stowed airbrake in the
            ///     wing's skin is on the wing)
            /// </summary>
            private HashSet<FARWingAerodynamicModel> Controls()
            {
                if (controls != null)
                    return controls;
                controls = new HashSet<FARWingAerodynamicModel>();
                if (vesselParts == null || panels.Count == 0 || panels[0].Wing is FARControllableSurface)
                    return controls;
                var on = new List<Panel>();
                var rest = new List<Panel>();
                foreach (Part p in vesselParts)
                {
                    if (p == null || FrameOf(p) != Frame)
                        continue;
                    FARWingAerodynamicModel w = WingOf(p);
                    if (!(w is FARControllableSurface))
                        continue;
                    Panel c = MakePanel(w, Frame);
                    if (c == null)
                        continue;
                    if (Touches(c))
                        on.Add(c);
                    else
                        rest.Add(c);
                }

                for (int i = 0; i < on.Count; i++)
                    for (int j = rest.Count - 1; j >= 0; j--)
                        if (Hinged(rest[j], on[i]) || Joined(rest[j], on[i]) && RidesOn(rest[j], on[i]))
                        {
                            on.Add(rest[j]);
                            rest.RemoveAt(j);
                        }

                foreach (Panel c in on)
                    controls.Add(c.Wing);
                return controls;
            }

            /// <summary>
            ///     The wing's aspect ratio, its span squared over its planform with the control surfaces on it included. A
            ///     wing spanning the centerline is a whole wing. A wing on a bare body is the whole wing through the body:
            ///     its span from tip to tip, the strip of body between the roots in its area. Otherwise it is a half wing
            ///     whose covered root (the mirror half, another wing) doubles it. A covered tip (a pod, a winglet) is an
            ///     endplate, worth a little more. Call after Measure.
            /// </summary>
            public double AspectRatio()
            {
                double area = Area + ControlArea;
                double coveredMin = (1 - ExposureMin).Clamp(0, 1), coveredMax = (1 - ExposureMax).Clamp(0, 1);
                if (Straddles)
                    return B2 * B2 / area * (1 + 0.25 * (coveredMin + coveredMax));
                double rootCovered = Math.Max(coveredMin, coveredMax), tipCovered = Math.Min(coveredMin, coveredMax);
                if (RootOnBody)
                    return TipToTip * TipToTip / (2 * (area + BodyStrip)) * (1 + 0.25 * tipCovered);
                return B2 * B2 / area * (1 + rootCovered + 0.5 * tipCovered);
            }

            /// <summary>
            ///     Whether another lifting panel in about this wing's plane lies between its root (at root, across the
            ///     flow) and the mirror root beyond the body's center c, over the root's chord: a strake or a lifting
            ///     center section, which carries the wing across itself; only a bare body between the roots makes the wing
            ///     and its mirror one wing through the body
            /// </summary>
            private bool LiftingBetween(float root, float c, Vector3 n, Vector3 f, Vector3 s, float[][] u, float[][] v)
            {
                // the root's chord along the flow: the panels at the root end
                float near = 0.02f * (float)B2 + 0.05f, uLo = float.MaxValue, uHi = float.MinValue;
                for (int i = 0; i < panels.Count; i++)
                    for (int k = 0; k < v[i].Length; k++)
                        if (Math.Abs(v[i][k] - root) < near)
                            for (int m = 0; m < u[i].Length; m++)
                            {
                                uLo = Math.Min(uLo, u[i][m]);
                                uHi = Math.Max(uHi, u[i][m]);
                            }
                if (uHi <= uLo || vesselParts == null)
                    return false;
                float half = Math.Abs(root - c) - 0.05f;
                var members = new HashSet<FARWingAerodynamicModel>(Members);
                // the mirror wing is the other end of that span, not a panel between: its root only 5 cm inside it, a
                // tilt of a few degrees put it in (Concorde's drooped root panels, 1.19 m out, 2.7 deg)
                //(FARDebugValues.modelFixes)
                foreach (FARWingAerodynamicModel m in FARDebugValues.modelFixes ? Members : Enumerable.Empty<FARWingAerodynamicModel>())
                    foreach (Part mirror in m.part.symmetryCounterparts)
                        if (WingOf(mirror) is FARWingAerodynamicModel mw)
                            members.Add(mw);
                foreach (Part p in vesselParts)
                {
                    FARWingAerodynamicModel w = p == null ? null : WingOf(p);
                    if (w == null || Shielded(w) || members.Contains(w) || w.MAC_actual <= 0)
                        continue;
                    // the wing's own control surfaces are the wing (FAR's planform of a sheared one can reach past its root),
                    // and their mirror images the mirror wing's (an elevator across the centerline to meet its mirror)
                    if (w is FARControllableSurface && (Holds(w) || p.symmetryCounterparts.Any(m =>
                            m != null && WingOf(m) is FARWingAerodynamicModel mw && Holds(mw))))
                        continue;
                    if (Math.Abs(Vector3.Dot(Frame.InverseTransformDirection(p.partTransform.forward), n)) < 0.7f)
                        continue;
                    Panel other = MakePanel(w, Frame);
                    if (other == null)
                        continue;
                    float pvLo = float.MaxValue, pvHi = float.MinValue, puLo = float.MaxValue, puHi = float.MinValue;
                    foreach (Vector3 q in other.Corners)
                    {
                        float pv = Vector3.Dot(q, s) - c, pu = Vector3.Dot(q, f);
                        pvLo = Math.Min(pvLo, pv);
                        pvHi = Math.Max(pvHi, pv);
                        puLo = Math.Min(puLo, pu);
                        puHi = Math.Max(puHi, pu);
                    }
                    if (pvHi > -half && pvLo < half && puHi > uLo && puLo < uHi)
                        return true;
                }
                return false;
            }

            private static double MergedLength(List<float> lo, List<float> hi)
            {
                int count = lo.Count;
                if (count == 0)
                    return 0;
                // insertion sort by start: a handful of panels at most
                for (int i = 1; i < count; i++)
                    for (int j = i; j > 0 && lo[j] < lo[j - 1]; j--)
                    {
                        float t = lo[j];
                        lo[j] = lo[j - 1];
                        lo[j - 1] = t;
                        t = hi[j];
                        hi[j] = hi[j - 1];
                        hi[j - 1] = t;
                    }

                double length = 0;
                float start = lo[0], end = hi[0];
                for (int i = 1; i < count; i++)
                {
                    if (lo[i] > end)
                    {
                        length += end - start;
                        start = lo[i];
                        end = hi[i];
                    }
                    else if (hi[i] > end)
                        end = hi[i];
                }

                return length + end - start;
            }

            /// <summary>
            ///     How exposed one end of the wing is (1: a free tip, 0: against a body): a part that is not a wing, attached
            ///     to any panel of the wing and lying out at that end, covers it (the fuselage a wing root is attached to,
            ///     whichever panel holds it; a pod at a tip); otherwise the share of the end's chord that no other part's
            ///     model covers just beyond the end, about at the wing's height (a winglet, a pod, a fin standing out of the
            ///     wing's plane).
            ///     From the parts' shapes, so the same in the editor and in flight (raycasts against colliders were not).
            /// </summary>
            /// <param name="end">Where the end is across the flow</param>
            /// <param name="outward">Out of the wing at that end</param>
            /// <param name="endOutward">Where the end is along outward</param>
            private double EndExposure(float[][] u, float[][] v, float end, Vector3 outward, float endOutward, double span,
                                       Vector3 f, Vector3 s, Vector3 n, out Part body)
            {
                // the body's center lies beyond a root, or within this much of the end: a strake's planform can reach
                // further inboard than the panel that holds the wing to the fuselage
                float bodyReach = 0.15f * (float)span;
                // of the bodies beyond that end, the farthest out: the fuselage, rather than an engine beside it that
                // holds a panel too
                body = null;
                float farthest = float.MinValue;
                foreach (Panel p in panels)
                {
                    Part b = BodyBeyond(p.Wing.part, outward, endOutward - bodyReach);
                    float at = b == null ? 0 : Vector3.Dot(Frame.InverseTransformPoint(b.partTransform.position), outward);
                    if (b != null && at > farthest)
                    {
                        body = b;
                        farthest = at;
                    }
                }

                if (body != null)
                    return 0;

                // the end's chord along the flow and its height: the corners of the panels at that end
                float near = 0.02f * (float)span + 0.05f;
                float tipLo = float.MaxValue, tipHi = float.MinValue, hSum = 0;
                int hCount = 0;
                for (int i = 0; i < panels.Count; i++)
                    for (int k = 0; k < v[i].Length; k++)
                        if (Math.Abs(v[i][k] - end) <= near)
                        {
                            tipLo = Math.Min(tipLo, u[i][k]);
                            tipHi = Math.Max(tipHi, u[i][k]);
                            hSum += Vector3.Dot(panels[i].Corners[k], n);
                            hCount++;
                        }
                if (hCount == 0 || tipHi - tipLo < 1e-3f || vesselParts == null)
                    return 1;
                float h = hSum / hCount, height = 0.2f + 0.25f * (tipHi - tipLo);
                const float gap = 0.05f;
                float side = Vector3.Dot(outward, s) > 0 ? 1 : -1;
                // a sphere's reach along s or n (both about unit vectors), with a little to spare for rounding
                float reachScale = Math.Max(s.magnitude, n.magnitude) * 1.001f;

                // the stretches of the end's chord that other parts cover, just beyond the end
                var members = new HashSet<FARWingAerodynamicModel>(Members);
                var lo = new List<float>();
                var hi = new List<float>();
                foreach (Part p in vesselParts)
                {
                    if (p == null)
                        continue;
                    FARWingAerodynamicModel w = WingOf(p);
                    // the wing's own panels are the wing, not what its end meets; a control surface is no endplate (its
                    // model moves as it deflects, so it would cover the end differently in flight than in the editor); nor
                    // is a panel in about the wing's plane, which carries the wing on (it is left out of the wing only when
                    // shielded, and FAR's shielding of a sliver at a tip differs between the editor and flight): a winglet
                    // or a fin standing out of the plane closes the end
                    if (w != null && (members.Contains(w) || w is FARControllableSurface ||
                                      Math.Abs(Vector3.Dot(Frame.InverseTransformDirection(p.partTransform.forward), n)) >= MinCos))
                        continue;
                    // nor a part whose bounds' sphere reaches neither past the end nor to its height (see below)
                    Corners8 bounds = BoundsCorners(p, Frame);
                    float r = bounds.Radius * reachScale, cs = Vector3.Dot(bounds.Center, s), cn = Vector3.Dot(bounds.Center, n);
                    if (bounds.Radius < 0 || (side > 0 ? cs + r <= end + gap : cs - r >= end - gap) ||
                        cn - r > h + height || cn + r < h - height)
                        continue;
                    Box box = BoxOf(p, f, s, n);
                    if (box.UMax < box.UMin)
                        continue;
                    // reaching past the end on its outer side, from within the gap of it
                    bool beyond = side > 0 ? box.VMin <= end + gap && box.VMax > end + gap
                                           : box.VMax >= end - gap && box.VMin < end - gap;
                    if (!beyond || box.HMin > h + height || box.HMax < h - height)
                        continue;
                    float x0 = Math.Max(tipLo, box.UMin), x1 = Math.Min(tipHi, box.UMax);
                    if (x1 > x0)
                    {
                        lo.Add(x0);
                        hi.Add(x1);
                    }
                }

                double covered = MergedLength(lo, hi);
                return Math.Max(0, 1 - covered / (tipHi - tipLo));
            }

            /// <summary>
            ///     The part that is not a wing, attached to a panel, that reaches past a point along outward: the fuselage at
            ///     a wing root, a pod at a tip; of several, the one farthest out (the fuselage rather than an engine beside
            ///     it). Null if none.
            /// </summary>
            private Part BodyBeyond(Part panel, Vector3 outward, float from)
            {
                Part best = null;
                float farthest = from;

                // a wing part is a body only as the part the panel hangs from, and only one shielded inside the fuselage or
                // standing well out of the wing's plane: the skin of a fuselage built of wing panels (a winglet on a tip is
                // the wing's child, and no body)
                void Consider(Part p, bool parent)
                {
                    if (p == null)
                        return;
                    FARWingAerodynamicModel w = WingOf(p);
                    if (w != null && (!parent || !Shielded(w) &&
                                      Math.Abs(Vector3.Dot(Frame.InverseTransformDirection(p.partTransform.forward),
                                                           panels[0].Normal)) >= SkinCos))
                        return;
                    float at = Vector3.Dot(Frame.InverseTransformPoint(p.partTransform.position), outward);
                    if (at > farthest)
                    {
                        best = p;
                        farthest = at;
                    }
                }

                Consider(panel.parent, true);
                foreach (Part child in panel.children)
                    Consider(child, false);
                return best;
            }
        }

        /// <summary>
        ///     Calculates effect of nearby wings on the effective aspect ratio multiplier of this wing
        /// </summary>
        /// <param name="wingForwardDir">Local velocity vector forward component</param>
        /// <param name="wingRightwardDir">Local velocity vector leftward component</param>
        /// <returns>Factor to multiply aspect ratio by to calculate effective lift slope and drag</returns>
        private double CalculateARFactor(double wingForwardDir, double wingRightwardDir)
        {
            double wingtipExposure = 0;
            double wingrootExposure = 0;

            if (wingForwardDir > 0)
            {
                wingForwardDir *= wingForwardDir;
                wingtipExposure += leftwardExposure * wingForwardDir;
                wingrootExposure += rightwardExposure * wingForwardDir;
            }
            else
            {
                wingForwardDir *= wingForwardDir;
                wingtipExposure += rightwardExposure * wingForwardDir;
                wingrootExposure += leftwardExposure * wingForwardDir;
            }

            if (wingRightwardDir > 0)
            {
                wingRightwardDir *= wingRightwardDir;
                wingtipExposure += backwardExposure * wingRightwardDir;
                wingrootExposure += forwardExposure * wingRightwardDir;
            }
            else
            {
                wingRightwardDir *= wingRightwardDir;
                wingtipExposure += forwardExposure * wingRightwardDir;
                wingrootExposure += backwardExposure * wingRightwardDir;
            }

            wingtipExposure = 1 - wingtipExposure;
            wingrootExposure = 1 - wingrootExposure;


            double effective_AR_modifier = wingrootExposure + wingtipExposure;

            if (effective_AR_modifier < 1)
                return effective_AR_modifier + 1;
            return 2 * (2 - effective_AR_modifier) + 8 * (effective_AR_modifier - 1);
        }

        private class RaycastHitComparer : IComparer<RaycastHit>
        {
            public int Compare(RaycastHit h1, RaycastHit h2)
            {
                return h1.distance.CompareTo(h2.distance);
            }
        }
    }
}
