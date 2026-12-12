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
using System.IO;
using ferram4;
using FerramAerospaceResearch.Settings;
using KSPCommunityFixes;
using UnityEngine;

namespace FerramAerospaceResearch
{
    public static class FARAeroUtil
    {
        //Based on ratio of density of water to density of air at SL
        private const double UNDERWATER_DENSITY_FACTOR_MINUS_ONE = 814.51020408163265306122448979592;

        //Standard Reynolds number for transition from laminar to turbulent flow
        private const double TRANSITION_REYNOLDS_NUMBER = 5e5;

        //Multiplier to skin friction due to surface roughness; approximately an 8% increase in drag
        private const double ROUGHNESS_SKIN_FRICTION_MULTIPLIER = 1.08;
        private static FloatCurve prandtlMeyerMach;
        private static FloatCurve prandtlMeyerAngle;
        public static double maxPrandtlMeyerTurnAngle;

        // The curves the aero solve evaluates, as exact copies any thread can evaluate (see ExactCurve). Every
        // slot uses these, flight included, so every slot computes the same numbers.
        // Built once under curveLock and read without it by any thread: volatile, so a reader never sees the
        // reference before the curve it points to.
        private static volatile ExactCurve prandtlMeyerMachExact;
        private static volatile ExactCurve prandtlMeyerAngleExact;
        private static volatile ExactCurve dragPseudoReynoldsExact;
        private static readonly object curveLock = new object();

        public static double massPerWingAreaSupported;
        public static double massStressPower;
        public static bool AJELoaded;

        public static int prevBodyIndex = -1;
        public static BodySettings currentBodyData;
        private static CelestialBody currentBody;

        public static bool loaded;

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // private static List<FARWingAerodynamicModel> curEditorWingCache;

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // Parts currently added to the vehicle in the editor
        // private static List<Part> CurEditorPartsCache;

        // Parts currently added, plus the ghost part(s) about to be attached
        private static List<Part> AllEditorPartsCache;

        private static int RaycastMaskVal, RaycastMaskEdit;

        private static readonly string[] RaycastLayers =
        {
            "Default", "TransparentFX", "Local Scenery", "Disconnected Parts"
        };

        public static CelestialBody CurrentBody
        {
            get
            {
                if (!(currentBody is null))
                    return currentBody;
                // Kerbin until there is a vessel to take the body of (FARVesselAero keeps it up to date in flight)
                if (!FlightGlobals.ActiveVessel)
                    currentBody = FlightGlobals.Bodies[1];
                else
                    currentBody = FlightGlobals.ActiveVessel.mainBody;

                return currentBody;
            }
        }

        // Set on the main thread for the duration of a parallel heatmap sweep. The adiabatic index is
        // constant for a given body during a sweep, and computing it live calls Planetarium/atmosphere
        // (main-thread only), so the sweep snapshots it once and every worker (a thread holding a sweep
        // slot, SimThreadContext.InSweep) reads the snapshot. The main thread keeps computing it live.
        public static double? SimAdiabaticIndexOverride;

        public static double CurrentAdiabaticIndex
        {
            get
            {
                // A prediction that carries its own (a snapshot's, captured on the main thread) reads no game state.
                double? call = SimThreadContext.Prediction?.AdiabaticIndex;
                if (call.HasValue)
                    return call.Value;
                double? sweep = SimAdiabaticIndexOverride;
                if (sweep.HasValue && SimThreadContext.InSweep)
                    return sweep.Value;

                double ut = Planetarium.fetch.time;
                if (HighLogic.LoadedSceneIsEditor)
                {
                    // vessels don't exist in editor
                    return FARAtmosphere.GetAdiabaticIndex(CurrentBody, Vector3d.zero, ut);
                }

                Vessel vessel = FlightGlobals.ActiveVessel;
                return FARAtmosphere.GetAdiabaticIndex(CurrentBody,
                                                       new Vector3d(vessel.latitude, vessel.longitude, vessel.altitude),
                                                       ut);
            }
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // public static FloatCurve PrandtlMeyerMach
        // {
        //     get
        //     {
        //         lock (curveLock)
        //         {
        //             BuildPrandtlMeyerCurves();
        //             return prandtlMeyerMach;
        //         }
        //     }
        // }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // public static FloatCurve PrandtlMeyerAngle
        // {
        //     get
        //     {
        //         lock (curveLock)
        //         {
        //             BuildPrandtlMeyerCurves();
        //             return prandtlMeyerAngle;
        //         }
        //     }
        // }

        // The exact Prandtl-Meyer curve asked for, built for the current adiabatic index if it is not there (at first
        // use, or after UpdateCurrentActiveBody discarded the last body's).
        private static ExactCurve PrandtlMeyerExact(bool mach)
        {
            lock (curveLock)
            {
                BuildPrandtlMeyerCurves();
                return mach ? prandtlMeyerMachExact : prandtlMeyerAngleExact;
            }
        }

        private static void BuildPrandtlMeyerCurves()
        {
            lock (curveLock)
            {
                if (prandtlMeyerMachExact != null && prandtlMeyerAngleExact != null && prandtlMeyerMach != null)
                    return;
                FARLogAnyThread.Info("Prandtl-Meyer Expansion Curves Initialized");
                var machCurve = new FloatCurve();
                var angleCurve = new FloatCurve();
                double M = 1;
                double gamma = CurrentAdiabaticIndex;

                double gamma_ = Math.Sqrt((gamma + 1) / (gamma - 1));

                while (M < 250)
                {
                    double mach = Math.Sqrt(M * M - 1);

                    double nu = Math.Atan(mach / gamma_);
                    nu *= gamma_;
                    nu -= Math.Atan(mach);
                    nu *= FARMathUtil.rad2deg;

                    double nu_mach = (gamma - 1) / 2;
                    nu_mach *= M * M;
                    nu_mach++;
                    nu_mach *= M;
                    nu_mach = mach / nu_mach;
                    nu_mach *= FARMathUtil.rad2deg;

                    machCurve.Add((float)M, (float)nu, (float)nu_mach, (float)nu_mach);

                    nu_mach = 1 / nu_mach;

                    angleCurve.Add((float)nu, (float)M, (float)nu_mach, (float)nu_mach);

                    M += M switch
                    {
                        < 3 => 0.1f,
                        < 10 => 0.5f,
                        < 25 => 2,
                        _ => 25
                    };
                }

                maxPrandtlMeyerTurnAngle = gamma_ - 1;
                maxPrandtlMeyerTurnAngle *= 90;

                prandtlMeyerMach = machCurve;
                prandtlMeyerAngle = angleCurve;
                prandtlMeyerMachExact = new ExactCurve(machCurve);
                prandtlMeyerAngleExact = new ExactCurve(angleCurve);
            }
        }

        /// <summary>Prandtl-Meyer angle (deg) for a Mach number; any thread.</summary>
        public static float PrandtlMeyerMachEval(float mach)
        {
            // One read of the field: a body change on the main thread can discard it at any moment.
            ExactCurve c = prandtlMeyerMachExact ?? PrandtlMeyerExact(true);
            return c.Evaluate(mach);
        }

        /// <summary>Mach number for a Prandtl-Meyer angle (deg); any thread.</summary>
        public static float PrandtlMeyerAngleEval(float nu)
        {
            ExactCurve c = prandtlMeyerAngleExact ?? PrandtlMeyerExact(false);
            return c.Evaluate(nu);
        }

        /// <summary>PhysicsGlobals.DragCurvePseudoReynolds as an exact copy any thread can evaluate.</summary>
        public static ExactCurve DragPseudoReynolds
        {
            get
            {
                ExactCurve c = dragPseudoReynoldsExact;
                if (c != null)
                    return c;
                lock (curveLock)
                    return dragPseudoReynoldsExact ??= new ExactCurve(PhysicsGlobals.DragCurvePseudoReynolds);
            }
        }

        /// <summary>
        /// Builds every curve the aero solve evaluates, so that none is first built on a worker thread (a curve is
        /// created from Unity objects), and takes a new copy of the stock pseudo-Reynolds curve if its keys changed
        /// (a Physics.cfg reload). Main thread; called before a parallel sweep and when a vessel snapshot is taken.
        /// Harmless to call again.
        /// </summary>
        public static void EnsureCurves()
        {
            _ = PrandtlMeyerExact(true);
            FloatCurve stock = PhysicsGlobals.DragCurvePseudoReynolds;
            lock (curveLock)
            {
                ExactCurve c = dragPseudoReynoldsExact;
                if (c == null || !c.Matches(stock.Curve))
                    dragPseudoReynoldsExact = new ExactCurve(stock);
            }
            FARAeroComponents.FARAeroSection.GenerateCrossFlowDragCurve();
            FARWingInteraction.GenerateCamberCurves();
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public static List<FARWingAerodynamicModel> CurEditorWings
        // {
        //     get { return curEditorWingCache ??= ListEditorWings(); }
        // }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // public static List<Part> CurEditorParts
        // {
        //     get { return CurEditorPartsCache ??= ListEditorParts(false); }
        // }

        public static List<Part> AllEditorParts
        {
            get { return AllEditorPartsCache ??= ListEditorParts(true); }
        }

        public static int RaycastMask
        {
            get
            {
                // Just to avoid the opaque integer constant; maybe it's enough to
                // document what layers come into it, but this is more explicit.
                if (RaycastMaskVal != 0)
                    return EditorAboutToAttach(true) ? RaycastMaskEdit : RaycastMaskVal;
                foreach (string name in RaycastLayers)
                    RaycastMaskVal |= 1 << LayerMask.NameToLayer(name);

                // When parts are being dragged in the editor, they are put into this
                // layer; however we have to raycast them, or the visible CoL will be
                // different from the one after the parts are attached.
                RaycastMaskEdit = RaycastMaskVal | 1 << LayerMask.NameToLayer("Ignore Raycast");

                FARLogger.Info("Raycast mask: " + RaycastMaskVal + " " + RaycastMaskEdit);

                return EditorAboutToAttach(true) ? RaycastMaskEdit : RaycastMaskVal;
            }
        }

        public static void LoadAeroDataFromConfig()
        {
            if (loaded)
                return;

            AJELoaded = ModUtils.IsAJEInstalled;
            SetDefaultValuesIfNoValuesLoaded();

            loaded = true;

            //Get Kerbin
            currentBodyData = FARAeroData.AtmosphericConfiguration[1];
        }

        private static void SetDefaultValuesIfNoValuesLoaded()
        {
            if (massPerWingAreaSupported.NearlyEqual(0))
                massPerWingAreaSupported = 0.05;
            if (massStressPower.NearlyEqual(0))
                massStressPower = 1.2;
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public static double MaxPressureCoefficientCalc(double M)
        // {
        //     double gamma = CurrentAdiabaticIndex;

        //     if (M <= 0)
        //         return 1;
        //     double value = RayleighPitotTubeStagPressure(M);
        //     //and now to convert to pressure coefficient
        //     value--;
        //     value *= 2 / (gamma * M * M);

        //     return value;
        // }

        public static double StagnationPressureCalc(double M)
        {
            double gamma = CurrentAdiabaticIndex;

            double ratio = M * M;
            ratio *= gamma - 1;
            ratio *= 0.5;
            ratio++;

            ratio = Math.Pow(ratio, gamma / (gamma - 1));
            return ratio;
        }

        public static double RayleighPitotTubeStagPressure(double M)
        {
            if (M <= 1)
                return StagnationPressureCalc(M);

            double gamma = CurrentAdiabaticIndex;
            //Rayleigh Pitot Tube Formula; gives max stagnation pressure behind shock
            double value = (gamma + 1) * M;
            value *= value;
            value /= 4 * gamma * M * M - 2 * (gamma - 1);
            value = Math.Pow(value, gamma / (gamma - 1));

            value *= 1 - gamma + 2 * gamma * M * M;
            value /= gamma + 1;

            return value;
        }

        public static double PressureBehindShockCalc(double M)
        {
            double gamma = CurrentAdiabaticIndex;

            double ratio = M * M;
            ratio *= 2 * gamma;
            ratio -= gamma - 1;
            ratio /= gamma + 1;

            return ratio;
        }

        public static double MachBehindShockCalc(double M)
        {
            double gamma = CurrentAdiabaticIndex;

            double ratio = gamma - 1;
            ratio *= M * M;
            ratio += 2;
            ratio /= 2 * gamma * M * M - (gamma - 1);
            ratio = Math.Sqrt(ratio);

            return ratio;
        }

        /// <summary>
        ///     The Mach number behind an oblique shock at angle asin(sinBeta) to a stream of Mach M: the normal shock's on
        ///     the normal component, Mn2 / sin(beta - theta), theta the flow's turn (theta-beta-Mach). The tangential
        ///     velocity goes through the shock unchanged, not its Mach number: the gas behind is hotter (at Mach 20 a
        ///     43 deg turn leaves Mach 1.8, not the 10 of the upstream tangential Mach).
        /// </summary>
        public static double ObliqueShockDownstreamMach(double M, double sinBeta)
        {
            double gamma = CurrentAdiabaticIndex;
            double beta = Math.Asin(sinBeta.Clamp(1 / Math.Max(M, 1), 1));
            double m2s2 = M * M * Math.Sin(beta) * Math.Sin(beta);
            double normalOutM = MachBehindShockCalc(Math.Sqrt(Math.Max(m2s2, 1)));
            double theta = Math.Atan(2 / Math.Tan(beta) * Math.Max(m2s2 - 1, 0) / (M * M * (gamma + Math.Cos(2 * beta)) + 2));
            return normalOutM / Math.Max(Math.Sin(beta - theta), 1e-6);
        }

        public static bool IsNonphysical(Part p)
        {
            return p.physicalSignificance == Part.PhysicalSignificance.NONE ||
                   p.HasModuleImplementingFast<LaunchClamp>() ||
                   HighLogic.LoadedSceneIsEditor &&
                   p != EditorLogic.RootPart &&
                   p.PhysicsSignificance == (int)Part.PhysicalSignificance.NONE;
        }

        /// <summary>
        /// The mass (t) a part's rigidbody has in flight: its own and its resources', plus that of the physicsless
        /// parts hanging off it, which KSP adds to their parent's rigidbody (FlightIntegrator). 0 for a part with no
        /// rigidbody of its own (its mass is its parent's) and for launch clamps, which stay with the ground. Taken
        /// at the part's CoM, as the rigidbody's is.
        /// </summary>
        public static double EditorPartMass(Part p)
        {
            if (IsNonphysical(p))
                return 0;
            return p.mass + p.GetResourceMass() + PhysicslessChildMass(p);
        }

        /// <summary>
        /// In the editor (no rigidbodies), the mass (t) of the rigidbody a part's forces will act on in flight: its
        /// own, or a physicsless part's physical parent's. The part's own mass if it has none of those.
        /// </summary>
        public static double EditorRigidbodyMass(Part p)
        {
            Part body = p;
            while (body != null && IsNonphysical(body))
                body = body.parent;
            double mass = body != null ? EditorPartMass(body) : 0;
            return mass > 0 ? mass : p.mass;
        }

        /// <summary>
        /// Whether a part's mass is in some rigidbody's <see cref="EditorPartMass" />: its own, or (physicsless) that
        /// of the physical part it hangs off. False for launch clamps and the physicsless parts on them.
        /// </summary>
        public static bool MassCounts(Part p)
        {
            for (; p != null; p = p.parent)
            {
                if (p.HasModuleImplementingFast<LaunchClamp>())
                    return false;
                if (!IsNonphysical(p))
                    return true;
            }

            return false;
        }

        /// <summary>
        /// The craft's mass (t) and centre of mass in the editor, as its rigidbodies will have them in flight: each
        /// physical part's <see cref="EditorPartMass" /> at its CoM. 0 (and the origin) for no parts.
        /// </summary>
        public static double EditorMassAndCoM(IEnumerable<Part> parts, out Vector3d com)
        {
            com = Vector3d.zero;
            double mass = 0;
            if (parts != null)
                foreach (Part p in parts)
                {
                    if (p == null || IsNonphysical(p))
                        continue;
                    double m = EditorPartMass(p);
                    com += m * (Vector3d)p.transform.TransformPoint(p.CoMOffset);
                    mass += m;
                }

            if (mass > 0)
                com /= mass;
            return mass;
        }

        // Not Part.GetPhysicslessChildMass: that takes the children with no rigidbody, which in the editor is all of
        // them, and only one level down
        private static double PhysicslessChildMass(Part p)
        {
            double mass = 0;
            foreach (Part child in p.children)
            {
                if (child == null || !IsNonphysical(child) || child.HasModuleImplementingFast<LaunchClamp>())
                    continue;
                mass += child.mass + child.GetResourceMass() + PhysicslessChildMass(child);
            }

            return mass;
        }

        public static void ResetEditorParts()
        {
            AllEditorPartsCache = null;
        }

        // Checks if there are any ghost parts almost attached to the craft
        public static bool EditorAboutToAttach(bool move_too = false)
        {
            return HighLogic.LoadedSceneIsEditor &&
                   EditorLogic.SelectedPart != null &&
                   (EditorLogic.SelectedPart.potentialParent != null ||
                    move_too && EditorLogic.SelectedPart == EditorLogic.RootPart);
        }

        public static List<Part> ListEditorParts(bool include_selected)
        {
            var list = new List<Part>();

            if (EditorLogic.RootPart)
                RecursePartList(list, EditorLogic.RootPart);

            if (!include_selected || !EditorAboutToAttach())
                return list;
            RecursePartList(list, EditorLogic.SelectedPart);

            foreach (Part sym in EditorLogic.SelectedPart.symmetryCounterparts)
                RecursePartList(list, sym);

            return list;
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // public static List<FARWingAerodynamicModel> ListEditorWings()
        // {
        //     List<Part> list = CurEditorParts;

        //     var wings = new List<FARWingAerodynamicModel>();
        //     foreach (Part p in list)
        //     {
        //         FARWingAerodynamicModel wing = p.GetComponent<FARWingAerodynamicModel>();
        //         if (!(wing is null))
        //             wings.Add(wing);
        //     }

        //     return wings;
        // }

        private static void RecursePartList(List<Part> list, Part part)
        {
            list.Add(part);
            foreach (Part p in part.children)
                RecursePartList(list, p);
        }

        //This approximates e^x; it's slightly inaccurate, but good enough.  It's much faster than an actual exponential function
        //It runs on the assumption e^x ~= (1 + x/256)^256
        public static double ExponentialApproximation(double x)
        {
            double exp = 1d + x * 0.00390625;
            exp *= exp;
            exp *= exp;
            exp *= exp;
            exp *= exp;
            exp *= exp;
            exp *= exp;
            exp *= exp;
            exp *= exp;

            return exp;
        }

        // ReSharper disable once UnusedMember.Global
        public static double GetFailureForceScaling(CelestialBody body, double altitude)
        {
            if (!body.ocean || altitude > 0)
                return 1;

            double densityMultFactor = Math.Max(-altitude, 1);
            densityMultFactor *= UNDERWATER_DENSITY_FACTOR_MINUS_ONE * 0.05; //base it on the density factor

            return densityMultFactor;
        }

        public static double GetFailureForceScaling(Vessel vessel)
        {
            if (!vessel.mainBody.ocean || vessel.altitude > 0)
                return 1;

            double densityMultFactor = Math.Max(-vessel.altitude, 1);
            densityMultFactor *= UNDERWATER_DENSITY_FACTOR_MINUS_ONE * 0.05; //base it on the density factor

            return densityMultFactor;
        }

        public static double GetCurrentDensity(Vessel v)
        {
            double density = 0;
            double counter = 0;
            foreach (Part p in v.parts)
            {
                if (p.physicalSignificance == Part.PhysicalSignificance.NONE)
                    continue;

                density += p.dynamicPressurekPa * (1.0 - p.submergedPortion);
                density += p.submergedDynamicPressurekPa * p.submergedPortion;
                counter++;
            }

            if (counter > 0)
                density /= counter;
            density *= 2000; //need answers in Pa, not kPa
            density /= v.srfSpeed * v.srfSpeed;

            return density;
        }

        public static double CalculateCurrentViscosity(double tempInK)
        {
            // A prediction that carries the body's settings (a snapshot's, captured on the main thread) reads no
            // game state.
            BodySettings bodyData = SimThreadContext.Prediction?.BodyData ?? currentBodyData;
            double visc = bodyData.ReferenceViscosity; //get viscosity

            double tempRat = tempInK / bodyData.ReferenceTemperature;
            tempRat *= tempRat * tempRat;
            tempRat = Math.Sqrt(tempRat);

            visc *= bodyData.ReferenceTemperature + 110;
            visc /= tempInK + 110;
            visc *= tempRat;

            return visc;
        }


        public static double ReferenceTemperatureRatio(double machNumber, double recoveryFactor, double gamma)
        {
            double tempRatio = machNumber * machNumber;
            tempRatio *= gamma - 1;
            tempRatio *= 0.5; //account for stagnation temp

            tempRatio *= recoveryFactor; //this accounts for adiabatic wall temp ratio

            tempRatio *= 0.58;
            tempRatio += 0.032 * machNumber * machNumber;

            tempRatio++;
            return tempRatio;
        }

        public static double CalculateReynoldsNumber(
            double density,
            double lengthScale,
            double vel,
            double machNumber,
            double externalTemp,
            double gamma
        )
        {
            if (lengthScale.NearlyEqual(0))
                return 0;

            double refTemp = externalTemp * ReferenceTemperatureRatio(machNumber, 0.843, gamma);
            double visc = CalculateCurrentViscosity(refTemp);
            double Re = lengthScale * density * vel / visc;
            return Re;
        }

        public static double SkinFrictionDrag(
            double density,
            double lengthScale,
            double vel,
            double machNumber,
            double externalTemp,
            double gamma
        )
        {
            if (lengthScale.NearlyEqual(0))
                return 0;

            double Re = CalculateReynoldsNumber(density, lengthScale, vel, machNumber, externalTemp, gamma);

            return SkinFrictionDrag(Re, machNumber);
        }

        public static double SkinFrictionDrag(double reynoldsNumber, double machNumber)
        {
            if (reynoldsNumber < TRANSITION_REYNOLDS_NUMBER)
            {
                double invSqrtRe = 1 / Math.Sqrt(reynoldsNumber);
                double lamCf = 1.328 * invSqrtRe;

                double rarefiedGasVal = machNumber / reynoldsNumber;
                if (rarefiedGasVal > 0.01)
                    return (lamCf + (0.075 - lamCf) * (rarefiedGasVal - 0.01) / (0.99 + rarefiedGasVal)) *
                           ROUGHNESS_SKIN_FRICTION_MULTIPLIER;
                return lamCf * ROUGHNESS_SKIN_FRICTION_MULTIPLIER;
            }

            double transitionFraction = TRANSITION_REYNOLDS_NUMBER / reynoldsNumber;

            double laminarCf = 1.328 / Math.Sqrt(TRANSITION_REYNOLDS_NUMBER);
            double turbulentCfInLaminar = TurbulentCf(TRANSITION_REYNOLDS_NUMBER);
            double turbulentCf = TurbulentCf(reynoldsNumber);

            // the compressibility factor (FARDebugValues.wettedFriction) on the turbulent share only: the laminar run is
            // left as below transition, and the friction stays continuous there
            //off, the released expression, for its rounding
            if (!FARDebugValues.wettedFriction)
                return (turbulentCf - transitionFraction * (turbulentCfInLaminar - laminarCf)) *
                       ROUGHNESS_SKIN_FRICTION_MULTIPLIER;
            double compressibility = TurbulentCompressibilityFactor(machNumber);
            return ((turbulentCf - transitionFraction * turbulentCfInLaminar) * compressibility +
                    transitionFraction * laminarCf) *
                   ROUGHNESS_SKIN_FRICTION_MULTIPLIER;
        }

        /// <summary>
        ///     A smooth flat plate's turbulent skin friction, incompressible, at a Reynolds number on its length: with
        ///     FARDebugValues.schlichtingFriction the Prandtl-Schlichting law, 0.455 / (log10 Re)^2.58 (DATCOM, Raymer), else
        ///     Prandtl's 1/5-power law, 0.074 / Re^0.2, which fits it near 10^7 and falls below it past (x0.87 at 10^8,
        ///     x0.79 at 5x10^8, x0.75 at 10^9: a launch stack's whole-length Reynolds number)
        /// </summary>
        public static double TurbulentCf(double reynoldsNumber)
        {
            if (FARDebugValues.schlichtingFriction)
                return 0.455 / Math.Pow(Math.Log10(reynoldsNumber), 2.58);
            return 0.074 / Math.Pow(reynoldsNumber, 0.2);
        }

        /// <summary>
        ///     The turbulent boundary layer's skin friction over its incompressible value at a Mach number, adiabatic wall:
        ///     (1 + 0.144 M^2)^-0.65 (Raymer, from the reference temperature method; 0.98 at Mach 0.5, 0.95 at Mach 0.785, 0.74
        ///     at Mach 2, 0.58 at Mach 3). The heated air near the wall is thinner: a supersonic aircraft's friction drag falls with speed.
        /// </summary>
        public static double TurbulentCompressibilityFactor(double machNumber)
        {
            if (machNumber <= 0)
                return 1;
            return Math.Pow(1 + 0.144 * machNumber * machNumber, -0.65);
        }

        public static void UpdateCurrentActiveBody(CelestialBody body)
        {
            if (!(body is null) && body.flightGlobalsIndex != prevBodyIndex)
                UpdateCurrentActiveBody(body.flightGlobalsIndex, body);
        }

        public static void UpdateCurrentActiveBody(int index, CelestialBody body)
        {
            if (index == prevBodyIndex)
                return;
            prevBodyIndex = index;
            currentBodyData = FARAeroData.AtmosphericConfiguration[prevBodyIndex];
            currentBody = body;

            // The curves depend on the body's adiabatic index: rebuild them (the exact copies every slot evaluates
            // included) for the new body, here on the main thread, so that no worker builds them (a FloatCurve is a
            // Unity object).
            lock (curveLock)
            {
                prandtlMeyerMach = null;
                prandtlMeyerAngle = null;
                prandtlMeyerMachExact = null;
                prandtlMeyerAngleExact = null;
                BuildPrandtlMeyerCurves();
            }
        }

        //Based on NASA Contractor Report 187173, Exact and Approximate Oblique Shock Equations for Real-Time Applications
        public static double CalculateSinWeakObliqueShockAngle(double MachNumber, double gamma, double deflectionAngle)
        {
            double M2 = MachNumber * MachNumber;
            double recipM2 = 1 / M2;
            double sin2def = Math.Sin(deflectionAngle);
            sin2def *= sin2def;

            double b = M2 + 2;
            b *= recipM2;
            b += gamma * sin2def;
            b = -b;

            double c = gamma + 1;
            c *= c * 0.25f;
            c += (gamma - 1) * recipM2;
            c *= sin2def;
            c += (2 * M2 + 1) * recipM2 * recipM2;

            double d = sin2def - 1;
            d *= recipM2 * recipM2;

            double Q = c * 0.33333333 - b * b * 0.111111111;
            double R = 0.16666667 * b * c - 0.5f * d - 0.037037037 * b * b * b;
            double D = Q * Q * Q + R * R;

            if (D > 0.001)
                return double.NaN;

            double phi = Math.Atan(Math.Sqrt((-D).Clamp(0, double.PositiveInfinity)) / R);
            if (R < 0)
                phi += Math.PI;
            phi *= 0.33333333;

            double chiW = -0.33333333 * b -
                          Math.Sqrt((-Q).Clamp(0, double.PositiveInfinity)) *
                          (Math.Cos(phi) - 1.7320508f * Math.Sin(phi));

            double betaW = Math.Sqrt(chiW.Clamp(0, double.PositiveInfinity));

            return betaW;
        }

        public static double CalculateSinMaxShockAngle(double MachNumber, double gamma)
        {
            double M2 = MachNumber * MachNumber;
            double gamP1_2_M2 = (gamma + 1) * 0.5 * M2;

            double b = gamP1_2_M2;
            b = 2 - b;
            b *= M2;

            double a = gamma * M2 * M2;

            double c = gamP1_2_M2 + 1;
            c = -c;

            double tmp = b * b - 4 * a * c;

            double sin2def = -b + Math.Sqrt(tmp.Clamp(0, double.PositiveInfinity));
            sin2def /= 2 * a;

            return Math.Sqrt(sin2def);
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public static double MaxShockAngleCheck(double MachNumber, double gamma, out bool attachedShock)
        // {
        //     double M2 = MachNumber * MachNumber;
        //     double gamP1_2_M2 = (gamma + 1) * 0.5 * M2;

        //     double b = gamP1_2_M2;
        //     b = 2 - b;
        //     b *= M2;

        //     double a = gamma * M2 * M2;

        //     double c = gamP1_2_M2 + 1;
        //     c = -c;

        //     double tmp = b * b - 4 * a * c;

        //     attachedShock = tmp > 0;

        //     return tmp;
        // }

        //Calculates Oswald's Efficiency e using Shevell's Method
        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public static double CalculateOswaldsEfficiency(double AR, double CosSweepAngle, double Cd0)
        // {
        //     double e = 1 - 0.02 * FARMathUtil.PowApprox(AR, 0.7) * FARMathUtil.PowApprox(Math.Acos(CosSweepAngle), 2.2);
        //     double tmp = AR * Cd0 * Mathf.PI + 1;
        //     e /= tmp;

        //     return e;
        // }

        //More modern, accurate Oswald's Efficiency
        //http://www.fzt.haw-hamburg.de/pers/Scholz/OPerA/OPerA_PUB_DLRK_12-09-10.pdf
        public static double CalculateOswaldsEfficiencyNitaScholz(
            double AR,
            double CosSweepAngle,
            double Cd0,
            double taperRatio
        )
        {
            //a reverse-tapered panel (tip chord over root chord above 1) as the same trapezoid the other way round: the
            //fit is for taper 0..1, and its quartic in taper ran away above it (the YF-12A's inboard elevon strip, 0.03 m
            //at its root and 1.4 m at its tip, taper 46: e 1e-6, an induced Cd of 2000 that doubled the craft's drag)
            if (taperRatio > 1 && FARDebugValues.modelFixes)
                taperRatio = 1 / taperRatio;
            //model coupling between taper and sweep
            double deltaTaper = Math.Acos(CosSweepAngle) * FARMathUtil.rad2deg;
            deltaTaper = ExponentialApproximation(-0.0375 * deltaTaper);
            deltaTaper *= 0.45;
            deltaTaper -= 0.357;

            taperRatio -= deltaTaper;

            //theoretic efficiency assuming an unswept wing with no sweep
            double straightWingE = 0.0524 * taperRatio;
            straightWingE += -0.15;
            straightWingE *= taperRatio;
            straightWingE += 0.1659;
            straightWingE *= taperRatio;
            straightWingE += -0.0706;
            straightWingE *= taperRatio;
            straightWingE += 0.0119;

            //Efficiency assuming only sweep and taper contributions; still need viscous contributions
            double theoreticE = straightWingE * AR + 1;
            theoreticE = 1 / theoreticE;

            // 1 - 2 * (fuse dia / span)^2, using avg val for ratio (0.114) because it isn't easy to get here
            //this results in this being a simple constant
            double eWingInterference = 0.974008 * theoreticE;

            double e = 0.38 * Cd0 * AR * Math.PI; //accounts for changes due to Mach number and compressibility
            e *= eWingInterference;
            e += 1;
            e = eWingInterference / e;

            return e;
        }
    }
}
