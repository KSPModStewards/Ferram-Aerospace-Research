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
using System.Text.RegularExpressions;
using ferram4;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.FARGUI;
using FerramAerospaceResearch.FARGUI.FAREditorGUI;
using FerramAerospaceResearch.FARGUI.FARFlightGUI;
using FerramAerospaceResearch.Resources;
using FerramAerospaceResearch.Settings;
using FerramAerospaceResearch.Threading;
using KSP.IO;
using KSP.UI.Screens;
using UnityEngine;

namespace FerramAerospaceResearch
{
    [KSPAddon(KSPAddon.Startup.MainMenu, true)]
    public class FARDebugAndSettings : MonoBehaviour
    {
        public static PluginConfiguration config;
        private static bool hasScenarioChanged = true;
        private static IButton FARDebugButtonBlizzy;
        public static ApplicationLauncherButton FARDebugButtonStock;
        public static Callback Toggle = delegate { };
        private static bool debugMenu;
        private static bool inputLocked;
        // the model options window (the toolbar button's right click)
        private static bool modelOptions;
        private static bool modelOptionsLocked;
        private static Rect modelWinPos = new Rect(80, 120, 520, 100);
        private static Vector2 modelScroll;
        private static GUIStyle groupTitleStyle;
        private static GUIStyle groupToggleStyle;

        private static readonly string[] MenuTab_str =
        {
            "Difficulty and Debug", "Aerodynamic Failure", "Atm Composition"
        };

        public static readonly string[] FlowMode_str =
        {
            "NO_FLOW", "ALL_VESSEL", "STAGE_PRIORITY_FLOW", "STACK_PRIORITY_SEARCH"
        };

        private Rect debugWinPos = new Rect(50, 50, 700, 250);
        private Texture2D cLTexture;
        private Texture2D cDTexture;
        private Texture2D cMTexture;
        private Texture2D l_DTexture;

        private MenuTab activeTab = MenuTab.DebugAndData;

        private int aeroStressIndex;
        private int atmBodyIndex = 1;

        private void Awake()
        {
            cLTexture = new Texture2D(25, 15);
            cDTexture = new Texture2D(25, 15);
            cMTexture = new Texture2D(25, 15);
            l_DTexture = new Texture2D(25, 15);
            GameEvents.onGameSceneSwitchRequested.Add(OnSceneChange);
            GameEvents.onGUIApplicationLauncherReady.Add(OnAppLauncherReadySetup);
        }

        private void Start()
        {
            FARAeroSection.GenerateCrossFlowDragCurve();
            FARAeroUtil.LoadAeroDataFromConfig();
            DontDestroyOnLoad(this);

            debugMenu = false;
        }

        private void Update()
        {
            if (!hasScenarioChanged)
                return;
            OnScenarioChanged();
            hasScenarioChanged = false;
        }

        // ReSharper disable once MemberCanBeMadeStatic.Local -> static does not work with GameEvents
        private void OnSceneChange(GameEvents.FromToAction<GameScenes, GameScenes> fromToScenes)
        {
            FARLogger.Info("check scene");
            if (fromToScenes.to == GameScenes.SPACECENTER)
            {
                if (!FARDebugValues.useBlizzyToolbar)
                    return;
                if (FARDebugButtonBlizzy != null)
                    return;
                CreateBlizzyButton();
            }
            else
            {
                DestroyBlizzyButton();
            }
        }

        private static void CreateBlizzyButton()
        {
            FARDebugButtonBlizzy = ToolbarManager.Instance.add("FerramAerospaceResearch", "FARDebugButtonBlizzy");
            FARDebugButtonBlizzy.TexturePath = "FerramAerospaceResearch/Textures/icon_button_blizzy";
            FARDebugButtonBlizzy.ToolTip = "FAR Debug Options";
            FARDebugButtonBlizzy.OnClick += e => debugMenu = !debugMenu;
        }

        // destroyed and forgotten: a destroyed button kept here stopped the next Space Center visit making a new one
        private static void DestroyBlizzyButton()
        {
            FARDebugButtonBlizzy?.Destroy();
            FARDebugButtonBlizzy = null;
        }

        // ReSharper disable once MemberCanBeMadeStatic.Local -> static does not work with GameEvents
        private void OnAppLauncherReadySetup()
        {
            OnGUIAppLauncherReady();
            GameEvents.onGUIApplicationLauncherReady.Remove(OnAppLauncherReadySetup);
            Toggle += onAppLaunchToggle;
            Toggle += EditorGUI.onAppLaunchToggle;
            Toggle += FlightGUI.onAppLaunchToggle;
        }

        private static void ToggleGUI()
        {
            Toggle();
        }

        private static void OnGUIAppLauncherReady()
        {
            FARLogger.Info("Adding Debug Button");
            FARDebugButtonStock = ApplicationLauncher.Instance.AddModApplication(ToggleGUI,
                                                                                 ToggleGUI,
                                                                                 null,
                                                                                 null,
                                                                                 null,
                                                                                 null,
                                                                                 ApplicationLauncher
                                                                                     .AppScenes.SPACECENTER |
                                                                                 ApplicationLauncher.AppScenes.VAB |
                                                                                 ApplicationLauncher.AppScenes.SPH |
                                                                                 ApplicationLauncher.AppScenes.FLIGHT,
                                                                                 FARAssets.Instance.Textures.IconLarge);
            // right click: the model options, in every scene the button is in
            FARDebugButtonStock.onRightClick = ToggleModelOptions;
        }

        /// <summary>The model options window shown or hidden (the toolbar button's right click)</summary>
        public static void ToggleModelOptions()
        {
            modelOptions = !modelOptions;
        }

        private static void onAppLaunchToggle()
        {
            debugMenu = !debugMenu;
        }

        public static void ForceCloseDebugWindow()
        {
            if (FARDebugButtonStock)
                FARDebugButtonStock.SetFalse(false);
            debugMenu = false;
        }

        public void OnGUI()
        {
            ModelOptionsGUI();

            if (HighLogic.LoadedScene != GameScenes.SPACECENTER)
            {
                debugMenu = false;
                if (!inputLocked)
                    return;
                InputLockManager.RemoveControlLock("FARDebugLock");
                inputLocked = false;
                return;
            }

            GUI.skin = HighLogic.Skin;
            if (debugMenu)
            {
                debugWinPos = GUILayout.Window("FARDebug".GetHashCode(),
                                               debugWinPos,
                                               debugWindow,
                                               "FAR Debug Options, " + Version.LongString,
                                               GUILayout.ExpandWidth(true),
                                               GUILayout.ExpandHeight(true));
                if (!inputLocked && debugWinPos.Contains(GUIUtils.GetMousePos()))
                {
                    InputLockManager.SetControlLock(ControlTypes.KSC_ALL, "FARDebugLock");
                    inputLocked = true;
                }
                else if (inputLocked && !debugWinPos.Contains(GUIUtils.GetMousePos()))
                {
                    InputLockManager.RemoveControlLock("FARDebugLock");
                    inputLocked = false;
                }
            }
            else if (inputLocked)
            {
                InputLockManager.RemoveControlLock("FARDebugLock");
                inputLocked = false;
            }
        }

        /// <summary>
        ///     The model options window: switches between FAR's aerodynamic models, for every tab of the editor's window
        ///     and in flight alike (FARDebugValues.ModelChanged tells them)
        /// </summary>
        private void ModelOptionsGUI()
        {
            bool sceneHasButton = HighLogic.LoadedSceneIsEditor || HighLogic.LoadedSceneIsFlight ||
                                  HighLogic.LoadedScene == GameScenes.SPACECENTER;
            if (!modelOptions || !sceneHasButton)
            {
                ModelOptionsLock(false);
                return;
            }

            GUI.skin = HighLogic.Skin;
            modelWinPos = GUILayout.Window("FARModelOptions".GetHashCode(),
                                           modelWinPos,
                                           ModelOptionsWindow,
                                           "FAR Model Options",
                                           GUILayout.Width(520));
            modelWinPos = GUIUtils.ClampToScreen(modelWinPos);
            ModelOptionsLock(modelWinPos.Contains(GUIUtils.GetMousePos()));
        }

        private static void ModelOptionsWindow(int windowID)
        {
            // a fixed height: an auto-sized window gives a scroll view only its least
            modelScroll = GUILayout.BeginScrollView(modelScroll, GUILayout.Height(Screen.height * 0.7f));

            GUILayout.BeginVertical(GUI.skin.box);
            bool groupOn = GUILayout.Toggle(FARDebugValues.RecommendedOn, "Recommended", GroupToggleStyle);
            if (groupOn != FARDebugValues.RecommendedOn)
                FARDebugValues.SetRecommended(groupOn);
            GUILayout.Label(groupOn
                                ? "Checked against flight and wind-tunnel data on real craft; on by default."
                                : "All off: the old model throughout. Each option's own setting is kept for when the " +
                                  "group is turned on again.");
            bool guiEnabled = GUI.enabled;
            GUI.enabled = guiEnabled && groupOn;

            bool whole = OptionToggle(FARDebugValues.wholeWingAspectRatio,
                                      "Whole-wing aspect ratio",
                                      "Each wing panel takes the aspect ratio of the whole wing it is part of, and supersonic " +
                                      "its leading-edge sweep and its sections' wave drag.",
                                      "Each wing panel keeps its own aspect ratio and sweep (old behavior).");
            if (whole != FARDebugValues.wholeWingAspectRatio)
            {
                FARDebugValues.wholeWingAspectRatio = whole;
                FARWingInteraction.InvalidateWingGroups();
                FARDebugValues.OnModelChanged();
            }

            bool newton = OptionToggle(FARDebugValues.newtonianBodyCrossflow,
                                       "Body crossflow by shape",
                                       "The body's crossflow lift and drag from its own outline (the wings apart): a flat " +
                                       "belly takes a plate's on its width, a round fuselage a cylinder's on its diameter.",
                                       "The body's crossflow from its cross-section's area and flatness, the wings in it " +
                                       "(old behavior).");
            if (newton != FARDebugValues.newtonianBodyCrossflow)
            {
                FARDebugValues.newtonianBodyCrossflow = newton;
                FARDebugValues.OnModelChanged();
            }

            bool datcomAc = OptionToggle(FARDebugValues.datcomAerodynamicCenter,
                                         "Wing aerodynamic center by DATCOM",
                                         "Each wing panel's aerodynamic center where DATCOM's wing-alone charts put the whole " +
                                         "wing's, for its planform at the Mach (a slender delta's well aft of the quarter chord).",
                                         "A quarter of each panel's chord subsonic, 40 % supersonic (old behavior).");
            if (datcomAc != FARDebugValues.datcomAerodynamicCenter)
            {
                FARDebugValues.datcomAerodynamicCenter = datcomAc;
                FARDebugValues.OnModelChanged();
            }

            bool downwash = OptionToggle(FARDebugValues.wingDownwash,
                                         "Downwash at the tail",
                                         "A tail behind a wing meets the wing's downwash (DATCOM's gradient), which takes some " +
                                         "of its angle of attack. Needs the whole-wing aspect ratio.",
                                         "Every wing panel meets the free stream (old behavior).");
            if (downwash != FARDebugValues.wingDownwash)
            {
                FARDebugValues.wingDownwash = downwash;
                FARDebugValues.OnModelChanged();
            }

            bool slender = OptionToggle(FARDebugValues.slenderBodyLift,
                                        "Body lift by slender-body theory",
                                        "The body's lift where it widens and its download where it narrows (its own outline, " +
                                        "the wings apart): a fuselage's destabilizing moment.",
                                        "The body's lift where it widens only, each section's capped (old behavior).");
            if (slender != FARDebugValues.slenderBodyLift)
            {
                FARDebugValues.slenderBodyLift = slender;
                FARDebugValues.OnModelChanged();
            }

            bool detached = OptionToggle(FARDebugValues.newtonianDetachedWing,
                                         "Hypersonic wings Newtonian past shock detachment",
                                         "Past the detachment of its leading edge's shock a hypersonic wing's lower surface " +
                                         "takes modified Newtonian pressures: a delta at high angle of attack. The Mach " +
                                         "behind an attached shock is the oblique shock's.",
                                         "The two-dimensional wedge's oblique shock at any angle (old behavior).");
            if (detached != FARDebugValues.newtonianDetachedWing)
            {
                FARDebugValues.newtonianDetachedWing = detached;
                FARDebugValues.OnModelChanged();
            }

            bool baseDrag = OptionToggle(FARDebugValues.subsonicBaseDrag,
                                         "Subsonic base drag",
                                         "A blunt base's suction below Mach 1, from the forebody's boundary layer (full-scale " +
                                         "flight data): the X-15's or a rocket stage's power-off drag.",
                                         "A blunt base drags only from Mach 1 (old behavior).");
            if (baseDrag != FARDebugValues.subsonicBaseDrag)
            {
                FARDebugValues.subsonicBaseDrag = baseDrag;
                FARDebugValues.OnModelChanged();
            }

            bool plateDrag = OptionToggle(FARDebugValues.supersonicPlateDrag,
                                          "Supersonic wing drag by its normal force",
                                          "Behind a supersonic leading edge a wing's drag due to lift is its normal force tilted " +
                                          "back (no suction); the stalled plate's drag floor only in subsonic or stalled flow.",
                                          "Linear theory's drag due to lift at any edge; the plate's floor at any Mach (old behavior).");
            if (plateDrag != FARDebugValues.supersonicPlateDrag)
            {
                FARDebugValues.supersonicPlateDrag = plateDrag;
                FARDebugValues.OnModelChanged();
            }

            bool crossflowEta = OptionToggle(FARDebugValues.crossflowFiniteLength,
                                             "Body crossflow of finite length",
                                             "A body's viscous crossflow lift takes Allen and Perkins' finite-length factor for " +
                                             "its fineness while the crossflow is subsonic (about 2/3).",
                                             "The infinite cylinder's crossflow drag (old behavior).");
            if (crossflowEta != FARDebugValues.crossflowFiniteLength)
            {
                FARDebugValues.crossflowFiniteLength = crossflowEta;
                FARDebugValues.OnModelChanged();
            }

            bool rocketBells = OptionToggle(FARDebugValues.rocketBellPlume,
                                            "Rocket nozzles filled by their exhaust",
                                            "A rocket's bell is taken full to its outline from the throat to the exit (its " +
                                            "exhaust in it): a bell modelled as a thin shell no longer leaves the area " +
                                            "closing at the base, and its exit is the base its plume fills.",
                                            "A bell's area as voxelized: a thin shell's, hollow (old behavior).");
            if (rocketBells != FARDebugValues.rocketBellPlume)
            {
                FARDebugValues.rocketBellPlume = rocketBells;
                FARDebugValues.OnModelChanged();
            }

            bool faceNormal = OptionToggle(FARDebugValues.crossflowFaceNormal,
                                           "Body crossflow on flat faces along their normal",
                                           "With body crossflow by shape, a flat face's share of the crossflow pushes along " +
                                           "the face's normal (a flat belly in sideslip, no side force from it); the round " +
                                           "share along the crossflow.",
                                           "All of the crossflow along the crossflow's direction (old behavior).");
            if (faceNormal != FARDebugValues.crossflowFaceNormal)
            {
                FARDebugValues.crossflowFaceNormal = faceNormal;
                FARDebugValues.OnModelChanged();
            }

            bool airBreathingFlowOption = OptionToggle(FARDebugValues.airBreathingFlow,
                                          "Jet intakes and exhausts in the area distribution",
                                          "An intake takes AJE's capture area off the body's cross-section, and a jet's exhaust carries on behind its nozzle at the nozzle's area: its afterbody and the vessel's end don't close to nothing there.",
                                          "The stock intake module's area, and the area closing behind each engine (old behavior).");
            if (airBreathingFlowOption != FARDebugValues.airBreathingFlow)
            {
                FARDebugValues.airBreathingFlow = airBreathingFlowOption;
                FARDebugValues.OnModelChanged();
            }

            bool wettedFrictionOption = OptionToggle(FARDebugValues.wettedFriction,
                                          "Skin friction on the wetted surface",
                                          "The body's friction on its own wetted surface (the voxel staircase taken out, the wings apart and each section its whole share), the wings' on their exposed faces with their thickness's form factor, turbulent friction falling with Mach.",
                                          "The voxel faces' area, the wings' too, a tenth on the wings for thickness, incompressible friction (old behavior).");
            if (wettedFrictionOption != FARDebugValues.wettedFriction)
            {
                FARDebugValues.wettedFriction = wettedFrictionOption;
                FARDebugValues.OnModelChanged();
            }

            bool bodySonicPressureOption = OptionToggle(FARDebugValues.bodySonicPressure,
                                          "Body sonic pressure's sign and nonlinear terms",
                                          "The sonic pressure's term on the area's change taken with the pressure curves' sign, no nonlinear correction, and the low-fineness blend 1 / (1 + fineness / 2).",
                                          "The old sign, the nonlinear correction and blend (old behavior).");
            if (bodySonicPressureOption != FARDebugValues.bodySonicPressure)
            {
                FARDebugValues.bodySonicPressure = bodySonicPressureOption;
                FARDebugValues.OnModelChanged();
            }

            bool transonicRiseOption = OptionToggle(FARDebugValues.transonicRise,
                                          "Body transonic rise near Mach 1",
                                          "The critical Mach from the fineness ratio alone, the drag rising as s^4 (5 - 4 s) from it to Mach 1.",
                                          "The critical Mach lowered for an uneven area distribution, a smoothstep rise (old behavior).");
            if (transonicRiseOption != FARDebugValues.transonicRise)
            {
                FARDebugValues.transonicRise = transonicRiseOption;
                FARDebugValues.OnModelChanged();
            }

            bool wingWaveDragOption = OptionToggle(FARDebugValues.wingWaveDrag,
                                          "Wing wave drag from its thickness",
                                          "A wing's transonic drag rise from Korn's equation on its mesh's thickness and its supersonic wave drag past a supersonic leading edge, its volume's otherwise in the body model's area distribution.",
                                          "DATCOM's compressibility increment on every panel (old behavior).");
            if (wingWaveDragOption != FARDebugValues.wingWaveDrag)
            {
                FARDebugValues.wingWaveDrag = wingWaveDragOption;
                FARDebugValues.OnModelChanged();
            }

            bool supersonicWingLiftOption = OptionToggle(FARDebugValues.supersonicWingLift,
                                          "Supersonic wing lift by the whole wing's leading edge",
                                          "The leading-edge factor from the whole wing's leading-edge sweep, transonic normal force no less than linear theory's, drag due to lift no more than the plate's normal force, the crossflow plate drag on the crossflow Mach.",
                                          "The panel's half-chord sweep, shock-expansion alone, linear drag due to lift, the plate drag on the freestream Mach (old behavior).");
            if (supersonicWingLiftOption != FARDebugValues.supersonicWingLift)
            {
                FARDebugValues.supersonicWingLift = supersonicWingLiftOption;
                FARDebugValues.OnModelChanged();
            }

            bool modelFixesOption = OptionToggle(FARDebugValues.modelFixes,
                                          "Fixes to the old model's bugs",
                                          "Intake and engine axes as directions (a scaled part's took no area off), a reverse-tapered panel's efficiency, the shock angle's clamp, whole-wing chords measured inside the ends and the mirror wing not between the roots.",
                                          "The old behavior, bugs and all.");
            if (modelFixesOption != FARDebugValues.modelFixes)
            {
                FARDebugValues.modelFixes = modelFixesOption;
                FARWingInteraction.InvalidateWingGroups(); //the whole wings' measures
                FARDebugValues.OnModelChanged();
            }

            bool wingBody = OptionToggle(FARDebugValues.supersonicWingBody,
                                         "Supersonic wing-body interference",
                                         "Supersonic, a wing on a body lifts as linear theory's whole wing, times the lift " +
                                         "the body's upwash adds and the lift the wing carries onto the body behind it.",
                                         "FAR's leading-edge factor (old behavior).");
            if (wingBody != FARDebugValues.supersonicWingBody)
            {
                FARDebugValues.supersonicWingBody = wingBody;
                FARDebugValues.OnModelChanged();
            }

            bool supBody = OptionToggle(FARDebugValues.supersonicBodyLift,
                                        "Supersonic body lift past the nose",
                                        "Supersonic, the body behind its nose keeps lifting (a cylinder after a nose carries " +
                                        "what slender-body theory gives it none of), and a boattail takes less download.",
                                        "Slender-body theory at any Mach (old behavior).");
            if (supBody != FARDebugValues.supersonicBodyLift)
            {
                FARDebugValues.supersonicBodyLift = supBody;
                FARDebugValues.OnModelChanged();
            }

            bool planformEdge = OptionToggle(FARDebugValues.planformEdge,
                                             "Supersonic edge of the lifting planform",
                                             "A chine or strake running on ahead of a wing's root carries its leading edge " +
                                             "forward: supersonic, the wing lifts as that more swept planform.",
                                             "The wing's own leading edge (old behavior).");
            if (planformEdge != FARDebugValues.planformEdge)
            {
                FARDebugValues.planformEdge = planformEdge;
                FARDebugValues.OnModelChanged();
            }

            bool flatBodyWing = OptionToggle(FARDebugValues.flatBodyWing,
                                             "No wing-body interference on a flat body",
                                             "A wing whose root sits on a body much broader than it is deep (a duct box, a " +
                                             "blended body) lifts with it as one planform: no supersonic interference " +
                                             "factors for a round fuselage.",
                                             "The interference factors on any body (old behavior).");
            if (flatBodyWing != FARDebugValues.flatBodyWing)
            {
                FARDebugValues.flatBodyWing = flatBodyWing;
                FARDebugValues.OnModelChanged();
            }

            bool linear = OptionToggle(FARDebugValues.linearFlapLift,
                                       "Linear flap lift",
                                       "A control surface hinged behind a wing adds the lift of the whole section it cambers, in proportion to its deflection.",
                                       "A hinged control surface's added lift is scaled by its angle of attack again (old behavior: weak, and weaker trailing edge up).");
            if (linear != FARDebugValues.linearFlapLift)
            {
                FARDebugValues.linearFlapLift = linear;
                FARDebugValues.UpdateWingInteractions();
                FARDebugValues.OnModelChanged();
            }

            GUI.enabled = guiEnabled;
            GUILayout.EndVertical();

            GUILayout.BeginVertical(GUI.skin.box);
            GUILayout.Label("Experimental", GroupTitleStyle);
            GUILayout.Label("Under evaluation: mixed or unproven against the data; off by default.");

            bool combined = OptionToggle(FARDebugValues.combinedChordCenter,
                                         "Control surfaces lift with their wing",
                                         "A wing and the control surface on its trailing edge lift as one section: the lift of " +
                                         "the angle of attack at the centre of their chords together, the deflection's aft.",
                                         "Each panel lifts at the centre of its own chord (old behavior).");
            if (combined != FARDebugValues.combinedChordCenter)
            {
                FARDebugValues.combinedChordCenter = combined;
                FARDebugValues.OnModelChanged();
            }

            bool supStrip = OptionToggle(FARDebugValues.supersonicBodyStrip,
                                         "Body strip lift supersonic",
                                         "A wing on a body carries the lift of the body between its roots at any speed, " +
                                         "supersonic too.",
                                         "The body strip's lift fades out through Mach 0.8-1.4 (old behavior).");
            if (supStrip != FARDebugValues.supersonicBodyStrip)
            {
                FARDebugValues.supersonicBodyStrip = supStrip;
                FARDebugValues.OnModelChanged();
            }

            bool rigidVoxelPose = OptionToggle(FARDebugValues.rigidVoxelPose,
                                               "Voxels from the as-built shape",
                                               "In flight the voxel model takes each part where the craft was built, " +
                                               "not where its joints have flexed it to: the same model whatever the " +
                                               "loads at the moment it was made.",
                                               "The parts where they are at the moment (old behavior).");
            if (rigidVoxelPose != FARDebugValues.rigidVoxelPose)
            {
                FARDebugValues.rigidVoxelPose = rigidVoxelPose;
                FARDebugValues.OnModelChanged();
            }

            bool intakeLift = OptionToggle(FARDebugValues.intakeBodyLift,
                                           "Body lift with its intakes",
                                           "The body lifts on its outside: an intake turns the air it captures with the body, " +
                                           "so its area counts for lift as the rest of the body's does (not for drag).",
                                           "Lift on the body less its intakes' area (old behavior).");
            if (intakeLift != FARDebugValues.intakeBodyLift)
            {
                FARDebugValues.intakeBodyLift = intakeLift;
                FARDebugValues.OnModelChanged();
            }

            bool wakeDownwash = OptionToggle(FARDebugValues.supersonicWakeDownwash,
                                             "Supersonic downwash of the wake",
                                             "A tail above a supersonic wing takes at least the downwash of the wing's " +
                                             "trailing vortices at its height (DATCOM's charts give a high tail none).",
                                             "DATCOM's supersonic charts alone (old behavior).");
            if (wakeDownwash != FARDebugValues.supersonicWakeDownwash)
            {
                FARDebugValues.supersonicWakeDownwash = wakeDownwash;
                FARDebugValues.OnModelChanged();
            }

            bool bodyAxes = OptionToggle(FARDebugValues.bodySectionAxes,
                                         "Body sections along the body's own line",
                                         "Each body section's axis follows the line of the body's centroids, its wings and " +
                                         "fins left out: a fin no longer tilts the tail's sections nose-down.",
                                         "Along the line of all the voxels' centroids, fins included (old behavior).");
            if (bodyAxes != FARDebugValues.bodySectionAxes)
            {
                FARDebugValues.bodySectionAxes = bodyAxes;
                FARDebugValues.OnModelChanged();
            }

            bool dragSlopes = OptionToggle(FARDebugValues.supersonicDragSlopes,
                                           "Supersonic body drag falling smoothly",
                                           "The body's pressure drag falls from its sonic to its hypersonic value with " +
                                           "Mach as 1/sqrt(M^2 - 1) does, without the hump near Mach 3.",
                                           "The curve's slopes signed as before: a drag hump at Mach 2.5-4 (old behavior).");
            if (dragSlopes != FARDebugValues.supersonicDragSlopes)
            {
                FARDebugValues.supersonicDragSlopes = dragSlopes;
                FARDebugValues.OnModelChanged();
            }

            bool schlichting = OptionToggle(FARDebugValues.schlichtingFriction,
                                            "Skin friction by Prandtl-Schlichting",
                                            "Turbulent skin friction 0.455 / (log Re)^2.58, the handbooks' law, good to the " +
                                            "Reynolds numbers of airliners and launch vehicles.",
                                            "Prandtl's 1/5-power law, low past Re 10^7 (old behavior).");
            if (schlichting != FARDebugValues.schlichtingFriction)
            {
                FARDebugValues.schlichtingFriction = schlichting;
                FARDebugValues.OnModelChanged();
            }

            bool supBases = OptionToggle(FARDebugValues.supersonicBases,
                                         "Bases held open supersonic",
                                         "A blunt base's closure takes no wave drag (its wake and plumes fill it); the base " +
                                         "drags by its own supersonic pressure, less what running rockets' plumes fill.",
                                         "The area closing at a base charged as a boattail (old behavior).");
            if (supBases != FARDebugValues.supersonicBases)
            {
                FARDebugValues.supersonicBases = supBases;
                FARDebugValues.OnModelChanged();
            }

            bool nearField = OptionToggle(FARDebugValues.nearFieldCp,
                                          "Supersonic body pressure from slender-body theory",
                                          "Each section's sonic pressure from the slender body's near field (its log term), " +
                                          "which the area rule's wave drag comes from.",
                                          "The far-field (Whitham F-function) pressure at the body (old behavior).");
            if (nearField != FARDebugValues.nearFieldCp)
            {
                FARDebugValues.nearFieldCp = nearField;
                FARDebugValues.OnModelChanged();
            }

            bool localIncl = OptionToggle(FARDebugValues.localInclination,
                                          "Supersonic pressure on steep surfaces from their own slope",
                                          "Each part's steep forward faces (10-20 deg and over) take a cone's pressure at " +
                                          "their own slope, in place of the smoothed body's share.",
                                          "The smoothed body's pressure everywhere (old behavior).");
            if (localIncl != FARDebugValues.localInclination)
            {
                FARDebugValues.localInclination = localIncl;
                FARDebugValues.OnModelChanged();
            }

            GUILayout.EndVertical();

            GUILayout.EndScrollView();

            if (GUILayout.Button("Close"))
                modelOptions = false;
            GUI.DragWindow();
        }

        private static GUIStyle GroupTitleStyle =>
            groupTitleStyle ??= new GUIStyle(GUI.skin.label) {fontStyle = FontStyle.Bold};

        private static GUIStyle GroupToggleStyle =>
            groupToggleStyle ??= new GUIStyle(GUI.skin.toggle) {fontStyle = FontStyle.Bold};

        // a model option's toggle and what its current setting does
        private static bool OptionToggle(bool value, string title, string whenOn, string whenOff)
        {
            value = GUILayout.Toggle(value, title);
            GUILayout.Label(value ? whenOn : whenOff);
            return value;
        }

        // the editor (or KSC) not clicked through the window
        private static void ModelOptionsLock(bool locked)
        {
            if (locked == modelOptionsLocked)
                return;
            modelOptionsLocked = locked;
            if (HighLogic.LoadedSceneIsEditor && EditorLogic.fetch != null)
            {
                if (locked)
                    EditorLogic.fetch.Lock(false, false, false, "FARModelOptionsLock");
                else
                    EditorLogic.fetch.Unlock("FARModelOptionsLock");
            }
            else if (locked)
            {
                InputLockManager.SetControlLock(ControlTypes.KSC_ALL | ControlTypes.CAMERACONTROLS, "FARModelOptionsLock");
            }
            else
            {
                InputLockManager.RemoveControlLock("FARModelOptionsLock");
            }
        }

        private void debugWindow(int windowID)
        {
            var thisStyle = new GUIStyle(GUI.skin.toggle)
            {
                stretchHeight = true,
                stretchWidth = true,
                padding = new RectOffset(4, 4, 4, 4),
                margin = new RectOffset(4, 4, 4, 4)
            };

            var buttonStyle = new GUIStyle(GUI.skin.button)
            {
                stretchHeight = true,
                stretchWidth = true,
                padding = new RectOffset(4, 4, 4, 4),
                margin = new RectOffset(4, 4, 4, 4)
            };

            var boxStyle = new GUIStyle(GUI.skin.box)
            {
                stretchHeight = true,
                stretchWidth = true,
                padding = new RectOffset(4, 4, 4, 4),
                margin = new RectOffset(4, 4, 4, 4)
            };

            activeTab = (MenuTab)GUILayout.SelectionGrid((int)activeTab, MenuTab_str, 3);

            switch (activeTab)
            {
                case MenuTab.DebugAndData:
                    DebugAndDataTab(thisStyle);
                    break;
                case MenuTab.AeroStress:
                    AeroStressTab(buttonStyle, boxStyle);
                    break;
                default:
                    AeroDataTab(buttonStyle, boxStyle);
                    break;
            }

            GUI.DragWindow();
            debugWinPos = GUIUtils.ClampToScreen(debugWinPos);
        }

        private void AeroDataTab(GUIStyle buttonStyle, GUIStyle boxStyle)
        {
            GUILayout.BeginVertical(boxStyle);

            FARControllableSurface.timeConstant =
                GUIUtils.TextEntryForDouble("Ctrl Surf Time Constant:", 160, FARControllableSurface.timeConstant);
            FARControllableSurface.timeConstantFlap =
                GUIUtils.TextEntryForDouble("Flap Time Constant:", 160, FARControllableSurface.timeConstantFlap);
            FARControllableSurface.timeConstantSpoiler =
                GUIUtils.TextEntryForDouble("Spoiler Time Constant:", 160, FARControllableSurface.timeConstantSpoiler);


            GUILayout.EndVertical();
            GUILayout.BeginVertical();
            GUILayout.Label("Celestial Body Atmospheric Properties");

            GUILayout.BeginHorizontal();

            GUILayout.BeginVertical(boxStyle);

            GUILayout.BeginHorizontal();
            int j = 0;
            for (int i = 0; i < FlightGlobals.Bodies.Count; i++)
            {
                CelestialBody body = FlightGlobals.Bodies[i];

                if (!body.atmosphere)
                    continue;

                bool active = GUILayout.Toggle(i == atmBodyIndex,
                                               body.GetName(),
                                               buttonStyle,
                                               GUILayout.Width(150),
                                               GUILayout.Height(40));
                if (active)
                    atmBodyIndex = i;
                if ((j + 1) % 4 == 0)
                {
                    GUILayout.EndHorizontal();
                    GUILayout.BeginHorizontal();
                }

                j++;
            }

            GUILayout.EndHorizontal();

            GUILayout.EndVertical();
            GUILayout.BeginVertical(boxStyle);

            int flightGlobalsIndex = FlightGlobals.Bodies[atmBodyIndex].flightGlobalsIndex;

            BodySettings atmProperties = FARAeroData.AtmosphericConfiguration[flightGlobalsIndex];

            atmProperties.ReferenceViscosity =
                GUIUtils.TextEntryForDouble("Gas Viscosity:", 80, atmProperties.ReferenceViscosity);
            atmProperties.ReferenceTemperature =
                GUIUtils.TextEntryForDouble("Ref Temp for Viscosity:", 80, atmProperties.ReferenceTemperature);

            FARAeroData.AtmosphericConfiguration[flightGlobalsIndex] = atmProperties;

            GUILayout.EndVertical();
            GUILayout.EndHorizontal();
            GUILayout.EndVertical();
        }

        private void AeroStressTab(GUIStyle buttonStyle, GUIStyle boxStyle)
        {
            int removeIndex = -1;
            GUILayout.BeginHorizontal();
            GUILayout.BeginVertical(boxStyle);

            for (int i = 0; i < FARAeroStress.StressTemplates.Count; i++)
            {
                GUILayout.BeginHorizontal();
                bool active = GUILayout.Toggle(i == aeroStressIndex,
                                               FARAeroStress.StressTemplates[i].Name,
                                               buttonStyle,
                                               GUILayout.Width(150));
                if (GUILayout.Button("-", buttonStyle, GUILayout.Width(30), GUILayout.Height(30)))
                    removeIndex = i;
                GUILayout.EndHorizontal();
                if (active)
                    aeroStressIndex = i;
            }

            if (removeIndex >= 0)
            {
                FARAeroStress.StressTemplates.RemoveAt(removeIndex);
                if (aeroStressIndex == removeIndex && removeIndex > 0)
                    aeroStressIndex--;
            }

            if (GUILayout.Button("+", buttonStyle, GUILayout.Width(30), GUILayout.Height(30)))
            {
                var newTemplate = new FARPartStressTemplate
                {
                    XZMaxStress = 500,
                    YMaxStress = 500,
                    Name = "default",
                    IsSpecial = false,
                    Resources =
                    {
                        NumRequired = 0,
                        RejectUnlisted = false,
                        FlowMode = ResourceFlowMode.NO_FLOW
                    },
                    RequiresCrew = false,
                    FlowModeNeeded = false
                };

                FARAeroStress.StressTemplates.Add(newTemplate);
            }

            GUILayout.EndVertical();
            GUILayout.BeginVertical(boxStyle);

            FARPartStressTemplate activeTemplate = FARAeroStress.StressTemplates[aeroStressIndex];

            GUIUtils.TextEntryField("Name:", 80, ref activeTemplate.Name);

            activeTemplate.YMaxStress =
                GUIUtils.TextEntryForDouble("Axial (Y-axis) Max Stress:", 240, activeTemplate.YMaxStress);
            activeTemplate.XZMaxStress =
                GUIUtils.TextEntryForDouble("Lateral (X,Z-axis) Max Stress:", 240, activeTemplate.XZMaxStress);

            activeTemplate.RequiresCrew = GUILayout.Toggle(activeTemplate.RequiresCrew, "Requires Crew Compartment");

            string tmp = activeTemplate.Resources.NumRequired.ToString();
            GUIUtils.TextEntryField("Min Num Resources:", 80, ref tmp);
            tmp = Regex.Replace(tmp, @"[^\d]", "");
            activeTemplate.Resources.NumRequired = Convert.ToInt32(tmp);

            GUILayout.Label("Req Resources:");
            StringListUpdateGUI(activeTemplate.Resources.Resources, buttonStyle, boxStyle);

            GUILayout.Label("Exclude Resources:");
            StringListUpdateGUI(activeTemplate.Resources.Excluded, buttonStyle, boxStyle);

            activeTemplate.Resources.RejectUnlisted =
                GUILayout.Toggle(activeTemplate.Resources.RejectUnlisted, "Reject Unlisted Res");

            activeTemplate.FlowModeNeeded =
                GUILayout.Toggle(activeTemplate.FlowModeNeeded, "Requires Specific Flow Mode");
            if (activeTemplate.FlowModeNeeded)
                activeTemplate.Resources.FlowMode =
                    (ResourceFlowMode)GUILayout.SelectionGrid((int)activeTemplate.Resources.FlowMode, FlowMode_str, 1);

            activeTemplate.IsSpecial = GUILayout.Toggle(activeTemplate.IsSpecial, "Special Hardcoded Usage");

            GUILayout.EndVertical();
            GUILayout.EndHorizontal();
        }

        private static void StringListUpdateGUI(List<string> stringList, GUIStyle thisStyle, GUIStyle boxStyle)
        {
            int removeIndex = -1;
            GUILayout.BeginVertical(boxStyle);
            for (int i = 0; i < stringList.Count; i++)
            {
                string tmp = stringList[i];
                GUILayout.BeginHorizontal();
                tmp = GUILayout.TextField(tmp, GUILayout.Height(30));
                if (GUILayout.Button("-", thisStyle, GUILayout.Width(30), GUILayout.Height(30)))
                    removeIndex = i;
                GUILayout.EndHorizontal();
                if (removeIndex >= 0)
                    break;

                stringList[i] = tmp;
            }

            if (removeIndex >= 0)
                stringList.RemoveAt(removeIndex);
            if (GUILayout.Button("+", thisStyle, GUILayout.Width(30), GUILayout.Height(30)))
                stringList.Add("");

            GUILayout.EndVertical();
        }

        private void DebugAndDataTab(GUIStyle thisStyle)
        {
            GUILayout.BeginHorizontal();
            GUILayout.BeginVertical(GUILayout.Width(250));
            GUILayout.Label("Debug / Cheat Options");
            FARDebugValues.allowStructuralFailures =
                GUILayout.Toggle(FARDebugValues.allowStructuralFailures, "Allow Aero-structural Failures", thisStyle);

            GUILayout.Label("Editor GUI Graph Colors");


            Color tmpColor = FARConfig.GUIColors.ClColor;
            ChangeColor("Cl", ref tmpColor, ref cLTexture);
            FARConfig.GUIColors.ClColor = tmpColor;

            tmpColor = FARConfig.GUIColors.CdColor;
            ChangeColor("Cd", ref tmpColor, ref cDTexture);
            FARConfig.GUIColors.CdColor = tmpColor;

            tmpColor = FARConfig.GUIColors.CmColor;
            ChangeColor("Cm", ref tmpColor, ref cMTexture);
            FARConfig.GUIColors.CmColor = tmpColor;

            tmpColor = FARConfig.GUIColors.LdColor;
            ChangeColor("L_D", ref tmpColor, ref l_DTexture);
            FARConfig.GUIColors.LdColor = tmpColor;

            FARActionGroupConfiguration.DrawGUI();
            GUILayout.Label("Other Options"); // DaMichel: put it above the toolbar toggle
            FARDebugValues.aeroFailureExplosions =
                GUILayout.Toggle(FARDebugValues.aeroFailureExplosions, "Aero Failures Create Explosions", thisStyle);
            FARDebugValues.showMomentArrows =
                GUILayout.Toggle(FARDebugValues.showMomentArrows, "Show Torque Arrows in Aero Overlay", thisStyle);
            FARDebugValues.DebugTools =
                GUILayout.Toggle(FARDebugValues.DebugTools,
                                 "Show Debug and Experimental Tools (Exposure Debug, Flight Assistance)",
                                 thisStyle);
            Changelog.ChangelogState.ShowOnUpdate =
                GUILayout.Toggle(Changelog.ChangelogState.ShowOnUpdate, "Show Changes After FAR Updates", thisStyle);
            if (GUILayout.Button("What's New in " + Version.ShortString))
            {
                // this window draws over the popup's UI
                ForceCloseDebugWindow();
                Changelog.ChangelogPopup.ShowCurrent();
            }
            if (ToolbarManager.ToolbarAvailable)
            {
                bool tmp = FARDebugValues.useBlizzyToolbar;
                FARDebugValues.useBlizzyToolbar = GUILayout.Toggle(FARDebugValues.useBlizzyToolbar,
                                                                   "Use Blizzy78 Toolbar instead of Stock AppManager",
                                                                   thisStyle);

                if (tmp != FARDebugValues.useBlizzyToolbar)
                {
                    DestroyBlizzyButton();

                    if (FARDebugValues.useBlizzyToolbar)
                        CreateBlizzyButton();
                }
            }

            GUILayout.EndVertical();
            GUILayout.BeginVertical();
            FARSettingsScenarioModule.Instance.DisplaySelection();

            GUILayout.EndVertical();
            GUILayout.EndHorizontal();
        }

        private static void ChangeColor(string colorTitle, ref Color input, ref Texture2D texture)
        {
            GUILayout.BeginHorizontal();

            GUILayout.Label(colorTitle + " (r,g,b):", GUILayout.Width(80));

            bool updateTexture = false;

            GUILayout.BeginHorizontal(GUILayout.Width(100));
            float tmp = input.r;
            input.r = (float)GUIUtils.TextEntryForDouble("", 0, input.r);
            updateTexture |= !tmp.NearlyEqual(input.r);
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal(GUILayout.Width(100));
            tmp = input.g;
            input.g = (float)GUIUtils.TextEntryForDouble("", 0, input.g);
            updateTexture |= !tmp.NearlyEqual(input.g);
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal(GUILayout.Width(100));
            tmp = input.b;
            input.b = (float)GUIUtils.TextEntryForDouble("", 0, input.b);
            updateTexture |= !tmp.NearlyEqual(input.b);
            GUILayout.EndHorizontal();

            if (updateTexture)
                ReColorTexture(input, ref texture);

            Rect textRect = GUILayoutUtility.GetRect(25, 15);
            textRect.Set(textRect.x, textRect.y + 10, textRect.width, textRect.height);
            GUI.DrawTexture(textRect, texture);
            GUILayout.EndHorizontal();
        }

        private static void ReColorTexture(Color color, ref Texture2D texture)
        {
            for (int i = 0; i < texture.width; i++)
                for (int j = 0; j < texture.height; j++)
                    texture.SetPixel(i, j, color);

            texture.Apply();
        }

        public static void LoadConfigs(ConfigNode node)
        {
            config = PluginConfiguration.CreateForType<FARSettingsScenarioModule>();
            config.load();

            if (node.HasValue("allowStructuralFailures") &&
                bool.TryParse(node.GetValue("allowStructuralFailures"), out bool tmp))
                FARDebugValues.allowStructuralFailures = tmp;
            else
                FARDebugValues.allowStructuralFailures = true;

            if (node.HasValue("showMomentArrows") && bool.TryParse(node.GetValue("showMomentArrows"), out tmp))
                FARDebugValues.showMomentArrows = tmp;
            else
                FARDebugValues.showMomentArrows = false;

            if (node.HasValue("useBlizzyToolbar") && bool.TryParse(node.GetValue("useBlizzyToolbar"), out tmp))
                FARDebugValues.useBlizzyToolbar = tmp;
            else
                FARDebugValues.useBlizzyToolbar = false;

            if (node.HasValue("aeroFailureExplosions") &&
                bool.TryParse(node.GetValue("aeroFailureExplosions"), out tmp))
                FARDebugValues.aeroFailureExplosions = tmp;
            else
                FARDebugValues.aeroFailureExplosions = true;

            FARDebugValues.wholeWingAspectRatio = ReadBool(node, "wholeWingAspectRatio", true);
            FARDebugValues.newtonianBodyCrossflow = ReadBool(node, "newtonianBodyCrossflow", true);
            FARDebugValues.datcomAerodynamicCenter = ReadBool(node, "datcomAerodynamicCenter", true);
            FARDebugValues.wingDownwash = ReadBool(node, "wingDownwash", true);
            FARDebugValues.slenderBodyLift = ReadBool(node, "slenderBodyLift", true);
            FARDebugValues.newtonianDetachedWing = ReadBool(node, "newtonianDetachedWing", true);
            FARDebugValues.subsonicBaseDrag = ReadBool(node, "subsonicBaseDrag", true);
            FARDebugValues.supersonicPlateDrag = ReadBool(node, "supersonicPlateDrag", true);
            FARDebugValues.crossflowFiniteLength = ReadBool(node, "crossflowFiniteLength", true);
            FARDebugValues.rocketBellPlume = ReadBool(node, "rocketBellPlume", true);
            FARDebugValues.crossflowFaceNormal = ReadBool(node, "crossflowFaceNormal", true);
            FARDebugValues.airBreathingFlow = ReadBool(node, "airBreathingFlow", true);
            FARDebugValues.wettedFriction = ReadBool(node, "wettedFriction", true);
            FARDebugValues.bodySonicPressure = ReadBool(node, "bodySonicPressure", true);
            FARDebugValues.transonicRise = ReadBool(node, "transonicRise", true);
            FARDebugValues.wingWaveDrag = ReadBool(node, "wingWaveDrag", true);
            FARDebugValues.supersonicWingLift = ReadBool(node, "supersonicWingLift", true);
            FARDebugValues.modelFixes = ReadBool(node, "modelFixes", true);
            FARDebugValues.combinedChordCenter = ReadBool(node, "combinedChordCenter", false);
            FARDebugValues.supersonicBodyStrip = ReadBool(node, "supersonicBodyStrip", false);
            FARDebugValues.supersonicWingBody = ReadBool(node, "supersonicWingBody", true);
            FARDebugValues.supersonicBodyLift = ReadBool(node, "supersonicBodyLift", true);
            FARDebugValues.planformEdge = ReadBool(node, "planformEdge", true);
            FARDebugValues.flatBodyWing = ReadBool(node, "flatBodyWing", true);
            FARDebugValues.rigidVoxelPose = ReadBool(node, "rigidVoxelPose", false);
            FARDebugValues.intakeBodyLift = ReadBool(node, "intakeBodyLift", false);
            FARDebugValues.supersonicWakeDownwash = ReadBool(node, "supersonicWakeDownwash", false);
            FARDebugValues.bodySectionAxes = ReadBool(node, "bodySectionAxes", false);
            FARDebugValues.supersonicDragSlopes = ReadBool(node, "supersonicDragSlopes", false);
            FARDebugValues.schlichtingFriction = ReadBool(node, "schlichtingFriction", false);
            FARDebugValues.supersonicBases = ReadBool(node, "supersonicBases", false);
            FARDebugValues.nearFieldCp = ReadBool(node, "nearFieldCp", false);
            FARDebugValues.localInclination = ReadBool(node, "localInclination", false);

            if (node.HasValue("linearFlapLift") && bool.TryParse(node.GetValue("linearFlapLift"), out tmp))
                FARDebugValues.linearFlapLift = tmp;
            else
                FARDebugValues.linearFlapLift = true;

            FARDebugValues.LoadRecommended(ReadBool(node, "recommendedOptions", true));

            if (node.HasValue("debugTools") && bool.TryParse(node.GetValue("debugTools"), out tmp))
                FARDebugValues.DebugTools = tmp;
            else
                FARDebugValues.DebugTools = false;

            FARAeroUtil.LoadAeroDataFromConfig();
            FARActionGroupConfiguration.LoadConfiguration();

            hasScenarioChanged = true;
        }

        /// <summary> Update GUI after a new scenario was loaded. </summary>
        private void OnScenarioChanged()
        {
            ReColorTexture(FARConfig.GUIColors.ClColor, ref cLTexture);
            ReColorTexture(FARConfig.GUIColors.CdColor, ref cDTexture);
            ReColorTexture(FARConfig.GUIColors.CmColor, ref cMTexture);
            ReColorTexture(FARConfig.GUIColors.LdColor, ref l_DTexture);
        }

        // a saved setting, or its default when it isn't there
        private static bool ReadBool(ConfigNode node, string key, bool fallback)
        {
            return node.HasValue(key) && bool.TryParse(node.GetValue(key), out bool value) ? value : fallback;
        }

        public static void SaveConfigs(ConfigNode node)
        {
            node.AddValue("allowStructuralFailures", FARDebugValues.allowStructuralFailures);
            node.AddValue("showMomentArrows", FARDebugValues.showMomentArrows);
            node.AddValue("useBlizzyToolbar", FARDebugValues.useBlizzyToolbar & ToolbarManager.ToolbarAvailable);
            node.AddValue("aeroFailureExplosions", FARDebugValues.aeroFailureExplosions);
            node.AddValue("wholeWingAspectRatio", FARDebugValues.Chosen(nameof(FARDebugValues.wholeWingAspectRatio)));
            node.AddValue("newtonianBodyCrossflow", FARDebugValues.Chosen(nameof(FARDebugValues.newtonianBodyCrossflow)));
            node.AddValue("datcomAerodynamicCenter", FARDebugValues.Chosen(nameof(FARDebugValues.datcomAerodynamicCenter)));
            node.AddValue("wingDownwash", FARDebugValues.Chosen(nameof(FARDebugValues.wingDownwash)));
            node.AddValue("combinedChordCenter", FARDebugValues.combinedChordCenter);
            node.AddValue("slenderBodyLift", FARDebugValues.Chosen(nameof(FARDebugValues.slenderBodyLift)));
            node.AddValue("supersonicBodyStrip", FARDebugValues.supersonicBodyStrip);
            node.AddValue("supersonicWingBody", FARDebugValues.Chosen(nameof(FARDebugValues.supersonicWingBody)));
            node.AddValue("supersonicBodyLift", FARDebugValues.Chosen(nameof(FARDebugValues.supersonicBodyLift)));
            node.AddValue("planformEdge", FARDebugValues.Chosen(nameof(FARDebugValues.planformEdge)));
            node.AddValue("flatBodyWing", FARDebugValues.Chosen(nameof(FARDebugValues.flatBodyWing)));
            node.AddValue("rigidVoxelPose", FARDebugValues.rigidVoxelPose);
            node.AddValue("intakeBodyLift", FARDebugValues.intakeBodyLift);
            node.AddValue("supersonicWakeDownwash", FARDebugValues.supersonicWakeDownwash);
            node.AddValue("bodySectionAxes", FARDebugValues.bodySectionAxes);
            node.AddValue("supersonicDragSlopes", FARDebugValues.supersonicDragSlopes);
            node.AddValue("newtonianDetachedWing", FARDebugValues.Chosen(nameof(FARDebugValues.newtonianDetachedWing)));
            node.AddValue("subsonicBaseDrag", FARDebugValues.Chosen(nameof(FARDebugValues.subsonicBaseDrag)));
            node.AddValue("supersonicPlateDrag", FARDebugValues.Chosen(nameof(FARDebugValues.supersonicPlateDrag)));
            node.AddValue("crossflowFiniteLength", FARDebugValues.Chosen(nameof(FARDebugValues.crossflowFiniteLength)));
            node.AddValue("rocketBellPlume", FARDebugValues.Chosen(nameof(FARDebugValues.rocketBellPlume)));
            node.AddValue("crossflowFaceNormal", FARDebugValues.Chosen(nameof(FARDebugValues.crossflowFaceNormal)));
            node.AddValue("schlichtingFriction", FARDebugValues.schlichtingFriction);
            node.AddValue("supersonicBases", FARDebugValues.supersonicBases);
            node.AddValue("nearFieldCp", FARDebugValues.nearFieldCp);
            node.AddValue("localInclination", FARDebugValues.localInclination);
            node.AddValue("airBreathingFlow", FARDebugValues.Chosen(nameof(FARDebugValues.airBreathingFlow)));
            node.AddValue("wettedFriction", FARDebugValues.Chosen(nameof(FARDebugValues.wettedFriction)));
            node.AddValue("bodySonicPressure", FARDebugValues.Chosen(nameof(FARDebugValues.bodySonicPressure)));
            node.AddValue("transonicRise", FARDebugValues.Chosen(nameof(FARDebugValues.transonicRise)));
            node.AddValue("wingWaveDrag", FARDebugValues.Chosen(nameof(FARDebugValues.wingWaveDrag)));
            node.AddValue("supersonicWingLift", FARDebugValues.Chosen(nameof(FARDebugValues.supersonicWingLift)));
            node.AddValue("modelFixes", FARDebugValues.Chosen(nameof(FARDebugValues.modelFixes)));
            node.AddValue("linearFlapLift", FARDebugValues.Chosen(nameof(FARDebugValues.linearFlapLift)));
            node.AddValue("recommendedOptions", FARDebugValues.RecommendedOn);
            node.AddValue("debugTools", FARDebugValues.DebugTools);

            FARActionGroupConfiguration.SaveConfiguration();
            // save in off thread so that it doesn't delay scene changes
            MainThread.StartCoroutine(ConfigAdapter.SaveAll);
            config.save();
        }

        private void OnDestroy()
        {
            GameEvents.onGameSceneSwitchRequested.Remove(OnSceneChange);

            DestroyBlizzyButton();
        }

        // ReSharper disable once UnusedMember.Local -> AtmComposition
        private enum MenuTab
        {
            DebugAndData,
            AeroStress,
            AtmComposition
        }
    }

    public static class FARDebugValues
    {
        //Right-click menu options
        public static bool allowStructuralFailures = true;
        public static bool showMomentArrows;

        public static bool useBlizzyToolbar;
        public static bool aeroFailureExplosions = true;

        // the aspect ratio of the whole wing a panel is part of (and that wing's sweep, its leading edge's supersonic, the
        // lift of the body between its roots, and the sections' supersonic wave drag past a supersonic leading edge); off:
        // each panel's own and the apex-cone share of the wave drag, as before. Set in the model options window
        public static bool wholeWingAspectRatio = true;

        // the body model's viscous crossflow from the body's own outline (the parts that are not wings), its Newtonian width
        // on the face the crossflow meets (VoxelCrossSection.newtonWidthXLo...); off: from the section's equivalent diameter
        // and its flatness factor, the wings' voxels in it, as before. Set in the model options window; on by default (recommended)
        public static bool newtonianBodyCrossflow = true;

        // a wing panel's aerodynamic centre from DATCOM's wing-alone charts (WingAerodynamicCenter) for the whole wing's
        // planform at the Mach, and the lift of the body strip between a wing's roots its panels carry at the strip's own
        // centre; off: a quarter of its chord subsonic, 40 % supersonic, forward through Mach 0.85-1, as before.
        // Set in the model options window; on by default (recommended)
        public static bool datcomAerodynamicCenter = true;

        // a tail's angle of attack less the downwash of the wing ahead of it, DATCOM's gradient (WingDownwash) times the
        // wing's angle of attack (FARWingInteraction.DownwashAngle; needs wholeWingAspectRatio, whose wing groups it finds
        // the wing from); off: every panel meets the free stream, as before. Set in the model options window; on by default (recommended)
        public static bool wingDownwash = true;

        // the wing panels in line along the flow (a wing and the control surface on its trailing edge) lift as one section:
        // the angle of attack's lift at the centre of their chords together (FARWingAerodynamicModel.CalculateAerodynamicCenter),
        // the deflection's where the flap effect puts it; off: each panel's at the centre of its own chord, as before. Set
        // in the model options window; off by default (experimental)
        public static bool combinedChordCenter;

        // the body's potential-flow normal force by slender-body theory: from its own cross-section (the wings' taken
        // out), uncapped, and negative where it narrows - the nose's lift and the afterbody's download a couple, the
        // body's destabilizing (Munk) moment (FARAeroSection.slenderBodyNormalForce); off: the whole cross-section's,
        // each section's change capped, nothing where it narrows, as before. Set in the model options window; on by default (recommended)
        public static bool slenderBodyLift = true;

        // the panels of a wing on a bare body carry the body strip's lift between its roots supersonic too (the supersonic
        // lift times WingGroup.BodyLiftFactor, as the subsonic lift slope is): off, the strip's lift fades out through Mach
        // 0.8-1.4 and is gone past it, as before. Set in the model options window; off by default (experimental)
        public static bool supersonicBodyStrip;

        // supersonic, the panels of a wing on a body lift as linear theory's whole wing (its leading edge and tips) times
        // the wing-body interference: the wing's lift in the body's upwash (slender-body K_W(B)) and the lift it carries onto
        // the body (K_B(W), no more than slender-body theory's, nor than the planar field between the root's Mach lines over
        // the body behind it gives), faded out as the crossflow turns supersonic. Supersedes supersonicBodyStrip. Off: FAR's
        // leading-edge factor, as before. Set in the model options window; on by default (recommended: the X-15's
        // supersonic trimmed lift x0.70 -> x0.92, the F-104's x0.68 -> x1.02)
        public static bool supersonicWingBody = true;

        // supersonic, the body behind its nose lifts on (a cylinder carries what slender-body theory gives it none of) and
        // a closing afterbody takes less of slender theory's download (VehicleAerodynamics.SupersonicBodyLoads), with
        // slenderBodyLift. Off: slender-body theory at any Mach. Set in the model options window; on by default (recommended,
        // with supersonicWingBody: its nose lift offsets the stability the carry-over adds aft)
        public static bool supersonicBodyLift = true;

        // the body's slender-body lift on its outside: the area its intakes and ducts take off for the drag put back (an
        // intake turns its captured stream with the body; VehicleAerodynamics.BodyLiftArea). Off: on the ducted area, as
        // before. Set in the model options window; off by default (experimental)
        public static bool intakeBodyLift;

        // supersonic, a wing's leading edge for its lift is the lifting planform's: a flat body running on ahead of its
        // root (a chine or strake) carries the edge forward to its start, the YF-12A's 57 deg wing edge 71 deg with its
        // chines (FARWingInteraction.PlanformEdgeTan), faded in as the wing's own edge turns supersonic. Off: the wing's
        // own edge, as before. Set in the model options window; on by default (recommended: the SR-71A's CNalpha
        // x0.86-1.14 and its Cmalpha the flight's from Mach 1.8; no other craft in the suite has a flat body ahead of its wing)
        public static bool planformEdge = true;

        // no supersonic wing-body interference (K_W(B), K_B(W): slender-body theory's for a wing beside a round body) for a
        // wing whose root sits on a flat body, FlatBodyRatio (2) times as broad across the span as deep along its root chord
        // (FARWingInteraction.RootBodyFlatness: the XB-70A's duct box under its wing, the YF-12A's chines): wing and body lift
        // as one planform. Off: the factors on any body, as before. Set in the model options window; on by default
        // (recommended, with planformEdge)
        public static bool flatBodyWing = true;

        // in flight, voxelize each part at its as-built place on the root part (orgPos, orgRot) rather than where the
        // joints have flexed it to (GeometryMesh.meshLocalToVesselAsBuilt): a craft on its gear or under load gave a
        // slightly different voxel model each time (the SR-71A's canted fins flexed 1.0-1.3 deg on the runway, its body
        // fineness 12.10 or 12.16, Cmalpha 10 % apart). Off: the live transforms, as before. Off by default (experimental)
        public static bool rigidVoxelPose;

        // a supersonic tail's downwash no less than the wing's trailing vortex pair gives at its height and span stations
        // (WingDownwash.SupersonicGradient): DATCOM's linear-theory charts give a tail high above a wing with subsonic edges
        // almost none (the F-104's T-tail 0.02 at Mach 1.8; its tunnel model's wing took about 0.45 off the tail's
        // slope at Mach 2.01, NACA RM L56H06). Off: the charts alone, as before. Set in the model options window; off by
        // default (experimental)
        public static bool supersonicWakeDownwash;

        // each body section's axis along the line of its neighbours' body centroids (VoxelCrossSection.bodyCentroid: the
        // parts that are not wings), the vessel's axis where a neighbour has no body: the line of all the voxels' centroids
        // put a fin's area in, so the F-104's tail sections sat 10 deg nose-down (the cap), and a load on one along its
        // crossflow had an axial part at alpha 0 (drag where the area grows, thrust where it shrinks). Off: all the
        // voxels' centroids, as before. Set in the model options window; off by default (experimental)
        public static bool bodySectionAxes;

        // the body's supersonic pressure (wave) drag curve (VehicleAerodynamics, its Mach 2, 5 and 10 points) with slopes
        // of the 1/sqrt(M^2 - 1) blend from its sonic to its hypersonic value: the forward curve's had the wrong sign
        // wherever both were drag (|sonic| - |hypersonic| for sonic - hypersonic), so the cubics between Mach 2 and 5 rose
        // past Mach 2's drag (the orbiter's CD at Mach 3 and 15 deg 1.45 x flight). Off: as before. Set in the model
        // options window; off by default (experimental)
        public static bool supersonicDragSlopes;

        // a hypersonic wing panel's lower surface takes modified Newtonian pressures past the detachment of its leading
        // edge's shock (FARWingAerodynamicModel.DetachedLeadingEdgeShare: the orbiter's wings at 40 deg), and the Mach
        // behind an attached shock is the oblique shock's (FARAeroUtil.ObliqueShockDownstreamMach); off: the
        // two-dimensional wedge's oblique shock at any angle, its downstream Mach FAR's own, as before. Set in the model
        // options window; on by default (recommended)
        public static bool newtonianDetachedWing = true;

        // a blunt base (the body's last section, less the jets' plumes filling it and the exits of rockets firing in it)
        // drags below Mach 1 too, its suction from the
        // forebody's boundary layer (VehicleAerodynamics.SubsonicBaseDragArea), faded out from the critical Mach to Mach 1
        // where the sonic pressure curve holds the base; off: a base drags only from Mach 1, as before. Set in the model
        // options window; on by default (recommended)
        public static bool subsonicBaseDrag = true;

        // supersonic, a wing panel's drag due to lift is its normal force tilted back (Cl tan a, no suction) behind a
        // supersonic leading edge, and the stalled plate's drag floor holds only in subsonic or stalled flow
        // (FARWingAerodynamicModel.DragDueToLift); off: linear theory's at any edge and the floor at any Mach, as before.
        // Set in the model options window; on by default (recommended)
        public static bool supersonicPlateDrag = true;

        // a body's viscous crossflow normal force takes Allen and Perkins' finite-length factor eta for its fineness while
        // the crossflow is subsonic, 1 once supersonic (FARAeroSection.CrossflowEtaForFineness); off: the infinite
        // cylinder's crossflow drag, as before. Set in the model options window; on by default (recommended)
        public static bool crossflowFiniteLength = true;

        // with newtonianBodyCrossflow, a face's flat share of the crossflow normal force (the flat plate's, by how flat it
        // is: FARAeroSection.CrossflowOnFace) pushes along the face's normal, its round share (the cylinder's) along the
        // crossflow (FARAeroSection.CalculateAeroForces): a flat belly met from below in sideslip pushes straight up, its
        // side force second order in the sideslip; off: all of it along the crossflow, as before. Set in the model options
        // window; on by default (recommended)
        public static bool crossflowFaceNormal = true;

        // on: a rocket engine's nozzle, from its throat to its exit, is taken full to its outline in the cross-sections
        // (VehicleAerodynamics.AddRocketBells): the exhaust fills it, and a bell modelled as a thin shell (RO's F-1) no
        // longer leaves the area closing to its shell at the base, nor its exit as small as the shell for the base its
        // plume fills; off: the bell's area as voxelized. Set in the model options window; on by default (recommended)
        public static bool rocketBellPlume = true;

        // turbulent skin friction by the Prandtl-Schlichting law (FARAeroUtil.TurbulentCf); off: Prandtl's 1/5-power law,
        // as before, low past a Reynolds number of 10^7. Set in the model options window; off by default (experimental)
        public static bool schlichtingFriction;

        // a blunt base's closure held open in the forward pressure curves (its wake and the plumes fill it: no wave or
        // sonic base drag on it), the base dragging by its own supersonic pressure, less the running rockets' plumes
        // (VehicleAerodynamics.BaseHoldFloor, FARAeroSection.SupersonicBaseDrag); off: the closure charged as a
        // boattail, as before. Set in the model options window; off by default (experimental)
        public static bool supersonicBases;

        // each section's sonic pressure from slender-body theory's near field (VehicleAerodynamics.CalculateCpNearField);
        // off: the far-field (Whitham F-function) pressure at the body, as before, about half the area rule's wave drag
        // on a forebody. Set in the model options window; off by default (experimental)
        public static bool nearFieldCp;

        // on: past Mach 1 each part's steep forward faces (their slope from the voxels' exposed faces, weighed in from 10 to
        // 20 deg) take a cone's surface pressure at that slope (Taylor-Maccoll, then towards the stagnation pressure past
        // the shock's detachment) in place of the smoothed body's share of their sections' pressure drag
        // (VehicleAerodynamics.LocalInclination); off: the smoothed body's pressure everywhere. Set in the model options
        // window; off by default (experimental)
        public static bool localInclination;

        // on: intakes take AJE's capture area off the cross-section (IntakeCrossSectionAdjuster.CaptureArea) and the jets'
        // exhaust plumes fill the area behind their nozzles and past the vessel's ends (VehicleAerodynamics.AddExhaustPlumes);
        // off: the stock module's area and no plumes. Set in the model options window; on by default (recommended)
        public static bool airBreathingFlow = true;

        // on: the body's friction on each section's wetted surface (its voxel faces over the part's staircase factor, the
        // wings' left to the wing model, not divided by the section count), the wings' on their exposed faces
        // (FARWingAerodynamicModel.WettedFraction) by their thickness's form factor, and the turbulent friction's
        // compressibility factor (FARAeroUtil.TurbulentCompressibilityFactor); off: as before. Set in the model options window; on by default (recommended)
        public static bool wettedFriction = true;

        // on: the body's sonic pressure term (cP times the area's change) with the pressure curves' sign, without
        // AdjustCpForNonlinearEffects, and the low fineness model's share 1 / (1 + fineness / 2); off: as before. Set in the model options window; on by default (recommended)
        public static bool bodySonicPressure = true;

        // on: the body's critical Mach from its fineness ratio alone and its drag's rise to Mach 1 as s^4 (5 - 4 s)
        // (VehicleAerodynamics.TransonicRise); off: lowered for an uneven area distribution, a smoothstep. Set in the model options window; on by default (recommended)
        public static bool transonicRise = true;

        // on: a wing panel's transonic drag divergence (Korn's equation on its mesh's thickness ratio) and supersonic
        // wave drag past a supersonic leading edge (FARWingAerodynamicModel.TransonicWaveDrag, SupersonicWaveDrag); off:
        // DATCOM's compressibility increment (CdCompressibilityZeroLiftIncrement). Set in the model options window; on by default (recommended)
        public static bool wingWaveDrag = true;

        // on: supersonic and transonic wing lift from the whole wing's leading-edge sweep, the transonic normal force no
        // less than linear theory's, drag due to lift no more than Cl tan(AoA), the plate floor on the crossflow Mach
        // (Newtonian past crossflow Mach 1); off: as before. Set in the model options window; on by default (recommended)
        public static bool supersonicWingLift = true;

        // on: bug fixes: the intakes' and engines' axes normalized (the matrices carry a part's scale), a reverse-tapered
        // panel's Oswald efficiency (taper inverted), the shock angle's clamp kept (ShockWaveCalculation), the whole
        // wing's end chords measured 1 % in from its ends and its mirror wing not taken as a panel between its roots;
        // off: as before. Set in the model options window; on by default (recommended)
        public static bool modelFixes = true;

        // a control surface hinged behind a wing: its section's added lift in proportion to its deflection (FARWingInteraction
        // ClIncrementFromRear times cos AoA); off: times sin AoA, as before. Set in the model options window
        public static bool linearFlapLift = true;

        private static bool debugTools;

        /// <summary>
        ///     FAR's debug and experimental tools shown: the flight window's debug window (the exposure renders) and its
        ///     flight assistance (wing leveler, dampers, AoA limiter, dynamic pressure scaling: they act only while shown),
        ///     and any test tools that look for it (the KspTests' put-on-water button). Off by default. Set in the debug
        ///     options window
        /// </summary>
        public static bool DebugTools
        {
            get { return debugTools; }
            set
            {
                if (debugTools == value)
                    return;
                debugTools = value;
                DebugToolsChanged?.Invoke();
            }
        }

        /// <summary>DebugTools was switched</summary>
        public static event Action DebugToolsChanged;

        /// <summary>
        ///     Every wing's neighbours found again (the editor's craft, the loaded vessels'): an option that changes how
        ///     they are found was changed
        /// </summary>
        public static void UpdateWingInteractions()
        {
            var parts = new List<Part>();
            if (HighLogic.LoadedSceneIsEditor && EditorLogic.fetch != null && EditorLogic.fetch.ship != null)
                parts.AddRange(EditorLogic.fetch.ship.parts);
            if (HighLogic.LoadedSceneIsFlight && FlightGlobals.Vessels != null)
                foreach (Vessel v in FlightGlobals.Vessels)
                    if (v != null && v.loaded)
                        parts.AddRange(v.parts);
            foreach (Part p in parts)
                if (p != null)
                    foreach (PartModule m in p.Modules)
                        if (m is ferram4.FARWingAerodynamicModel w)
                            w.UpdateThisWingInteractions();
        }

        /// <summary>
        ///     The model options window's Recommended group, by field name: every model option on by default. With the
        ///     group off the model is released FAR's with its whole-wing aspect ratio off
        /// </summary>
        public static readonly string[] RecommendedOptions =
        {
            nameof(wholeWingAspectRatio),
            nameof(newtonianBodyCrossflow),
            nameof(datcomAerodynamicCenter),
            nameof(wingDownwash),
            nameof(slenderBodyLift),
            nameof(newtonianDetachedWing),
            nameof(subsonicBaseDrag),
            nameof(supersonicPlateDrag),
            nameof(crossflowFiniteLength),
            nameof(rocketBellPlume),
            nameof(crossflowFaceNormal),
            nameof(airBreathingFlow),
            nameof(wettedFriction),
            nameof(bodySonicPressure),
            nameof(transonicRise),
            nameof(wingWaveDrag),
            nameof(supersonicWingLift),
            nameof(modelFixes),
            nameof(supersonicWingBody),
            nameof(supersonicBodyLift),
            nameof(planformEdge),
            nameof(flatBodyWing),
            nameof(linearFlapLift)
        };

        private static System.Reflection.FieldInfo[] recommendedFields;

        // the group's options as set, kept while the group is off (null while it is on)
        private static bool[] recommendedChoices;

        private static System.Reflection.FieldInfo[] RecommendedFields =>
            recommendedFields ??= Array.ConvertAll(RecommendedOptions, n => typeof(FARDebugValues).GetField(n));

        /// <summary>
        ///     The Recommended group on: each of its options as set. Off: all of them off (the old model), each one's
        ///     setting kept for when the group is turned on again. Saved as recommendedOptions, the options' own settings
        ///     beside it whatever it is
        /// </summary>
        public static bool RecommendedOn => recommendedChoices == null;

        /// <summary>The Recommended group turned on or off, and everything that depends on its options told</summary>
        public static void SetRecommended(bool on)
        {
            if (on == RecommendedOn)
                return;
            ApplyRecommended(on);
            FARWingInteraction.InvalidateWingGroups();
            UpdateWingInteractions();
            OnModelChanged();
        }

        /// <summary>The options just loaded are their settings; the group's switch, saved beside them, applied</summary>
        public static void LoadRecommended(bool on)
        {
            recommendedChoices = null;
            if (!on)
                ApplyRecommended(false);
        }

        private static void ApplyRecommended(bool on)
        {
            System.Reflection.FieldInfo[] fields = RecommendedFields;
            if (on)
            {
                for (int i = 0; i < fields.Length; i++)
                    fields[i].SetValue(null, recommendedChoices[i]);
                recommendedChoices = null;
                return;
            }

            recommendedChoices = new bool[fields.Length];
            for (int i = 0; i < fields.Length; i++)
            {
                recommendedChoices[i] = (bool)fields[i].GetValue(null);
                fields[i].SetValue(null, false);
            }
        }

        /// <summary>
        ///     An option's own setting: its value, or for one of the Recommended group while the group is off, the setting
        ///     kept for it
        /// </summary>
        public static bool Chosen(string option)
        {
            int i = Array.IndexOf(RecommendedOptions, option);
            System.Reflection.FieldInfo field = i >= 0 ? RecommendedFields[i] : typeof(FARDebugValues).GetField(option);
            return i >= 0 && !RecommendedOn ? recommendedChoices[i] : (bool)field.GetValue(null);
        }

        /// <summary>A model option changed: the editor's analyses go stale</summary>
        public static event Action ModelChanged;

        public static void OnModelChanged()
        {
            ModelChanged?.Invoke();
        }
    }
}
