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
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using ferram4;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.DesignConcerns;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using FerramAerospaceResearch.FARPartGeometry;
using FerramAerospaceResearch.FARThreading;
using FerramAerospaceResearch.Resources;
using KSP.Localization;
using KSP.UI.Screens;
using KSPCommunityFixes;
using ModuleWheels;
using PreFlightTests;
using UnityEngine;
using Debug = UnityEngine.Debug;

namespace FerramAerospaceResearch.FARGUI.FAREditorGUI
{
    [KSPAddon(KSPAddon.Startup.EditorAny, false)]
    public class EditorGUI : MonoBehaviour
    {
        private static bool showGUI;

        private static IButton blizzyEditorGUIButton;

        // ReSharper disable once ConvertToConstant.Local
        private readonly bool useKSPSkin = true; // currently cannot be changed from outside
        private readonly List<GeometryPartModule> _currentGeometryModules = new List<GeometryPartModule>();
        private readonly List<FARWingAerodynamicModel> _wingAerodynamicModel = new List<FARWingAerodynamicModel>();
        private readonly Stopwatch voxelWatch = new Stopwatch();

        private readonly List<IDesignConcern> _customDesignConcerns = new List<IDesignConcern>();

        private int _updateRateLimiter;
        public bool VoxelizationUpdateQueued { get; private set; } = true;
        private Rect guiRect;

        private VehicleAerodynamics _vehicleAero;

        private int prevPartCount;
        private bool partMovement;

        private EditorSimManager _simManager;

        private InstantConditionSim _instantSim;
        private EditorAreaRulingOverlay _areaRulingOverlay;
        private StaticAnalysisGraphGUI _editorGraph;
        private StabilityDerivGUI _stabDeriv;
        private StabilityDerivSimulationGUI _stabDerivLinSim;
        private ComponentsGUI _components;
        // whether the Components tab was shown (its tints on the parts) when last drawn
        private bool componentsShown;
        // the window to fit itself to the Components tab at the next layout (it was shown, or its table toggled)
        private bool fitWindow;
        private HeatmapsGUI _heatmaps;
        private EngineDeckGUI _engineDeck;
        private CoefficientExportGUI _coefficientExport;

        private MethodInfo editorReportUpdate;

        private bool gearToggle;
        // Velocity/AoA arrow, toggled by the Show/Hide button. The button and the arrow are both absent
        // on the Heatmaps tab, which has no use for the arrow; elsewhere it defaults on.
        private bool showAoAArrow = true;

        private ArrowPointer velocityArrow;
        private Transform arrowTransform;

        private GUIDropDown<FAREditorMode> modeDropdown;
        private FAREditorMode currentMode = FAREditorMode.STATIC;
        public static EditorGUI Instance { get; private set; }

        /// <summary>
        ///     The craft voxelized with its landing gear up: a retractable gear part (IsRetractableGear) left out of the
        ///     voxel model, folded away into the body as it flies, for the heatmaps' sweeps (HeatmapsGUI). Main thread.
        /// </summary>
        internal static bool GearUp;

        /// <summary>Whether the voxel model the editor's aero data was last built from has the gear up.</summary>
        internal bool VoxelGearUp { get; private set; }

        // the gear of the voxelization running, recorded once it has started (TryVoxelUpdate)
        private bool _voxelizingGearUp;

        /// <summary>
        ///     Counts the voxelizations started, and the one the editor's aero data was last built from: a request (as
        ///     the heatmaps' gear switch) knows its own voxelization by the count when it is done
        /// </summary>
        internal int VoxelizationsStarted { get; private set; }

        internal int VoxelizationCompleted { get; private set; }

        // a voxelization running, or done and its aero data not yet built
        internal bool VoxelizationInFlight => _vehicleAero != null && (_vehicleAero.Voxelizing || _vehicleAero.CalculationCompleted);

        /// <summary>A voxelization running (its result not yet in the aero data).</summary>
        internal bool Voxelizing => _vehicleAero.Voxelizing;

        private int _voxelizingNumber;

        /// <summary>
        ///     A landing gear that retracts: a wheel with stock's deployment module or a mod's deploying or retracting
        ///     gear module (Kerbal Foundries' adjustable gear). Fixed gear stays down.
        /// </summary>
        internal static bool IsRetractableGear(Part p)
        {
            bool wheel = false, retracts = false;
            foreach (PartModule m in p.Modules)
            {
                string n = m.moduleName;
                if (n == "ModuleWheelBase" || n == "KSPWheelBase")
                    wheel = true;
                if (n == "ModuleWheelDeployment" || n == "KSPWheelAdjustableGear" || n == "KSPWheelDeployment" ||
                    n.Contains("Retract"))
                    retracts = true;
            }

            return wheel && retracts;
        }

        public static Rect GUIRect
        {
            get { return Instance.guiRect; }
        }

        private void Start()
        {
            if (Instance == null)
            {
                Instance = this;
            }
            else
            {
                Destroy(this);
                return;
            }

            showGUI = false;
            if (FARDebugAndSettings.FARDebugButtonStock)
                FARDebugAndSettings.FARDebugButtonStock.SetFalse(false);

            _vehicleAero = new VehicleAerodynamics();

            // ReSharper disable PossibleLossOfFraction
            guiRect = new Rect(Screen.width / 4, Screen.height / 6, 10, 10);
            // ReSharper restore PossibleLossOfFraction

            _instantSim = new InstantConditionSim();
            var flapSettingDropDown =
                new GUIDropDown<int>(new[]
                                     {
                                         Localizer.Format("FARFlapSetting0"),
                                         Localizer.Format("FARFlapSetting1"),
                                         Localizer.Format("FARFlapSetting2"),
                                         Localizer.Format("FARFlapSetting3")
                                     },
                                     new[] {0, 1, 2, 3});
            GUIDropDown<CelestialBody> celestialBodyDropdown = CreateBodyDropdown();

            // The Engine Deck tab is useless without SolverEngines/AJE (its thrust sampling has nothing
            // to talk to), so drop it from the tab list on installs that don't have them. The Heatmaps
            // tab stays — it falls back to an engine-independent stability-only sweep there.
            Simulation.SolverEnginesInterop.Initialize();
            bool hasEngineDeck = Simulation.SolverEnginesInterop.Available;

            var modeLabels = new List<string>
            {
                Localizer.Format("FAREditorModeStatic"),
                Localizer.Format("FAREditorModeDataStab"),
                Localizer.Format("FAREditorModeDerivSim"),
                Localizer.Format("FAREditorModeHeatmaps")
            };
            var modeValues = new List<FAREditorMode>
            {
                FAREditorMode.STATIC,
                FAREditorMode.STABILITY,
                FAREditorMode.SIMULATION,
                FAREditorMode.HEATMAPS
            };
            if (hasEngineDeck)
            {
                modeLabels.Add(Localizer.Format("FAREditorModeEngineDeck"));
                modeValues.Add(FAREditorMode.ENGINE_DECK);
            }

            modeLabels.Add(Localizer.Format("FAREditorModeTrans"));
            modeValues.Add(FAREditorMode.AREA_RULING);
            modeLabels.Add(Localizer.Format("FAREditorModeComponents"));
            modeValues.Add(FAREditorMode.COMPONENTS);
            modeLabels.Add(Localizer.Format("FAREditorModeExport"));
            modeValues.Add(FAREditorMode.EXPORT);

            modeDropdown = new GUIDropDown<FAREditorMode>(modeLabels.ToArray(), modeValues.ToArray());

            _simManager = new EditorSimManager(_instantSim);

            _editorGraph = new StaticAnalysisGraphGUI(_simManager, flapSettingDropDown, celestialBodyDropdown);
            _stabDeriv = new StabilityDerivGUI(_simManager, flapSettingDropDown, celestialBodyDropdown);
            _stabDerivLinSim = new StabilityDerivSimulationGUI(_simManager);
            _components = new ComponentsGUI(_simManager, flapSettingDropDown, celestialBodyDropdown, ShowVoxels);
            _heatmaps = new HeatmapsGUI(_simManager, flapSettingDropDown, celestialBodyDropdown);
            _engineDeck = new EngineDeckGUI(celestialBodyDropdown);
            _coefficientExport = new CoefficientExportGUI(_simManager, flapSettingDropDown, celestialBodyDropdown);

            Color crossSection = FARConfig.GUIColors.LdColor;
            crossSection.a = 0.8f;

            Color crossSectionDeriv = FARConfig.GUIColors.CmColor;
            crossSectionDeriv.a = 0.8f;

            _areaRulingOverlay =
                EditorAreaRulingOverlay.CreateNewAreaRulingOverlay(new Color(0.05f, 0.05f, 0.05f, 0.7f),
                                                                   crossSection,
                                                                   crossSectionDeriv,
                                                                   10,
                                                                   5);
            guiRect.height = 500;
            guiRect.width = 650;


            GameEvents.onEditorVariantApplied.Add(UpdateGeometryEvent);
            GameEvents.onEditorPartEvent.Add(UpdateGeometryEvent);
            GameEvents.onEditorUndo.Add(ResetEditorEvent);
            GameEvents.onEditorRedo.Add(ResetEditorEvent);
            GameEvents.onEditorShipModified.Add(ResetEditorEvent);
            GameEvents.onEditorLoad.Add(ResetEditorEvent);
            FARDebugValues.ModelChanged += OnModelChanged;

            GameEvents.onGUIEngineersReportReady.Add(AddDesignConcerns);
            GameEvents.onGUIEngineersReportDestroy.Add(RemoveDesignConcerns);

            RequestUpdateVoxel();
        }

        // a model option changed (the model options window): the Components tab recomputes; the other tabs' results are
        // from their last run, and show the new model when run again
        private void OnModelChanged()
        {
            _components?.MarkDirty();
        }

        private void AddDesignConcerns()
        {
            editorReportUpdate = EngineersReport.Instance.GetType()
                                                .GetMethod("UpdateDesignConcern",
                                                           BindingFlags.Instance | BindingFlags.NonPublic,
                                                           null,
                                                           Type.EmptyTypes,
                                                           null);
            _customDesignConcerns.Add(new AreaRulingConcern(_vehicleAero));
            foreach (IDesignConcern designConcern in _customDesignConcerns)
                EngineersReport.Instance.AddTest(designConcern);
        }

        private void RemoveDesignConcerns()
        {
            foreach (IDesignConcern designConcern in _customDesignConcerns)
                EngineersReport.Instance.RemoveTest(designConcern);
        }

        private void OnDestroy()
        {
            GameEvents.onEditorVariantApplied.Remove(UpdateGeometryEvent);
            GameEvents.onEditorPartEvent.Remove(UpdateGeometryEvent);
            GameEvents.onEditorUndo.Remove(ResetEditorEvent);
            GameEvents.onEditorRedo.Remove(ResetEditorEvent);
            GameEvents.onEditorShipModified.Remove(ResetEditorEvent);
            GameEvents.onEditorLoad.Remove(ResetEditorEvent);
            FARDebugValues.ModelChanged -= OnModelChanged;

            GameEvents.onGUIEngineersReportReady.Remove(AddDesignConcerns);
            GameEvents.onGUIEngineersReportDestroy.Remove(RemoveDesignConcerns);

            if (blizzyEditorGUIButton != null)
            {
                blizzyEditorGUIButton.Destroy();
                blizzyEditorGUIButton = null;
            }

            // the graphs hold Unity textures, which the garbage collector does not free
            _stabDerivLinSim?.Dispose();
            _stabDerivLinSim = null;
            _components?.ClearTints();
            _components = null;
            _heatmaps?.Cleanup();
            _heatmaps = null;
            _engineDeck = null;
            _simManager?.CoefficientExport.Stop();
            _coefficientExport = null;
            _instantSim = null;
            _areaRulingOverlay.Cleanup();
            _areaRulingOverlay = null;
            _editorGraph?.Dispose();
            _editorGraph = null;
            _stabDeriv = null;

            _vehicleAero?.ForceCleanup();
            _vehicleAero = null;
        }

        // ReSharper disable once MemberCanBeMadeStatic.Local -> static does not work with GameEvents
        private void ResetEditorEvent(ShipConstruct construct)
        {
            // Rodhern: Partial fix to https://github.com/ferram4/Ferram-Aerospace-Research/issues/177 .
            FARAeroUtil.ResetEditorParts();

            if (EditorLogic.RootPart != null)
            {
                List<Part> partsList = EditorLogic.SortedShipList;
                foreach (Part part in partsList)
                    UpdateGeometryModule(part);
            }

            // Only re-voxelize when the voxelized ship actually changed. onEditorShipModified also
            // fires for edits that leave SortedShipList untouched -- most visibly moving or deleting a
            // detached piece, but also fuel/crew/action-group tweaks -- and those can't change the
            // voxel model. Mesh/shape edits queue their own voxel through GeometryPartModule, so gating
            // here can't drop a real geometry change.
            int sig = ComputeShipVoxelSignature();
            if (_haveShipVoxelSig && sig == _lastShipVoxelSig)
                return;
            _haveShipVoxelSig = true;
            _lastShipVoxelSig = sig;

            RequestUpdateVoxel();
        }

        private int _lastShipVoxelSig;
        private bool _haveShipVoxelSig;

        // Cheap signature of the voxelized ship: part count plus each part's id and world transform.
        // A detached piece isn't in SortedShipList, so moving or deleting it leaves this unchanged.
        private static int ComputeShipVoxelSignature()
        {
            List<Part> parts = EditorLogic.SortedShipList;
            if (parts == null)
                return 0;

            int hash = 17;
            hash = hash * 31 + parts.Count;
            foreach (Part p in parts)
            {
                if (p is null)
                    continue;
                hash = hash * 31 + (int)p.persistentId;
                Transform t = p.partTransform;
                if (t == null)
                    continue;
                hash = hash * 31 + t.position.GetHashCode();
                hash = hash * 31 + t.rotation.GetHashCode();
            }

            return hash;
        }

        // ReSharper disable once MemberCanBeMadeStatic.Local -> static does not work with GameEvents
        private void ResetEditorEvent(ShipConstruct construct, CraftBrowserDialog.LoadType type)
        {
            ResetEditor();
        }

        // ReSharper disable once MemberCanBeMadeStatic.Local -> static does not work with GameEvents
        public static void ResetEditor()
        {
            Instance._areaRulingOverlay.RestartOverlay();
            // a craft loaded, or an undo or redo: the wings find their neighbours again once it is voxelized. Their
            // interactions are otherwise found again only when the part count changes, so a craft of the last one's
            // part count kept the neighbours its wings found while it loaded, among the last craft's parts.
            FARAeroUtil.ResetEditorParts();
            Instance.prevPartCount = -1;
            RequestUpdateVoxel();
        }

        // ReSharper disable once MemberCanBeMadeStatic.Local -> static does not work with GameEvents
        private void UpdateGeometryEvent(Part part, PartVariant partVariant)
        {
            UpdateGeometryEvent(ConstructionEventType.Unknown, part);
        }

        // ReSharper disable once MemberCanBeMadeStatic.Local -> static does not work with GameEvents
        private void UpdateGeometryEvent(ConstructionEventType type, Part pEvent)
        {
            if (type != ConstructionEventType.PartRotated &&
                type != ConstructionEventType.PartOffset &&
                type != ConstructionEventType.PartAttached &&
                type != ConstructionEventType.PartDetached &&
                type != ConstructionEventType.PartRootSelected &&
                type != ConstructionEventType.Unknown)
                return;
            if (EditorLogic.SortedShipList.Count > 0)
                UpdateGeometryModule(type, pEvent);
            RequestUpdateVoxel();

            if (type != ConstructionEventType.Unknown)
                partMovement = true;
        }

        private static void UpdateGeometryModule(ConstructionEventType type, Part p)
        {
            if (p is null)
                return;
            GeometryPartModule g = p.GetComponent<GeometryPartModule>();
            if (g == null || !g.Ready)
                return;
            if (type == ConstructionEventType.Unknown)
                g.RebuildAllMeshData();
            else
                g.EditorUpdate();
        }

        private static void UpdateGeometryModule(Part p)
        {
            if (p is null)
                return;
            GeometryPartModule g = p.GetComponent<GeometryPartModule>();
            if (g != null && g.Ready)
                g.EditorUpdate();
        }


        private void LEGACY_UpdateWingAeroModels(bool updateWingInteractions)
        {
            List<Part> partsList = EditorLogic.SortedShipList;
            _wingAerodynamicModel.Clear();
            // the wings take the editor's part list again (EditorUpdateWingInteractions): made anew from the ship as it is
            // now, not one made while a craft was still loading, which lacks the parts attached after it and so leaves
            // a wing's raycasts hitting parts it does not know (a root against a tank counted as exposed)
            if (updateWingInteractions)
                FARAeroUtil.ResetEditorParts();
            foreach (Part p in partsList)
            {
                if (p == null)
                    continue;
                if (p.FindModuleImplementingFast<FARWingAerodynamicModel>() is FARWingAerodynamicModel w)
                {
                    if (updateWingInteractions)
                        w.EditorUpdateWingInteractions();
                    _wingAerodynamicModel.Add(w);
                }
                else if (p.FindModuleImplementingFast<FARControllableSurface>() is FARControllableSurface c)
                {
                    if (updateWingInteractions)
                        c.EditorUpdateWingInteractions();
                    _wingAerodynamicModel.Add(c);
                }
            }
        }

        private void Awake()
        {
            VoxelizationThreadpool.RunInMainThread = Debug.isDebugBuild;
            if (FARDebugValues.useBlizzyToolbar)
                GenerateBlizzyToolbarButton();
        }

        private void Update()
        {
            VoxelizationThreadpool.Instance.ExecuteMainThreadTasks();
            // the heatmaps' gear (a Run waiting for it, back as built after a sweep) on any tab, or with the window shut
            _heatmaps?.UpdateGear();
        }

        private void FixedUpdate()
        {
            if (EditorLogic.RootPart != null)
            {
                if (_vehicleAero.CalculationCompleted)
                {
                    _vehicleAero.UpdateSonicDragArea();
                    LEGACY_UpdateWingAeroModels(EditorLogic.SortedShipList.Count != prevPartCount || partMovement);
                    prevPartCount = EditorLogic.SortedShipList.Count;
                    // a part moved: its voxelization has updated the wings, and the next one need not unless parts move again
                    partMovement = false;

                    voxelWatch.Stop();
                    FARLogger.Info("Voxelization Time (ms): " + voxelWatch.ElapsedMilliseconds);

                    voxelWatch.Reset();

                    _simManager.UpdateAeroData(_vehicleAero, _wingAerodynamicModel);
                    VoxelGearUp = _voxelizingGearUp;
                    VoxelizationCompleted = _voxelizingNumber;
                    _components.MarkDirty();
                    UpdateCrossSections();
                    
                    foreach (IDesignConcern designConcern in _customDesignConcerns)
                        designConcern.Test();
                    editorReportUpdate.Invoke(EngineersReport.Instance, null);
                }

                if (_updateRateLimiter < FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate)
                {
                    _updateRateLimiter++;
                }
                else if (VoxelizationUpdateQueued)
                {
                    string shipname = EditorLogic.fetch.ship.shipName ?? "unknown ship";
                    FARLogger.Info("Updating " + shipname);
                    RecalculateVoxel();
                }
            }
            else
            {
                VoxelizationUpdateQueued = true;
                _updateRateLimiter = FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate - 2;
            }
        }

        public static void RequestUpdateVoxel()
        {
            if (Instance._updateRateLimiter > FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate)
                Instance._updateRateLimiter = FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate - 2;
            Instance.VoxelizationUpdateQueued = true;
        }

        private void RecalculateVoxel()
        {
            //this has been updated recently in the past; queue an update and return
            if (_updateRateLimiter < FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate)
            {
                VoxelizationUpdateQueued = true;
                return;
            }

            _updateRateLimiter = 0;
            VoxelizationUpdateQueued = false;
            List<Part> partList = EditorLogic.SortedShipList;

            _currentGeometryModules.Clear();

            bool gearUp = GearUp;
            foreach (Part p in partList)
            {
                if (!(p.FindModuleImplementingFast<GeometryPartModule>() is GeometryPartModule g))
                    continue;
                if (gearUp && IsRetractableGear(p))
                    continue;
                if (g.Ready)
                {
                    _currentGeometryModules.Add(g);
                }
                else
                {
                    _updateRateLimiter = FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate - 2;
                    VoxelizationUpdateQueued = true;
                    return;
                }
            }

            TriggerIGeometryUpdaters();


            if (_currentGeometryModules.Count <= 0)
                return;
            voxelWatch.Start();
            if (_vehicleAero.TryVoxelUpdate(EditorLogic.RootPart.partTransform.worldToLocalMatrix,
                                            EditorLogic.RootPart.partTransform.localToWorldMatrix,
                                            FARSettingsScenarioModule.VoxelSettings.numVoxelsControllableVessel,
                                            partList,
                                            _currentGeometryModules))
            {
                // started: what it is made with (one already running when it would not start completes as its own)
                _voxelizingGearUp = gearUp;
                _voxelizingNumber = ++VoxelizationsStarted;
                return;
            }
            voxelWatch.Stop();
            voxelWatch.Reset();
            _updateRateLimiter = FARSettingsScenarioModule.VoxelSettings.minPhysTicksPerUpdate - 2;
            VoxelizationUpdateQueued = true;
        }

        private void TriggerIGeometryUpdaters()
        {
            foreach (GeometryPartModule geoModule in _currentGeometryModules)
                geoModule.RunIGeometryUpdaters();
        }

        private void UpdateCrossSections()
        {
            double[] areas = _vehicleAero.GetCrossSectionAreas();
            double[] secondDerivAreas = _vehicleAero.GetCrossSection2ndAreaDerivs();
            double[] pressureCoeff = _vehicleAero.GetPressureCoeffs();

            double sectionThickness = _vehicleAero.SectionThickness;
            double offset = _vehicleAero.FirstSectionXOffset();

            var xAxis = new double[areas.Length];

            double maxValue = Math.Max(0, areas.Max());

            for (int i = 0; i < xAxis.Length; i++)
                xAxis[i] = (xAxis.Length - i - 1) * sectionThickness + offset;

            _areaRulingOverlay.UpdateAeroData(_vehicleAero.VoxelAxisToLocalCoordMatrix(),
                                              xAxis,
                                              areas,
                                              secondDerivAreas,
                                              pressureCoeff,
                                              maxValue);
        }

        private void OnGUI()
        {
            //Make this an option
            if (useKSPSkin)
                GUI.skin = HighLogic.Skin;

            PreventClickThrough();
        }

        /// <summary> Lock the model if our own window is shown and has cursor focus to prevent click-through. </summary>
        private void PreventClickThrough()
        {
            bool cursorInGUI = false;
            EditorLogic EdLogInstance = EditorLogic.fetch;
            if (!EdLogInstance)
                return;
            if (showGUI)
            {
                // the window fit to the tab again (the layout grows it to the controls), in the layout pass only so
                // that the events after it see the same size
                if (fitWindow && Event.current.type == EventType.Layout)
                {
                    fitWindow = false;
                    guiRect.width = guiRect.height = 100;
                }

                guiRect = GUILayout.Window(GetHashCode(),
                                           guiRect,
                                           OverallSelectionGUI,
                                           Localizer.Format("FAREditorTitle"));
                guiRect = GUIUtils.ClampToScreen(guiRect);
                cursorInGUI = guiRect.Contains(GUIUtils.GetMousePos());
            }

            // Heatmap tooltips are drawn here, at the top level, so they are not clipped to the FAR
            // window. A no-op unless a cell was hovered this frame.
            // the Components tab's wing numbers over the craft (windows are drawn over them), under the tooltip
            if (showGUI && componentsShown && currentMode == FAREditorMode.COMPONENTS)
                _components?.DrawGroupLabels();

            HeatmapAxes.DrawQueuedTooltip();

            if (cursorInGUI)
            {
                if (!CameraMouseLook.GetMouseLook())
                    EdLogInstance.Lock(false, false, false, "FAREdLock");
                else
                    EdLogInstance.Unlock("FAREdLock");
            }
            else
            {
                EdLogInstance.Unlock("FAREdLock");
            }
        }

        private void OverallSelectionGUI(int windowId)
        {
            GUILayout.BeginHorizontal(GUILayout.Width(800));
            // the Components tab: its planet at the right of this row, and no velocity arrow (it has no use there)
            bool components = modeDropdown.ActiveSelection == FAREditorMode.COMPONENTS;
            if (components)
                modeDropdown.GUIDropDownDisplay(GUILayout.Width(200));
            else
                modeDropdown.GUIDropDownDisplay();
            currentMode = modeDropdown.ActiveSelection;

            if (components)
            {
                if (GUILayout.Button(gearToggle
                                         ? Localizer.Format("FARGearToggleLower")
                                         : Localizer.Format("FARGearToggleRaise"),
                                     GUILayout.Width(110)))
                    ToggleGear();
                GUILayout.FlexibleSpace();
                _components.PlanetDisplay();
            }
            else
            {
                GUILayout.BeginVertical();
                if (GUILayout.Button(gearToggle
                                         ? Localizer.Format("FARGearToggleLower")
                                         : Localizer.Format("FARGearToggleRaise")))
                    ToggleGear();
                GUILayout.EndVertical();
            }

            // Vel-indicator toggle — shown on every tab except Heatmaps and Components, which have no use for the arrow.
            if (currentMode != FAREditorMode.HEATMAPS && !components)
            {
                GUILayout.BeginVertical();
                if (GUILayout.Button(showAoAArrow
                                         ? Localizer.Format("FARVelIndHide")
                                         : Localizer.Format("FARVelIndShow")))
                    showAoAArrow = !showAoAArrow;
                GUILayout.EndVertical();
            }

            GUILayout.EndHorizontal();
            switch (currentMode)
            {
                case FAREditorMode.STATIC:
                    _editorGraph.Display();
                    guiRect.height = useKSPSkin ? 570 : 450;
                    break;
                case FAREditorMode.STABILITY:
                    _stabDeriv.Display();
                    guiRect.height = useKSPSkin ? 680 : 450;
                    break;
                case FAREditorMode.SIMULATION:
                    _stabDerivLinSim.Display();
                    guiRect.height = useKSPSkin ? 570 : 450;
                    break;
                case FAREditorMode.HEATMAPS:
                    _heatmaps.Display();
                    // Fill the display: the maps are sized (HeatmapsGUI) to exactly fill this height.
                    guiRect.height = HeatmapsGUI.WindowFloor();
                    break;
                case FAREditorMode.ENGINE_DECK:
                    _engineDeck.Display();
                    guiRect.height = useKSPSkin ? 620 : 500;
                    break;
                case FAREditorMode.AREA_RULING:
                    CrossSectionAnalysisGUI();
                    DebugVisualizationGUI();
                    guiRect.height = useKSPSkin ? 350 : 220;
                    break;
                case FAREditorMode.COMPONENTS:
                    // back on the tab: its tints again, and the window fit to it
                    if (!componentsShown)
                    {
                        _components.MarkDirty();
                        fitWindow = true;
                    }

                    componentsShown = true;
                    _components.Display();
                    if (_components.TakeResize())
                        fitWindow = true;
                    break;
                case FAREditorMode.EXPORT:
                    _coefficientExport.Display();
                    guiRect.height = useKSPSkin ? 450 : 350;
                    break;
            }

            GUI.DragWindow();
        }

        private void DebugVisualizationGUI()
        {
            GUILayout.BeginHorizontal();
            // no model to show while one is queued or being built (the last one's chunks are given back as the next is queued)
            GUI.enabled = !Instance.VoxelizationUpdateQueued && !_vehicleAero.Voxelizing;
            if (GUILayout.Button(Localizer.Format("FARDebugVoxels")))
                ShowVoxels();

            GUI.enabled = true;
            GUILayout.EndHorizontal();
        }

        private void ShowVoxels()
        {
            Matrix4x4? localToWorldMatrix = null;
            try
            {
                // even with no root parts in the editor, neither RootPart or its partTransform are null
                // but trying to get localToWorldMatrix throws NRE
                localToWorldMatrix = EditorLogic.RootPart.partTransform.localToWorldMatrix;
            }
            catch (NullReferenceException)
            {
            }

            if (localToWorldMatrix != null)
                _vehicleAero.DebugVisualizeVoxels((Matrix4x4)localToWorldMatrix);
        }

        private void CrossSectionAnalysisGUI()
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(Localizer.Format("FAREditorTitleTransonic"), GUILayout.Width(350));
            GUILayout.EndHorizontal();

            var BackgroundStyle = new GUIStyle(GUI.skin.box);
            BackgroundStyle.hover = BackgroundStyle.active = BackgroundStyle.normal;

            GUILayout.BeginHorizontal();
            GUILayout.BeginVertical(BackgroundStyle, GUILayout.Width(350), GUILayout.ExpandHeight(true));
            GUILayout.Label(Localizer.Format("FAREditorTransMaxArea") +
                            _vehicleAero.MaxCrossSectionArea.ToString("G6") +
                            " " +
                            Localizer.Format("FARUnitMSq"));
            GUILayout.Label(Localizer.Format("FAREditorTransMach1DragArea") +
                            _vehicleAero.SonicDragArea.ToString("G6") +
                            " " +
                            Localizer.Format("FARUnitMSq"));
            GUILayout.Label(Localizer.Format("FAREditorTransCritMach") + _vehicleAero.CriticalMach.ToString("G6"));
            GUILayout.EndVertical();

            GUILayout.BeginVertical(BackgroundStyle, GUILayout.ExpandHeight(true));
            GUILayout.Label(Localizer.Format("FAREditorTransMinDragExp1"));
            bool areaVisible = _areaRulingOverlay.IsVisible(EditorAreaRulingOverlay.OverlayType.AREA);
            bool derivVisible = _areaRulingOverlay.IsVisible(EditorAreaRulingOverlay.OverlayType.DERIV);
            bool coeffVisible = _areaRulingOverlay.IsVisible(EditorAreaRulingOverlay.OverlayType.COEFF);

            if (GUILayout.Toggle(areaVisible, Localizer.Format("FAREditorTransAreaCurve")) != areaVisible)
                _areaRulingOverlay.SetVisibility(EditorAreaRulingOverlay.OverlayType.AREA, !areaVisible);

            if (GUILayout.Toggle(derivVisible, Localizer.Format("FAREditorTransCurvCurve")) != derivVisible)
                _areaRulingOverlay.SetVisibility(EditorAreaRulingOverlay.OverlayType.DERIV, !derivVisible);

            if (GUILayout.Toggle(coeffVisible, Localizer.Format("FAREditorTransPresCurve")) != coeffVisible)
                _areaRulingOverlay.SetVisibility(EditorAreaRulingOverlay.OverlayType.COEFF, !coeffVisible);

            GUILayout.Label(Localizer.Format("FAREditorTransMinDragExp2"));
            GUILayout.EndVertical();
            GUILayout.EndHorizontal();
        }

        private void LateUpdate()
        {
            // the Components tab's tints off once it is left or the window closed
            if (componentsShown && (!showGUI || currentMode != FAREditorMode.COMPONENTS))
            {
                componentsShown = false;
                _components.ClearTints();
            }

            if (arrowTransform == null)
            {
                if (velocityArrow != null)
                    Destroy(velocityArrow);

                if (EditorLogic.RootPart != null)
                    arrowTransform = EditorLogic.RootPart.partTransform;
                else
                    return;
            }

            if (velocityArrow == null)
                velocityArrow =
                    ArrowPointer.Create(arrowTransform, Vector3.zero, Vector3.forward, 15, Color.white, true);

            if (showGUI && showAoAArrow && currentMode != FAREditorMode.HEATMAPS)
            {
                velocityArrow.gameObject.SetActive(true);
                ArrowDisplay();
            }
            else
            {
                velocityArrow.gameObject.SetActive(false);
            }
        }

        private void ArrowDisplay()
        {
            switch (currentMode)
            {
                case FAREditorMode.STATIC:
                    _editorGraph.ArrowAnim(velocityArrow);
                    break;
                case FAREditorMode.STABILITY:
                case FAREditorMode.SIMULATION:
                    _stabDeriv.ArrowAnim(velocityArrow);
                    break;
                default:
                    velocityArrow.Direction = Vector3.zero;
                    break;
            }
        }

        private static void GenerateBlizzyToolbarButton()
        {
            if (blizzyEditorGUIButton != null)
                return;
            blizzyEditorGUIButton = ToolbarManager.Instance.add("FerramAerospaceResearch", "FAREditorButtonBlizzy");
            blizzyEditorGUIButton.TexturePath = FARAssets.Instance.Textures.IconSmall.Url;
            blizzyEditorGUIButton.ToolTip = "FAR Editor";
            // right click: the model options
            blizzyEditorGUIButton.OnClick += e =>
            {
                if (e.MouseButton == 1)
                    FARDebugAndSettings.ToggleModelOptions();
                else
                    showGUI = !showGUI;
            };
        }

        public static void onAppLaunchToggle()
        {
            showGUI = !showGUI;
        }

        private static GUIDropDown<CelestialBody> CreateBodyDropdown()
        {
            CelestialBody[] bodies = FlightGlobals.Bodies.ToArray();
            var bodyNames = new string[bodies.Length];
            for (int i = 0; i < bodyNames.Length; i++)
                bodyNames[i] = bodies[i].bodyName;

            const int kerbinIndex = 1;
            var celestialBodyDropdown = new GUIDropDown<CelestialBody>(bodyNames, bodies, kerbinIndex);
            return celestialBodyDropdown;
        }

        private void ToggleGear()
        {
            List<Part> partsList = EditorLogic.SortedShipList;
            foreach (Part p in partsList)
            {
                if (p.FindModuleImplementingFast<ModuleWheelDeployment>() is ModuleWheelDeployment l)
                {
                    l.ActionToggle(new KSPActionParam(KSPActionGroup.Gear,
                                                      gearToggle ? KSPActionType.Activate : KSPActionType.Deactivate));
                }

                if (p.Modules.Contains("FSwheel"))
                {
                    PartModule m = p.Modules["FSwheel"];
                    MethodInfo method =
                        m.GetType().GetMethod("animate", BindingFlags.Instance | BindingFlags.NonPublic);
                    if (method == null)
                        FARLogger.Error("FSwheel does not have method 'animate");
                    else
                        method.Invoke(m, gearToggle ? new object[] {"Deploy"} : new object[] {"Retract"});
                }

                if (p.Modules.Contains("FSBDwheel"))
                {
                    PartModule m = p.Modules["FSBDwheel"];
                    MethodInfo method =
                        m.GetType().GetMethod("animate", BindingFlags.Instance | BindingFlags.NonPublic);
                    if (method == null)
                        FARLogger.Error("FSBDwheel does not have method 'animate");
                    else
                        method.Invoke(m, gearToggle ? new object[] {"Deploy"} : new object[] {"Retract"});
                }

                // ReSharper disable once InvertIf
                if (p.Modules.Contains("KSPWheelAdjustableGear"))
                {
                    PartModule m = p.Modules["KSPWheelAdjustableGear"];
                    ToggleGearDeploymentOnKSPWheelPM(m, "deployAction");
                }
                else if (p.Modules.Contains("KSPWheelDeployment"))
                {
                    PartModule m = p.Modules["KSPWheelDeployment"];
                    ToggleGearDeploymentOnKSPWheelPM(m, "toggleGearAction");
                }
            }

            gearToggle = !gearToggle;
        }

        private void ToggleGearDeploymentOnKSPWheelPM(PartModule pm, string methodName)
        {
            MethodInfo method = pm.GetType().GetMethod(methodName, BindingFlags.Instance | BindingFlags.Public);
            var action = new KSPActionParam(KSPActionGroup.Gear, gearToggle ? KSPActionType.Activate : KSPActionType.Deactivate);
            try
            {
                if (method == null)
                    FARLogger.Error($"{pm.GetType().Name} does not have method '{methodName}'");
                else
                    method.Invoke(pm, new[] { action });
            }
            catch (Exception e)
            {
                //we just catch and print this ourselves to allow things to continue working, since there seems to be a bug in KSPWheels as of this writing
                FARLogger.Exception(e);
            }
        }

        private enum FAREditorMode
        {
            STATIC,
            STABILITY,
            SIMULATION,
            HEATMAPS,
            ENGINE_DECK,
            AREA_RULING,
            COMPONENTS,
            EXPORT
        }
    }
}
