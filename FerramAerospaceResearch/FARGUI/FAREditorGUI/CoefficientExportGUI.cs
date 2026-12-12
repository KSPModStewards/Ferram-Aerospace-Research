/*
Ferram Aerospace Research
=========================
The editor tab for CoefficientExportSim: the craft's aerodynamic coefficients, exported to a CSV file.

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.
 */

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using ferram4;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using KSP.Localization;
using UnityEngine;

namespace FerramAerospaceResearch.FARGUI.FAREditorGUI
{
    internal class CoefficientExportGUI
    {
        private const int LabelWidth = 150;

        private readonly RangeInput altitudeKm = new RangeInput("FAREditorStabDerivAlt", "0", "0", "1", 0, 1e6);
        private readonly RangeInput mach = new RangeInput("FARAbbrevMach", "0.2", "2", "10", 0, 100);
        private readonly RangeInput alpha = new RangeInput("FARAbbrevAoA", "-5", "25", "16", -90, 90);
        private readonly RangeInput beta = new RangeInput("FARAbbrevSideslip", "-5", "5", "11", -90, 90);
        private readonly RangeInput pitch = new RangeInput("FAREditorStaticPitchSetting", "-1", "1", "5", -1, 1);
        private readonly RangeInput yaw = new RangeInput("FAREditorStaticYawSetting", "0", "0", "1", -1, 1);
        private readonly RangeInput roll = new RangeInput("FAREditorStaticRollSetting", "0", "0", "1", -1, 1);
        private readonly RangeInput deflection = new RangeInput("FAREditorExportDeflection", "-1", "1", "5", -1, 1);

        private readonly EditorSimManager simManager;
        private readonly GUIDropDown<int> flapSettingDropdown;
        private readonly GUIDropDown<CelestialBody> bodySettingDropdown;

        private bool spoilers;
        private bool surfacesAlone;
        private readonly HashSet<uint> chosenSurfaces = new HashSet<uint>(); // their parts' persistent ids
        private Vector2 surfacesScroll;
        private Part litPart;

        // the last export started
        private string path;
        private long rowCount;

        public CoefficientExportGUI(
            EditorSimManager simManager,
            GUIDropDown<int> flapSettingDropdown,
            GUIDropDown<CelestialBody> bodySettingDropdown
        )
        {
            this.simManager = simManager;
            this.flapSettingDropdown = flapSettingDropdown;
            this.bodySettingDropdown = bodySettingDropdown;
        }

        public void Display()
        {
            GUILayout.BeginVertical();
            FlightConditionGUI();

            GUILayout.BeginHorizontal();
            GUILayout.Label("", GUILayout.Width(LabelWidth));
            GUILayout.Label(Localizer.Format("FAREditorStaticGraphLowLim"), GUILayout.Width(RangeInput.FieldWidth));
            GUILayout.Label(Localizer.Format("FAREditorStaticGraphUpLim"), GUILayout.Width(RangeInput.FieldWidth));
            GUILayout.Label(Localizer.Format("FAREditorStaticGraphPtCount"), GUILayout.Width(RangeInput.FieldWidth));
            GUILayout.EndHorizontal();
            if (EditorSimManager.UseAccurateViscousCalc)
                altitudeKm.Display();
            mach.Display();
            alpha.Display();
            beta.Display();
            surfacesAlone = GUILayout.Toggle(surfacesAlone, Localizer.Format("FAREditorExportSurfaces"));
            List<ExportSurface> surfaces = FindSurfaces();
            if (surfacesAlone)
            {
                deflection.Display();
                SurfacesGUI(surfaces);
            }
            else
            {
                pitch.Display();
                yaw.Display();
                roll.Display();
            }

            ExportButtonGUI(surfaces.Where(IsChosen).ToList());
            GUILayout.EndVertical();
        }

        private void FlightConditionGUI()
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(Localizer.Format("FAREditorStabDerivPlanet"));
            bodySettingDropdown.GUIDropDownDisplay();
            GUILayout.Label(Localizer.Format("FAREditorStabDerivFlap"));
            flapSettingDropdown.GUIDropDownDisplay();
            GUILayout.Label(Localizer.Format("FAREditorStabDerivSpoiler"));
            spoilers = GUILayout.Toggle(spoilers,
                                        spoilers
                                            ? Localizer.Format("FAREditorStabDerivSDeploy")
                                            : Localizer.Format("FAREditorStabDerivSRetract"),
                                        GUILayout.Width(100));
            GUILayout.EndHorizontal();

            bool viscous = GUILayout.Toggle(EditorSimManager.UseAccurateViscousCalc, "More accurate aerodynamics");
            if (viscous != EditorSimManager.UseAccurateViscousCalc)
                EditorSimManager.UseAccurateViscousCalc = viscous;
        }

        /// <summary>The craft's control surfaces that can deflect, numbered in the craft's part order.</summary>
        private List<ExportSurface> FindSurfaces()
        {
            if (simManager.Wings == null || EditorLogic.RootPart == null)
                return new List<ExportSurface>();
            return simManager.Wings.OfType<FARControllableSurface>()
                             .Where(module => module != null && !module.maxdeflect.NearlyEqual(0))
                             .Select((module, index) => new ExportSurface
                             {
                                 Number = index + 1,
                                 Module = module,
                                 MaxDeflection = Math.Abs(module.maxdeflect)
                             })
                             .ToList();
        }

        private bool IsChosen(ExportSurface surface)
        {
            return chosenSurfaces.Contains(surface.Module.part.persistentId);
        }

        private void SurfacesGUI(List<ExportSurface> surfaces)
        {
            GUILayout.BeginHorizontal();
            if (GUILayout.Button(Localizer.Format("FAREditorExportAll"), GUILayout.Width(RangeInput.FieldWidth)))
                chosenSurfaces.UnionWith(surfaces.Select(surface => surface.Module.part.persistentId));
            if (GUILayout.Button(Localizer.Format("FAREditorExportNone"), GUILayout.Width(RangeInput.FieldWidth)))
                chosenSurfaces.Clear();
            GUILayout.EndHorizontal();

            Part hovered = null;
            surfacesScroll = GUILayout.BeginScrollView(surfacesScroll, GUILayout.Height(150));
            foreach (ExportSurface surface in surfaces)
            {
                Part part = surface.Module.part;
                Vector3d position = CoefficientExportSim.FromRoot(part.partTransform.position);
                bool chosen = IsChosen(surface);
                if (GUILayout.Toggle(chosen,
                                     string.Format(CultureInfo.InvariantCulture,
                                                   "{0}. {1} (x {2:F1}, y {3:F1}, z {4:F1} m)",
                                                   surface.Number,
                                                   part.partInfo.title,
                                                   position.x,
                                                   position.y,
                                                   position.z)) != chosen)
                {
                    if (chosen)
                        chosenSurfaces.Remove(part.persistentId);
                    else
                        chosenSurfaces.Add(part.persistentId);
                }

                if (GUILayoutUtility.GetLastRect().Contains(Event.current.mousePosition))
                    hovered = part;
            }

            GUILayout.EndScrollView();
            if (Event.current.type != EventType.Repaint)
                return;
            // a row scrolled out of the list is still under the mouse outside of it
            LightUp(GUILayoutUtility.GetLastRect().Contains(Event.current.mousePosition) ? hovered : null);
        }

        /// <summary>The part of the row under the mouse lit in the editor, to tell the surfaces apart.</summary>
        private void LightUp(Part part)
        {
            if (part == litPart)
                return;
            if (litPart != null)
                litPart.SetHighlightDefault();
            if (part != null)
            {
                part.SetHighlightType(Part.HighlightType.AlwaysOn);
                part.SetHighlightColor(Color.white);
                part.SetHighlight(true, false);
            }

            litPart = part;
        }

        private void ExportButtonGUI(List<ExportSurface> chosen)
        {
            CoefficientExportSim sim = simManager.CoefficientExport;
            bool valid = TryReadInputs(chosen, out ExportGrid grid);
            GUILayout.Label(valid
                                ? Localizer.Format("FAREditorExportRows", grid.RowCount.ToString())
                                : Localizer.Format("FAREditorExportInvalid", RangeInput.MaxCount.ToString()));

            if (sim.IsRunning)
            {
                if (GUILayout.Button(Localizer.Format("FAREditorExportCancel"), GUILayout.Width(LabelWidth)))
                    sim.Stop();
            }
            else
            {
                GUI.enabled = valid && sim.IsReady && !EditorGUI.Instance.VoxelizationUpdateQueued;
                if (GUILayout.Button(Localizer.Format("FAREditorExportButton"), GUILayout.Width(LabelWidth)))
                    StartExport(grid);
                GUI.enabled = true;
            }

            GUILayout.Label(path == null
                                ? ""
                                : Localizer.Format("FAREditorExportProgress",
                                                   sim.RowsDone.ToString(),
                                                   rowCount.ToString(),
                                                   path));
        }

        private bool TryReadInputs(List<ExportSurface> chosen, out ExportGrid grid)
        {
            grid = new ExportGrid {Flaps = flapSettingDropdown.ActiveSelection, Spoilers = spoilers};
            if (EditorSimManager.UseAccurateViscousCalc)
            {
                CelestialBody body = bodySettingDropdown.ActiveSelection;
                if (!altitudeKm.TryRead(out ExportRange km) || !body.atmosphere || km.Max * 1000 >= body.atmosphereDepth)
                    return false;
                grid.Altitude = new ExportRange(km.Min * 1000, km.Max * 1000, km.Count);
            }

            if (!mach.TryRead(out grid.Mach) || !alpha.TryRead(out grid.Alpha) || !beta.TryRead(out grid.Beta))
                return false;

            if (surfacesAlone)
            {
                grid.Pitch = grid.Yaw = grid.Roll = new ExportRange(0, 0, 1);
                grid.Surfaces = chosen;
                return deflection.TryRead(out grid.Deflection) && chosen.Count > 0;
            }

            return pitch.TryRead(out grid.Pitch) &&
                   yaw.TryRead(out grid.Yaw) &&
                   roll.TryRead(out grid.Roll);
        }

        private void StartExport(ExportGrid grid)
        {
            string craft = Localizer.Format(EditorLogic.fetch.ship.shipName);
            string date = DateTime.Now.ToString(FARConfig.FlightLog.DatetimeFormat);
            Directory.CreateDirectory(FARConfig.FlightLog.Directory);
            // the extension after sanitizing, which replaces its dot
            path = Path.Combine(FARConfig.FlightLog.Directory,
                                KSPUtil.SanitizeFilename($"{craft}_coefficients_{date}") + ".csv");
            rowCount = grid.RowCount;
            EditorGUI.Instance.StartCoroutine(
                simManager.CoefficientExport.Export(grid, bodySettingDropdown.ActiveSelection, path));
        }

        /// <summary>A row of the tab: an input's lowest and highest values and its number of points.</summary>
        internal class RangeInput
        {
            public const int FieldWidth = 100;
            public const int MaxCount = 1000;

            private readonly string labelKey;
            private readonly double lowest;
            private readonly double highest;
            private string min;
            private string max;
            private string count;

            public RangeInput(string labelKey, string min, string max, string count, double lowest, double highest)
            {
                this.labelKey = labelKey;
                this.min = min;
                this.max = max;
                this.count = count;
                this.lowest = lowest;
                this.highest = highest;
            }

            public void Display()
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label(Localizer.Format(labelKey), GUILayout.Width(LabelWidth));
                min = GUILayout.TextField(min, GUILayout.Width(FieldWidth));
                max = GUILayout.TextField(max, GUILayout.Width(FieldWidth));
                count = GUILayout.TextField(count, GUILayout.Width(FieldWidth));
                GUILayout.EndHorizontal();
            }

            public bool TryRead(out ExportRange range)
            {
                range = default;
                if (!double.TryParse(min, NumberStyles.Float, CultureInfo.InvariantCulture, out double low) ||
                    !double.TryParse(max, NumberStyles.Float, CultureInfo.InvariantCulture, out double high) ||
                    !int.TryParse(count, NumberStyles.None, CultureInfo.InvariantCulture, out int points))
                    return false;

                range = new ExportRange(low, high, points);
                return low >= lowest && high >= low && high <= highest && points >= 1 && points <= MaxCount;
            }
        }
    }
}
