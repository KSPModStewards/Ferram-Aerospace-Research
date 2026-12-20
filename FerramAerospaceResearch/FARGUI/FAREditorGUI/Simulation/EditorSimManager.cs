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

using System.Collections.Generic;
using ferram4;
using FerramAerospaceResearch.FARAeroComponents;
using KSP.IO;

namespace FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation
{
    internal class EditorSimManager
    {
        private readonly InstantConditionSim _instantCondition;

        private readonly EditorAeroCenter _aeroCenter;

        public StabilityDerivOutput vehicleData;

        // Shared opt-in: when on, the Static Analysis and Stability Derivatives tabs solve with the real
        // viscous conditions (skin friction / Reynolds sampled from the actual flight point) instead of
        // FAR's original hardcoded defaults — the same accuracy the heatmap sweep uses. Off by default so
        // those tabs match historical FAR behaviour. Persisted in the plugin config, loaded lazily.
        private static bool _viscousLoaded;
        private static bool _useAccurateViscous;

        public static bool UseAccurateViscousCalc
        {
            get
            {
                if (!_viscousLoaded)
                {
                    PluginConfiguration cfg = FARDebugAndSettings.config;
                    _useAccurateViscous = cfg != null && cfg.GetValue("editor_useViscousCalc", 0) != 0;
                    _viscousLoaded = true;
                }

                return _useAccurateViscous;
            }
            set
            {
                _useAccurateViscous = value;
                _viscousLoaded = true;
                PluginConfiguration cfg = FARDebugAndSettings.config;
                if (cfg == null)
                    return;
                cfg.SetValue("editor_useViscousCalc", value ? 1 : 0);
                cfg.save();
            }
        }

        /// <summary>Builds the viscous condition for a flight point, using the vehicle's reference length.</summary>
        public SimAeroCondition MakeAeroCondition(CelestialBody body, double altitude, double mach)
        {
            return SimAeroCondition.ForFlightPoint(body, altitude, mach, _instantCondition._bodyLength);
        }

        /// <summary>
        /// Sets (or clears, with null) the viscous condition the shared sim reads. Callers MUST clear it
        /// in a finally — it is instance state on the one sim every tab solves against.
        /// </summary>
        public void SetAeroCondition(SimAeroCondition? cond)
        {
            _instantCondition.AeroCondition = cond;
        }

        public EditorSimManager(InstantConditionSim _instantSim)
        {
            _instantCondition = _instantSim;
            StabDerivCalculator = new StabilityDerivCalculator(_instantCondition);
            SweepSim = new SweepSim(_instantCondition);
            CoefficientExport = new CoefficientExportSim(_instantCondition);
            EnvelopeCalculator = new PerformanceEnvelopeCalculator(_instantCondition);
            _aeroCenter = new EditorAeroCenter();
            vehicleData = new StabilityDerivOutput();
        }

        public StabilityDerivCalculator StabDerivCalculator { get; }

        public SweepSim SweepSim { get; }

        public CoefficientExportSim CoefficientExport { get; }

        // the craft's latest aero data, as the simulations have it (the Components tab reads it)
        public List<FARAeroSection> AeroSections { get; private set; }
        public List<FARWingAerodynamicModel> Wings { get; private set; }

        public PerformanceEnvelopeCalculator EnvelopeCalculator { get; }

        public void UpdateAeroData(VehicleAerodynamics vehicleAero, List<FARWingAerodynamicModel> wingAerodynamicModel)
        {
            CoefficientExport.Stop();
            vehicleAero.GetNewAeroData(out List<FARAeroPartModule> aeroModules, out List<FARAeroSection> aeroSections);
            _instantCondition.UpdateAeroData(aeroModules, aeroSections, vehicleAero, wingAerodynamicModel);
            _aeroCenter.UpdateAeroData(aeroSections);
            AeroSections = aeroSections;
            Wings = wingAerodynamicModel;
        }
    }
}
