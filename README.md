# Ferram Aerospace Research Continued v0.18.0.0 "McCormick"

[![Build](https://github.com/KSPModStewards/Ferram-Aerospace-Research/actions/workflows/package.yml/badge.svg?branch=master)](https://github.com/KSPModStewards/Ferram-Aerospace-Research/actions/workflows/package.yml)  
Download latest build [here](https://nightly.link/KSPModStewards/Ferram-Aerospace-Research/workflows/package/master/FerramAerospaceResearch.zip)  

=========================  
Aerodynamics model for Kerbal Space Program

Serious thanks:  

* a.g., for tons of bugfixes and code-refactorings  
* stupid_chris, for the RealChuteLite implementation  
* Taverius, for correcting a ton of incorrect values  
* Tetryds, for finding lots of bugs and issues and not letting me get away with them, and work on example crafts  
* sarbian, for refactoring code for working with MechJeb, and the Module Manager updates  
* ialdabaoth (who is awesome), who originally created Module Manager  
* Regex, for adding RPM support  
* DaMichel, for some ferramGraph updates and some control surface-related features  
* Duxwing, for copy editing the readme  

CompatibilityChecker by Majiir, BSD 2-clause [http://opensource.org/licenses/BSD-2-Clause](http://opensource.org/licenses/BSD-2-Clause)

Part.cfg changes powered by sarbian & ialdabaoth's ModuleManager plugin; used with permission  
[http://forum.kerbalspaceprogram.com/threads/55219](http://forum.kerbalspaceprogram.com/threads/55219)

ModularFLightIntegrator by Sarbian, Starwaster and Ferram4, MIT: [http://opensource.org/licenses/MIT](http://opensource.org/licenses/MIT)  
[http://forum.kerbalspaceprogram.com/threads/118088](http://forum.kerbalspaceprogram.com/threads/118088)

Toolbar integration powered by blizzy78's Toolbar plugin; used with permission  
[http://forum.kerbalspaceprogram.com/threads/60863](http://forum.kerbalspaceprogram.com/threads/60863)

Source available at: [https://github.com/dkavolis/Ferram-Aerospace-Research](https://github.com/dkavolis/Ferram-Aerospace-Research)

## Installation

Install by merging the GameData folder in the zip with the GameData folder in your KSP install

ModuleManager, ModularFlightIntegrator and KSPCommunityFixes (1.36.0 or newer) are REQUIRED for FAR to work properly.  Failing to copy this over will result in strange errors.

## Building

The plugin DLLs are not in the repository: building `FerramAerospaceResearch.sln` (with the `buildtools` submodule
checked out) copies them into `GameData/FerramAerospaceResearch/Plugins`. The Unity project needs
`FerramAerospaceResearch.Base` built in the `Editor` configuration first, which copies it into its `Assets/Plugins`.

## Legacy wing configs

Sample Part.cfg:

For wings

```cfg
MODULE  
{  
    name = FARControllableSurface / FARWingAerodynamicModel  
    b_2 = 0.5                       // distance from wing root to tip; semi-span  
    MAC = 0.5                       // Mean Aerodynamic Chord  
    nonSideAttach = 0               // 0 for canard-like / normal wing pieces, 1 for ctrlsurfaces attached to the back of other wing parts  
    TaperRatio = 0.7                // Ratio of tip chord to root chord generally < 1, must be > 0  
    MidChordSweep = 25              // Sweep angle in degrees; measured down the center of the span / midchord position  
    maxdeflect = 15                 // Default maximum deflection value; only used by FARControlableSurface  
    controlSurfacePivot = 1, 0, 0;  // Local vector that obj_ctrlSrf pivots about; defaults to 1, 0, 0 (right)  
    ctrlSurfFrac = 0.2              // Value from 0-1, percentage of the part that is a flap; only used by FARControlableSurface  
}
```

For control surfaces, use above but replace `FARWingAerodynamicModel` with `FARControllableSurface` and add `maxdeflect` value

Set all the other winglet/control surface values to zero

## CHANGELOG

In [GameData/FerramAerospaceResearch/CHANGELOG.md](GameData/FerramAerospaceResearch/CHANGELOG.md). After an update, FAR shows the changes since the version last run when KSP reaches the main menu.
