using FerramAerospaceResearch.Reflection;

namespace FerramAerospaceResearch.Settings
{
    [ConfigNode("Settings", parent: typeof(FARConfig))]
    public static class FARSettings
    {
        [ConfigValue("exposedAreaUsesKSPHack")]
        public static bool ExposedAreaUsesKSPHack = true;
        [ConfigValue("exposedAreaLimited")]
        public static bool ExposedAreaLimited = true;

        [ConfigValue("submergedDragMultiplier")] public static double SubmergedDragMultiplier = 0.25;
        [ConfigValue("submergedLiftMultiplier")] public static double SubmergedLiftMultiplier = 0.25;

        // the Recommended model options in a save without the group's switch (a new one, or one from 0.17.0.0): off, the
        // old model, until the player turns them on in the model options window, but for whole-wing aspect ratio (on
        // since 0.17.0.0). FARConfig's, so a ModuleManager patch can turn them on. In game each option is kept per save
        [ConfigValue("recommendedOptions")] public static bool RecommendedOptions;
    }
}
