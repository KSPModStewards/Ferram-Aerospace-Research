using System.Globalization;

namespace FerramAerospaceResearch.FARAeroComponents
{
    /// <summary>
    /// A part's water state that outlives a flight: its bottom's failure as the water model left it (failed, the area
    /// open, the water in it), so a holed, flooding part loads so. Held by its FARAeroPartModule (saved in its node) and
    /// read and written by the part's PartHydrodynamics directly.
    /// </summary>
    internal sealed class HydroState
    {
        public bool BottomFailed;
        public double OpenArea;     // m2
        public double FloodVolume;  // m3

        // (the keys as they were when these were the module's own fields: saved crafts and games load the same)
        private const string BottomFailedKey = "waterBottomFailed";
        private const string OpenAreaKey = "waterOpenArea";
        private const string FloodVolumeKey = "waterFloodVolume";

        public void Load(ConfigNode node)
        {
            node.TryGetValue(BottomFailedKey, ref BottomFailed);
            if (node.GetValue(OpenAreaKey) is string open)
                double.TryParse(open, NumberStyles.Float, CultureInfo.InvariantCulture, out OpenArea);
            if (node.GetValue(FloodVolumeKey) is string flood)
                double.TryParse(flood, NumberStyles.Float, CultureInfo.InvariantCulture, out FloodVolume);
        }

        // (only what differs from a new part's: an untouched part saves nothing)
        public void Save(ConfigNode node)
        {
            if (BottomFailed)
                node.SetValue(BottomFailedKey, bool.TrueString, true);
            if (OpenArea != 0)
                node.SetValue(OpenAreaKey, OpenArea.ToString("R", CultureInfo.InvariantCulture), true);
            if (FloodVolume != 0)
                node.SetValue(FloodVolumeKey, FloodVolume.ToString("R", CultureInfo.InvariantCulture), true);
        }
    }
}
