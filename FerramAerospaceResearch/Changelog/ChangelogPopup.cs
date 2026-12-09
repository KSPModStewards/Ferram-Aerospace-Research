using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using UnityEngine.UI;

namespace FerramAerospaceResearch.Changelog
{
    /// <summary>
    /// What the player has seen of the changelog, in PluginData (kept by CKAN upgrades and by installs merged over the
    /// old GameData, outside ModuleManager's cache): the FAR version last run, and whether to show the changes after an
    /// update. Not in Custom_FARConfig.cfg, which would then pin every FAR setting for everyone at its current value.
    /// </summary>
    public static class ChangelogState
    {
        private static string FilePath =>
            PathUtil.Combine(PathUtil.RootDir, "PluginData", "Changelog.cfg");

        private static bool loaded;
        private static System.Version lastSeen;
        private static bool showOnUpdate = true;

        /// <summary>The FAR version last run, null if none recorded</summary>
        public static System.Version LastSeen
        {
            get
            {
                Load();
                return lastSeen;
            }
        }

        public static bool ShowOnUpdate
        {
            get
            {
                Load();
                return showOnUpdate;
            }
            set
            {
                Load();
                if (showOnUpdate == value)
                    return;
                showOnUpdate = value;
                Save();
            }
        }

        public static void MarkSeen(System.Version version)
        {
            Load();
            if (lastSeen == version)
                return;
            lastSeen = version;
            Save();
        }

        private static void Load()
        {
            if (loaded)
                return;
            loaded = true;
            if (!File.Exists(FilePath))
                return;

            try
            {
                ConfigNode node = ConfigNode.Load(FilePath);
                string version = node?.GetValue("lastVersion");
                if (!string.IsNullOrEmpty(version) && System.Version.TryParse(version, out System.Version v))
                    lastSeen = v;
                bool show = true;
                if (node != null && node.TryGetValue("showOnUpdate", ref show))
                    showOnUpdate = show;
            }
            catch (Exception e)
            {
                FARLogger.Exception(e, $"Could not read {FilePath}");
            }
        }

        private static void Save()
        {
            try
            {
                Directory.CreateDirectory(System.IO.Path.GetDirectoryName(FilePath)!);
                var node = new ConfigNode();
                if (lastSeen != null)
                    node.AddValue("lastVersion", lastSeen.ToString());
                node.AddValue("showOnUpdate", showOnUpdate);
                node.Save(FilePath);
            }
            catch (Exception e)
            {
                FARLogger.Exception(e, $"Could not write {FilePath}");
            }
        }
    }

    /// <summary>
    /// At the first main menu after FAR was updated, the changes since the version last run, by version. "Don't show
    /// this again" turns it off for later updates (back on in FAR's settings window, which also shows the current
    /// version's changes on demand).
    /// </summary>
    [KSPAddon(KSPAddon.Startup.MainMenu, true)]
    public class ChangelogPopup : MonoBehaviour
    {
        private const float Width = 620;
        private const float Height = 460;
        private static PopupDialog dialog;

        private IEnumerator Start()
        {
            // nobody to read it in tests and other batchmode runs
            if (Application.isBatchMode)
                yield break;

            // let the main menu finish setting up first
            yield return null;
            yield return null;

            System.Version running = ChangelogFile.RunningVersion;
            System.Version lastSeen = ChangelogState.LastSeen;
            if (lastSeen == running)
                yield break;

            // shown once, also when it goes with a scene change instead of its Close button
            ChangelogState.MarkSeen(running);

            if (!ChangelogState.ShowOnUpdate)
                yield break;

            List<ChangelogSection> sections = ChangelogFile.Since(ReadSections(), lastSeen, running);
            if (sections.Count == 0)
                yield break;

            string title = lastSeen is null
                               ? $"FAR {Version.ShortString}: what's new"
                               : $"FAR {Version.ShortString}: changes since v{lastSeen}";
            Show(title, sections, true);
        }

        public static List<ChangelogSection> ReadSections()
        {
            string path = PathUtil.Combine(PathUtil.RootDir, ChangelogFile.FileName);
            try
            {
                return ChangelogFile.Parse(File.ReadAllLines(path));
            }
            catch (Exception e)
            {
                FARLogger.Exception(e, $"Could not read {path}");
                return new List<ChangelogSection>();
            }
        }

        /// <summary>The running version's changes (and any unreleased), for the settings window's button</summary>
        public static void ShowCurrent()
        {
            List<ChangelogSection> sections = ChangelogFile.Since(ReadSections(), null, ChangelogFile.RunningVersion);
            if (sections.Count == 0)
            {
                ScreenMessages.PostScreenMessage($"No changelog for FAR {Version.ShortString}", 5f);
                return;
            }

            Show($"FAR {Version.ShortString}: what's new", sections, false);
        }

        private static void Show(string title, List<ChangelogSection> sections, bool optOut)
        {
            if (dialog != null)
                dialog.Dismiss();

            var items = new List<DialogGUIBase>
            {
                new DialogGUIContentSizer(ContentSizeFitter.FitMode.Unconstrained,
                                          ContentSizeFitter.FitMode.PreferredSize,
                                          true)
            };
            foreach (ChangelogSection section in sections)
            {
                items.Add(new DialogGUILabel($"<size=16><b>{section.Title}</b></size>", true));
                // the skin's label green is hard to read in long text
                items.Add(new DialogGUILabel($"<color=#e0e0e0>{ChangelogFile.ToRichText(section)}</color>", true));
                items.Add(new DialogGUISpace(8));
            }

            var scroll = new DialogGUIScrollList(new Vector2(Width - 20, Height - 110),
                                                 false,
                                                 true,
                                                 new DialogGUIVerticalLayout(10,
                                                                             100,
                                                                             4,
                                                                             new RectOffset(6, 24, 6, 6),
                                                                             TextAnchor.UpperLeft,
                                                                             items.ToArray()));

            var buttons = new DialogGUIHorizontalLayout(
                new DialogGUIButton("Full changelog", () => Application.OpenURL(ChangelogFile.Url), 130, 30, false),
                new DialogGUIFlexibleSpace(),
                new DialogGUIButton("Close", () => { }, 100, 30, true));

            var rows = new List<DialogGUIBase> { scroll };
            if (optOut)
                rows.Add(new DialogGUIToggle(false,
                                             "Don't show this again",
                                             dontShow => ChangelogState.ShowOnUpdate = !dontShow,
                                             -1,
                                             24));
            rows.Add(buttons);

            dialog = PopupDialog.SpawnPopupDialog(new Vector2(0.5f, 0.5f),
                                                  new Vector2(0.5f, 0.5f),
                                                  new MultiOptionDialog("FARChangelog",
                                                                        "",
                                                                        title,
                                                                        HighLogic.UISkin,
                                                                        new Rect(0.5f, 0.5f, Width, Height),
                                                                        rows.ToArray()),
                                                  false,
                                                  HighLogic.UISkin);
            dialog.StartCoroutine(ScrollToTop(dialog));
            dialog.gameObject.AddComponent<MainMenuLock>();
        }

        // a new scroll list opens part way down its content
        private static IEnumerator ScrollToTop(PopupDialog popup)
        {
            // the content's size settles over the first frames
            for (int i = 0; i < 3; i++)
            {
                yield return null;
                if (popup == null)
                    yield break;
                Canvas.ForceUpdateCanvases();
                foreach (ScrollRect scrollRect in popup.GetComponentsInChildren<ScrollRect>())
                    scrollRect.verticalNormalizedPosition = 1;
            }
        }

        /// <summary>
        /// The main menu's buttons while the popup is open, as for stock's dialogs there: they take clicks through it
        /// (OnMouseDown, not the UI's events), such as the click that brings the game back after "Full changelog"
        /// opened the browser, which landed on Credits. Released with the popup, closed or gone with the scene.
        /// </summary>
        private class MainMenuLock : MonoBehaviour
        {
            // one per popup: a replaced popup is destroyed after the next one locks
            private string lockId;

            private void Awake()
            {
                lockId = "FARChangelog" + GetInstanceID();
                InputLockManager.SetControlLock(ControlTypes.MAIN_MENU, lockId);
            }

            private void OnDestroy()
            {
                InputLockManager.RemoveControlLock(lockId);
            }
        }
    }
}
