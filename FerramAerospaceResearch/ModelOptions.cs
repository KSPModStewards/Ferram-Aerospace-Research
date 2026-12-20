using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using UnityEngine;

namespace FerramAerospaceResearch
{
    /// <summary>The models the model options window has a tab for, in the tabs' order</summary>
    public enum FarModel
    {
        Aero,
        Hydro
    }

    /// <summary>
    ///     A model option: a static bool or double field or property that the model options window shows (a toggle, or
    ///     for a double a slider), the save keeps (under the member's name) and a save without it starts at the member's
    ///     initial value. Declared once, on the member, in any file of FAR's: the window, the save and the load find it
    ///     (ModelOptions), so an option added in one place touches no list shared with other options.
    /// </summary>
    [AttributeUsage(AttributeTargets.Field | AttributeTargets.Property)]
    public sealed class ModelOptionAttribute : Attribute
    {
        public ModelOptionAttribute(string title, string whenOn, string whenOff)
        {
            Title = title;
            WhenOn = whenOn;
            WhenOff = whenOff;
        }

        /// <summary>The toggle's text; for a double the slider's label, a format with its value as {0}</summary>
        public string Title { get; }

        /// <summary>
        ///     What the model does with the option on (a double: above Min). The window's list shows only the titles: this
        ///     and WhenOff are in the option's illustration window (its "(illustrate)" link), under its picture,
        ///     PluginData/Illustrations/{the member's name}.png, when there is one
        /// </summary>
        public string WhenOn { get; }

        /// <summary>What it does with the option off (a double: at Min)</summary>
        public string WhenOff { get; }

        /// <summary>A double's range (a save's value is held to it)</summary>
        public double Min { get; set; }

        public double Max { get; set; } = 1;

        /// <summary>A double's step on the slider; 0: none</summary>
        public double Step { get; set; }

        /// <summary>The group it is drawn in: a class marked ModelOptionGroup; none: drawn after the groups</summary>
        public Type Group { get; set; }

        /// <summary>The model whose tab it is drawn in (with its group); aerodynamics by default</summary>
        public FarModel Model { get; set; }

        /// <summary>
        ///     A static method without parameters called after the option is switched in the window, before
        ///     FARDebugValues.ModelChanged: a method of ChangedIn, else of the declaring type
        /// </summary>
        public string Changed { get; set; }

        public Type ChangedIn { get; set; }

        /// <summary>
        ///     A static field, property or parameterless method of DefaultIn, else of the declaring type, giving the
        ///     option's default (a setting read at load); none: the member's initial value
        /// </summary>
        public string Default { get; set; }

        public Type DefaultIn { get; set; }
    }

    /// <summary>
    ///     A group of model options in the window, on the (empty) class its options name as their Group: its title and a
    ///     note under it, in order (low first, then by the class's name). Declared once, in any file
    /// </summary>
    [AttributeUsage(AttributeTargets.Class)]
    public sealed class ModelOptionGroupAttribute : Attribute
    {
        public ModelOptionGroupAttribute(string title)
        {
            Title = title;
        }

        public string Title { get; }

        /// <summary>The note under the title (with Switch: while the group is on)</summary>
        public string Note { get; set; }

        public int Order { get; set; }

        /// <summary>Drawn folded, its title only, until opened in the window</summary>
        public bool Collapsed { get; set; }

        /// <summary>
        ///     The title a toggle for the whole group: off, every option in it off (the old model), each one's own setting
        ///     kept for when the group is on again. Saved under SaveKey, the options' own settings beside it
        /// </summary>
        public bool Switch { get; set; }

        /// <summary>With Switch: the note while the group is off</summary>
        public string NoteOff { get; set; }

        /// <summary>With Switch: the save's key for the group's switch; none: the class's name</summary>
        public string SaveKey { get; set; }

        /// <summary>
        ///     With Switch: a static bool field, property or parameterless method of OptionsDefaultIn, else of the group's
        ///     class (a setting read at load), giving the default of its options that name none of their own (Default) in a
        ///     save without the group's switch (one from before the group, or a new one); none: their initial values
        /// </summary>
        public string OptionsDefault { get; set; }

        public Type OptionsDefaultIn { get; set; }
    }

    /// <summary>
    ///     The model options checked against flight and wind-tunnel data on real craft, switched off together by the
    ///     group's toggle. In a save without the group's switch its options are off (FARConfig's recommendedOptions,
    ///     FARSettings.RecommendedOptions, which a ModuleManager patch can turn on), but for those that name their own
    ///     default (whole-wing aspect ratio, on since 0.17.0.0)
    /// </summary>
    [ModelOptionGroup("Recommended",
                      Note = "Checked against flight and wind-tunnel data on real craft.",
                      NoteOff = "All off: the old model throughout. Each option's own setting is kept for when the " +
                                "group is turned on again.",
                      Switch = true,
                      SaveKey = "recommendedOptions",
                      OptionsDefaultIn = typeof(Settings.FARSettings),
                      OptionsDefault = nameof(Settings.FARSettings.RecommendedOptions))]
    public sealed class RecommendedOptions
    {
    }

    /// <summary>A group of model options (ModelOptionGroupAttribute), its options and, with Switch, whether it is on</summary>
    public sealed class ModelOptionGroup
    {
        private readonly Func<object> optionsDefault;

        internal ModelOptionGroup(Type type, ModelOptionGroupAttribute info)
        {
            Type = type;
            Info = info;
            Open = !info.Collapsed;
            if (info.Switch && !string.IsNullOrEmpty(info.OptionsDefault))
                optionsDefault = ModelOption.ValueGetter(info.OptionsDefaultIn ?? type, info.OptionsDefault, typeof(bool),
                                                         "group " + type.Name);
        }

        public Type Type { get; }
        public ModelOptionGroupAttribute Info { get; }
        public List<ModelOption> Options { get; } = new List<ModelOption>();

        public string SaveKey => string.IsNullOrEmpty(Info.SaveKey) ? Type.Name : Info.SaveKey;

        /// <summary>Unfolded in the window: its note and options drawn (kept for the session, not saved)</summary>
        public bool Open { get; set; }

        /// <summary>The group on (always, unless it has Switch)</summary>
        public bool On { get; private set; } = true;

        /// <summary>
        ///     The default of its options that name none of their own in a save without its switch (OptionsDefault's);
        ///     null: none, their initial values
        /// </summary>
        public bool? OptionsDefault
        {
            get { return optionsDefault == null ? (bool?)null : (bool)optionsDefault(); }
        }

        /// <summary>Switched as from the window: every changed option's Changed method, then FARDebugValues.ModelChanged</summary>
        public void Switch(bool on)
        {
            if (!Info.Switch || on == On)
                return;
            var before = Options.Select(o => o.Value).ToList();
            Load(on);
            var called = new HashSet<string>();
            for (int i = 0; i < Options.Count; i++)
                if (Options[i].Value != before[i])
                    Options[i].CallChanged(called);
            FARDebugValues.OnModelChanged();
        }

        /// <summary>Switched as from a save: nothing else told</summary>
        public void Load(bool on)
        {
            if (!Info.Switch || on == On)
                return;
            On = on;
            foreach (ModelOption o in Options)
                o.GroupSwitched(on);
        }

        internal void Reset()
        {
            On = true;
        }
    }

    /// <summary>One model option (ModelOptionAttribute) and its member</summary>
    public sealed class ModelOption
    {
        private readonly Func<object> get;
        private readonly Action<object> set;
        private readonly Func<object> defaultValue;
        private readonly MethodInfo changed;

        // its own setting while its group is switched off (its value false then)
        private bool kept;

        internal ModelOption(MemberInfo member, ModelOptionAttribute a, ModelOptionGroup group)
        {
            Member = member;
            Attribute = a;
            GroupState = group;
            Type type = member.DeclaringType;
            switch (member)
            {
                case FieldInfo f:
                    IsNumber = f.FieldType == typeof(double);
                    get = () => f.GetValue(null);
                    set = v => f.SetValue(null, v);
                    break;
                case PropertyInfo p:
                    IsNumber = p.PropertyType == typeof(double);
                    get = () => p.GetValue(null, null);
                    set = v => p.SetValue(null, v, null);
                    break;
            }

            HasIllustration = File.Exists(IllustrationPath);
            object initial = get();
            defaultValue = string.IsNullOrEmpty(a.Default)
                               ? () => initial
                               : ValueGetter(a.DefaultIn ?? type, a.Default, IsNumber ? typeof(double) : typeof(bool),
                                             "model option " + member.Name);

            if (!string.IsNullOrEmpty(a.Changed))
            {
                Type changedIn = a.ChangedIn ?? type;
                changed = changedIn.GetMethod(a.Changed,
                                              BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic,
                                              null,
                                              Type.EmptyTypes,
                                              null) ??
                          throw new ArgumentException($"Model option {Name}: no static {changedIn.Name}.{a.Changed}()");
            }
        }

        public MemberInfo Member { get; }
        public ModelOptionAttribute Attribute { get; }

        /// <summary>The key it is saved under: the member's name</summary>
        public string Name => Member.Name;

        public string Title => Attribute.Title;

        /// <summary>Its group's class; null: none</summary>
        public Type Group => Attribute.Group;

        /// <summary>Its group; null: none</summary>
        public ModelOptionGroup GroupState { get; }

        /// <summary>The model whose tab it is in</summary>
        public FarModel Model => Attribute.Model;

        /// <summary>Its illustration's file: PluginData/Illustrations/{its name}.png, read when first shown</summary>
        public string IllustrationPath => Path.Combine(Path.Combine(Path.Combine(PathUtil.RootDir, "PluginData"),
                                                                    "Illustrations"),
                                                       Name + ".png");

        /// <summary>The file there (found once): its picture at the top of its illustration window</summary>
        public bool HasIllustration { get; }

        /// <summary>Its title without a double's value: the illustration window's title</summary>
        public string Heading => IsNumber ? Title.Split('{')[0].TrimEnd(' ', ':') : Title;

        /// <summary>Its group's title, note and order; null: none</summary>
        public ModelOptionGroupAttribute GroupInfo => GroupState?.Info;

        /// <summary>A double, a slider; else a bool, a toggle</summary>
        public bool IsNumber { get; }

        /// <summary>The value the model uses (a bool option's)</summary>
        public bool Value
        {
            get { return (bool)get(); }
        }

        /// <summary>Its own setting: its value, or while its group is switched off the setting kept for it</summary>
        public bool Chosen
        {
            get { return GroupState == null || GroupState.On ? (bool)get() : kept; }
        }

        /// <summary>Its default in a save with its group's switch (or without a group): the initial value, or Default's</summary>
        public bool Default
        {
            get { return (bool)defaultValue(); }
        }

        /// <summary>
        ///     Its default in a save without its group's switch: its group's OptionsDefault, if the group has one and the
        ///     option names no Default of its own; else Default
        /// </summary>
        public bool DefaultWithoutGroupSwitch
        {
            get
            {
                bool? group = GroupState?.OptionsDefault;
                return group.HasValue && string.IsNullOrEmpty(Attribute.Default) ? group.Value : Default;
            }
        }

        /// <summary>A double option's value</summary>
        public double Number
        {
            get { return (double)get(); }
        }

        public double DefaultNumber
        {
            get { return (double)defaultValue(); }
        }

        /// <summary>A double option set as from the window (held to its range): as Switch</summary>
        public void SetNumber(double value)
        {
            value = Clamp(value);
            if (value == Number)
                return;
            set(value);
            CallChanged(null);
            FARDebugValues.OnModelChanged();
        }

        /// <summary>A double option from a save (held to its range): nothing else told</summary>
        public void LoadNumber(double value)
        {
            set(Clamp(value));
        }

        private double Clamp(double v)
        {
            return Math.Max(Attribute.Min, Math.Min(Attribute.Max, v));
        }

        /// <summary>
        ///     Set as from the window: its Changed method called, then FARDebugValues.ModelChanged. While its group is off
        ///     only its own setting changes (the model's value stays off)
        /// </summary>
        public void Switch(bool value)
        {
            if (GroupState != null && !GroupState.On)
            {
                kept = value;
                return;
            }

            if (value == (bool)get())
                return;
            set(value);
            CallChanged(null);
            FARDebugValues.OnModelChanged();
        }

        /// <summary>Its own setting from a save (its group's switch is loaded after): nothing else told</summary>
        public void Load(bool value)
        {
            set(value);
        }

        internal void GroupSwitched(bool on)
        {
            if (on)
            {
                set(kept);
                return;
            }

            kept = (bool)get();
            set(false);
        }

        // its Changed method, once per method in a group's switch
        internal void CallChanged(HashSet<string> called)
        {
            if (changed == null)
                return;
            if (called != null && !called.Add(changed.DeclaringType?.FullName + "." + changed.Name))
                return;
            changed.Invoke(null, null);
        }

        internal static Func<object> ValueGetter(Type type, string name, Type valueType, string owner)
        {
            const BindingFlags flags = BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic;
            FieldInfo f = type.GetField(name, flags);
            if (f != null && f.FieldType == valueType)
                return () => f.GetValue(null);
            PropertyInfo p = type.GetProperty(name, flags);
            if (p != null && p.PropertyType == valueType)
                return () => p.GetValue(null, null);
            MethodInfo m = type.GetMethod(name, flags, null, Type.EmptyTypes, null);
            if (m != null && m.ReturnType == valueType)
                return () => m.Invoke(null, null);
            throw new ArgumentException($"{owner}: no static {valueType.Name} {type.Name}.{name}");
        }
    }

    /// <summary>
    ///     Every model option of FAR's (ModelOptionAttribute), found once on first use, with their initial values taken
    ///     then as their defaults; the window's toggles and the save's values made from them
    /// </summary>
    public static class ModelOptions
    {
        private static List<ModelOption> all;
        private static List<ModelOptionGroup> groups;
        private static List<FarModel> models;

        // the window's runs of options: one model's options of one group (or ungrouped), in the window's order
        private static List<Section> sections;

        private static FarModel tab;

        // a tab, fold or illustration link clicked, applied at the next layout (IMGUI's layout and repaint passes must
        // draw the same)
        private static FarModel? pendingTab;
        private static ModelOptionGroup pendingFold;
        private static ModelOption pendingIllustration;

        /// <summary>The link after each option's title: its illustration window</summary>
        public const string IllustrateLink = "(illustrate)";

        /// <summary>The option whose illustration window is open (beside the options'); null: none</summary>
        public static ModelOption Illustrated { get; private set; }

        /// <summary>Its picture, read from its file when it was opened; null: it has none</summary>
        public static Texture2D Illustration { get; private set; }

        /// <summary>
        ///     An option's illustration window opened (another's closed): its picture, if it has one, and its text; false:
        ///     its picture could not be read (the window opened with its text alone)
        /// </summary>
        public static bool Illustrate(ModelOption o)
        {
            CloseIllustration();
            if (o == null)
                return false;
            Illustrated = o;
            if (!o.HasIllustration)
                return true;
            try
            {
                var texture = new Texture2D(2, 2, TextureFormat.RGBA32, false);
                if (!texture.LoadImage(File.ReadAllBytes(o.IllustrationPath)))
                {
                    UnityEngine.Object.Destroy(texture);
                    throw new IOException("not an image");
                }

                texture.wrapMode = TextureWrapMode.Clamp;
                Illustration = texture;
                return true;
            }
            catch (Exception e)
            {
                FARLogger.Error($"Model option {o.Name}: its illustration {o.IllustrationPath} could not be read: {e.Message}");
                return false;
            }
        }

        public static void CloseIllustration()
        {
            if (Illustration != null)
                UnityEngine.Object.Destroy(Illustration);
            Illustration = null;
            Illustrated = null;
        }

        /// <summary>A tab's title</summary>
        public static string Title(FarModel model)
        {
            return model == FarModel.Hydro ? "Hydrodynamics" : "Aerodynamics";
        }

        /// <summary>The models that have options, in the tabs' order (the tabs drawn when there are two or more)</summary>
        public static IReadOnlyList<FarModel> Models
        {
            get
            {
                if (all == null)
                    Find();
                return models;
            }
        }

        /// <summary>The tab shown: a model that has options</summary>
        public static FarModel Tab
        {
            get { return Models.Contains(tab) || Models.Count == 0 ? tab : Models[0]; }
            set { tab = value; }
        }

        /// <summary>The option in view: its tab shown and its group open</summary>
        public static void Show(ModelOption o)
        {
            Tab = o.Model;
            if (o.GroupState != null)
                o.GroupState.Open = true;
        }

        /// <summary>The options in the window's order: by group, then ungrouped, each by title then name</summary>
        public static IReadOnlyList<ModelOption> All
        {
            get
            {
                if (all == null)
                    Find();
                return all;
            }
        }

        /// <summary>The groups that have options, in the window's order</summary>
        public static IReadOnlyList<ModelOptionGroup> Groups
        {
            get
            {
                if (all == null)
                    Find();
                return groups;
            }
        }

        public static ModelOption Get(string name)
        {
            return All.FirstOrDefault(o => o.Name == name);
        }

        public static ModelOptionGroup GetGroup(Type type)
        {
            return Groups.FirstOrDefault(g => g.Type == type);
        }

        /// <summary>Each option's own setting from the node, those it lacks at their defaults; then the groups' switches</summary>
        public static void Load(ConfigNode node)
        {
            foreach (ModelOptionGroup g in Groups)
                g.Reset();
            foreach (ModelOption o in All)
                if (o.IsNumber)
                    o.LoadNumber(ReadDouble(node, o.Name, o.DefaultNumber));
                else
                    o.Load(ReadBool(node, o.Name,
                                    o.GroupState != null && o.GroupState.Info.Switch && !node.HasValue(o.GroupState.SaveKey)
                                        ? o.DefaultWithoutGroupSwitch
                                        : o.Default));
            foreach (ModelOptionGroup g in Groups)
                if (g.Info.Switch)
                    g.Load(ReadBool(node, g.SaveKey, true));
        }

        /// <summary>
        ///     As Load, then as if each option the node changed had been switched in the window: its Changed method (once
        ///     per method), then FARDebugValues.ModelChanged
        /// </summary>
        public static void Restore(ConfigNode node)
        {
            var before = All.Select(o => o.IsNumber ? (object)o.Number : o.Value).ToList();
            Load(node);
            var called = new HashSet<string>();
            bool any = false;
            for (int i = 0; i < all.Count; i++)
            {
                ModelOption o = all[i];
                if (Equals(before[i], o.IsNumber ? (object)o.Number : o.Value))
                    continue;
                any = true;
                o.CallChanged(called);
            }

            if (any)
                FARDebugValues.OnModelChanged();
        }

        /// <summary>Each option's own setting, and the groups' switches (a key the node already has is left as it is)</summary>
        public static void Save(ConfigNode node)
        {
            foreach (ModelOption o in All)
                if (Free(node, o.Name))
                    node.AddValue(o.Name,
                                  o.IsNumber ? o.Number.ToString("R", CultureInfo.InvariantCulture) : o.Chosen.ToString());
            foreach (ModelOptionGroup g in Groups)
                if (g.Info.Switch && Free(node, g.SaveKey))
                    node.AddValue(g.SaveKey, g.On);
        }

        // a key not yet in the node: another setting (FARSettingsScenarioModule's, LoadConfigs') would be read in its place
        private static bool Free(ConfigNode node, string key)
        {
            if (!node.HasValue(key))
                return true;
            FARLogger.Error($"Model option {key}: the save already has a value under that name; the option is not saved");
            return false;
        }

        /// <summary>
        ///     The tabs, one a model with options, when there are two or more; a tab or fold clicked before applied here at
        ///     layout. True: the tab shown changed
        /// </summary>
        public static bool DrawTabs()
        {
            bool changed = false;
            if (Event.current.type == EventType.Layout)
            {
                if (pendingTab is FarModel picked)
                {
                    changed = picked != Tab;
                    Tab = picked;
                    pendingTab = null;
                }

                if (pendingFold != null)
                {
                    pendingFold.Open = !pendingFold.Open;
                    pendingFold = null;
                }

                if (pendingIllustration != null)
                {
                    if (pendingIllustration == Illustrated)
                        CloseIllustration();
                    else
                        Illustrate(pendingIllustration);
                    pendingIllustration = null;
                }
            }

            if (Models.Count < 2)
                return changed;
            int at = Math.Max(0, models.IndexOf(Tab));
            int clicked = GUILayout.SelectionGrid(at, models.Select(Title).ToArray(), models.Count);
            if (clicked != at)
                pendingTab = models[clicked];
            return changed;
        }

        /// <summary>The shown tab's toggles, group by group, a folded group's title only</summary>
        public static void Draw()
        {
            bool guiEnabled = GUI.enabled;
            FarModel shown = Tab;
            foreach (Section s in sections)
            {
                if (s.Model != shown)
                    continue;
                bool open = BeginGroup(s, guiEnabled);
                if (open)
                    foreach (ModelOption o in s.Options)
                        DrawOption(o);
                EndGroup(guiEnabled);
            }
        }

        private static void DrawOption(ModelOption o)
        {
            // one line each: its title (a toggle, or a double's label) and its illustration link; its text is in that window
            GUILayout.BeginHorizontal();
            bool v = !o.IsNumber && GUILayout.Toggle(o.Value, o.Title, GUILayout.Width(ToggleWidth(o.Title)));
            if (o.IsNumber)
                GUILayout.Label(string.Format(o.Title, o.Number), GUILayout.ExpandWidth(false));
            DrawLink(o);
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();

            if (o.IsNumber)
            {
                ModelOptionAttribute a = o.Attribute;
                // the slider works in floats: only a value it moved to is set (the double it was given does not come
                // back from it exactly, and would otherwise be set to its float on every draw)
                float shown = (float)o.Number;
                float moved = GUILayout.HorizontalSlider(shown, (float)a.Min, (float)a.Max);
                if (moved != shown)
                {
                    double x = moved;
                    if (a.Step > 0)
                        x = a.Min + Math.Round((x - a.Min) / a.Step) * a.Step;
                    o.SetNumber(x);
                }

                return;
            }

            // the toggle shows the value the model uses: while a switched group is off, off (each one's own setting is
            // kept, not shown)
            if (v != o.Value)
                o.Switch(v);
        }

        // a toggle's width for its text: KSP's toggle style sizes itself by its box alone, its text drawn past it (over
        // whatever follows on the line)
        private static float ToggleWidth(string text)
        {
            var content = new GUIContent(text);
            return Math.Max(GUI.skin.toggle.CalcSize(content).x, GUI.skin.label.CalcSize(content).x + ToggleBoxWidth);
        }

        // the toggle's box and the gap before its text
        private const float ToggleBoxWidth = 38;

        // the link to an option's illustration window (clicked again: closed), live while its group is off too
        private static void DrawLink(ModelOption o)
        {
            bool enabled = GUI.enabled;
            GUI.enabled = true;
            if (GUILayout.Button(IllustrateLink, LinkStyle))
                pendingIllustration = o;
            GUI.enabled = enabled;
        }

        // the group's box and title row (its fold button, its switch or title); true: open, its note drawn, its options
        // to draw
        private static bool BeginGroup(Section s, bool guiEnabled)
        {
            GUILayout.BeginVertical(GUI.skin.box);
            ModelOptionGroup group = s.Group;
            if (group == null)
                return true;
            ModelOptionGroupAttribute info = group.Info;
            GUILayout.BeginHorizontal();
            if (GUILayout.Button(group.Open ? "-" : "+", GUILayout.Width(24)))
                pendingFold = group;
            if (info.Switch)
            {
                bool on = GUILayout.Toggle(group.On, info.Title, GroupToggleStyle);
                if (on != group.On)
                    group.Switch(on);
            }
            else
            {
                GUILayout.Label(info.Title, GroupTitleStyle);
            }

            if (!group.Open)
                GUILayout.Label(s.Options.Count == 1 ? "(1 option)" : $"({s.Options.Count} options)");
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();
            if (!group.Open)
                return false;

            // a label whenever the group has a note in either state, so a switch flipped mid-frame keeps the controls'
            // count (IMGUI's layout and repaint passes must draw the same)
            if (!string.IsNullOrEmpty(info.Note) || info.Switch && !string.IsNullOrEmpty(info.NoteOff))
                GUILayout.Label((group.On || string.IsNullOrEmpty(info.NoteOff) ? info.Note : info.NoteOff) ?? "");
            GUI.enabled = guiEnabled && group.On;
            return true;
        }

        private static void EndGroup(bool guiEnabled)
        {
            GUI.enabled = guiEnabled;
            GUILayout.EndVertical();
        }

        private static bool ReadBool(ConfigNode node, string key, bool fallback)
        {
            return node != null && node.HasValue(key) && bool.TryParse(node.GetValue(key), out bool v) ? v : fallback;
        }

        private static double ReadDouble(ConfigNode node, string key, double fallback)
        {
            return node != null &&
                   node.HasValue(key) &&
                   double.TryParse(node.GetValue(key), NumberStyles.Float, CultureInfo.InvariantCulture, out double v)
                       ? v
                       : fallback;
        }

        private static GUIStyle groupTitleStyle;
        private static GUIStyle groupToggleStyle;

        private static GUIStyle GroupTitleStyle
        {
            get { return groupTitleStyle ??= new GUIStyle(GUI.skin.label) {fontStyle = FontStyle.Bold}; }
        }

        private static GUIStyle linkStyle;

        private static GUIStyle LinkStyle
        {
            get
            {
                if (linkStyle != null)
                    return linkStyle;
                linkStyle = new GUIStyle(GUI.skin.label) {fontStyle = FontStyle.Italic, stretchWidth = false, wordWrap = false};
                linkStyle.normal.textColor = new Color(0.44f, 0.72f, 1f);
                linkStyle.hover.textColor = Color.white;
                linkStyle.active.textColor = Color.white;
                return linkStyle;
            }
        }

        private static GUIStyle GroupToggleStyle
        {
            get { return groupToggleStyle ??= new GUIStyle(GUI.skin.toggle) {fontStyle = FontStyle.Bold}; }
        }

        private static void Find()
        {
            Assembly asm = typeof(ModelOptions).Assembly;
            Type[] types;
            try
            {
                types = asm.GetTypes();
            }
            catch (ReflectionTypeLoadException e)
            {
                types = e.Types.Where(t => t != null).ToArray();
            }

            // instance members too: an option declared on one is an error, not silently missing
            const BindingFlags flags = BindingFlags.Static | BindingFlags.Instance | BindingFlags.Public |
                                       BindingFlags.NonPublic | BindingFlags.DeclaredOnly;
            var byType = new Dictionary<Type, ModelOptionGroup>();
            var found = new List<ModelOption>();
            var names = new HashSet<string>();
            foreach (Type t in types)
            foreach (MemberInfo m in t.GetFields(flags).Cast<MemberInfo>().Concat(t.GetProperties(flags)))
            {
                if (!(m.GetCustomAttributes(typeof(ModelOptionAttribute), false).FirstOrDefault() is ModelOptionAttribute a))
                    continue;
                // a bad declaration is logged and left out: an exception here would stop the save's settings loading
                try
                {
                    ModelOption option = Make(t, m, a, byType);
                    if (!names.Add(option.Name))
                        throw new ArgumentException($"another model option is named {option.Name}: they would share a save key");
                    option.GroupState?.Options.Add(option);
                    found.Add(option);
                }
                catch (Exception e)
                {
                    FARLogger.Error($"Model option {t.Name}.{m.Name} left out: {e.Message}");
                }
            }

            // the groups by their Order and class name, then the ungrouped
            List<ModelOption> ordered = found.OrderBy(o => o.Group == null)
                                             .ThenBy(o => o.GroupInfo?.Order ?? 0)
                                             .ThenBy(o => o.Group?.FullName ?? "", StringComparer.Ordinal)
                                             .ThenBy(o => o.Attribute.Title, StringComparer.OrdinalIgnoreCase)
                                             .ThenBy(o => o.Name, StringComparer.Ordinal)
                                             .ToList();
            List<ModelOptionGroup> used = ordered.Select(o => o.GroupState).Where(g => g != null).Distinct().ToList();
            foreach (ModelOptionGroup g in used)
            {
                g.Options.Sort((x, y) => ordered.IndexOf(x).CompareTo(ordered.IndexOf(y)));
                if (g.Info.Switch && !names.Add(g.SaveKey))
                    FARLogger.Error($"Model option group {g.Type.Name}: its save key {g.SaveKey} is an option's name; the group's switch is not saved");
            }

            groups = used;
            all = ordered;
            models = ordered.Select(o => o.Model).Distinct().OrderBy(m => m).ToList();
            // the runs in each tab: the groups in their order, then the ungrouped
            sections = new List<Section>();
            foreach (FarModel model in models)
            foreach (ModelOption o in ordered.Where(o => o.Model == model))
            {
                Section last = sections.Count > 0 ? sections[sections.Count - 1] : null;
                if (last == null || last.Model != model || last.Group != o.GroupState)
                    sections.Add(last = new Section(model, o.GroupState));
                last.Options.Add(o);
            }
        }

        private sealed class Section
        {
            public Section(FarModel model, ModelOptionGroup group)
            {
                Model = model;
                Group = group;
            }

            public FarModel Model { get; }
            public ModelOptionGroup Group { get; }
            public List<ModelOption> Options { get; } = new List<ModelOption>();
        }

        private static ModelOption Make(Type t, MemberInfo m, ModelOptionAttribute a, Dictionary<Type, ModelOptionGroup> byType)
        {
            Type mt;
            switch (m)
            {
                case FieldInfo f:
                    if (!f.IsStatic)
                        throw new ArgumentException("it is not static");
                    if (f.IsLiteral || f.IsInitOnly)
                        throw new ArgumentException("it is const or readonly");
                    mt = f.FieldType;
                    break;
                case PropertyInfo p:
                    MethodInfo getter = p.GetGetMethod(true), setter = p.GetSetMethod(true);
                    if (getter == null || setter == null)
                        throw new ArgumentException("it needs a getter and a setter");
                    if (!getter.IsStatic)
                        throw new ArgumentException("it is not static");
                    mt = p.PropertyType;
                    break;
                default:
                    throw new ArgumentException("not a field or property");
            }

            if (mt != typeof(bool) && mt != typeof(double))
                throw new ArgumentException("it is neither a bool nor a double");

            ModelOptionGroup group = null;
            if (a.Group != null && !byType.TryGetValue(a.Group, out group))
            {
                var info = a.Group.GetCustomAttributes(typeof(ModelOptionGroupAttribute), false).FirstOrDefault() as
                               ModelOptionGroupAttribute ??
                           throw new ArgumentException($"its group {a.Group.Name} is not marked ModelOptionGroup");
                byType[a.Group] = group = new ModelOptionGroup(a.Group, info);
            }

            if (mt == typeof(double) && group != null && group.Info.Switch)
                throw new ArgumentException("a double can't be in a switched group");
            return new ModelOption(m, a, group);
        }
    }
}
