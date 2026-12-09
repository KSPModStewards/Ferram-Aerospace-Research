using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using UnityEngine;

namespace FerramAerospaceResearch
{
    /// <summary>
    ///     A model option: a static bool field or property that the model options window shows, the save keeps (under the
    ///     member's name) and a save without it starts at the member's initial value. Declared once, on the member, in any
    ///     file of FAR's: the window, the save and the load find it (ModelOptions), so an option added in one place
    ///     touches no list shared with other options.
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

        /// <summary>The toggle's text</summary>
        public string Title { get; }

        /// <summary>What the model does with the option on, shown under the toggle</summary>
        public string WhenOn { get; }

        /// <summary>What it does with the option off, shown under the toggle</summary>
        public string WhenOff { get; }

        /// <summary>The group it is drawn in (a ModelOptionGroup's name); none: drawn first, before the groups</summary>
        public string Group { get; set; } = "";

        /// <summary>Its place in its group, low first (then by name)</summary>
        public int Order { get; set; }

        /// <summary>
        ///     A static method without parameters called after the option is switched in the window, before
        ///     FARDebugValues.ModelChanged: a method of ChangedIn, else of the declaring type
        /// </summary>
        public string Changed { get; set; }

        public Type ChangedIn { get; set; }

        /// <summary>
        ///     A static bool field, property or parameterless method of the declaring type giving the option's default (a
        ///     setting read at load); none: the member's initial value
        /// </summary>
        public string Default { get; set; }
    }

    /// <summary>A group of model options in the window: its title and a note under it, in order (low first)</summary>
    [AttributeUsage(AttributeTargets.Assembly, AllowMultiple = true)]
    public sealed class ModelOptionGroupAttribute : Attribute
    {
        public ModelOptionGroupAttribute(string name, string title)
        {
            Name = name;
            Title = title;
        }

        public string Name { get; }
        public string Title { get; }
        public string Note { get; set; }
        public int Order { get; set; }
    }

    /// <summary>One model option (ModelOptionAttribute) and its member</summary>
    public sealed class ModelOption
    {
        private readonly Func<bool> get;
        private readonly Action<bool> set;
        private readonly Func<bool> defaultValue;
        private readonly Action changed;

        internal ModelOption(MemberInfo member, ModelOptionAttribute a)
        {
            Member = member;
            Attribute = a;
            Type type = member.DeclaringType;
            switch (member)
            {
                case FieldInfo f:
                    get = () => (bool)f.GetValue(null);
                    set = v => f.SetValue(null, v);
                    break;
                case PropertyInfo p:
                    get = () => (bool)p.GetValue(null, null);
                    set = v => p.SetValue(null, v, null);
                    break;
            }

            bool initial = get();
            defaultValue = string.IsNullOrEmpty(a.Default) ? () => initial : BoolGetter(type, a.Default, member);

            if (!string.IsNullOrEmpty(a.Changed))
            {
                Type changedIn = a.ChangedIn ?? type;
                MethodInfo m = changedIn.GetMethod(a.Changed,
                                                   BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic,
                                                   null,
                                                   Type.EmptyTypes,
                                                   null) ??
                               throw new ArgumentException($"Model option {Name}: no static {changedIn.Name}.{a.Changed}()");
                changed = () => m.Invoke(null, null);
            }
        }

        public MemberInfo Member { get; }
        public ModelOptionAttribute Attribute { get; }

        /// <summary>The key it is saved under: the member's name</summary>
        public string Name => Member.Name;

        public string Title => Attribute.Title;
        public string Group => Attribute.Group ?? "";

        public bool Value
        {
            get { return get(); }
        }

        public bool Default
        {
            get { return defaultValue(); }
        }

        /// <summary>Set as from the window: its Changed method called, then FARDebugValues.ModelChanged</summary>
        public void Switch(bool value)
        {
            if (value == get())
                return;
            set(value);
            changed?.Invoke();
            FARDebugValues.OnModelChanged();
        }

        /// <summary>Set as from a save: nothing else told</summary>
        public void Load(bool value)
        {
            set(value);
        }

        private static Func<bool> BoolGetter(Type type, string name, MemberInfo option)
        {
            const BindingFlags flags = BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic;
            FieldInfo f = type.GetField(name, flags);
            if (f != null && f.FieldType == typeof(bool))
                return () => (bool)f.GetValue(null);
            PropertyInfo p = type.GetProperty(name, flags);
            if (p != null && p.PropertyType == typeof(bool))
                return () => (bool)p.GetValue(null, null);
            MethodInfo m = type.GetMethod(name, flags, null, Type.EmptyTypes, null);
            if (m != null && m.ReturnType == typeof(bool))
                return () => (bool)m.Invoke(null, null);
            throw new ArgumentException($"Model option {option.Name}: no static bool {type.Name}.{name}");
        }
    }

    /// <summary>
    ///     Every model option of FAR's (ModelOptionAttribute), found once on first use, with their initial values taken
    ///     then as their defaults; the window's toggles and the save's values made from them
    /// </summary>
    public static class ModelOptions
    {
        private static List<ModelOption> all;
        private static List<ModelOptionGroupAttribute> groups;

        /// <summary>The options in the window's order: ungrouped first, then by group, each by Order then name</summary>
        public static IReadOnlyList<ModelOption> All
        {
            get
            {
                if (all == null)
                    Find();
                return all;
            }
        }

        public static IReadOnlyList<ModelOptionGroupAttribute> Groups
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

        /// <summary>Each option from the node, those it lacks at their defaults</summary>
        public static void Load(ConfigNode node)
        {
            foreach (ModelOption o in All)
                o.Load(node != null && node.HasValue(o.Name) && bool.TryParse(node.GetValue(o.Name), out bool v)
                           ? v
                           : o.Default);
        }

        public static void Save(ConfigNode node)
        {
            foreach (ModelOption o in All)
                node.AddValue(o.Name, o.Value);
        }

        /// <summary>The window's toggles, group by group</summary>
        public static void Draw()
        {
            string group = null;
            foreach (ModelOption o in All)
            {
                if (o.Group != group)
                {
                    if (group != null)
                        GUILayout.EndVertical();
                    group = o.Group;
                    GUILayout.BeginVertical(GUI.skin.box);
                    ModelOptionGroupAttribute g = groups.FirstOrDefault(x => x.Name == group);
                    if (group.Length > 0)
                        GUILayout.Label(g?.Title ?? group, GroupTitleStyle);
                    if (!string.IsNullOrEmpty(g?.Note))
                        GUILayout.Label(g.Note);
                }

                bool v = GUILayout.Toggle(o.Value, o.Title);
                GUILayout.Label(v ? o.Attribute.WhenOn : o.Attribute.WhenOff);
                if (v != o.Value)
                    o.Switch(v);
            }

            if (group != null)
                GUILayout.EndVertical();
        }

        private static GUIStyle groupTitleStyle;

        private static GUIStyle GroupTitleStyle
        {
            get { return groupTitleStyle ??= new GUIStyle(GUI.skin.label) {fontStyle = FontStyle.Bold}; }
        }

        private static void Find()
        {
            Assembly asm = typeof(ModelOptions).Assembly;
            groups = asm.GetCustomAttributes(typeof(ModelOptionGroupAttribute), false)
                        .Cast<ModelOptionGroupAttribute>()
                        .OrderBy(g => g.Order)
                        .ThenBy(g => g.Name, StringComparer.Ordinal)
                        .ToList();

            Type[] types;
            try
            {
                types = asm.GetTypes();
            }
            catch (ReflectionTypeLoadException e)
            {
                types = e.Types.Where(t => t != null).ToArray();
            }

            const BindingFlags flags = BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic |
                                       BindingFlags.DeclaredOnly;
            var found = new List<ModelOption>();
            foreach (Type t in types)
            foreach (MemberInfo m in t.GetFields(flags).Cast<MemberInfo>().Concat(t.GetProperties(flags)))
            {
                if (!(m.GetCustomAttributes(typeof(ModelOptionAttribute), false).FirstOrDefault() is ModelOptionAttribute a))
                    continue;
                Type mt = m is FieldInfo f ? f.FieldType : ((PropertyInfo)m).PropertyType;
                if (mt != typeof(bool))
                    throw new ArgumentException($"Model option {t.Name}.{m.Name} is not a bool");
                found.Add(new ModelOption(m, a));
            }

            // a group's place: ungrouped first, then the declared groups in order, then any undeclared by name
            int GroupRank(string g)
            {
                if (g.Length == 0)
                    return -1;
                int i = groups.FindIndex(x => x.Name == g);
                return i >= 0 ? i : groups.Count;
            }

            all = found.OrderBy(o => GroupRank(o.Group))
                       .ThenBy(o => o.Group, StringComparer.Ordinal)
                       .ThenBy(o => o.Attribute.Order)
                       .ThenBy(o => o.Name, StringComparer.Ordinal)
                       .ToList();

            var names = new HashSet<string>();
            foreach (ModelOption o in all)
                if (!names.Add(o.Name))
                    throw new ArgumentException($"Two model options are named {o.Name}: they would share a save key");
        }
    }
}
