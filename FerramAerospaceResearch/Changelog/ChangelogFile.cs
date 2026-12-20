using System.Collections.Generic;
using System.Text;
using System.Text.RegularExpressions;

namespace FerramAerospaceResearch.Changelog
{
    /// <summary>One version's changes in CHANGELOG.md</summary>
    public sealed class ChangelogSection
    {
        /// <summary>null for the unreleased changes (the "master branch" heading)</summary>
        public System.Version Version { get; }

        /// <summary>0.17.0.0 "Maxwell", or Unreleased</summary>
        public string Title { get; }

        /// <summary>The section's lines as written, blank lines kept, trailing ones dropped</summary>
        public List<string> Lines { get; } = new();

        public ChangelogSection(System.Version version, string title)
        {
            Version = version;
            Title = title;
        }
    }

    /// <summary>
    /// CHANGELOG.md read by version. Each version starts with a line like
    /// <c>0.17.0.0V "Maxwell"------</c>; changes not released yet go under <c>---master branch---</c>, which
    /// <c>python -m buildtools replace</c> turns into the version line at a release (config.json). A testing release's
    /// build splits that section by test release (.github/scripts/testing_changelog.py), so a tester gets the changes
    /// since the test release they last ran.
    /// </summary>
    public static class ChangelogFile
    {
        public const string FileName = "CHANGELOG.md";

        public const string Url =
            "https://github.com/KSPModStewards/Ferram-Aerospace-Research/blob/master/GameData/FerramAerospaceResearch/CHANGELOG.md";

        // 0.17.0.0V "Maxwell"----, 0.14.4v----, 0.15V "Euler"----
        private static readonly Regex VersionHeading =
            new(@"^\s*(\d+(?:\.\d+){1,3})\s*[Vv]?\s*(?:""([^""]*)"")?\s*-{3,}\s*$");

        private static readonly Regex UnreleasedHeading =
            new(@"^\s*-{3,}\s*master branch\s*-{3,}\s*$", RegexOptions.IgnoreCase);

        private static readonly Regex Link = new(@"\[([^\]]+)\]\([^)\s]+\)");
        private static readonly Regex Code = new(@"`([^`]+)`");
        private static readonly Regex Bold = new(@"\*\*([^*]+)\*\*");

        public static System.Version RunningVersion { get; } =
            new(Version.Major, Version.Minor, Version.Build, Version.Revision);

        /// <summary>The sections in file order (newest first); lines before the first heading are skipped</summary>
        public static List<ChangelogSection> Parse(IEnumerable<string> lines)
        {
            var sections = new List<ChangelogSection>();
            ChangelogSection current = null;
            foreach (string raw in lines)
            {
                string line = raw.TrimEnd();
                Match match = VersionHeading.Match(line);
                if (match.Success)
                {
                    string number = match.Groups[1].Value;
                    string title = match.Groups[2].Success ? $"{number} \"{match.Groups[2].Value}\"" : number;
                    current = new ChangelogSection(System.Version.Parse(number), title);
                    sections.Add(current);
                    continue;
                }

                if (UnreleasedHeading.IsMatch(line))
                {
                    current = new ChangelogSection(null, "Unreleased");
                    sections.Add(current);
                    continue;
                }

                // no leading blank lines
                if (current is null || (current.Lines.Count == 0 && line.Length == 0))
                    continue;
                current.Lines.Add(line);
            }

            foreach (ChangelogSection section in sections)
            {
                List<string> l = section.Lines;
                while (l.Count > 0 && l[l.Count - 1].Length == 0)
                    l.RemoveAt(l.Count - 1);
            }

            sections.RemoveAll(s => s.Lines.Count == 0);
            return sections;
        }

        /// <summary>
        /// The sections to show a player last running <paramref name="lastSeen"/> who now runs
        /// <paramref name="running"/>: those newer than <paramref name="lastSeen"/>, the unreleased ones included. With
        /// no last version (FAR before this popup, or a new install) the running version's own and the unreleased ones.
        /// None after a downgrade.
        /// </summary>
        public static List<ChangelogSection> Since(
            IEnumerable<ChangelogSection> sections,
            System.Version lastSeen,
            System.Version running
        )
        {
            var result = new List<ChangelogSection>();
            if (lastSeen != null && Normalized(lastSeen) > Normalized(running))
                return result;

            foreach (ChangelogSection section in sections)
            {
                if (section.Version is null ||
                    (lastSeen is null ? Normalized(section.Version) >= Normalized(running) : Normalized(section.Version) > Normalized(lastSeen)))
                    result.Add(section);
            }

            return result;
        }

        // 0.15 and 0.15.0.0 compare equal: System.Version has -1 for missing parts
        private static System.Version Normalized(System.Version v)
        {
            return new System.Version(v.Major, v.Minor, v.Build < 0 ? 0 : v.Build, v.Revision < 0 ? 0 : v.Revision);
        }

        /// <summary>
        /// One CHANGELOG.md line as TextMeshPro rich text: links as their text, <c>code</c> and <c>**bold**</c> styled,
        /// and any '&lt;' of its own kept from being read as a tag.
        /// </summary>
        public static string ToRichText(string line)
        {
            string text = line.Replace("<", "<noparse><</noparse>");
            text = Link.Replace(text, "<color=#8cc8ff>$1</color>");
            text = Code.Replace(text, "<color=#ffd27f>$1</color>");
            text = Bold.Replace(text, "<b>$1</b>");
            return text;
        }

        /// <summary>
        /// A section's lines as one rich text block, each change a bullet; a line quoted ("&gt; ", a release's note
        /// about it) a paragraph of its own, no bullet
        /// </summary>
        public static string ToRichText(ChangelogSection section)
        {
            var sb = new StringBuilder();
            foreach (string line in section.Lines)
            {
                if (sb.Length > 0)
                    sb.Append('\n');
                if (line.Length == 0)
                    continue;

                string trimmed = line.TrimStart();
                bool indented = trimmed.Length < line.Length;
                if (trimmed.StartsWith(">"))
                {
                    sb.Append(ToRichText(trimmed.Substring(1).TrimStart()));
                    continue;
                }

                if (trimmed.StartsWith("- ") || trimmed.StartsWith("* "))
                    trimmed = trimmed.Substring(2);

                // the older versions' "Features:" and "Bugfixes:" groups
                if (!indented && trimmed.EndsWith(":"))
                    sb.Append("<b>").Append(ToRichText(trimmed)).Append("</b>");
                else
                    sb.Append(indented ? "      • " : "• ").Append(ToRichText(trimmed));
            }

            return sb.ToString();
        }
    }
}
