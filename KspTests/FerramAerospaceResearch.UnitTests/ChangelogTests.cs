using System;
using System.IO;
using System.Linq;
using FerramAerospaceResearch.Changelog;
using Xunit;

namespace FerramAerospaceResearch.UnitTests
{
    /// <summary>
    /// CHANGELOG.md read by version for the update popup (ChangelogPopup): the headings, which sections a player gets
    /// after an update, and the markdown as rich text.
    /// </summary>
    public class ChangelogTests
    {
        private static readonly string ShippedPath =
            Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "../../../../../GameData/FerramAerospaceResearch/CHANGELOG.md"));

        private static readonly string[] Sample =
        {
            "# FAR changelog",
            "",
            "------------------------master branch---------------------  ",
            "",
            "Unreleased fix [#200](https://example.com/200)  ",
            "",
            "0.17.1.0V \"Maxwell\"------------------------------------  ",
            "",
            "Point release change  ",
            "",
            "0.17.0.0V \"Maxwell\"------------------------------------  ",
            "",
            "Big change one  ",
            "Big change two  ",
            "",
            "0.16.2.0V \"Maskell\"------------------------------------  ",
            "",
            "Older change  ",
            "",
            "0.15V \"Euler\"------------------------------------  ",
            "Features:",
            "Something  ",
            "    Contributed thing  ",
            "",
            "0.14.4v------------------------------------",
            "Oldest  ",
        };

        private static System.Version V(string s) => System.Version.Parse(s);

        [Fact]
        public void HeadingsStartSections()
        {
            var sections = ChangelogFile.Parse(Sample);
            Assert.Equal(new[] { "Unreleased", "0.17.1.0 \"Maxwell\"", "0.17.0.0 \"Maxwell\"", "0.16.2.0 \"Maskell\"", "0.15 \"Euler\"", "0.14.4" },
                         sections.Select(s => s.Title));
            Assert.Null(sections[0].Version);
            Assert.Equal(V("0.17.0.0"), sections[2].Version);
            Assert.Equal(new[] { "Big change one", "Big change two" }, sections[2].Lines);
            Assert.Equal(new[] { "Features:", "Something", "    Contributed thing" }, sections[4].Lines);
        }

        [Fact]
        public void SinceTheLastVersionRunIncludesEverySkippedVersion()
        {
            var sections = ChangelogFile.Parse(Sample);
            var shown = ChangelogFile.Since(sections, V("0.16.2.0"), V("0.17.1.0"));
            Assert.Equal(new[] { "Unreleased", "0.17.1.0 \"Maxwell\"", "0.17.0.0 \"Maxwell\"" }, shown.Select(s => s.Title));
        }

        [Fact]
        public void WithNoLastVersionOnlyTheRunningVersionsOwn()
        {
            var sections = ChangelogFile.Parse(Sample);
            var shown = ChangelogFile.Since(sections, null, V("0.17.0.0"));
            Assert.Equal(new[] { "Unreleased", "0.17.1.0 \"Maxwell\"", "0.17.0.0 \"Maxwell\"" }, shown.Select(s => s.Title));

            shown = ChangelogFile.Since(sections, null, V("0.15.0.0"));
            Assert.Contains(shown, s => s.Title == "0.15 \"Euler\"");
            Assert.DoesNotContain(shown, s => s.Title == "0.14.4");
        }

        [Fact]
        public void ADowngradeShowsNothing()
        {
            var sections = ChangelogFile.Parse(Sample);
            Assert.Empty(ChangelogFile.Since(sections, V("0.17.1.0"), V("0.17.0.0")));
            Assert.Empty(ChangelogFile.Since(sections, V("0.17.0.4"), V("0.17.0.0")));
        }

        [Fact]
        public void MarkdownBecomesRichText()
        {
            Assert.Equal("Fixed <color=#8cc8ff>#190</color>, thanks <color=#8cc8ff>@siimav</color>",
                         ChangelogFile.ToRichText("Fixed [#190](https://github.com/x/y/pull/190), thanks [@siimav](https://github.com/siimav)"));
            Assert.Equal("Set <color=#ffd27f>device = None</color>", ChangelogFile.ToRichText("Set `device = None`"));
            Assert.Equal("a <noparse><</noparse>b> c", ChangelogFile.ToRichText("a <b> c"));

            var section = ChangelogFile.Parse(Sample)[4];
            Assert.Equal("<b>Features:</b>\n• Something\n      • Contributed thing", ChangelogFile.ToRichText(section));

            // a release's note: quoted paragraphs without bullets, then its changes
            var note = new ChangelogSection(null, "Unreleased");
            note.Lines.AddRange(new[] { "> A note, `x`", ">", "> More", "", "A change" });
            Assert.Equal("A note, <color=#ffd27f>x</color>\n\nMore\n\n• A change", ChangelogFile.ToRichText(note));
        }

        /// <summary>The shipped file: unreleased changes (or the running version) first, and 0.17.0.0 found</summary>
        [SkippableFact]
        public void TheShippedChangelogParses()
        {
            Skip.IfNot(File.Exists(ShippedPath), $"no {ShippedPath}");
            var sections = ChangelogFile.Parse(File.ReadAllLines(ShippedPath));
            Assert.True(sections[0].Version is null || sections[0].Version >= ChangelogFile.RunningVersion, sections[0].Title);
            ChangelogSection maxwell = Assert.Single(sections, s => s.Version == V("0.17.0.0"));
            Assert.Contains(maxwell.Lines, l => l.Contains("#174"));
            Assert.All(sections, s => Assert.NotEmpty(s.Lines));
        }
    }
}
