"""Write the players' changelog for a release from its pull requests.

Each pull request worth telling players about starts its description with one sentence for them, no technical
detail:

    Summary for players: Floating craft no longer bounce and spin on the water.

A pull request without that line is left out (CI, tests, refactoring). This script finds the pull requests merged
into the default branch since the latest stable release (their merge commits in HEAD's history, not in the release's
tag), takes each one's summary and writes it, with a link to the pull request, under CHANGELOG.md's
"---master branch---" heading (or, once `python -m buildtools replace` has made that the new version's heading, under
the heading of config.json's version), which the update popup shows. Run it in the release's pull request, after the
others are merged.

The section is updated, not rewritten: a line that links a pull request found here is replaced by its summary (or
dropped, if it has none), and the others are kept, in place: the release's note (quoted, "> " lines, shown as
paragraphs) and any change made without a pull request. New summaries go at the end, oldest merge first.

usage: python .github/scripts/player_changelog.py [--since TAG] [--pr N ...] [--repo OWNER/NAME] [--dry-run]
       [CHANGELOG.md]
  --since    the stable release to start from (default: the repository's latest release)
  --pr       also take these pull requests, merged or not (a preview before they are merged)
  --dry-run  print the section instead of writing it
Needs git and gh (logged in, or GH_TOKEN).
"""

import argparse
import json
import re
import subprocess
import sys

UNRELEASED = re.compile(r"^\s*-{3,}\s*master branch\s*-{3,}\s*$", re.IGNORECASE)
HEADING = re.compile(r'^\s*(\d+(?:\.\d+){1,3})\s*[Vv]?\s*(?:"([^"]*)")?\s*-{3,}\s*$')
SUMMARY = re.compile(r"^\W*summary for players\W*:\W*\s*(.*)$", re.IGNORECASE)
PR_LINK = re.compile(r"\[#(\d+)\]\(https?://github\.com/[^)\s]+/pull/(\d+)\)")


def run(*args, check=True):
    p = subprocess.run(args, capture_output=True, text=True, encoding="utf-8")
    if check and p.returncode != 0:
        sys.exit(f"{' '.join(args)} failed: {p.stderr.strip()}")
    return p


def default_repo():
    url = run("git", "remote", "get-url", "origin").stdout.strip()
    m = re.search(r"github\.com[:/]([^/]+/[^/]+?)(?:\.git)?$", url)
    if not m:
        sys.exit(f"origin ({url}) is not a GitHub repository: give --repo")
    return m.group(1)


def summary(body):
    """The summary for players in a pull request's description: its paragraph after the prefix; None without one"""
    lines = (body or "").replace("\r\n", "\n").split("\n")
    for i, line in enumerate(lines):
        m = SUMMARY.match(line.strip())
        if not m:
            continue
        text = [m.group(1).strip()]
        for more in lines[i + 1:]:
            if not more.strip():
                break
            text.append(more.strip())
        text = " ".join(t for t in text if t).strip()
        return text or None
    return None


def merged_since(repo, since):
    """The pull requests merged into HEAD's history since the tag, oldest merge first"""
    run("git", "rev-parse", "-q", "--verify", f"refs/tags/{since}^{{commit}}")
    prs = json.loads(run("gh", "pr", "list", "-R", repo, "--state", "merged", "--limit", "1000",
                         "--json", "number,title,body,url,mergedAt,mergeCommit").stdout)
    found = []
    for pr in prs:
        sha = (pr.get("mergeCommit") or {}).get("oid")
        if not sha or run("git", "cat-file", "-e", f"{sha}^{{commit}}", check=False).returncode != 0:
            continue
        in_head = run("git", "merge-base", "--is-ancestor", sha, "HEAD", check=False).returncode == 0
        in_tag = run("git", "merge-base", "--is-ancestor", sha, since, check=False).returncode == 0
        if in_head and not in_tag:
            found.append(pr)
    return sorted(found, key=lambda pr: pr["mergedAt"])


def entry(pr, text):
    return f"{text} [#{pr['number']}]({pr['url']})  "


def config_version():
    try:
        with open("config.json", encoding="utf-8") as f:
            v = json.load(f)["variables"]
        return f"{v['VersionMajor']}.{v['VersionMinor']}.{v['VersionBuild']}.{v['VersionRevision']}"
    except (OSError, KeyError, ValueError):
        return None


def section_start(lines):
    """The release's section: "master branch", else the heading of config.json's version (after buildtools replace)"""
    start = next((i for i, line in enumerate(lines) if UNRELEASED.match(line)), None)
    if start is None:
        version = config_version()
        start = next((i for i, line in enumerate(lines)
                      if HEADING.match(line) and HEADING.match(line).group(1) == version), None)
    if start is None:
        sys.exit(f"no ---master branch--- section, nor one for config.json's version ({config_version()})")
    return start


def update(lines, prs):
    """The changelog's lines with the release's section updated from the pull requests"""
    start = section_start(lines)
    end = start + 1
    while end < len(lines) and not (HEADING.match(lines[end]) or UNRELEASED.match(lines[end])):
        end += 1

    texts = {pr["number"]: summary(pr["body"]) for pr in prs}
    done = set()
    kept = []
    for line in lines[start + 1:end]:
        m = PR_LINK.search(line)
        n = int(m.group(1)) if m else None
        if n in texts:
            if texts[n] and n not in done:
                kept.append(entry(next(pr for pr in prs if pr["number"] == n), texts[n]))
            done.add(n)
        else:
            kept.append(line)
    # no doubled blank lines where entries were dropped, none at the ends
    kept = [line for i, line in enumerate(kept) if line.strip() or (i > 0 and kept[i - 1].strip())]
    while kept and not kept[-1].strip():
        kept.pop()
    if kept and kept[0].strip():
        kept.insert(0, "")

    for pr in prs:
        if pr["number"] in done or not texts[pr["number"]]:
            continue
        if kept and kept[-1].strip():
            kept.append("")
        kept.append(entry(pr, texts[pr["number"]]))

    return lines[:start + 1] + kept + [""] + lines[end:]


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("changelog", nargs="?", default="GameData/FerramAerospaceResearch/CHANGELOG.md")
    parser.add_argument("--since")
    parser.add_argument("--pr", type=int, action="append", default=[])
    parser.add_argument("--repo")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    repo = args.repo or default_repo()
    since = args.since or run("gh", "api", f"repos/{repo}/releases/latest", "-q", ".tag_name").stdout.strip()
    prs = merged_since(repo, since)
    for n in args.pr:
        if all(pr["number"] != n for pr in prs):
            prs.append(json.loads(run("gh", "pr", "view", str(n), "-R", repo,
                                      "--json", "number,title,body,url,mergedAt").stdout))
    prs.sort(key=lambda pr: pr.get("mergedAt") or "9999")

    for pr in prs:
        text = summary(pr["body"])
        print(f"#{pr['number']} {pr['title']}: {text or '(no summary for players: left out)'}", file=sys.stderr)

    with open(args.changelog, encoding="utf-8", newline="") as f:
        content = f.read()
    nl = "\r\n" if "\r\n" in content else "\n"
    lines = update(content.replace("\r\n", "\n").split("\n"), prs)
    if args.dry_run:
        start = section_start(lines)
        end = start + 1
        while end < len(lines) and not HEADING.match(lines[end]):
            end += 1
        print("\n".join(lines[start:end]))
        return
    with open(args.changelog, "w", encoding="utf-8", newline="") as f:
        f.write(nl.join(lines))
    print(f"{args.changelog}: since {since}, {sum(1 for pr in prs if summary(pr['body']))} of {len(prs)} pull requests",
          file=sys.stderr)


if __name__ == "__main__":
    main()
