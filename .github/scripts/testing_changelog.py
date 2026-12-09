"""Split a testing release's changelog section by test release.

After `python -m buildtools replace` the newest section of CHANGELOG.md is this release's (0.17.0.4V "Maxwell"---)
and holds every change since the last stable release. Each earlier test release on the same stable one (its tag,
v0.17.0.3_testing, is the merge it was built from) gets back a section of the changes it brought that this release
still has, so the update popup shows a tester only what is new since the test release they last ran. A stable
release needs nothing: master never has these sections, so its own has everything.

usage: python testing_changelog.py GameData/FerramAerospaceResearch/CHANGELOG.md 0.17.0.4
"""

import re
import subprocess
import sys

HEADING = re.compile(r'^\s*(\d+(?:\.\d+){1,3})\s*[Vv]?\s*(?:"([^"]*)")?\s*-{3,}\s*$')
UNRELEASED = re.compile(r"^\s*-{3,}\s*master branch\s*-{3,}\s*$", re.IGNORECASE)
# where a test release's source keeps the changelog (README.md before it moved)
SOURCES = ("GameData/FerramAerospaceResearch/CHANGELOG.md", "README.md")


def key(line):
    return line.strip()


def section(lines, is_heading):
    """(heading index, end) of the first section whose heading is_heading takes, or None"""
    for i, line in enumerate(lines):
        if is_heading(line):
            end = i + 1
            while end < len(lines) and not (HEADING.match(lines[end]) or UNRELEASED.match(lines[end])):
                end += 1
            return i, end
    return None


def git(*args):
    return subprocess.run(["git", *args], capture_output=True, text=True, encoding="utf-8")


def unreleased_changes(tag):
    """The changes under "master branch" in a test release's source"""
    for path in SOURCES:
        shown = git("show", f"{tag}:{path}")
        if shown.returncode != 0:
            continue
        lines = shown.stdout.splitlines()
        found = section(lines, UNRELEASED.match)
        if found:
            return [line for line in lines[found[0] + 1:found[1]] if line.strip()]
    print(f"::warning::no changelog in {tag}", file=sys.stderr)
    return []


def tidy(lines):
    """No leading, trailing or doubled blank lines"""
    result = []
    for line in lines:
        if line.strip() or (result and result[-1].strip()):
            result.append(line)
    while result and not result[-1].strip():
        result.pop()
    return result


def main(path, version):
    stable, revision = version.rsplit(".", 1)
    tag = re.compile(rf"v{re.escape(stable)}\.(\d+)_testing")
    earlier = sorted(
        (int(m.group(1)), t)
        for t in git("tag", "--list", f"v{stable}.*_testing").stdout.split()
        if (m := tag.fullmatch(t)) and int(m.group(1)) < int(revision)
    )

    with open(path, encoding="utf-8", newline="") as f:
        text = f.read()
    newline = "\r\n" if "\r\n" in text else "\n"
    lines = text.splitlines()

    found = section(lines, lambda line: (m := HEADING.match(line)) is not None and m.group(1) == version)
    # none when master has no "master branch" section (a stable release's commit, until a change adds one back)
    if not found:
        print(f"::warning::no {version} heading in {path}: its changelog is not split")
        return
    start, end = found
    changes = lines[start + 1:end]
    current = {key(line) for line in changes if line.strip()}

    # oldest first: each takes the changes no earlier one had
    seen = set()
    sections = []
    for number, t in earlier:
        brought = [line for line in unreleased_changes(t) if key(line) in current and key(line) not in seen]
        seen.update(key(line) for line in brought)
        if brought:
            sections.append((lines[start].replace(version, f"{stable}.{number}", 1), brought))
    sections.append((lines[start], [line for line in changes if key(line) not in seen]))

    out = lines[:start]
    for heading, body in reversed(sections):
        out += [heading, ""] + tidy(body) + [""]
    out += lines[end:]
    with open(path, "w", encoding="utf-8", newline="") as f:
        f.write(newline.join(out) + (newline if text.endswith(("\n", "\r")) else ""))
    print(f"{path}: {version}'s changes split over " + ", ".join(h.split("V", 1)[0].strip() for h, _ in reversed(sections)))


if __name__ == "__main__":
    main(*sys.argv[1:])
