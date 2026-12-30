#!/usr/bin/env python3
"""Check local paths and heading anchors in the reader-facing Markdown guides."""

import re
import sys
from pathlib import Path
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]


def heading_anchors(text):
    anchors = set()
    counts = {}
    # Remove fenced examples so sample headings are not treated as document headings.
    text = re.sub(r"```.*?```", "", text, flags=re.S)
    for heading in re.findall(r"^#{1,6}\s+(.+?)\s*#*\s*$", text, re.M):
        slug = re.sub(r"[^\w\- ]", "", heading.lower()).replace(" ", "-")
        count = counts.get(slug, 0)
        counts[slug] = count + 1
        anchors.add(f"{slug}-{count}" if count else slug)
    return anchors


def check():
    files = [ROOT / "README.md", ROOT / "src/README.md", *sorted((ROOT / "docs").rglob("*.md"))]
    files.append(ROOT / "foxglove/README.md")
    errors = []
    checked = 0
    for source in files:
        text = source.read_text()
        for target in re.findall(r"!?\[[^\]]*\]\(([^\s)]+)(?:\s+[^)]*)?\)", text):
            url = urlsplit(target.strip("<>"))
            if url.scheme or url.netloc:
                continue
            path = unquote(url.path)
            destination = (
                (ROOT / path.lstrip("/")) if path.startswith("/") else source.parent / path
            )
            destination = destination.resolve()
            checked += 1
            if not destination.exists():
                errors.append(f"{source.relative_to(ROOT)}: missing {target}")
            elif url.fragment and destination.suffix == ".md":
                if unquote(url.fragment) not in heading_anchors(destination.read_text()):
                    errors.append(f"{source.relative_to(ROOT)}: missing heading {target}")
    for error in errors:
        print(error, file=sys.stderr)
    if errors:
        return 1
    print(f"Documentation checks passed: {len(files)} guides, {checked} local links/anchors.")
    return 0


if __name__ == "__main__":
    sys.exit(check())
