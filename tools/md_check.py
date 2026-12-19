#!/usr/bin/env python3
"""
md_check.py - checks relative file links and GitHub Markdown heading anchors
across all .md files in the repository.

Only the Python standard library is used (Python 3.8+).
"""

import argparse
import os
import re
import sys
import unicodedata
from urllib.parse import unquote

FENCE_RE = re.compile(r"^(\s*)(`{3,}|~{3,})")
HEADING_RE = re.compile(r"^#{1,6}\s+(.*?)\s*#*\s*$")
LINK_RE = re.compile(r"!?\[[^\]]*\]\(([^)]+)\)")
INLINE_CODE_RE = re.compile(r"`+[^`]*`+")


def slugify_github(heading):
    """GitHub-compatible anchor slugification (supports Cyrillic and Unicode)."""
    text = unicodedata.normalize("NFC", heading)
    text = re.sub(r"!?\[([^\]]*)\]\([^)]*\)", r"\1", text)
    text = text.replace("`", "").replace("**", "").replace("*", "").replace("__", "")
    text = text.strip().lower()
    out = []
    for ch in text:
        if ch in (" ", "-"):
            out.append("-")
        elif ch.isalnum() or ch == "_":
            out.append(ch)
    return "".join(out)


def strip_fenced_blocks(lines):
    """Yield (line_no, line_text) outside fenced code blocks."""
    in_fence = None
    for idx, raw in enumerate(lines, 1):
        m = FENCE_RE.match(raw)
        if m:
            marker = m.group(2)
            if in_fence is None:
                in_fence = (marker[0], len(marker))
                continue
            if marker[0] == in_fence[0] and len(marker) >= in_fence[1] and not raw[m.end():].strip():
                in_fence = None
                continue
        if in_fence is None:
            yield idx, raw


def collect_anchors(md_path):
    slugs = set()
    counts = {}
    with open(md_path, encoding="utf-8") as f:
        lines = f.readlines()
    for _, line in strip_fenced_blocks(lines):
        m = HEADING_RE.match(line.strip())
        if not m:
            continue
        base = slugify_github(m.group(1))
        if not base:
            continue
        n = counts.get(base, 0)
        slug = base if n == 0 else "%s-%d" % (base, n)
        counts[base] = n + 1
        slugs.add(slug)
    return slugs


def find_md_files(root):
    out = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in dirnames if d not in (".git", "__pycache__")]
        for fn in sorted(filenames):
            if fn.lower().endswith(".md"):
                out.append(os.path.abspath(os.path.join(dirpath, fn)))
    return sorted(out)


def check_repo(root):
    root = os.path.abspath(root)
    md_files = find_md_files(root)
    anchors = {os.path.normcase(p): collect_anchors(p) for p in md_files}
    errors = []

    for md_path in md_files:
        rel_src = os.path.relpath(md_path, root)
        with open(md_path, encoding="utf-8") as f:
            lines = f.readlines()
        for line_no, line in strip_fenced_blocks(lines):
            cleaned = INLINE_CODE_RE.sub("", line)
            for m in LINK_RE.finditer(cleaned):
                raw_target = m.group(1).strip()
                if not raw_target or raw_target.startswith(("http://", "https://", "mailto:", "tel:")):
                    continue
                if " " in raw_target and not raw_target.startswith("<"):
                    raw_target = raw_target.split()[0]
                raw_target = raw_target.strip("<>")
                if "#" in raw_target:
                    path_part, frag_part = raw_target.split("#", 1)
                else:
                    path_part, frag_part = raw_target, None

                dec_path = unquote(path_part)
                target_abs = (
                    os.path.abspath(os.path.join(os.path.dirname(md_path), dec_path))
                    if dec_path
                    else md_path
                )
                if not os.path.exists(target_abs):
                    errors.append(
                        "%s:%d: broken path %r -> %s does not exist"
                        % (rel_src, line_no, raw_target, os.path.relpath(target_abs, root))
                    )
                    continue

                if frag_part is not None:
                    norm_key = os.path.normcase(target_abs)
                    if os.path.isdir(target_abs):
                        readme_cand = os.path.join(target_abs, "README.md")
                        norm_key = os.path.normcase(readme_cand)
                    if norm_key in anchors:
                        want = unicodedata.normalize("NFC", unquote(frag_part)).lower()
                        if want not in anchors[norm_key]:
                            errors.append(
                                "%s:%d: broken anchor %r (anchor #%s not found in %s)"
                                % (rel_src, line_no, raw_target, want, os.path.relpath(target_abs, root))
                            )
    return md_files, errors


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.strip())
    ap.add_argument("root", nargs="?", default=".", help="repository root directory")
    a = ap.parse_args(argv)
    md_files, errors = check_repo(a.root)
    if errors:
        for err in errors:
            print("ERROR   %s" % err)
        print("md_check: %d broken link(s)/anchor(s) across %d Markdown file(s)"
              % (len(errors), len(md_files)))
        return 1
    print("md_check: OK (%d Markdown file(s), 0 broken links/anchors)" % len(md_files))
    return 0


if __name__ == "__main__":
    sys.exit(main())
