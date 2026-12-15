# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Yaolin Dong
"""Check the bilingual guides without a network connection or a controller."""
from pathlib import Path
import re
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
GITHUB = "https://github.com/YaolinDong/infrabot-sdk/blob/main/"


def headings(path):
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("#"):
            title = line.lstrip("# ").strip().lower()
            yield re.sub(r"[^\w -]", "", title).replace(" ", "-")


def check_links(path):
    # Ignore inline types such as list[float](7).
    text = re.sub(r"```.*?```|`[^`\n]+`", "", path.read_text(encoding="utf-8"), flags=re.DOTALL)
    for href in re.findall(r"\]\(([^)\s]+)\)", text):
        base = path.parent
        if href.startswith(GITHUB):
            href = href[len(GITHUB):]
            base = ROOT
        link = urlsplit(href)
        if link.scheme or link.netloc:
            continue
        target = base / unquote(link.path) if link.path else path
        assert target.exists(), (path, href)
        if link.fragment and target.suffix == ".md":
            assert unquote(link.fragment) in headings(target), (path, href)


def commands(text):
    return re.findall(r"^ *```(?:bash|sh)\n(.*?)^ *```", text, re.MULTILINE | re.DOTALL)


def rows(name, pattern):
    return re.findall(pattern, (DOCS / name).read_text(encoding="utf-8"), re.MULTILINE)


def check_guides():
    pages = set(DOCS.rglob("*.md"))
    for path in pages | {ROOT / "README.md", ROOT / "README.zh-CN.md"}:
        check_links(path)
    for path in pages:
        # Doxygen supplies its own language switch for the four reference home pages.
        if path.parent == DOCS / "reference" and path.name.startswith("mainpage"):
            continue
        en = path.with_name(path.name.replace(".zh-CN.md", ".md"))
        zh = en.with_suffix(".zh-CN.md")
        assert en in pages and zh in pages, path
        if path == zh:
            continue
        english = en.read_text(encoding="utf-8")
        chinese = zh.read_text(encoding="utf-8")
        assert f"]({zh.name})" in english and f"]({en.name})" in chinese, path
        assert commands(english) == commands(chinese), path
    for stem, pattern in (
        ("examples", r"^\| (\d\d) \| `(\w+)` \|"),
        ("protocol", r"^\| `(0x[0-9a-fA-F]+)` \| `(\w+)` \|"),
    ):
        en = rows(stem + ".md", pattern)
        assert en and en == rows(stem + ".zh-CN.md", pattern), stem


if __name__ == "__main__":
    check_guides()
    print("Bilingual guides, local links, shell commands, examples and protocol tables passed.")
