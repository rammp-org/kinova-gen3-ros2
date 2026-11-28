"""The panel page must load with no network: every local reference resolves
to a file under web/, and nothing fetches an http(s) URL.

Scan policy for http(s):
- Non-vendor files (index.html and any of our own .js/.css): the whole text,
  comments stripped.
- Vendor CSS: whole text, comments stripped.
- Vendor JS: import specifiers only. Library code legitimately contains URL
  strings that are never fetched (XML namespaces, doc links), so a text scan
  would only produce noise; what the page can load is what the imports,
  the HTML tags and CSS url() reference.
"""

import json
import re
from pathlib import Path

import pytest

WEB = Path(__file__).resolve().parent.parent / "web"
VENDOR = WEB / "vendor"
INDEX = WEB / "index.html"

HTML_COMMENT = re.compile(r"<!--.*?-->", re.S)
BLOCK_COMMENT = re.compile(r"/\*.*?\*/", re.S)
# `//` starts a line comment unless it follows ':' (as in "https://").
LINE_COMMENT = re.compile(r"(?<!:)//[^\n]*")
IMPORT_SPEC = re.compile(
    r"""(?:\bimport\s*(?:[^'"()]*?\bfrom\s*)?|\bexport\s[^'"();]*?\bfrom\s*)['"]([^'"]+)['"]"""
    r"""|\bimport\s*\(\s*['"]([^'"]+)['"]\s*\)"""
)
CSS_URL = re.compile(r"""url\(\s*['"]?([^'")]+?)['"]?\s*\)""")
SCRIPT_TAG = re.compile(r"<script\b([^>]*)>(.*?)</script>", re.S | re.I)
ATTR = re.compile(r"""\b(src|href)\s*=\s*["']([^"']+)["']""", re.I)
HTTP = re.compile(r"https?://", re.I)


def strip_js_comments(text):
    return LINE_COMMENT.sub("", BLOCK_COMMENT.sub("", text))


def is_vendor(path):
    return VENDOR in path.parents


def is_remote(spec):
    return HTTP.match(spec) or spec.startswith("//")


def load_importmap():
    html = HTML_COMMENT.sub("", INDEX.read_text())
    for attrs, body in SCRIPT_TAG.findall(html):
        if "importmap" in attrs:
            return json.loads(body)["imports"]
    pytest.fail("index.html has no import map")


def resolve_import(spec, importer, imports):
    """Return the file a module specifier loads, or None for a remote URL."""
    if is_remote(spec):
        return None
    if spec.startswith(("./", "../", "/")):
        return (importer.parent / spec).resolve()
    if spec in imports:
        return (WEB / imports[spec]).resolve()
    for prefix, target in imports.items():
        if prefix.endswith("/") and spec.startswith(prefix):
            return (WEB / (target + spec[len(prefix) :])).resolve()
    pytest.fail(
        f"{importer.relative_to(WEB)}: bare specifier {spec!r} not in import map"
    )


def imports_of(text):
    return [a or b for a, b in IMPORT_SPEC.findall(strip_js_comments(text))]


def js_files():
    return sorted(WEB.rglob("*.js"))


def css_files():
    return sorted(WEB.rglob("*.css"))


def own_text_files():
    return [INDEX] + [p for p in js_files() + css_files() if not is_vendor(p)]


def test_index_exists():
    assert INDEX.is_file()


def test_import_map_targets_exist():
    for spec, target in load_importmap().items():
        assert not is_remote(target), f"{spec} -> {target} is remote"
        if target.endswith("/"):
            assert (WEB / target).is_dir(), f"{spec} -> {target}"
        else:
            assert (WEB / target).is_file(), f"{spec} -> {target}"


def test_html_tags_resolve_locally():
    html = HTML_COMMENT.sub("", INDEX.read_text())
    for attr, value in ATTR.findall(html):
        if value.startswith(("#", "data:")):
            continue
        assert not is_remote(value), f"index.html {attr}={value}"
        assert (WEB / value).is_file(), f"index.html {attr}={value} missing"


def test_inline_module_imports_resolve():
    imports = load_importmap()
    html = HTML_COMMENT.sub("", INDEX.read_text())
    for attrs, body in SCRIPT_TAG.findall(html):
        if "importmap" in attrs:
            continue
        for spec in imports_of(body):
            target = resolve_import(spec, INDEX, imports)
            assert target and target.is_file(), f"index.html imports {spec}"


@pytest.mark.parametrize("path", js_files(), ids=lambda p: str(p.relative_to(WEB)))
def test_js_imports_resolve(path):
    imports = load_importmap()
    for spec in imports_of(path.read_text()):
        target = resolve_import(spec, path, imports)
        assert target is not None, f"{path.name} imports remote {spec}"
        assert target.is_file(), f"{path.name} imports {spec} -> {target}"
        assert WEB.resolve() in target.parents, f"{path.name}: {spec} leaves web/"


@pytest.mark.parametrize("path", css_files(), ids=lambda p: str(p.relative_to(WEB)))
def test_css_urls_resolve(path):
    css = BLOCK_COMMENT.sub("", path.read_text())
    for spec in CSS_URL.findall(css):
        if spec.startswith(("data:", "#")):
            continue
        assert not is_remote(spec), f"{path.name} url({spec})"
        assert (path.parent / spec).is_file(), f"{path.name} url({spec}) missing"


def test_no_http_urls_outside_comments():
    offenders = []
    for path in own_text_files() + [p for p in css_files() if is_vendor(p)]:
        text = path.read_text()
        text = HTML_COMMENT.sub("", text) if path.suffix == ".html" else text
        text = strip_js_comments(text)
        if HTTP.search(text):
            offenders.append(str(path.relative_to(WEB)))
    for path in js_files():
        if is_vendor(path):
            offenders += [
                f"{path.relative_to(WEB)}: {s}"
                for s in imports_of(path.read_text())
                if is_remote(s)
            ]
    assert not offenders, offenders


def test_google_fonts_replaced():
    css = (VENDOR / "fonts" / "fonts.css").read_text()
    assert css.count("@font-face") == 7
    assert "googleapis" not in INDEX.read_text()
