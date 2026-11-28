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
CSS_IMPORT = re.compile(r"""@import\s+['"]([^'"]+)['"]""")
STYLE_TAG = re.compile(r"<style\b[^>]*>(.*?)</style>", re.S | re.I)
STYLE_ATTR = re.compile(r"""\bstyle\s*=\s*(?:"([^"]*)"|'([^']*)')""", re.I)
# import( not directly followed by a quoted string literal (variable, template, ...)
DYNAMIC_IMPORT = re.compile(r"""\bimport\s*\(\s*(?!['"])""")
SCRIPT_TAG = re.compile(r"<script\b([^>]*)>(.*?)</script>", re.S | re.I)
ATTR = re.compile(r"""\b(src|href)\s*=\s*["']([^"']+)["']""", re.I)
HTTP = re.compile(r"https?://", re.I)


def strip_js_comments(text):
    return LINE_COMMENT.sub("", BLOCK_COMMENT.sub("", text))


def is_vendor(path):
    return VENDOR in path.parents


def is_remote(spec):
    return HTTP.match(spec) or spec.startswith("//")


def html_files():
    return sorted(WEB.glob("*.html"))


def html_text(page):
    return HTML_COMMENT.sub("", page.read_text())


def load_importmap(page):
    for attrs, body in SCRIPT_TAG.findall(html_text(page)):
        if "importmap" in attrs:
            return json.loads(body)["imports"]
    pytest.fail(f"{page.name} has no import map")


def css_refs(css):
    """Targets of url(...) and @import "..." in CSS text (data: and # skipped)."""
    css = BLOCK_COMMENT.sub("", css)
    return [
        s
        for s in CSS_URL.findall(css) + CSS_IMPORT.findall(css)
        if not s.startswith(("data:", "#"))
    ]


def resolve_import(spec, importer, imports):
    """Return the file a module specifier loads, or None for a remote URL.

    Raises LookupError for a bare specifier the import map does not cover.
    """
    if is_remote(spec):
        return None
    if spec.startswith(("./", "../", "/")):
        return (importer.parent / spec).resolve()
    if spec in imports:
        return (WEB / imports[spec]).resolve()
    for prefix, target in imports.items():
        if prefix.endswith("/") and spec.startswith(prefix):
            return (WEB / (target + spec[len(prefix) :])).resolve()
    raise LookupError(
        f"{importer.relative_to(WEB)}: bare specifier {spec!r} not in import map"
    )


def imports_of(text):
    return [a or b for a, b in IMPORT_SPEC.findall(strip_js_comments(text))]


def js_files():
    return sorted(WEB.rglob("*.js"))


def css_files():
    return sorted(WEB.rglob("*.css"))


def own_text_files():
    return html_files() + [p for p in js_files() + css_files() if not is_vendor(p)]


def test_index_exists():
    assert INDEX.is_file()


@pytest.mark.parametrize("page", html_files(), ids=lambda p: p.name)
def test_import_map_targets_exist(page):
    for spec, target in load_importmap(page).items():
        assert not is_remote(target), f"{spec} -> {target} is remote"
        if target.endswith("/"):
            assert (WEB / target).is_dir(), f"{spec} -> {target}"
        else:
            assert (WEB / target).is_file(), f"{spec} -> {target}"


@pytest.mark.parametrize("page", html_files(), ids=lambda p: p.name)
def test_html_tags_resolve_locally(page):
    for attr, value in ATTR.findall(html_text(page)):
        if value.startswith(("#", "data:")):
            continue
        assert not is_remote(value), f"{page.name} {attr}={value}"
        assert (WEB / value).is_file(), f"{page.name} {attr}={value} missing"


@pytest.mark.parametrize("page", html_files(), ids=lambda p: p.name)
def test_inline_module_imports_resolve(page):
    imports = load_importmap(page)
    for attrs, body in SCRIPT_TAG.findall(html_text(page)):
        if "importmap" in attrs:
            continue
        code = strip_js_comments(body)
        assert not DYNAMIC_IMPORT.search(code), f"{page.name}: non-literal import()"
        for spec in imports_of(body):
            target = resolve_import(spec, page, imports)
            assert target and target.is_file(), f"{page.name} imports {spec}"


@pytest.mark.parametrize("page", html_files(), ids=lambda p: p.name)
def test_inline_css_refs_resolve(page):
    html = html_text(page)
    blocks = STYLE_TAG.findall(html) + [a or b for a, b in STYLE_ATTR.findall(html)]
    for css in blocks:
        for spec in css_refs(css):
            assert not is_remote(spec), f"{page.name} inline css {spec}"
            assert (WEB / spec).is_file(), f"{page.name} inline css {spec} missing"


@pytest.mark.parametrize("path", js_files(), ids=lambda p: str(p.relative_to(WEB)))
def test_js_imports_resolve(path):
    """Each import must resolve under at least one page's import map."""
    maps = [load_importmap(p) for p in html_files()]
    for spec in imports_of(path.read_text()):
        targets, errors = [], []
        for imports in maps:
            try:
                targets.append(resolve_import(spec, path, imports))
            except LookupError as e:
                errors.append(str(e))
        assert targets, errors[0] if errors else f"{path.name}: no pages"
        assert all(t is not None for t in targets), f"{path.name} remote import {spec}"
        assert any(t.is_file() for t in targets), f"{path.name} imports {spec} missing"
        assert all(
            WEB.resolve() in t.parents for t in targets
        ), f"{path.name}: {spec} leaves web/"


@pytest.mark.parametrize(
    "path",
    [p for p in js_files() if not is_vendor(p)],
    ids=lambda p: str(p.relative_to(WEB)) if isinstance(p, Path) else str(p),
)
def test_no_non_literal_dynamic_import(path):
    # Vendor libraries are exempt: their dynamic imports are not page entry points.
    assert not DYNAMIC_IMPORT.search(strip_js_comments(path.read_text())), path.name


@pytest.mark.parametrize("path", css_files(), ids=lambda p: str(p.relative_to(WEB)))
def test_css_urls_resolve(path):
    for spec in css_refs(path.read_text()):
        assert not is_remote(spec), f"{path.name} {spec}"
        assert (path.parent / spec).is_file(), f"{path.name} {spec} missing"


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
