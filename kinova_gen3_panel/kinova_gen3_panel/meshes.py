"""URDF mesh URL rewriting and safe /pkg/ resolution. No ROS imports at import time."""

import re
from pathlib import Path
from typing import Callable, Optional
from urllib.parse import unquote

_FILENAME = re.compile(r"""(<mesh\b[^>]*?(?<![\w:-])filename=)(['"])(.*?)\2""")


def share_of_ament(name: str) -> Optional[str]:
    from ament_index_python.packages import (
        PackageNotFoundError,
        get_package_share_directory,
    )

    try:
        return get_package_share_directory(name)
    except PackageNotFoundError:
        return None


def _file_pkg(path: str):
    """For an absolute path, (pkg, share_prefix, rest) from its last /share/<pkg>/ segment."""
    i = path.rfind("/share/")
    if i < 0:
        return None
    pkg, sep, rest = path[i + len("/share/") :].partition("/")
    if not pkg or not sep:
        return None
    return pkg, path[: i + len("/share/") + len(pkg)], rest


def _file_match(url: str, share_of):
    if not url.startswith("file://"):
        return None
    m = _file_pkg(url[len("file://") :])
    if m is None:
        return None
    pkg, prefix, rest = m
    share = share_of(pkg)
    try:
        if share and Path(share).resolve() == Path(prefix).resolve():
            return pkg, share, rest
    except (ValueError, OSError):
        pass
    return None


def known_shares(urdf: str, share_of: Callable[[str], Optional[str]]) -> dict:
    """Package name -> share dir for every package named by a mesh URL in the URDF."""
    out = {}
    for m in _FILENAME.finditer(urdf):
        url = m.group(3)
        if url.startswith("package://"):
            name = url[len("package://") :].partition("/")[0]
            share = share_of(name) if name else None
            if share:
                out[name] = share
        else:
            hit = _file_match(url, share_of)
            if hit:
                out[hit[0]] = hit[1]
    return out


def rewrite_urls(urdf: str, share_of: Callable[[str], Optional[str]]) -> str:
    def sub(m):
        url = m.group(3)
        if url.startswith("package://"):
            url = "/pkg/" + url[len("package://") :]
        else:
            hit = _file_match(url, share_of)
            if hit:
                url = f"/pkg/{hit[0]}/{hit[2]}"
        return m.group(1) + m.group(2) + url + m.group(2)

    return _FILENAME.sub(sub, urdf)


def resolve(url_path: str, share_of: Callable[[str], Optional[str]]) -> Optional[Path]:
    """Map /pkg/NAME/rel to a real file inside that package share, else None. Never raises."""
    try:
        path = unquote(url_path.split("?", 1)[0].split("#", 1)[0])
        if not path.startswith("/pkg/") or "\x00" in path:
            return None
        name, _, rel = path[len("/pkg/") :].partition("/")
        parts = rel.split("/")
        if not name or not rel or ".." in parts or "" in parts:
            return None
        share = share_of(name)
        if not share:
            return None
        # Containment is decided on the path: with no "..", empty or absolute
        # parts it stays inside the share. colcon --symlink-install installs each
        # mesh as a symlink into the source tree, so the share's own symlinks are
        # followed (resolving and comparing would refuse every one of them).
        root = Path(share)
        f = root.joinpath(*parts)
        return f if f.is_relative_to(root) and f.is_file() else None
    except Exception:
        return None
