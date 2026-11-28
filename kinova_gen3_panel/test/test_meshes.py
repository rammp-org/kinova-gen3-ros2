import os

import pytest

from kinova_gen3_panel.meshes import known_shares, resolve, rewrite_urls


@pytest.fixture
def shares(tmp_path):
    k = tmp_path / "share" / "kortex_description"
    (k / "arms/gen3/7dof/meshes").mkdir(parents=True)
    (k / "arms/gen3/7dof/meshes/base_link.STL").write_bytes(b"stl")
    r = tmp_path / "share" / "robotiq_description"
    (r / "meshes").mkdir(parents=True)
    (r / "meshes/a.dae").write_bytes(b"dae")
    (tmp_path / "secret.txt").write_text("x")
    return {"kortex_description": str(k), "robotiq_description": str(r)}, tmp_path


def share_fn(d):
    return lambda name: d.get(name)


URDF = (
    "<robot><link><visual><geometry>"
    '<mesh filename="package://kortex_description/arms/gen3/7dof/meshes/base_link.STL"/>'
    "</geometry></visual>"
    '<visual><mesh filename="package://robotiq_description/meshes/a.dae" scale="1 1 1"/></visual>'
    "<!-- package://kortex_description/x not an attribute --></link></robot>"
)


def test_package_rewrite(shares):
    d, _ = shares
    out = rewrite_urls(URDF, share_fn(d))
    assert (
        'filename="/pkg/kortex_description/arms/gen3/7dof/meshes/base_link.STL"' in out
    )
    assert 'filename="/pkg/robotiq_description/meshes/a.dae" scale="1 1 1"' in out
    assert "<!-- package://kortex_description/x" in out


def test_file_url_rewrite(shares):
    d, tmp = shares
    urdf = (
        f'<mesh filename="file://{d["robotiq_description"]}/meshes/a.dae"/>'
        '<mesh filename="file:///etc/passwd"/>'
        f'<mesh filename="file://{tmp}/secret.txt"/>'
        '<mesh filename="package://kortex_description/arms/gen3/7dof/meshes/base_link.STL"/>'
    )
    out = rewrite_urls(urdf, share_fn(d))
    assert 'filename="/pkg/robotiq_description/meshes/a.dae"' in out
    assert 'filename="file:///etc/passwd"' in out
    assert f'filename="file://{tmp}/secret.txt"' in out


def test_ros_install_file_url():
    # exact real-world form: file:///opt/ros/humble/share/<pkg>/...
    share = "/opt/ros/humble/share/kortex_description"
    urdf = f'<mesh filename="file://{share}/arms/gen3/7dof/meshes/base_link.dae"/>'
    out = rewrite_urls(urdf, lambda n: share if n == "kortex_description" else None)
    assert out == (
        '<mesh filename="/pkg/kortex_description/arms/gen3/7dof/meshes/base_link.dae"/>'
    )
    assert known_shares(urdf, lambda n: share) == {"kortex_description": share}
    # share_of points somewhere else, or unknown package: unchanged
    assert rewrite_urls(urdf, lambda n: "/elsewhere/share/kortex_description") == urdf
    assert rewrite_urls(urdf, lambda n: None) == urdf


def test_known_shares(shares):
    d, _ = shares
    assert known_shares(URDF, share_fn(d)) == d
    assert known_shares(URDF, share_fn({})) == {}


def test_resolve_ok(shares):
    d, _ = shares
    p = resolve(
        "/pkg/kortex_description/arms/gen3/7dof/meshes/base_link.STL", share_fn(d)
    )
    assert p is not None and p.read_bytes() == b"stl"
    assert resolve("/pkg/robotiq_description/meshes/a.dae?v=1", share_fn(d)) is not None


@pytest.mark.parametrize(
    "url",
    [
        "/pkg/kortex_description/../secret.txt",
        "/pkg/kortex_description/../../secret.txt",
        "/pkg/nope/meshes/a.dae",
        "/pkg/kortex_description/missing.STL",
        "/pkg/kortex_description/arms",
        "/pkg/kortex_description",
        "/pkg/",
        "/other/x",
        "/pkg/kortex_description/a\x00b",
        "/pkg/\x00/a",
        "/pkg//etc/passwd",
        "/pkg/kortex_description//etc/passwd",
        "",
    ],
)
def test_resolve_rejects(shares, url):
    d, _ = shares
    assert resolve(url, share_fn(d)) is None


def test_resolve_symlinked_share(tmp_path):
    # colcon build --symlink-install installs every mesh as a symlink into the
    # source tree. The URL path is inside the share, so it is served; only the
    # path (no "..", no empty or absolute parts) decides containment.
    src = tmp_path / "src" / "meshes"
    src.mkdir(parents=True)
    (src / "a.STL").write_bytes(b"stl")
    share = tmp_path / "install" / "share" / "kortex_description"
    (share / "meshes").mkdir(parents=True)
    (share / "meshes" / "a.STL").symlink_to(src / "a.STL")
    (share / "meshes" / "gone.STL").symlink_to(src / "missing.STL")
    (tmp_path / "secret.txt").write_text("x")
    fn = share_fn({"kortex_description": str(share)})
    p = resolve("/pkg/kortex_description/meshes/a.STL", fn)
    assert p is not None and p.read_bytes() == b"stl"
    assert resolve("/pkg/kortex_description/meshes/gone.STL", fn) is None
    assert resolve("/pkg/kortex_description/../../../secret.txt", fn) is None
    assert resolve("/pkg/kortex_description/meshes/../../../../secret.txt", fn) is None


def test_resolve_symlink_within(shares):
    d, tmp = shares
    os.symlink(
        tmp / "share/kortex_description/arms/gen3/7dof/meshes/base_link.STL",
        tmp / "share" / "kortex_description" / "alias.STL",
    )
    assert resolve("/pkg/kortex_description/alias.STL", share_fn(d)) is not None


def test_resolve_never_raises(shares):
    def boom(name):
        raise OSError("x")

    assert resolve("/pkg/kortex_description/a", boom) is None


@pytest.mark.parametrize("exc", [RuntimeError("x"), ImportError("no ament")])
def test_resolve_swallows_any_share_of_error(exc):
    def boom(name):
        raise exc

    assert resolve("/pkg/kortex_description/a", boom) is None


def test_single_quoted_and_non_mesh_attrs():
    urdf = (
        "<mesh filename='package://p/a.dae'/>"
        '<mesh scale="1 1 1" filename="package://p/b.dae"/>'
        '<mesh x-filename="package://p/c.dae"/>'
        '<foo filename="package://p/d.dae"/>'
    )
    out = rewrite_urls(urdf, lambda n: "/s/" + n)
    assert "<mesh filename='/pkg/p/a.dae'/>" in out
    assert 'filename="/pkg/p/b.dae"' in out
    assert 'x-filename="package://p/c.dae"' in out
    assert '<foo filename="package://p/d.dae"/>' in out
