import asyncio
import json
import struct
from contextlib import asynccontextmanager

from kinova_gen3_panel.wsserver import PanelServer, accept_key
from ws_client import connect


@asynccontextmanager
async def running(static_root, **kw):
    events = []

    async def on_message(c, text):
        events.append(("msg", text))
        await c.send_text(text)

    srv = PanelServer(
        static_root,
        lambda p: None,
        on_connect=lambda c: events.append(("connect", None)),
        on_message=on_message,
        on_disconnect=lambda c, reason: events.append(("disc", reason)),
        **kw,
    )
    port = await srv.start("127.0.0.1", 0)
    try:
        yield port, events
    finally:
        await srv.stop()


async def wait_for_event(events, kind, timeout=0.5):
    async def poll():
        while True:
            for e in events:
                if e[0] == kind:
                    return e[1]
            await asyncio.sleep(0.01)

    return await asyncio.wait_for(poll(), timeout)


def run(coro):
    return asyncio.run(coro)


def test_handshake_accept_key():
    assert accept_key("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="


def test_text_roundtrip_and_disconnect_reasons(tmp_path):
    async def main():
        async with running(tmp_path) as (port, events):
            c = await connect(port)
            await c.send_json({"a": 1})
            assert await c.recv_json() == {"a": 1}
            await c.close()
            assert await wait_for_event(events, "disc") == "closed"
        async with running(tmp_path) as (port, events):
            c = await connect(port)
            await wait_for_event(events, "connect")
            c.drop()
            assert await wait_for_event(events, "disc") in ("closed", "error")

    run(main())


def test_silent_client_times_out(tmp_path):
    async def main():
        async with running(tmp_path, ping_s=0.1, dead_s=0.3) as (port, events):
            c = await connect(port)
            await wait_for_event(events, "connect")
            c.go_silent()
            assert await wait_for_event(events, "disc") == "timeout"

    run(main())


def test_fragmented_text_reassembled(tmp_path):
    async def main():
        async with running(tmp_path) as (port, events):
            c = await connect(port)
            await c.send_raw(b'{"a":', 0x1, fin=False)
            await c.send_raw(b"1", 0x0, fin=False)
            await c.send_raw(b"}", 0x0, fin=True)
            assert await c.recv_json() == {"a": 1}

    run(main())


def test_binary_frame_ignored(tmp_path):
    async def main():
        async with running(tmp_path) as (port, events):
            c = await connect(port)
            await c.send_raw(b"\x00\x01", 0x2)
            await c.send_json({"still": "up"})
            assert await c.recv_json() == {"still": "up"}
            assert [e for e in events if e[0] == "msg"] == [
                ("msg", json.dumps({"still": "up"}))
            ]

    run(main())


def test_oversized_frame_closes(tmp_path):
    async def main():
        async with running(tmp_path, max_frame=100) as (port, events):
            c = await connect(port)
            await c.send_raw(b"x" * 101)
            assert await c.recv_close_code() == 1009
            assert await wait_for_event(events, "disc") == "error"

    run(main())


def test_unmasked_client_frame_closes(tmp_path):
    async def main():
        async with running(tmp_path) as (port, events):
            c = await connect(port)
            await c.send_raw(b"hi", mask=False)
            assert await c.recv_close_code() == 1002

    run(main())


async def http_get(port, target, method="GET"):
    r, w = await asyncio.open_connection("127.0.0.1", port)
    w.write(f"{method} {target} HTTP/1.1\r\nHost: x\r\n\r\n".encode())
    data = await r.read()
    w.close()
    head, _, body = data.partition(b"\r\n\r\n")
    return int(head.split()[1]), head.decode().lower(), body


def test_static_and_traversal(tmp_path):
    root = tmp_path / "web"
    root.mkdir()
    (root / "index.html").write_text("<h1>hi</h1>")
    (root / "app.js").write_text("1")
    (tmp_path / "setup.py").write_text("secret")

    async def main():
        async with running(root) as (port, _):
            status, _, body = await http_get(port, "/")
            assert (status, body) == (200, b"<h1>hi</h1>")
            status, head, _ = await http_get(port, "/app.js")
            assert status == 200 and "content-type: text/javascript" in head
            status, head, body = await http_get(port, "/", "HEAD")
            assert status == 200 and body == b""
            for bad in (
                "/../setup.py",
                "/%2e%2e/setup.py",
                "/pkg/x/../../etc/passwd",
                "/nope",
                "/%00",
            ):
                assert (await http_get(port, bad))[0] == 404, bad

    run(main())


def test_frame_header_sizes():
    from kinova_gen3_panel.wsserver import encode_frame

    assert encode_frame(b"x" * 126, 1, False)[1] == 126
    assert encode_frame(b"x" * 70000, 1, False)[1] == 127
    assert struct.unpack(">Q", encode_frame(b"x" * 70000, 1, False)[2:10])[0] == 70000


def test_dotdot_guard_direct(tmp_path):
    (tmp_path / "sub").mkdir()
    (tmp_path / "index.html").write_text("x")
    srv = PanelServer(tmp_path, lambda p: None, None, None, None)
    assert srv._locate("/index.html") is not None
    # would resolve inside the root if ".." were followed
    assert srv._locate("/sub/../index.html") is None


def test_live_client_not_timed_out(tmp_path):
    async def main():
        async with running(tmp_path, ping_s=0.1, dead_s=0.3) as (port, events):
            c = await connect(port)
            end = asyncio.get_running_loop().time() + 1.0
            while asyncio.get_running_loop().time() < end:
                try:
                    await c.recv_json(timeout=0.05)  # answers pings with pongs
                except asyncio.TimeoutError:
                    pass
            assert not [e for e in events if e[0] == "disc"]
            await c.send_json({"ok": 1})
            assert await c.recv_json() == {"ok": 1}

    run(main())


def test_fragmented_message_capped(tmp_path):
    async def main():
        async with running(tmp_path, max_frame=100) as (port, events):
            c = await connect(port)
            for i in range(3):
                await c.send_raw(b"x" * 60, 0x1 if i == 0 else 0x0, fin=False)
            assert await c.recv_close_code() == 1009
            assert await wait_for_event(events, "disc") == "error"

    run(main())


def test_invalid_utf8_closes_1007(tmp_path):
    async def main():
        async with running(tmp_path) as (port, events):
            c = await connect(port)
            await c.send_raw(b"\xff\xfe")
            assert await c.recv_close_code() == 1007

    run(main())


def test_stop_fires_disconnect_before_returning(tmp_path):
    async def main():
        events = []
        srv = PanelServer(
            tmp_path,
            lambda p: None,
            on_connect=lambda c: events.append("connect"),
            on_message=lambda c, t: None,
            on_disconnect=lambda c, r: events.append(("disc", r)),
        )
        port = await srv.start("127.0.0.1", 0)
        await connect(port)
        while "connect" not in events:
            await asyncio.sleep(0.01)
        await srv.stop()
        assert events.count(("disc", "closed")) == 1

    run(main())


def test_disconnect_once_when_callbacks_raise(tmp_path):
    async def main():
        events = []

        def boom(c, t):
            raise RuntimeError("x")

        def bad_disc(c, r):
            events.append(r)
            raise RuntimeError("y")

        srv = PanelServer(tmp_path, lambda p: None, lambda c: None, boom, bad_disc)
        port = await srv.start("127.0.0.1", 0)
        c = await connect(port)
        await c.send_json({"a": 1})
        for _ in range(50):
            if events:
                break
            await asyncio.sleep(0.01)
        await srv.stop()
        assert events == ["error"]

    run(main())


def test_symlinked_static_files_served(tmp_path):
    # colcon build --symlink-install installs each web file as a symlink into the
    # source tree: the served path is inside the root even though the target isn't.
    src = tmp_path / "src"
    (src / "vendor/three/build").mkdir(parents=True)
    (src / "index.html").write_text("<h1>hi</h1>")
    (src / "vendor/three/build/three.module.js").write_text("export {}")
    root = tmp_path / "share" / "web"
    (root / "vendor/three/build").mkdir(parents=True)
    (root / "index.html").symlink_to(src / "index.html")
    (root / "vendor/three/build/three.module.js").symlink_to(
        src / "vendor/three/build/three.module.js"
    )
    (root / "dangling.js").symlink_to(src / "missing.js")
    (tmp_path / "setup.py").write_text("secret")

    async def main():
        async with running(root) as (port, _):
            status, _, body = await http_get(port, "/")
            assert (status, body) == (200, b"<h1>hi</h1>")
            status, head, body = await http_get(
                port, "/vendor/three/build/three.module.js"
            )
            assert status == 200 and body == b"export {}"
            assert "content-type: text/javascript" in head
            for bad in (
                "/dangling.js",
                "/../setup.py",
                "/%2e%2e/setup.py",
                "/vendor/../../setup.py",
                "//etc/passwd",
                "/%00",
            ):
                assert (await http_get(port, bad))[0] == 404, bad

    run(main())


async def ws_upgrade(port, headers):
    r, w = await asyncio.open_connection("127.0.0.1", port)
    w.write(
        (
            "GET /ws HTTP/1.1\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
            "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
            "Sec-WebSocket-Version: 13\r\n" + headers + "\r\n"
        ).encode()
    )
    head = await asyncio.wait_for(r.readuntil(b"\r\n\r\n"), 2.0)
    w.close()
    return int(head.split()[1])


def test_ws_origin_check(tmp_path):
    async def main():
        async with running(tmp_path) as (port, events):
            host = f"Host: 10.0.0.5:{port}\r\n"
            same = f"Origin: http://10.0.0.5:{port}\r\n"
            assert await ws_upgrade(port, host + same) == 101
            assert await ws_upgrade(port, host.upper() + same) == 101
            assert await ws_upgrade(port, host) == 101  # no Origin: not a browser
            for origin in (
                "http://evil.example",
                f"http://10.0.0.5:{port + 1}",
                f"http://evil.example:{port}",
                "null",
            ):
                code = await ws_upgrade(port, host + f"Origin: {origin}\r\n")
                assert code == 403, origin
            # an Origin with no Host to compare against is refused too
            assert await ws_upgrade(port, same) == 403
            await asyncio.sleep(0.05)
            assert sum(1 for e in events if e[0] == "connect") == 3

    run(main())


def test_tcp_reset_is_a_quiet_disconnect(tmp_path, caplog):
    import socket

    async def main():
        async with running(tmp_path) as (port, events):
            c = await connect(port)
            await wait_for_event(events, "connect")
            sock = c.writer.get_extra_info("socket")
            sock.setsockopt(
                socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0)
            )
            c.writer.transport.abort()  # close with linger 0: the peer sees a RST
            assert await wait_for_event(events, "disc", 2.0) in ("closed", "error")

    with caplog.at_level("DEBUG", logger="kinova_gen3_panel.wsserver"):
        run(main())
    errors = [r for r in caplog.records if r.levelname in ("ERROR", "CRITICAL")]
    assert not errors, [r.getMessage() for r in errors]
    assert not [r for r in caplog.records if r.exc_info], "logged a traceback"
