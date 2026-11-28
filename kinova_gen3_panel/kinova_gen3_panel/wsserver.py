"""Stdlib asyncio HTTP + RFC 6455 WebSocket server. No ROS imports."""

import asyncio
import base64
import hashlib
import inspect
import logging
import mimetypes
import os
import struct
import time
import uuid
from pathlib import Path
from typing import Callable, Optional
from urllib.parse import unquote, urlsplit

log = logging.getLogger(__name__)

_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
_MAX_BUFFER = 1 << 20
_TYPES = {
    ".js": "text/javascript",
    ".stl": "model/stl",
    ".dae": "model/vnd.collada+xml",
}


def _same_origin(headers: dict) -> bool:
    """A browser sends Origin: refuse another site's page (it could drive the arm
    from any tab on the operator's machine). No Origin is not a browser: allowed."""
    origin = headers.get("origin")
    if origin is None:
        return True
    host = headers.get("host", "").lower()
    return bool(host) and urlsplit(origin.lower()).netloc == host


class ProtocolError(Exception):
    def __init__(self, code: int, msg: str = ""):
        super().__init__(msg or str(code))
        self.code = code


def accept_key(key: str) -> str:
    return base64.b64encode(hashlib.sha1((key + _GUID).encode()).digest()).decode()


def encode_frame(payload: bytes, opcode: int, mask: bool, fin: bool = True) -> bytes:
    n = len(payload)
    head = bytearray([(0x80 if fin else 0) | opcode])
    m = 0x80 if mask else 0
    if n < 126:
        head.append(m | n)
    elif n < 1 << 16:
        head += bytes([m | 126]) + struct.pack(">H", n)
    else:
        head += bytes([m | 127]) + struct.pack(">Q", n)
    if mask:
        key = os.urandom(4)
        head += key
        payload = _xor(payload, key)
    return bytes(head) + payload


def _xor(data: bytes, key: bytes) -> bytes:
    n = len(data)
    if not n:
        return data
    k = (key * (n // 4 + 1))[:n]
    return (int.from_bytes(data, "big") ^ int.from_bytes(k, "big")).to_bytes(n, "big")


async def read_frame(reader, max_len, require_mask: Optional[bool] = None):
    """Return (fin, opcode, payload). Raises ProtocolError(1002/1009)."""
    b0, b1 = await reader.readexactly(2)
    masked = bool(b1 & 0x80)
    if require_mask is not None and masked != require_mask:
        raise ProtocolError(1002, "bad masking")
    n = b1 & 0x7F
    if n == 126:
        (n,) = struct.unpack(">H", await reader.readexactly(2))
    elif n == 127:
        (n,) = struct.unpack(">Q", await reader.readexactly(8))
    if n > max_len:
        raise ProtocolError(1009, "frame too large")
    key = await reader.readexactly(4) if masked else b""
    payload = await reader.readexactly(n)
    if masked:
        payload = _xor(payload, key)
    return bool(b0 & 0x80), b0 & 0x0F, payload


class WsClient:
    def __init__(self, writer, peer: str):
        self.id = uuid.uuid4().hex[:8]
        self.peer = peer
        self._writer = writer
        self.reason: Optional[str] = None
        self.task = None

    def _drop(self, reason: str) -> None:
        if self.reason is None:
            self.reason = reason
        self._writer.transport.abort()

    async def _send(self, payload: bytes, opcode: int) -> None:
        t = self._writer.transport
        if t.is_closing():
            return
        if t.get_write_buffer_size() > _MAX_BUFFER:
            self._drop("error")
            return
        self._writer.write(encode_frame(payload, opcode, False))

    async def send_text(self, s: str) -> None:
        await self._send(s.encode(), 0x1)

    async def close(self, code: int = 1000) -> None:
        await self._send(struct.pack(">H", code), 0x8)
        self._writer.close()


class PanelServer:
    def __init__(
        self,
        static_root: Path,
        resolve_mesh: Callable[[str], Optional[Path]],
        on_connect,
        on_message,
        on_disconnect,
        max_frame=65536,
        ping_s=2.0,
        dead_s=6.0,
    ):
        self.static_root = Path(static_root).resolve()
        self.resolve_mesh = resolve_mesh
        self.on_connect = on_connect
        self.on_message = on_message
        self.on_disconnect = on_disconnect
        self.max_frame = max_frame
        self.ping_s = ping_s
        self.dead_s = dead_s
        self._server = None
        self._clients: set = set()

    async def start(self, host: str, port: int) -> int:
        self._server = await asyncio.start_server(self._handle, host, port)
        return self._server.sockets[0].getsockname()[1]

    async def stop(self) -> None:
        if self._server is None:
            return
        self._server.close()
        clients = list(self._clients)
        for c in clients:
            c._drop("closed")
        await asyncio.gather(
            *(c.task for c in clients if c.task), return_exceptions=True
        )
        await self._server.wait_closed()
        self._server = None

    async def _call(self, cb, *args) -> None:
        res = cb(*args)
        if inspect.isawaitable(res):
            await res

    async def _call_safe(self, cb, *args) -> None:
        try:
            await self._call(cb, *args)
        except Exception:
            log.exception("panel callback failed")

    async def _handle(self, reader, writer) -> None:
        try:
            head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), 5.0)
            lines = head.decode("latin-1").split("\r\n")
            method, target, _ = lines[0].split(" ", 2)
            headers = {}
            for line in lines[1:]:
                if ":" in line:
                    k, v = line.split(":", 1)
                    headers[k.strip().lower()] = v.strip()
        except Exception:
            writer.close()
            return
        path = urlsplit(target).path
        if (
            path == "/ws"
            and method == "GET"
            and "upgrade" in headers.get("connection", "").lower()
            and headers.get("upgrade", "").lower() == "websocket"
            and "sec-websocket-key" in headers
        ):
            if not _same_origin(headers):
                log.warning(
                    "refused a cross-origin WebSocket from %s", headers["origin"]
                )
                await self._refuse(writer)
                return
            await self._serve_ws(reader, writer, headers["sec-websocket-key"])
        else:
            await self._serve_static(writer, method, path)

    async def _serve_static(self, writer, method: str, raw_path: str) -> None:
        status, ctype, body = 404, "text/plain", b"not found"
        file = None if method in ("GET", "HEAD") else False
        if file is False:
            status, body = 405, b"method not allowed"
        else:
            file = self._locate(unquote(raw_path))
            if file is not None:
                try:
                    body = file.read_bytes()
                    status = 200
                    ctype = (
                        _TYPES.get(file.suffix)
                        or mimetypes.guess_type(file.name)[0]
                        or ("application/octet-stream")
                    )
                except OSError:
                    pass
        reason = {200: "OK", 404: "Not Found", 405: "Method Not Allowed"}[status]
        head = (
            f"HTTP/1.1 {status} {reason}\r\nContent-Type: {ctype}\r\n"
            f"Content-Length: {len(body)}\r\nConnection: close\r\n\r\n"
        ).encode()
        try:
            writer.write(head + (b"" if method == "HEAD" else body))
            await writer.drain()
        except ConnectionError:
            pass
        finally:
            writer.close()

    async def _refuse(self, writer) -> None:
        body = b"cross-origin WebSocket refused"
        try:
            writer.write(
                b"HTTP/1.1 403 Forbidden\r\nContent-Type: text/plain\r\n"
                b"Content-Length: %d\r\nConnection: close\r\n\r\n%s" % (len(body), body)
            )
            await writer.drain()
        except ConnectionError:
            pass
        finally:
            writer.close()

    def _locate(self, path: str) -> Optional[Path]:
        if "\x00" in path or ".." in path.split("/"):
            return None
        if path.startswith("/pkg/"):
            f = self.resolve_mesh(path)
            return f if f is not None and f.is_file() else None
        rel = "index.html" if path == "/" else path.lstrip("/")
        # Containment is decided on the path, not on where it resolves to:
        # colcon --symlink-install installs each web file as a symlink into the
        # source tree. With no ".." segments and no absolute part the path stays
        # inside the root; a symlink in the installed tree is ours to follow.
        try:
            f = self.static_root.joinpath(*[p for p in rel.split("/") if p])
            if f.is_relative_to(self.static_root) and f.is_file():
                return f
        except (ValueError, OSError):
            pass
        return None

    async def _serve_ws(self, reader, writer, key: str) -> None:
        writer.write(
            (
                "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                f"Connection: Upgrade\r\nSec-WebSocket-Accept: {accept_key(key)}\r\n\r\n"
            ).encode()
        )
        peer = writer.get_extra_info("peername")
        client = WsClient(writer, f"{peer[0]}:{peer[1]}" if peer else "?")
        client.task = asyncio.current_task()
        self._clients.add(client)
        last_rx = time.monotonic()

        async def pinger():
            while True:
                await asyncio.sleep(self.ping_s)
                if time.monotonic() - last_rx > self.dead_s:
                    client._drop("timeout")
                    return
                await client._send(b"", 0x9)

        ping_task = asyncio.ensure_future(pinger())
        try:
            await self._call(self.on_connect, client)
            text_parts = None
            while True:
                fin, op, payload = await read_frame(
                    reader, self.max_frame, require_mask=True
                )
                last_rx = time.monotonic()
                if op == 0x8:
                    await client._send(payload[:2], 0x8)
                    break
                if op == 0x9:
                    await client._send(payload, 0xA)
                elif op in (0x1, 0x2, 0x0):
                    if op != 0x0:
                        text_parts = [payload] if op == 0x1 else None
                    elif text_parts is not None:
                        text_parts.append(payload)
                        if sum(map(len, text_parts)) > self.max_frame:
                            raise ProtocolError(1009, "message too large")
                    if fin and text_parts is not None:
                        data = b"".join(text_parts)
                        text_parts = None
                        try:
                            text = data.decode()
                        except UnicodeDecodeError:
                            raise ProtocolError(1007, "invalid utf-8") from None
                        await self._call(self.on_message, client, text)
                    elif fin:
                        text_parts = None
            reason = client.reason or "closed"
        except ProtocolError as e:
            await client._send(struct.pack(">H", e.code), 0x8)
            reason = "error"
        except (asyncio.IncompleteReadError, ConnectionError):
            # The page went away (closed, reset, broken pipe): not a fault.
            reason = client.reason or "closed"
        except Exception:
            if client.reason is None:
                log.exception("websocket client %s failed", client.peer)
            reason = client.reason or "error"
        finally:
            ping_task.cancel()
            self._clients.discard(client)
            writer.close()
        await self._call_safe(self.on_disconnect, client, reason)
