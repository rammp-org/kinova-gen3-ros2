"""Minimal RFC 6455 test client."""

import asyncio
import base64
import json
import os
import struct

from kinova_gen3_panel.wsserver import encode_frame, read_frame


class Client:
    def __init__(self, reader, writer):
        self.reader = reader
        self.writer = writer

    async def send_raw(self, payload: bytes, opcode=0x1, mask=True, fin=True):
        self.writer.write(encode_frame(payload, opcode, mask, fin))
        await self.writer.drain()

    async def send_json(self, obj):
        await self.send_raw(json.dumps(obj).encode())

    async def recv_frame(self, timeout=2.0):
        return await asyncio.wait_for(read_frame(self.reader, 1 << 24), timeout)

    async def recv_json(self, timeout=2.0):
        while True:
            _fin, opcode, payload = await self.recv_frame(timeout)
            if opcode == 0x1:
                return json.loads(payload)
            if opcode == 0x9:
                await self.send_raw(payload, 0xA)

    async def recv_close_code(self, timeout=2.0):
        while True:
            _fin, opcode, payload = await self.recv_frame(timeout)
            if opcode == 0x8:
                return struct.unpack(">H", payload[:2])[0]

    async def close(self):
        await self.send_raw(struct.pack(">H", 1000), 0x8)
        self.writer.close()

    def drop(self):
        self.writer.transport.abort()

    def go_silent(self):
        """Keep the socket open but never read or write again (a pulled network)."""


async def connect(port) -> Client:
    reader, writer = await asyncio.open_connection("127.0.0.1", port)
    key = base64.b64encode(os.urandom(16)).decode()
    writer.write(
        (
            f"GET /ws HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\n"
            f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        ).encode()
    )
    head = await reader.readuntil(b"\r\n\r\n")
    assert head.startswith(b"HTTP/1.1 101"), head
    return Client(reader, writer)
