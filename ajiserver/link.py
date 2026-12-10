"""Packet framing and mux demultiplexing for one client connection."""
from __future__ import annotations

import asyncio
import logging

from .protocol import MAX_PACKET, MUX_CMD, MUX_FIFO_BASE, MUX_NOTIFY, packet_header

log = logging.getLogger(__name__)


class ByteStream:
    """In-order byte queue for one inbound FIFO mux (TDI on 4, TMS on 5, ...)."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.cond = asyncio.Condition()
        self.closed = False
        # Bytes to buffer before the read loop stops reading the socket (TCP
        # backpressure); None = unlimited.  Set only while a command is consuming
        # this FIFO: a command's data can arrive before the command packet, so a
        # limit at any other time could deadlock.
        self.limit: int | None = None

    async def set_limit(self, limit: int | None) -> None:
        async with self.cond:
            self.limit = limit
            self.cond.notify_all()

    async def feed(self, data: bytes) -> None:
        async with self.cond:
            await self.cond.wait_for(
                lambda: self.limit is None or len(self.buf) < self.limit or self.closed)
            self.buf += data
            self.cond.notify_all()

    async def close(self) -> None:
        async with self.cond:
            self.closed = True
            self.cond.notify_all()

    async def read(self, n: int) -> bytes:
        if n == 0:
            return b""
        async with self.cond:
            await self.cond.wait_for(lambda: len(self.buf) >= n or self.closed)
            if len(self.buf) < n:
                raise ConnectionError("connection closed while waiting for FIFO data")
            out = bytes(self.buf[:n])
            del self.buf[:n]
            self.cond.notify_all()                  # room for a blocked feed()
            return out


class Link:
    def __init__(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        self.r = reader
        self.w = writer
        self.commands: asyncio.Queue[bytes | None] = asyncio.Queue()
        self.fifos = [ByteStream() for _ in range(12)]     # mux 4..15
        self._out = bytearray()          # packets queued until drain()
        self.peer = writer.get_extra_info("peername")

    # ---------------------------------------------------------------- receive
    async def read_loop(self) -> None:
        try:
            while True:
                hdr = await self.r.readexactly(2)
                h = (hdr[0] << 8) | hdr[1]
                mux, n = h >> 12, (h & 0x0FFF) + 1
                data = await self.r.readexactly(n)
                if log.isEnabledFor(5):
                    log.log(5, "RX mux%d %s", mux, data.hex())
                if mux == MUX_CMD:
                    await self.commands.put(data)
                elif mux >= MUX_FIFO_BASE:
                    await self.fifos[mux - MUX_FIFO_BASE].feed(data)
                elif mux == MUX_NOTIFY:
                    log.debug("ignoring notify from client: %s", data.hex())
                else:
                    log.debug("ignoring packet on unused mux %d", mux)
        except (asyncio.IncompleteReadError, ConnectionError, OSError):
            pass
        finally:
            await self.commands.put(None)
            for f in self.fifos:
                await f.close()

    def fifo(self, index: int) -> ByteStream:
        return self.fifos[index]

    # ---------------------------------------------------------------- send
    def _send(self, mux: int, data: bytes) -> None:
        # Queued and written in one call by drain(): a reply made of several
        # small writes (FIFO data, then the response) stalled ~50 ms per
        # round trip over a real network (delayed ACK / Nagle interplay),
        # which made e.g. a GDB memory dump over Wi-Fi ~10x slower.
        if log.isEnabledFor(5):
            log.log(5, "TX mux%d %s", mux, data.hex())
        self._out += packet_header(mux, len(data)) + data

    def send_command_packet(self, data: bytes) -> None:
        if len(data) > MAX_PACKET:
            raise ValueError(f"response packet too long ({len(data)} bytes)")
        self._send(MUX_CMD, data)

    def send_fifo(self, index: int, data: bytes) -> None:
        """Send the complete output of ONE command on FIFO `index`.

        The client stores each packet into the RX FIFO at the head of its queue
        and asserts if a packet overruns it, so packets must never straddle
        two commands' outputs: call this once per command.
        """
        mux = MUX_FIFO_BASE + index
        for off in range(0, len(data), MAX_PACKET):
            self._send(mux, data[off:off + MAX_PACKET])

    def socket_backlog(self) -> int:
        """Bytes received by the kernel but not yet read by us (debugging; -1 where
        it cannot be read, e.g. on Windows, which has no fcntl/termios)."""
        try:
            import fcntl, struct, termios
        except ImportError:
            return -1
        sock = self.w.get_extra_info("socket")
        try:
            return struct.unpack("i", fcntl.ioctl(sock.fileno(), termios.FIONREAD, b"\0\0\0\0"))[0]
        except (OSError, AttributeError, ValueError):        # closed socket
            return -1

    def send_notify(self, data: bytes) -> None:
        """Asynchronous notification (mux 1), written at once: it reports work in
        progress, so it must not wait for the reply of the packet being run."""
        if log.isEnabledFor(5):
            log.log(5, "TX mux%d %s", MUX_NOTIFY, data.hex())
        self.w.write(packet_header(MUX_NOTIFY, len(data)) + data)

    def flush(self) -> None:
        if self._out:
            self.w.write(bytes(self._out))
            self._out.clear()

    async def drain(self) -> None:
        self.flush()
        await self.w.drain()

    def close(self) -> None:
        self.flush()
        self.w.close()
