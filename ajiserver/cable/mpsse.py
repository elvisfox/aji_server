"""FTDI MPSSE JTAG cable (FT2232H / FT4232H / FT232H), e.g. the Arrow USB Blaster.

Adapter model
-------------
The MPSSE (Multi-Protocol Synchronous Serial Engine, FTDI AN_108) takes a stream
of commands; any data it samples comes back in order on the read side.  JTAG uses
the low GPIO byte: ADBUS0 TCK, ADBUS1 TDI, ADBUS2 TDO (input), ADBUS3 TMS.  On the
Arrow USB Blaster (CYC1000) nothing else is needed: with every pin an input, TCK
reads low (pulled down) and the rest high, and with only these three driven the
IDCODE reads back (ANALYSIS 2c).  TCK idles low; data goes out on the falling edge
and TDO is sampled on the rising edge.

Commands used (LSB first throughout):

* ``0x19 / 0x39 len16 data``: shift len+1 whole bytes out on TDI (0x39 also reads
  them from TDO).  TMS keeps its last level.
* ``0x1B / 0x3B len byte``: the same for len+1 (1..8) bits.  The bits read come back
  in the top of one byte (``byte >> (8 - n)``).
* ``0x4B / 0x6B len byte``: clock len+1 (1..7) bits of TMS from ``byte`` bits 0..6,
  TDI held at ``byte`` bit 7; 0x6B also reads TDO, top-aligned like 0x3B.
* ``0x80 value dir``: set the low GPIO byte; ``0x86 lo hi``: clock divisor,
  TCK = 60 MHz / (2 * (1 + d)) with ``0x8A`` (divide-by-5 off); ``0x87``: send the
  read data now instead of when the latency timer runs out.

Since 0x19 cannot change TMS, the last bit of a scan (TMS=1) goes out with 0x4B/0x6B.

Reads are pipelined like the USB-Blaster's: requests pile up until ``read_budget``
bytes are outstanding, then the host collects them.  The chip itself buffers only
4 KiB towards the host, but FTDI's D2XX driver keeps reading into its own buffer
(64 KiB, set in the transport), so the budget only has to stay below that.

After a failed transfer the MPSSE may be inside a command waiting for its data, so
recovery resets it (bit mode 0 then MPSSE again), purges, checks that it answers
the bad-command probe (0xAA -> 0xFA 0xAA), and sets pins and clock again.  If the
device handle itself is dead (the cable was replugged), the transport is reopened.
"""
from __future__ import annotations

import logging
import time
from typing import Protocol

log = logging.getLogger(__name__)

# GPIO (low byte)
TCK, TDI, TDO, TMS = 0x01, 0x02, 0x04, 0x08
PIN_DIR = TCK | TDI | TMS               # TDO and ADBUS4..7 stay inputs
PIN_IDLE = TMS                          # TCK low, TMS high (Test-Logic-Reset is safe)

# MPSSE opcodes
W_BYTES, RW_BYTES = 0x19, 0x39
W_BITS, RW_BITS = 0x1B, 0x3B
W_TMS, RW_TMS = 0x4B, 0x6B
SET_LOW = 0x80
LOOPBACK_OFF = 0x85
SET_DIV = 0x86
SEND_NOW = 0x87
DIV5_OFF, ADAPTIVE_OFF, THREE_PHASE_OFF = 0x8A, 0x97, 0x8D
BAD_CMD = 0xAA                          # answered with 0xFA 0xAA

BASE_HZ = 60_000_000                    # H-series MPSSE clock with divide-by-5 off
MAX_HZ = BASE_HZ // 2                   # 30 MHz
MIN_HZ = BASE_HZ // (2 * 65536)         # 457 Hz
DEFAULT_HZ = 6_000_000                  # see ANALYSIS 2c
MAX_SHIFT_BYTES = 65536
READ_BUDGET = 8192                      # TDO bytes in flight (D2XX buffers 64 KiB)
MAX_READ_BUDGET = 32768
WRITE_CHUNK = 65536


class MpsseTransport(Protocol):
    def open(self) -> None: ...
    def close(self) -> None: ...
    def write(self, data: bytes) -> None: ...
    def read(self, n: int) -> bytes: ...
    def purge(self) -> None: ...
    def reset_mpsse(self) -> None: ...      # bit mode reset, then MPSSE


def mpsse_clock(hz: int) -> tuple[int, int]:
    """(actual Hz, divisor) for the fastest TCK not above hz (30 MHz .. 457 Hz)."""
    d = -(-BASE_HZ // (2 * max(hz, 1))) - 1          # ceil, then 1 + d
    d = min(max(d, 0), 65535)
    return BASE_HZ // (2 * (d + 1)), d


class _Reads:
    """TDO for the current operation, as (response bytes, bits per byte) segments.
    bits == 8: whole bytes, LSB first; bits < 8: one bit command, top-aligned."""

    def __init__(self) -> None:
        self.segments: list[list[int]] = []
        self.data = bytearray()
        self.in_flight = 0

    def add(self, nbytes: int, bits: int) -> None:
        if self.segments and self.segments[-1][1] == bits:
            self.segments[-1][0] += nbytes
        else:
            self.segments.append([nbytes, bits])
        self.in_flight += nbytes

    def assemble(self) -> int:
        value, shift, i = 0, 0, 0
        for count, bits in self.segments:
            chunk = self.data[i:i + count]
            i += count
            if bits == 8:
                value |= int.from_bytes(chunk, "little") << shift
                shift += count * 8
            else:
                m = (1 << bits) - 1
                for b in chunk:
                    value |= ((b >> (8 - bits)) & m) << shift
                    shift += bits
        self.reset()
        return value

    def reset(self) -> None:
        self.segments.clear()
        self.data.clear()
        self.in_flight = 0


class MpsseCable:
    def __init__(self, transport: MpsseTransport, read_budget: int = READ_BUDGET,
                 clock_hz: int = DEFAULT_HZ) -> None:
        if not 1 <= read_budget <= MAX_READ_BUDGET:
            raise ValueError(f"read_budget must be 1..{MAX_READ_BUDGET}")
        self.t = transport
        self.read_budget = read_budget
        self.clock_hz, self._div = mpsse_clock(clock_hz)
        self.out = bytearray()
        self.reads = _Reads()
        self.tms = 1                    # TMS level the pins are left at

    # ------------------------------------------------------------ lifecycle
    def init(self) -> None:
        self.t.open()
        self._setup()

    def _setup(self) -> None:
        """MPSSE reset, check it answers, then clock and pins."""
        self.out.clear()
        self.reads.reset()
        self.t.reset_mpsse()
        self.t.purge()
        self.t.write(bytes([BAD_CMD]))
        echo = self.t.read(2)
        if echo != bytes([0xFA, BAD_CMD]):
            raise IOError(f"MPSSE not in step (bad-command probe returned {echo.hex()})")
        self.t.write(bytes([DIV5_OFF, ADAPTIVE_OFF, THREE_PHASE_OFF, LOOPBACK_OFF,
                            SET_DIV, self._div & 0xFF, self._div >> 8,
                            SET_LOW, PIN_IDLE, PIN_DIR]))
        self.tms = 1

    def _recover(self) -> None:
        """After a failed transfer: drop everything queued and bring the MPSSE back."""
        self.out.clear()
        self.reads.reset()
        try:
            try:
                self._setup()
            except Exception as e:      # noqa: BLE001 - the handle may be dead: reopen
                log.debug("MPSSE reset failed (%s), reopening", e)
                self.t.close()
                self.t.open()
                self._setup()
        except Exception as e:          # noqa: BLE001 - e.g. cable unplugged
            log.warning("MPSSE resync failed: %s", e)

    def close(self) -> None:
        try:
            self.flush()
            self.t.write(bytes([SET_LOW, 0, 0]))     # release the JTAG pins
        finally:
            self.t.close()

    # ------------------------------------------------------------ clock
    def round_clock(self, hz: int) -> int:
        return mpsse_clock(hz)[0]

    def set_clock(self, hz: int) -> int:
        self.flush()
        self.clock_hz, self._div = mpsse_clock(hz)
        self.out += bytes([SET_DIV, self._div & 0xFF, self._div >> 8])
        self._sync()
        log.info("MPSSE: TCK %d Hz (requested %d Hz)", self.clock_hz, hz)
        return self.clock_hz

    # ------------------------------------------------------------ queueing
    def _emit(self, data: bytes | bytearray) -> None:
        self.out += data
        if len(self.out) >= WRITE_CHUNK and not self.reads.in_flight:
            self._send()

    def _send(self) -> None:
        if self.out:
            self.t.write(bytes(self.out))
            self.out.clear()

    def _sync(self) -> None:
        """Send everything queued and collect all TDO in flight."""
        try:
            missing = self.reads.in_flight - len(self.reads.data)
            if missing:
                self.out.append(SEND_NOW)
            self._send()
            if missing:
                self.reads.data += self.t.read(missing)
        except Exception:
            self._recover()
            raise

    def _room(self) -> int:
        room = self.read_budget - (self.reads.in_flight - len(self.reads.data))
        if room <= 0:
            self._sync()
            room = self.read_budget
        return room

    def _result(self, read: bool) -> int | None:
        if not read:
            return None
        self._sync()
        return self.reads.assemble()

    # ------------------------------------------------------------ primitives
    def _bytes(self, payload: bytes, read: bool) -> None:
        pos = 0
        while pos < len(payload):
            size = min(MAX_SHIFT_BYTES, len(payload) - pos)
            if read:
                size = min(size, self._room())
            self._emit(bytes([RW_BYTES if read else W_BYTES, (size - 1) & 0xFF,
                              (size - 1) >> 8]) + payload[pos:pos + size])
            if read:
                self.reads.add(size, 8)
            pos += size

    def _bits(self, value: int, n: int, read: bool) -> None:
        """1..8 bits on TDI, TMS held."""
        if read:
            self._room()
            self.reads.add(1, n)
        self._emit(bytes([RW_BITS if read else W_BITS, n - 1, value & 0xFF]))

    def _tms(self, tms: int, n: int, tdi: int, read: bool) -> None:
        """1..7 TMS bits with TDI held at tdi."""
        if read:
            self._room()
            self.reads.add(1, n)
        self._emit(bytes([RW_TMS if read else W_TMS, n - 1,
                          (tms & 0x7F) | (0x80 if tdi else 0)]))
        self.tms = (tms >> (n - 1)) & 1

    # ------------------------------------------------------------ Cable API
    def tms_seq(self, tms: int, n: int) -> None:
        for pos in range(0, n, 7):
            k = min(7, n - pos)
            self._tms(tms >> pos, k, 0, False)

    def shift(self, tdi: int, n: int, read: bool, exit_on_last: bool) -> int | None:
        if n <= 0:
            return 0 if read else None
        # The body keeps TMS at its last level (0x19 does not drive it), as on the
        # USB-Blaster: the engine enters shift states and Run-Test/Idle with TMS=0.
        body = n - 1 if exit_on_last else n
        whole = body // 8
        if whole:
            self._bytes((tdi & ((1 << (whole * 8)) - 1)).to_bytes(whole, "little"), read)
        rest = body - whole * 8
        if rest:
            self._bits(tdi >> (whole * 8), rest, read)
        if exit_on_last:
            self._tms(1, 1, (tdi >> (n - 1)) & 1, read)
        return self._result(read)

    def clock_raw(self, tms: int, tdi: int, n: int, read: bool) -> int | None:
        """Arbitrary TMS/TDI per clock: runs of constant TDI, up to 7 bits each."""
        i = 0
        while i < n:
            bit = (tdi >> i) & 1
            k = 1
            while k < 7 and i + k < n and (tdi >> (i + k)) & 1 == bit:
                k += 1
            self._tms(tms >> i, k, bit, read)
            i += k
        return self._result(read)

    def flush(self) -> None:
        self._sync()

    def sleep_us(self, us: int) -> None:
        self.flush()
        time.sleep(us / 1e6)
