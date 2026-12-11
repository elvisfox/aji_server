"""USB-Blaster cable (v1 and II): turns JTAG operations into the adapter's byte stream.

Adapter model
-------------
The USB-Blaster is an FT245 USB FIFO feeding a small CPLD.  The host writes a
stream of bytes; the CPLD consumes them one at a time from the FIFO and pushes
any TDO it samples back up through the FIFO.  Each byte is one of:

* **Pin byte** (bit 7 = 0): set the output pins directly.
    bit0 TCK, bit1 TMS, bit2 nCE, bit3 nCS, bit4 TDI, bit5 OE (drive outputs, LED),
    bit6 READ: also sample TDO and send back one byte (TDO in bit 0).
* **Shift header** (bit 7 = 1): bit6 READ, bits 5..0 = N (1..63).  The next N
  bytes are clocked out LSB first on TDI, 8 TCK pulses per byte, with TMS held
  at its last pin-byte value.  With READ, N bytes of TDO come back (LSB first).
  TCK must be low when the header arrives.

Since TMS cannot change inside a shift block, the final bit of a scan (the one
that leaves Shift-xR with TMS=1) always goes out as pin bytes.

USB-Blaster II
--------------
The USB-Blaster II takes the same byte stream, but holds TDO until it receives the
command byte 0x5F (``COPY_TDO``; as a pin byte it would mean "outputs off, READ",
which a v1 never needs).  With ``copy_tdo=True`` the cable sends it whenever it
collects TDO, and also during resync so no stale TDO is left in the adapter.  It
stalls with ~1.5 KiB of TDO unread (MAX_READ_BUDGET_BLASTER2 keeps clear of that).

TCK on the USB-Blaster II (``set_clock``; measured on hardware, see ANALYSIS 2b).
Bytes with OE (bit 5) clear are commands, each followed by one argument byte:

* ``0x19 m``: m bit 0 selects the clock of shift blocks and pin bytes, 0 = 24 MHz,
  1 = 16 MHz.  Bit 4 must be set: with it clear, TDO from the clock generator below
  read back as all ones.  Other bits made no difference.
* ``0x18 d``: divider of the clock generator below: 12 MHz / d.
* ``0x1A n`` / ``0x5A n``: n TCK cycles (1..255) at 12 MHz / d, with TMS and TDI as
  the last pin byte left them; 0x5A also returns one TDO byte per cycle (bit 0,
  sampled before the rising edge, like a pin byte's READ).

24 and 16 MHz use the normal byte stream (at 16 MHz each pin-byte cycle gets an
extra low byte, a conservative choice: pin-byte timing at 16 MHz was not measured).
Slower clocks (12 MHz / d, d = 1..255: 12 MHz down to 47 kHz) send every TCK through
0x1A / 0x5A, with a pin byte only where TMS or TDI changes.  A request is rounded down
to the nearest of these.  Quartus' own server offers only certain fixed values; we
found no reason to limit it that way (every divider tried passed the stress test), so
all dividers are deliberately allowed.  Below 16 MHz throughput is bounded by USB (two
to three command bytes per bit, one TDO byte per bit read), so faster clocks there
mostly speed up writes.

Read flow control
-----------------
Writes are batched, and TDO reads are pipelined: requests are allowed to pile
up until ``read_budget`` bytes are outstanding, then the host collects them.
The budget is a hard cap.  On a clone adapter, ~305-320 bytes outstanding made
the adapter silently drop a byte, while 256 survived long stress runs
(tools/hwtest.py).  A genuine Blaster passed hwtest at 380, but stalled (USB
write timeout) at 350+ in a flash verify: write-only scans, then long reads.
320 held there, so the server refuses budgets above MAX_READ_BUDGET (320).
That is a limit for genuine adapters only: clones may lose data above ~300, so
keep them at the default (192) or below 256.

If a transfer fails, everything queued is thrown away and the CPLD is resynced
(twice, see _discard), so the next operation starts in step.
"""
from __future__ import annotations

import logging
import time
from typing import Protocol

log = logging.getLogger(__name__)

# pin byte bits
TCK = 0x01
TMS = 0x02
NCE = 0x04
NCS = 0x08
TDI = 0x10
OE = 0x20
READ = 0x40
SHIFT = 0x80
COPY_TDO = 0x5F             # USB-Blaster II only: send the TDO collected so far
B2_MODE = 0x19              # USB-Blaster II: + arg, bit 0: 16 MHz instead of 24 MHz
B2_MODE_BASE = 0x10         # bit 4, always set: without it the generator's TDO reads as 1s
B2_DIV = 0x18               # USB-Blaster II: + arg d, clock generator = 12 MHz / d
B2_CLK = 0x1A               # USB-Blaster II: + arg n, n TCK cycles at 12 MHz / d
B2_CLK_READ = 0x5A          # same, returning one TDO byte per cycle
FIXED_TCK = 6_000_000       # USB-Blaster (v1): ~6 MHz (its CPLD runs from 12 MHz,
                            # two cycles per TCK), not settable
B2_FAST = 24_000_000
B2_MID = 16_000_000
B2_GEN = 12_000_000         # clock generator base
B2_MIN_DIV, B2_MAX_DIV = 1, 255
B2_SLOW_READ_BUDGET = 768   # through 0x5A the adapter stalls between 896 and 1024


def blaster2_clock(hz: int) -> tuple[int, int, int]:
    """The USB-Blaster II setting for a requested TCK: (actual Hz, 0x19 arg, divider;
    0 = shift blocks).  The highest supported rate not above the request; below
    the slowest (47 kHz) the slowest."""
    if hz >= B2_FAST:
        return B2_FAST, 0, 0
    if hz >= B2_MID:
        return B2_MID, 1, 0
    d = max(B2_MIN_DIV, -(-B2_GEN // max(hz, 1)))       # ceil
    d = min(d, B2_MAX_DIV)
    return B2_GEN // d, 0, d

SHIFT_MAX = 63              # bytes per shift block (6-bit count)
READ_BUDGET = 192           # TDO bytes allowed in flight; see module docstring
MAX_READ_BUDGET = 320       # genuine Blasters stall from ~350; clones may drop bytes above ~300
READ_BUDGET_BLASTER2 = 1024     # USB-Blaster II: hwtest clean up to 1400
MAX_READ_BUDGET_BLASTER2 = 1400  # stalls (USB write timeout) at 1536
WRITE_CHUNK = 4096          # flush queued writes at this size when nothing is pending
IDLE = OE | NCE | NCS       # outputs enabled, AS-interface selects inactive, TCK low


class Transport(Protocol):
    def open(self) -> None: ...
    def close(self) -> None: ...
    def write(self, data: bytes) -> None: ...
    def read(self, n: int) -> bytes: ...
    def purge(self) -> None: ...
    def drain(self) -> int: ...


class _Reads:
    """Outstanding TDO for the current operation, as (byte count, bits per byte)
    segments.  Shift blocks give 8 bits per byte; pin-byte reads give 1."""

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
            else:
                for k, b in enumerate(chunk):
                    value |= (b & 1) << (shift + k)
            shift += count * bits
        self.reset()
        return value

    def reset(self) -> None:
        self.segments.clear()
        self.data.clear()
        self.in_flight = 0


class UsbBlasterCable:
    def __init__(self, transport: Transport, read_budget: int = READ_BUDGET,
                 copy_tdo: bool = False) -> None:
        if read_budget < 1:
            raise ValueError("read_budget must be >= 1")
        self.t = transport
        self.read_budget = read_budget
        self.copy_tdo = copy_tdo
        self.out = bytearray()
        self.reads = _Reads()
        self.pins = IDLE           # last pin state sent (TCK always low between ops)
        # USB-Blaster II clock: Hz, 0x19 argument, divider (0 = full-speed byte stream);
        # a v1 has a fixed clock
        self.clock_hz = B2_FAST if copy_tdo else FIXED_TCK
        self._mode, self._div = 0, 0
        self._slow_cache: dict[tuple[int, int, bool], tuple[bytes, int]] = {}

    # ------------------------------------------------------------ lifecycle
    def init(self) -> None:
        self.t.open()
        self._resync()
        if self.copy_tdo:
            # 0x19 / 0x18 are adapter state: a previous user may have left another clock.
            self._apply_clock()
            self._send()

    def round_clock(self, hz: int) -> int:
        """The TCK set_clock(hz) would use (a v1's clock is fixed)."""
        return blaster2_clock(hz)[0] if self.copy_tdo else FIXED_TCK

    def set_clock(self, hz: int) -> int:
        """Set TCK; returns the frequency actually used.  A v1's clock is fixed: it
        stays as it is (clients learn the result by reading JtagClock back)."""
        if not self.copy_tdo:
            log.debug("USB-Blaster: TCK fixed at %d Hz (requested %d Hz)", FIXED_TCK, hz)
            return FIXED_TCK
        self.flush()
        self.clock_hz, self._mode, self._div = blaster2_clock(hz)
        self._apply_clock()
        self._send()
        log.info("USB-Blaster II: TCK %s (requested %d Hz)", fmt_hz(self.clock_hz), hz)
        return self.clock_hz

    def _apply_clock(self) -> None:
        self.out += bytes([B2_MODE, B2_MODE_BASE | self._mode, B2_DIV, self._div])

    def _resync(self) -> None:
        """Bring the CPLD back to a byte boundary we know.  It may be inside a
        shift block (from a previous user, or a transfer that failed half way)
        and expect up to 63 more data bytes.  Feeding it 64 idle pin bytes
        completes any such block, after which they are plain "TCK low" bytes.
        Whatever TDO that produced is then discarded.  A USB-Blaster II also gets
        COPY_TDO so that TDO it still holds (it survives a reopen) is sent and
        drained; its purge() reads IN first, which also unblocks a stalled cable."""
        self.t.purge()
        self.t.write(bytes([IDLE]) * 64 + (bytes([COPY_TDO]) if self.copy_tdo else b""))
        time.sleep(0.01)
        self.t.drain()
        self.pins = IDLE
        # (The clock setting itself survives: 0x19 / 0x18 are adapter state.  If the
        # 64 idle bytes completed a half-sent clock command, the next operation
        # after recovery starts with Test-Logic-Reset, and _discard reapplies it.)

    def close(self) -> None:
        try:
            self.flush()
            self.t.write(bytes([0]))            # outputs off, LED off
        finally:
            self.t.close()

    # ------------------------------------------------------------ queueing
    def _emit(self, *data: int) -> None:
        self.out.extend(data)
        if len(self.out) >= WRITE_CHUNK and not self.reads.in_flight:
            self._send()

    def _send(self) -> None:
        if self.out:
            self.t.write(bytes(self.out))
            self.out.clear()

    def _sync(self) -> None:
        """Send everything queued and collect all TDO that is in flight."""
        try:
            missing = self.reads.in_flight - len(self.reads.data)
            if missing and self.copy_tdo:
                self.out.append(COPY_TDO)
            self._send()
            if missing:
                self.reads.data += self.t.read(missing)
        except Exception:
            self._discard()
            raise

    def _discard(self) -> None:
        """After a failed transfer: drop everything queued and resync, or the
        CPLD may take our next commands as the rest of a shift block (seen as
        "unexpected bytes" and a chain that no longer scans).  After a write
        timeout, data of the aborted transfer can still reach the CPLD after a
        first resync, so wait and resync again (on hardware: one resync left the
        cable out of step in 2 of 3 stalls, two resyncs in none of 7)."""
        self.out.clear()
        self.reads.reset()
        try:
            self._resync()
            time.sleep(0.2)
            self._resync()
            if self.copy_tdo:
                self._apply_clock()             # a cut-off command may have eaten it
                self._send()
        except Exception as e:                  # noqa: BLE001 - e.g. cable unplugged
            log.warning("USB-Blaster resync failed: %s", e)

    def _budget(self) -> int:
        return min(self.read_budget, B2_SLOW_READ_BUDGET) if self._div else self.read_budget

    def _room(self) -> int:
        """TDO bytes that may still be requested before we have to collect."""
        budget = self._budget()
        room = budget - (self.reads.in_flight - len(self.reads.data))
        if room <= 0:
            self._sync()
            room = budget
        return room

    def _bit(self, tms: int, tdi: int, read: bool) -> None:
        """One TCK cycle as two pin bytes: set TMS/TDI with TCK low, then raise TCK
        (sampling TDO first if asked; TDO changed on the previous falling edge).
        Blaster II at 16 MHz: two low bytes.  Below that: pin byte if the pins
        change, then one cycle from the clock generator."""
        if read:
            self._room()
        p = IDLE | (TMS if tms else 0) | (TDI if tdi else 0)
        if self._div:
            if p != self.pins:
                self._emit(p)
            self._emit(B2_CLK_READ if read else B2_CLK, 1)
        elif self._mode:
            self._emit(p, p, p | TCK | (READ if read else 0))
        else:
            self._emit(p, p | TCK | (READ if read else 0))
        self.pins = p
        if read:
            self.reads.add(1, 1)

    def _tck_low(self) -> None:
        if not self._div:                       # the clock generator leaves TCK low
            self._emit(self.pins)

    def _slow_byte(self, pins: int, value: int, read: bool) -> tuple[bytes, int]:
        """Commands clocking out 8 TDI bits (LSB first) through the clock generator,
        starting from pin state `pins`: a pin byte where TDI changes, then one
        0x1A/0x5A per run of equal bits.  Returns (commands, pin state after)."""
        key = (pins, value, read)
        hit = self._slow_cache.get(key)
        if hit is not None:
            return hit
        out = bytearray()
        cmd = B2_CLK_READ if read else B2_CLK
        i = 0
        while i < 8:
            bit = (value >> i) & 1
            run = 1
            while i + run < 8 and (value >> (i + run)) & 1 == bit:
                run += 1
            p = (pins & ~TDI) | (TDI if bit else 0)
            if p != pins:
                out.append(p)
                pins = p
            out += bytes([cmd, run])
            i += run
        hit = (bytes(out), pins)
        self._slow_cache[key] = hit
        return hit

    def _shift_slow(self, payload: bytes, read: bool) -> None:
        for b in payload:
            if read and self._room() < 8:
                self._sync()
            cmds, self.pins = self._slow_byte(self.pins, b, read)
            self._emit(*cmds)
            if read:
                self.reads.add(8, 1)

    def _result(self, read: bool) -> int | None:
        if not read:
            return None
        self._sync()
        return self.reads.assemble()

    # ------------------------------------------------------------ Cable API
    def tms_seq(self, tms: int, n: int) -> None:
        for i in range(n):
            self._bit((tms >> i) & 1, 0, False)
        self._tck_low()

    def shift(self, tdi: int, n: int, read: bool, exit_on_last: bool) -> int | None:
        if n <= 0:
            return 0 if read else None
        hold = 1 if self.pins & TMS else 0
        # Bits that can go as whole bytes in shift blocks; the remainder (and the
        # exit bit, which needs TMS=1) is clocked as pin bytes.
        whole = (n - 1 if exit_on_last else n) // 8
        payload = (tdi & ((1 << (whole * 8)) - 1)).to_bytes(whole, "little")
        if whole:
            self._tck_low()
        pos = whole if self._div else 0
        if self._div and whole:
            # TMS must be held: the pin state already carries it (hold).
            self._shift_slow(payload, read)
        while pos < whole:
            size = min(SHIFT_MAX, whole - pos)
            if read:
                size = min(size, self._room())
            self._emit(SHIFT | (READ if read else 0) | size, *payload[pos:pos + size])
            if read:
                self.reads.add(size, 8)
            pos += size
        for i in range(whole * 8, n):
            last = exit_on_last and i == n - 1
            self._bit(1 if last else hold, (tdi >> i) & 1, read)
        self._tck_low()
        return self._result(read)

    def clock_raw(self, tms: int, tdi: int, n: int, read: bool) -> int | None:
        for i in range(n):
            self._bit((tms >> i) & 1, (tdi >> i) & 1, read)
        self._tck_low()
        return self._result(read)

    def flush(self) -> None:
        self._sync()

    def sleep_us(self, us: int) -> None:
        self.flush()
        time.sleep(us / 1e6)


def fmt_hz(hz: int) -> str:
    if hz >= 1_000_000 and hz % 1000 == 0 and (hz % 1_000_000 == 0 or hz >= 10_000_000):
        return f"{hz / 1e6:g} MHz"
    if hz >= 1_000_000:
        return f"{hz / 1e6:.3f} MHz"
    return f"{hz / 1e3:.3g} kHz" if hz >= 1000 else f"{hz} Hz"
