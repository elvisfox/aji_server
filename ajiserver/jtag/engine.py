"""Cable-agnostic JTAG engine: TAP state tracking on top of a low level Cable.

Bit vectors are Python ints, bit 0 = first bit shifted (first on TDI / first
out of TDO), which matches AJI's byte layout (byte 0 bit 0 first) via
int.from_bytes(..., "little").
"""
from __future__ import annotations

from typing import Protocol

from .tap import Tap, tms_path, walk


class Cable(Protocol):
    """What a JTAG adapter backend must provide.  All calls are synchronous.

    Every call must leave TCK low.  TDI is don't-care during tms_seq.
    """

    def init(self) -> None: ...
    def close(self) -> None: ...

    def tms_seq(self, tms: int, n: int) -> None:
        """Clock n bits of TMS (LSB first) with TDI=0."""

    def shift(self, tdi: int, n: int, read: bool, exit_on_last: bool) -> int | None:
        """Shift n bits with TMS=0, except TMS=1 on the last bit if exit_on_last.
        Returns captured TDO bits when read is true."""

    def clock_raw(self, tms: int, tdi: int, n: int, read: bool) -> int | None:
        """Arbitrary per-clock TMS/TDI (ANY_SEQUENCE)."""

    def flush(self) -> None: ...
    def sleep_us(self, us: int) -> None: ...


def mask(n: int) -> int:
    return (1 << n) - 1


class JtagEngine:
    def __init__(self, cable: Cable) -> None:
        self.cable = cable
        self.state = Tap.TEST_LOGIC_RESET

    def init(self) -> None:
        self.cable.init()
        self.reset()

    # ---- state movement
    def reset(self) -> None:
        self.cable.tms_seq(0b11111, 5)
        self.state = Tap.TEST_LOGIC_RESET

    def goto(self, target: Tap) -> None:
        if target == Tap.TEST_LOGIC_RESET:
            self.reset()
            return
        bits, n = tms_path(self.state, target)
        if n:
            self.cable.tms_seq(bits, n)
        self.state = target

    # ---- scans
    def _scan(self, shift_state: Tap, exit1: Tap, tdi: int, n: int, read: bool,
              end: Tap) -> int | None:
        if n <= 0:
            raise ValueError("scan length must be > 0")
        self.goto(shift_state)
        tdo = self.cable.shift(tdi & mask(n), n, read, exit_on_last=True)
        self.state = exit1
        self.goto(end)
        return tdo

    def shift_ir(self, tdi: int, n: int, read: bool = True,
                 end: Tap = Tap.UPDATE_IR) -> int | None:
        return self._scan(Tap.SHIFT_IR, Tap.EXIT1_IR, tdi, n, read, end)

    def shift_dr(self, tdi: int, n: int, read: bool = True,
                 end: Tap = Tap.UPDATE_DR) -> int | None:
        return self._scan(Tap.SHIFT_DR, Tap.EXIT1_DR, tdi, n, read, end)

    # ---- one DR scan in pieces (streamed writes; no TDO)
    def shift_dr_begin(self) -> None:
        self.goto(Tap.SHIFT_DR)

    def shift_dr_more(self, tdi: int, n: int) -> None:
        """Shift n bits and stay in Shift-DR."""
        if self.state != Tap.SHIFT_DR:
            raise RuntimeError("shift_dr_more outside Shift-DR")
        if n > 0:
            self.cable.shift(tdi & mask(n), n, read=False, exit_on_last=False)

    def shift_dr_end(self, tdi: int, n: int, end: Tap = Tap.UPDATE_DR) -> None:
        """Shift the last n bits (n >= 1), leave Shift-DR on the last one."""
        if self.state != Tap.SHIFT_DR or n <= 0:
            raise RuntimeError("bad shift_dr_end")
        self.cable.shift(tdi & mask(n), n, read=False, exit_on_last=True)
        self.state = Tap.EXIT1_DR
        self.goto(end)

    def run_test_idle(self, clocks: int, exit_rti: bool = False) -> None:
        self.goto(Tap.RUN_TEST_IDLE)
        if clocks:
            self.cable.shift(0, clocks, read=False, exit_on_last=False)
        if exit_rti:
            self.goto(Tap.SELECT_DR_SCAN)

    def raw(self, tms: int, tdi: int, n: int, read: bool) -> tuple[int | None, bool]:
        """Returns (tdo, visited SHIFT_IR)."""
        tdo = self.cable.clock_raw(tms & mask(n), tdi & mask(n), n, read)
        self.state, shifted_ir = walk(self.state, tms, n)
        return tdo, shifted_ir

    def flush(self) -> None:
        self.cable.flush()

    def sleep_us(self, us: int) -> None:
        self.cable.sleep_us(us)

    def close(self) -> None:
        self.cable.close()
