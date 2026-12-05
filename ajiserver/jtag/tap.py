"""IEEE 1149.1 TAP controller model.  State numbering matches AJI's TAP_STATE."""
from __future__ import annotations

import enum
from collections import deque
from functools import lru_cache


class Tap(enum.IntEnum):
    TEST_LOGIC_RESET = 0
    RUN_TEST_IDLE = 1
    SELECT_DR_SCAN = 2
    CAPTURE_DR = 3
    SHIFT_DR = 4
    EXIT1_DR = 5
    PAUSE_DR = 6
    EXIT2_DR = 7
    UPDATE_DR = 8
    SELECT_IR_SCAN = 9
    CAPTURE_IR = 10
    SHIFT_IR = 11
    EXIT1_IR = 12
    PAUSE_IR = 13
    EXIT2_IR = 14
    UPDATE_IR = 15


T = Tap
# NEXT[state] = (next if TMS=0, next if TMS=1)
NEXT: dict[Tap, tuple[Tap, Tap]] = {
    T.TEST_LOGIC_RESET: (T.RUN_TEST_IDLE, T.TEST_LOGIC_RESET),
    T.RUN_TEST_IDLE: (T.RUN_TEST_IDLE, T.SELECT_DR_SCAN),
    T.SELECT_DR_SCAN: (T.CAPTURE_DR, T.SELECT_IR_SCAN),
    T.CAPTURE_DR: (T.SHIFT_DR, T.EXIT1_DR),
    T.SHIFT_DR: (T.SHIFT_DR, T.EXIT1_DR),
    T.EXIT1_DR: (T.PAUSE_DR, T.UPDATE_DR),
    T.PAUSE_DR: (T.PAUSE_DR, T.EXIT2_DR),
    T.EXIT2_DR: (T.SHIFT_DR, T.UPDATE_DR),
    T.UPDATE_DR: (T.RUN_TEST_IDLE, T.SELECT_DR_SCAN),
    T.SELECT_IR_SCAN: (T.CAPTURE_IR, T.TEST_LOGIC_RESET),
    T.CAPTURE_IR: (T.SHIFT_IR, T.EXIT1_IR),
    T.SHIFT_IR: (T.SHIFT_IR, T.EXIT1_IR),
    T.EXIT1_IR: (T.PAUSE_IR, T.UPDATE_IR),
    T.PAUSE_IR: (T.PAUSE_IR, T.EXIT2_IR),
    T.EXIT2_IR: (T.SHIFT_IR, T.UPDATE_IR),
    T.UPDATE_IR: (T.RUN_TEST_IDLE, T.SELECT_DR_SCAN),
}


@lru_cache(maxsize=None)
def tms_path(src: Tap, dst: Tap) -> tuple[int, int]:
    """Shortest TMS sequence from src to dst.  Returns (bits, count), LSB first.

    Going to TEST_LOGIC_RESET always uses five TMS=1 clocks so it also works
    when the real state is unknown.
    """
    if dst == T.TEST_LOGIC_RESET:
        return 0b11111, 5
    if src == dst:
        return 0, 0
    seen = {src}
    q: deque[tuple[Tap, int, int]] = deque([(src, 0, 0)])
    while q:
        st, bits, n = q.popleft()
        for tms in (0, 1):
            nx = NEXT[st][tms]
            if nx in seen:
                continue
            nbits = bits | (tms << n)
            if nx == dst:
                return nbits, n + 1
            seen.add(nx)
            q.append((nx, nbits, n + 1))
    raise ValueError(f"no path {src.name} -> {dst.name}")


def walk(state: Tap, tms: int, n: int) -> tuple[Tap, bool]:
    """Apply n TMS bits.  Returns (final state, visited SHIFT_IR?)."""
    shifted_ir = False
    for i in range(n):
        state = NEXT[state][(tms >> i) & 1]
        shifted_ir |= state == T.SHIFT_IR
    return state, shifted_ir
