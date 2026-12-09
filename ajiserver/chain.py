"""Chain controller: turns per-TAP AJI operations into whole-chain JTAG scans.

AJI positions count from TDO: position 0 is the TAP nearest TDO.  In a scan
bit vector (bit 0 = first shifted) a TAP's bits sit after the bits of all TAPs
with a lower position, for both TDI and TDO.

Model of the other TAPs:
  * IR scans for one TAP load BYPASS (all ones) into every other TAP.
  * hw_ir[] tracks what is really in each IR: an int opcode, IDCODE (after
    Test-Logic-Reset) or None (unknown, e.g. after raw whole-chain access).
  * Before a DR scan we make sure the target holds the IR its open expects
    and that the other TAPs are in a state of known DR length, re-shifting IR
    if needed.

Overlay registers (SLD hub): on Intel devices USER1 selects the hub's "overlay"
DR, whose value picks the debug node (and its virtual IR) that USER0 scans talk
to.  AJI promises that after a lock "the values in the instruction and overlay
registers will be preserved from the last call to unlock", so several clients
(SignalTap, System Console, OpenOCD, ...) can interleave.  Each open therefore
client (connection) has a Context recording the IR and overlay values it last
wrote through any of its opens; hw_overlay[] tracks what the hardware holds, and
restore() puts a context back on lock.
Whole-chain (raw) scans are decoded per TAP so they are tracked too.

Everything here is synchronous and must run on the chain's worker thread.
"""
from __future__ import annotations

import logging
from dataclasses import dataclass, field

from . import devices as devdb
from .jtag.engine import JtagEngine, mask
from .jtag.tap import Tap
from .protocol import DevFeat, Err

log = logging.getLogger(__name__)

IDCODE = "IDCODE"          # marker: TAP is in its post-reset instruction
MAX_TAPS = 32
MAX_IR = 1024
SLD_OVERLAY_IR = 0x00E     # USER1 on Intel FPGAs: selects the SLD hub's overlay DR
SLD_OVERLAID_IR = 0x00C    # USER0: data register of the node the overlay selects


# Quartus' programmer GUI (pgm_japi.dll) reads these after every chain scan and
# refuses the cable ("check your hardware") without them.  Names as Intel's
# jtagserver uses them; values are (bit length, bits), first bit out = LSB.
CAPTURED_PARAMS = ("CapturedDR",        # DR after reset: IDCODE (32) / BYPASS (1) per TAP
                   "CapturedIR",        # IR capture value (...01 per TAP), total IR length
                   "CapturedBypass",    # BYPASS registers just after loading BYPASS
                   "NormalBypass")      # BYPASS registers on a second scan


def captured_text(value: tuple[int, int] | None) -> bytes:
    """Wire format of Intel's jtagserver 25.1: e.g. "(02B140DD) [32]" and a NUL;
    "()" and a NUL when the chain could not be read."""
    if value is None:
        return b"()\0"
    n, bits = value
    return f"({bits:0{(n + 3) // 4}X}) [{n}]".encode() + b"\0"


class ChainError(Exception):
    def __init__(self, code: int, msg: str = "") -> None:
        super().__init__(msg or str(code))
        self.code = code


@dataclass
class Device:
    idcode: int | None           # None = TAP without IDCODE (BYPASS after reset)
    irlen: int                   # 0 = unknown -> client gets DEVICE_NOT_CONFIGURED
    name: str = ""
    features: int = 0

    @property
    def aji_idcode(self) -> int:
        return self.idcode or 0


@dataclass
class Context:
    """Register values one AJI open expects to find again when it re-locks."""
    ir: dict[int, int] = field(default_factory=dict)                  # pos -> instruction
    overlay: dict[int, tuple[int, int]] = field(default_factory=dict)  # pos -> (len, value)


Ctx = Context | dict[int, Context] | None     # whole-chain context, per-TAP contexts, or none


def _ctx_for(ctx: Ctx, pos: int) -> Context | None:
    if isinstance(ctx, Context):
        return ctx
    return ctx.get(pos) if ctx else None


class ChainController:
    def __init__(self, engine: JtagEngine) -> None:
        self.e = engine
        self.devices: list[Device] = []
        self.hw_ir: list[object] = []
        self.hw_overlay: list[tuple[int, int] | None] = []   # per TAP; None = unknown
        self.overlay_ir: dict[int, int] = {}                 # pos -> overlay instruction
        self.overlaid_ir: dict[int, set[int]] = {}           # pos -> overlaid instructions
        self.defined: dict[int, tuple[int, str, int]] = {}   # idcode -> (irlen, name, features)
        # DEFINE_DEVICE for one position: pos -> (idcode, irlen, name, features).
        # Kept across rescans while that position still has the same IDCODE.
        self.pos_defined: dict[int, tuple[int, int, str, int]] = {}
        # Chain-test values of the last scan, served as GET_PARAMETER_BLOCK text
        # parameters exactly as Intel's jtagserver does (see captured_text()).
        self.captured: dict[str, tuple[int, int] | None] = dict.fromkeys(CAPTURED_PARAMS)
        self._stream: tuple | None = None   # streamed DR scan in progress (dr_stream_*)

    # ------------------------------------------------------------ detection
    def scan(self) -> list[Device]:
        e = self.e
        # 1. IDCODE / BYPASS bits after reset, shifting ones in.
        self.captured = dict.fromkeys(CAPTURED_PARAMS)     # "()" unless the scan succeeds
        e.reset()
        nbits = 32 * MAX_TAPS + 32
        tdo = e.shift_dr(mask(nbits), nbits, True, end=Tap.RUN_TEST_IDLE)
        dr_after_reset = tdo
        ids: list[int | None] = []
        pos = 0
        while pos + 32 <= nbits and len(ids) <= MAX_TAPS:
            if (tdo >> pos) & 1:
                word = (tdo >> pos) & 0xFFFFFFFF
                if word == 0xFFFFFFFF:
                    break
                ids.append(word)
                pos += 32
            else:
                ids.append(None)
                pos += 1
        if not ids:
            raise ChainError(37, "no devices (TDO stuck high?)")
        if len(ids) > MAX_TAPS:
            raise ChainError(87, "chain broken (TDO stuck low?)")

        # 2. Total IR length: fill with zeros, then ones; count the zeros that
        #    come back.  The IRs end up all-ones (BYPASS), never EXTEST.
        tdo = e.shift_ir(mask(MAX_IR) << MAX_IR, 2 * MAX_IR, True, end=Tap.RUN_TEST_IDLE)
        ones = tdo >> MAX_IR
        total_ir = (ones & -ones).bit_length() - 1 if ones else -1
        if total_ir <= 0:
            raise ChainError(87, "cannot measure IR length")
        ir_capture = tdo & mask(total_ir)       # first bits out: what Capture-IR loaded
        # 2b. Every IR now holds BYPASS: one more DR scan reads the BYPASS bits.
        ntap = len(ids)
        bypass = e.shift_dr(0, ntap, True, end=Tap.RUN_TEST_IDLE)
        bypass2 = e.shift_dr(0, ntap, True, end=Tap.RUN_TEST_IDLE)
        dr_len = sum(32 if i is not None else 1 for i in ids)
        self.captured = {"CapturedDR": (dr_len, dr_after_reset & mask(dr_len)),
                         "CapturedIR": (total_ir, ir_capture),
                         "CapturedBypass": (ntap, bypass),
                         "NormalBypass": (ntap, bypass2)}

        # 3. Split total IR among TAPs: definitions, then database, then deduce
        #    a single unknown from the total.
        devs: list[Device] = []
        for idc in ids:
            name, irlen, feats = devdb.lookup(idc)
            if idc is not None and idc in self.defined:
                irlen, name, feats = self.defined[idc]
            pd = self.pos_defined.get(len(devs))
            if pd is not None and pd[0] == (idc or 0):
                irlen, name, feats = pd[1], pd[2] or name, pd[3]
            devs.append(Device(idc, irlen or 0, name, feats))
        unknown = [d for d in devs if not d.irlen]
        known = sum(d.irlen for d in devs)
        if len(unknown) == 1 and total_ir - known >= 2:
            unknown[0].irlen = total_ir - known
        elif not unknown and known != total_ir:
            log.warning("IR length mismatch: measured %d, database says %d", total_ir, known)
        elif len(unknown) > 1:
            log.warning("%d TAPs with unknown IR length; use DEFINE_DEVICE", len(unknown))

        e.reset()
        e.goto(Tap.RUN_TEST_IDLE)
        self.devices = devs
        self.hw_ir = [IDCODE] * len(devs)
        self.hw_overlay = [None] * len(devs)
        self.overlay_ir = {i: SLD_OVERLAY_IR for i, d in enumerate(devs)
                           if d.features & DevFeat.POSSIBLE_HUB}
        self.overlaid_ir = {i: {SLD_OVERLAID_IR} for i in self.overlay_ir}
        self.total_ir = total_ir
        log.info("chain: %s", ", ".join(
            f"{d.aji_idcode:08X}/{d.irlen}" for d in devs))
        return devs

    def define(self, position: int | None, idcode: int, irlen: int, name: str,
               features: int) -> None:
        if position is None:
            self.defined[idcode] = (irlen, name, features)
            return
        if position >= len(self.devices):
            raise ChainError(39)
        d = self.devices[position]
        d.irlen, d.name, d.features = irlen, name or d.name, features
        self.pos_defined[position] = (d.aji_idcode, irlen, name, features)

    # ------------------------------------------------------------ helpers
    def _dev(self, pos: int) -> Device:
        if pos >= len(self.devices):
            raise ChainError(39)
        d = self.devices[pos]
        if d.irlen < 2:
            raise ChainError(42)
        return d

    def _ir_layout(self) -> list[int]:
        offs, o = [], 0
        for d in self.devices:
            if d.irlen < 2:
                raise ChainError(42, "unknown IR length in chain")
            offs.append(o)
            o += d.irlen
        return offs

    def _dr_pad(self, q: int) -> int | None:
        """DR length of a TAP we are not talking to, or None if unknown."""
        d, ir = self.devices[q], self.hw_ir[q]
        if ir == IDCODE:
            return 32 if d.idcode is not None else 1
        if isinstance(ir, int) and ir == mask(d.irlen):
            return 1
        return None

    # ------------------------------------------------------------ per-TAP ops
    def access_ir(self, pos: int, instruction: int, ctx: Ctx = None) -> int:
        return self.access_ir_multi({pos: instruction}, ctx)[pos]

    def access_ir_multi(self, instrs: dict[int, int], ctx: Ctx = None) -> dict[int, int]:
        """One IR scan loading instrs[pos] into each listed TAP, BYPASS elsewhere.
        Returns the captured IR of each listed TAP."""
        offs = self._ir_layout()
        total = sum(x.irlen for x in self.devices)
        tdi = mask(total)
        for pos, instr in instrs.items():
            d = self._dev(pos)
            tdi = tdi & ~(mask(d.irlen) << offs[pos]) | ((instr & mask(d.irlen)) << offs[pos])
        tdo = self.e.shift_ir(tdi, total, True, end=Tap.UPDATE_IR)
        self.hw_ir = [mask(x.irlen) for x in self.devices]
        for pos, instr in instrs.items():
            self.hw_ir[pos] = instr
            c = _ctx_for(ctx, pos)
            if c is not None:
                c.ir[pos] = instr
        return {pos: (tdo >> offs[pos]) & mask(self.devices[pos].irlen) for pos in instrs}

    def ensure_ir(self, pos: int, want: object) -> None:
        self.ensure_ir_multi({pos: want})

    def ensure_ir_multi(self, wants: dict[int, object]) -> None:
        """Make sure each listed TAP holds the wanted instruction (None = keep
        whatever it has) and every other TAP has a known DR length."""
        wants = {p: (self.hw_ir[p] if w is None else w) for p, w in wants.items()}
        others_ok = all(self._dr_pad(q) is not None
                        for q in range(len(self.devices)) if q not in wants)
        if others_ok and all(self.hw_ir[p] == w for p, w in wants.items()):
            return
        if all(isinstance(w, int) for w in wants.values()):
            self.access_ir_multi(wants)                       # type: ignore[arg-type]
        elif all(w == IDCODE for w in wants.values()) or len(wants) == 1:
            self.e.reset()                     # IDCODE or unknown: back to reset state
            self.hw_ir = [IDCODE] * len(self.devices)
            self.hw_overlay = [None] * len(self.devices)
        else:
            raise ChainError(Err.IR_MULTIPLE, "mixed IDCODE / explicit instructions")

    def access_dr(self, pos: int, want_ir: object, length: int, tdi: int, read: bool,
                  end: Tap, ctx: Ctx = None) -> int:
        return self.access_dr_multi([(pos, want_ir, length, tdi)], read, end, ctx)[0]

    def access_dr_multi(self, items: list[tuple[int, object, int, int]], read: bool,
                        end: Tap, ctx: Ctx = None) -> list[int]:
        """One DR scan through several TAPs.  items = (pos, wanted IR, length, tdi);
        returns the captured bits of each item."""
        by_pos = {}
        for i, (pos, want, length, _) in enumerate(items):
            self._dev(pos)
            if pos in by_pos:
                raise ChainError(Err.INVALID_PARAMETER, "TAP listed twice")
            by_pos[pos] = i
        self.ensure_ir_multi({pos: want for pos, want, _, _ in items})
        tdi_all, total, offs = 0, 0, {}
        for q in range(len(self.devices)):
            if q in by_pos:
                _, _, length, tdi = items[by_pos[q]]
                offs[q] = total
                tdi_all |= (tdi & mask(length)) << total
                total += length
            else:
                total += self._dr_pad(q)
        tdo = self.e.shift_dr(tdi_all, total, read, end=end) or 0
        for pos, _, length, tdi in items:
            self._note_overlay(pos, length, tdi, end, ctx)
        return [(tdo >> offs[pos]) & mask(length) for pos, _, length, _ in items]

    # ------------------------------------------------------------ streamed DR
    # A long write (a bitstream) is shifted while its data arrives, so the client
    # gets PROGRESS and a killed client stops the scan.  One item (`big`) gets its
    # data in pieces; the others are complete.  Write-only.
    def dr_stream_begin(self, items: list[tuple[int, object, int, int]], big: int,
                        big_woff: int, big_wlen: int) -> None:
        """items = (pos, wanted IR, length, tdi) as for access_dr_multi; the tdi of
        items[big] is ignored: its bits woff..woff+wlen follow in dr_stream_data /
        dr_stream_end, the rest of it is zero."""
        by_pos = {}
        for i, (pos, _, _, _) in enumerate(items):
            self._dev(pos)
            if pos in by_pos:
                raise ChainError(Err.INVALID_PARAMETER, "TAP listed twice")
            by_pos[pos] = i
        self.ensure_ir_multi({pos: want for pos, want, _, _ in items})
        pbig, _, blen, _ = items[big]
        pre_v = pre_n = post_v = post_n = 0
        for q in range(len(self.devices)):
            if q == pbig:
                continue
            if q in by_pos:
                _, _, length, tdi = items[by_pos[q]]
                v, n = tdi & mask(length), length
            else:
                v, n = 0, self._dr_pad(q)
            if q < pbig:
                pre_v |= v << pre_n
                pre_n += n
            else:
                post_v |= v << post_n
                post_n += n
        pre_n += big_woff                                   # zeros before the data
        tail = blen - big_woff - big_wlen                   # zeros after it
        self._stream = (items, (post_v << tail), post_n + tail)
        self.e.shift_dr_begin()
        self.e.shift_dr_more(pre_v, pre_n)

    def dr_stream_data(self, tdi: int, n: int) -> None:
        self.e.shift_dr_more(tdi, n)

    def dr_stream_end(self, tdi: int, n: int, end: Tap, ctx: Ctx = None) -> None:
        items, post_v, post_n = self._stream
        self._stream = None
        self.e.shift_dr_end((tdi & mask(n)) | (post_v << n), n + post_n, end)
        for pos, _, length, tdi_i in items:
            self._note_overlay(pos, length, tdi_i, end, ctx)

    # ------------------------------------------------------------ overlay tracking
    def _note_overlay(self, pos: int, length: int | None, tdi: int, end: Tap,
                      ctx: Ctx) -> None:
        """Record a DR scan through TAP pos; it changes the overlay register if
        that TAP holds its overlay instruction and the scan reaches Update-DR."""
        oir = self.overlay_ir.get(pos)
        if oir is None or self.hw_ir[pos] != oir:
            return
        c = _ctx_for(ctx, pos)
        if length is None or end != Tap.UPDATE_DR:
            self.hw_overlay[pos] = None          # unknown / not committed yet
            return
        val = (length, tdi & mask(length))
        self.hw_overlay[pos] = val
        if c is not None:
            c.overlay[pos] = val

    def restore(self, ctx: Context, pos: int | None) -> None:
        """Re-establish the overlay and IR values an open last left (AJI lock
        semantics).  pos=None restores a whole-chain open."""
        if not self.devices:
            return
        targets = range(len(self.devices)) if pos is None else [pos]
        touched = False
        for q in targets:
            ov, oir = ctx.overlay.get(q), self.overlay_ir.get(q)
            if ov is not None and oir is not None and self.hw_overlay[q] != ov:
                log.debug("restore: tap %d overlay <- %d bits 0x%X", q, ov[0], ov[1])
                self.access_ir_multi({q: oir})
                self.access_dr_multi([(q, oir, ov[0], ov[1])], False, Tap.UPDATE_DR)
                touched = True
        want = {q: ctx.ir[q] for q in targets if q in ctx.ir}
        if want and (touched or any(self.hw_ir[q] != i for q, i in want.items())):
            log.debug("restore: IR %s", {q: hex(i) for q, i in want.items()})
            self.access_ir_multi(want)

    # ------------------------------------------------------------ whole chain
    def decode_ir(self, length: int, tdi: int) -> dict[int, int] | None:
        """Per-TAP instructions of a whole-chain IR scan, or None if the scan
        does not match the chain layout."""
        try:
            offs = self._ir_layout()
        except ChainError:
            return None
        if length != sum(d.irlen for d in self.devices):
            return None
        return {q: (tdi >> o) & mask(d.irlen)
                for q, (o, d) in enumerate(zip(offs, self.devices))}

    def _dr_split(self, length: int) -> list[int | None]:
        """Per-TAP DR lengths of a whole-chain DR scan, given the current IRs.
        At most one TAP (one holding its overlay instruction) may be unknown."""
        lens = [None if self.hw_ir[q] == self.overlay_ir.get(q) else self._dr_pad(q)
                for q in range(len(self.devices))]
        unknown = [q for q, n in enumerate(lens) if n is None]
        if len(unknown) == 1:
            rest = length - sum(n for n in lens if n is not None)
            lens[unknown[0]] = rest if rest > 0 else None
        elif len(unknown) > 1:
            lens = [n if q not in unknown else None for q, n in enumerate(lens)]
        return lens

    def overlay_writes(self, length: int, tdi: int) -> dict[int, tuple[int, int] | None]:
        """Overlay values a whole-chain DR scan would write, per TAP holding its
        overlay instruction (None = cannot tell)."""
        out: dict[int, tuple[int, int] | None] = {}
        off = 0
        lens = self._dr_split(length)
        exact = None not in lens
        for q, n in enumerate(lens):
            if self.overlay_ir.get(q) is not None and self.hw_ir[q] == self.overlay_ir[q]:
                out[q] = (n, (tdi >> off) & mask(n)) if exact and n else None
            off += n or 0
        return out

    def raw_ir(self, length: int, tdi: int, read: bool, ctx: Context | None = None) -> int:
        tdo = self.e.shift_ir(tdi, length, read, end=Tap.UPDATE_IR) or 0
        decoded = self.decode_ir(length, tdi)
        if decoded is not None:
            self.hw_ir = [decoded[q] for q in range(len(self.devices))]
            if ctx is not None:
                ctx.ir = dict(decoded)
        else:
            self.hw_ir = [None] * len(self.devices)
            if ctx is not None:
                ctx.ir = {}
        return tdo

    def raw_dr(self, length: int, tdi: int, read: bool, end: Tap,
               ctx: Context | None = None) -> int:
        writes = self.overlay_writes(length, tdi) if self.overlay_ir else {}
        tdo = self.e.shift_dr(tdi, length, read, end=end) or 0
        for q, w in writes.items():
            self._note_overlay(q, w[0] if w else None, w[1] if w else 0, end, ctx)
        return tdo

    def any_sequence(self, n: int, tdi: int, tms: int, read: bool) -> int:
        tdo, shifted_ir = self.e.raw(tms, tdi, n, read)
        if shifted_ir:
            self.hw_ir = [None] * len(self.devices)
        self.hw_overlay = [None] * len(self.devices)    # cannot tell what was shifted
        if self.e.state == Tap.TEST_LOGIC_RESET:
            self.hw_ir = [IDCODE] * len(self.devices)
        return tdo or 0

    def run_test_idle(self, clocks: int, exit_rti: bool) -> None:
        self.e.run_test_idle(clocks, exit_rti)

    def test_logic_reset(self) -> None:
        self.e.reset()
        self.hw_ir = [IDCODE] * len(self.devices)
        self.hw_overlay = [None] * len(self.devices)

    def delay_us(self, us: int) -> None:
        self.e.sleep_us(us)

    def flush(self) -> None:
        self.e.flush()

    def recover(self) -> None:
        """After a cable error: TAP state is unknown, so go through Test-Logic-Reset."""
        self.e.reset()
        self.e.flush()
        self.hw_ir = [IDCODE] * len(self.devices)
        self.hw_overlay = [None] * len(self.devices)
