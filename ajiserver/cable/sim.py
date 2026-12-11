"""Simulation backend: a virtual JTAG chain behind a virtual USB-Blaster.

SimBlasterTransport decodes the exact byte stream UsbBlasterCable produces, so
tests exercise the real encoder, the engine, the chain logic and the AJI server
without hardware.
"""
from __future__ import annotations

from ..jtag.tap import NEXT, Tap


class SimDevice:
    """A TAP with IDCODE, BYPASS and some plain data registers (e.g. USER0/1)."""

    def __init__(self, idcode: int | None, irlen: int = 10, idcode_op: int = 0x006,
                 user_regs: dict[int, int] | None = None) -> None:
        self.idcode = idcode
        self.irlen = irlen
        self.idcode_op = idcode_op
        self.bypass_op = (1 << irlen) - 1
        # opcode -> [length, value]; Altera USER0=0x00C, USER1=0x00E
        self.regs = {op: [ln, 0] for op, ln in (user_regs or {0x00C: 32, 0x00E: 32}).items()}
        # Optional SLD-hub model: the USER1 (0x00E) register is the overlay, and the
        # USER0 (0x00C) register seen depends on the overlay value (node select).
        self.hub_nodes: dict[int, list[int]] | None = None
        self.reset()

    def _reg(self) -> list[int] | None:
        if self.hub_nodes is not None and self.ir == 0x00C:
            return self.hub_nodes.setdefault(self.regs[0x00E][1], [32, 0])
        return self.regs.get(self.ir)

    def reset(self) -> None:
        self.ir = self.idcode_op if self.idcode is not None else self.bypass_op
        self.ir_sr = 0
        self.dr_sr = 0
        self.dr_len = 1

    def capture_dr(self) -> None:
        if self.ir == self.idcode_op and self.idcode is not None:
            self.dr_len, self.dr_sr = 32, self.idcode
        elif self._reg() is not None:
            self.dr_len, self.dr_sr = self._reg()
        else:
            self.dr_len, self.dr_sr = 1, 0          # BYPASS captures 0

    def update_dr(self) -> None:
        reg = self._reg()
        if reg is not None:
            reg[1] = self.dr_sr


class SimChain:
    def __init__(self, devices: list[SimDevice]) -> None:
        self.devices = devices                      # index 0 = nearest TDO
        self.state = Tap.TEST_LOGIC_RESET
        self.clocks = 0

    @property
    def tdo(self) -> int:
        if not self.devices:
            return 1
        d0 = self.devices[0]
        if self.state == Tap.SHIFT_IR:
            return d0.ir_sr & 1
        if self.state == Tap.SHIFT_DR:
            return d0.dr_sr & 1
        return 1

    def _shift(self, tdi: int, ir: bool) -> None:
        outs = [((d.ir_sr if ir else d.dr_sr) & 1) for d in self.devices]
        for k, d in enumerate(self.devices):
            bit = outs[k + 1] if k + 1 < len(self.devices) else tdi
            if ir:
                d.ir_sr = (d.ir_sr >> 1) | (bit << (d.irlen - 1))
            else:
                d.dr_sr = (d.dr_sr >> 1) | (bit << (d.dr_len - 1))

    def clock(self, tms: int, tdi: int) -> None:
        self.clocks += 1
        st = self.state
        if st == Tap.CAPTURE_IR:
            for d in self.devices:
                d.ir_sr = 0b01                      # mandatory ...01 capture
        elif st == Tap.SHIFT_IR:
            self._shift(tdi, True)
        elif st == Tap.CAPTURE_DR:
            for d in self.devices:
                d.capture_dr()
        elif st == Tap.SHIFT_DR:
            self._shift(tdi, False)
        nx = NEXT[st][tms]
        if nx == Tap.UPDATE_IR:
            for d in self.devices:
                d.ir = d.ir_sr
        elif nx == Tap.UPDATE_DR:
            for d in self.devices:
                d.update_dr()
        elif nx == Tap.TEST_LOGIC_RESET:
            for d in self.devices:
                d.reset()
        self.state = nx


class SimBlasterTransport:
    """Decodes USB-Blaster bytes and drives a SimChain.

    With ``blaster2=True`` it behaves like a USB-Blaster II: TDO is held until the
    0x5F command byte (or until a whole 512-byte packet is ready), and a read that
    asks for more than was released fails.  It also takes the clock commands
    0x19/0x18 (recorded in ``mode`` / ``div``) and 0x1A/0x5A n (n clocks with the
    last pin byte's TMS/TDI, 0x5A returning one TDO byte per clock), and counts
    clocks by how they were made (``clocks_by``: 'shift', 'pin', 'gen').
    """

    PKT2 = 512

    def __init__(self, chain: SimChain, blaster2: bool = False) -> None:
        self.chain = chain
        self.blaster2 = blaster2
        self.held = bytearray()             # Blaster II: TDO not yet released
        self.rx = bytearray()
        self.tck = 0
        self.tms = 0
        self.tdi = 0
        self.sh_left = 0
        self.sh_read = False
        self.cmd: int | None = None         # Blaster II command waiting for its argument
        self.mode = 0
        self.div = 0
        self.clocks_by = {"shift": 0, "pin": 0, "gen": 0}

    def open(self) -> None: ...
    def close(self) -> None: ...

    def purge(self) -> None:
        self.rx.clear()
        if not self.blaster2:
            self.held.clear()

    def _tdo(self, v: int) -> None:
        if not self.blaster2:
            self.rx.append(v)
            return
        self.held.append(v)
        if len(self.held) >= self.PKT2:
            self.rx += self.held[:self.PKT2]
            del self.held[:self.PKT2]

    def drain(self) -> int:
        n = len(self.rx)
        self.rx.clear()
        return n

    def write(self, data: bytes) -> None:
        ch = self.chain
        for b in data:
            if self.sh_left:
                v = 0
                for i in range(8):
                    v |= ch.tdo << i
                    ch.clock(self.tms, (b >> i) & 1)
                if self.sh_read:
                    self._tdo(v)
                self.sh_left -= 1
                self.clocks_by["shift"] += 8
                continue
            if self.cmd is not None:
                cmd, self.cmd = self.cmd, None
                if cmd == 0x19:
                    self.mode = b
                elif cmd == 0x18:
                    self.div = b
                else:                               # 0x1A / 0x5A: b clocks
                    if not self.div:
                        raise AssertionError("sim: clock generator used with divider 0")
                    if not self.mode & 0x10:
                        # On hardware the generator's TDO read back all ones without it.
                        raise AssertionError("sim: clock generator used without 0x19 bit 4")
                    if b == 0:
                        raise AssertionError("sim: clock command with count 0")
                    for _ in range(b):
                        if cmd == 0x5A:
                            self._tdo(ch.tdo)
                        ch.clock(self.tms, self.tdi)
                    self.clocks_by["gen"] += b
                continue
            if self.blaster2 and b == 0x5F:
                self.rx += self.held
                self.held.clear()
                continue
            if self.blaster2 and b in (0x19, 0x18, 0x1A, 0x5A):
                self.cmd = b
                continue
            if b & 0x80:
                self.sh_left = b & 0x3F
                self.sh_read = bool(b & 0x40)
                continue
            tck, tms, tdi = b & 1, (b >> 1) & 1, (b >> 4) & 1
            if b & 0x40:
                self._tdo(ch.tdo)                   # sample before the edge
            if tck and not self.tck:
                ch.clock(tms, tdi)
                self.clocks_by["pin"] += 1
            self.tck, self.tms, self.tdi = tck, tms, tdi

    def read(self, n: int) -> bytes:
        if len(self.rx) < n:
            raise TimeoutError(f"sim: wanted {n} bytes, have {len(self.rx)}")
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out


class SimMpsseTransport:
    """Decodes the FTDI MPSSE commands MpsseCable produces and drives a SimChain.

    Knows only the commands the cable uses (see mpsse.py); anything else fails, like
    a command arriving before reset_mpsse().  Data is clocked out on the falling
    edge and TDO sampled before the rising edge.  Records the clock divisor
    (``div``) and the low GPIO byte (``pins``, ``dir``)."""

    LEN = {0x19: None, 0x39: None, 0x1B: 2, 0x3B: 2, 0x4B: 2, 0x6B: 2, 0x80: 2, 0x86: 2,
           0x85: 0, 0x87: 0, 0x8A: 0, 0x8D: 0, 0x97: 0, 0xAA: 0}

    def __init__(self, chain: SimChain) -> None:
        self.chain = chain
        self.mpsse = False
        self.buf = bytearray()
        self.rx = bytearray()
        self.div = None
        self.pins = self.dir = 0
        self.tms = 0

    def open(self) -> None: ...
    def close(self) -> None:
        self.mpsse = False

    def reset_mpsse(self) -> None:
        self.mpsse = True
        self.buf.clear()

    def purge(self) -> None:
        self.rx.clear()

    def _clock(self, tms: int, tdi: int) -> int:
        tdo = self.chain.tdo
        self.chain.clock(tms, tdi)
        return tdo

    def write(self, data: bytes) -> None:
        if not self.mpsse:
            raise AssertionError("sim: MPSSE command before reset_mpsse()")
        self.buf += data
        while self.buf:
            op = self.buf[0]
            if op not in self.LEN:
                raise AssertionError(f"sim: unknown MPSSE command 0x{op:02x}")
            n = self.LEN[op]
            if n is None:                               # 0x19 / 0x39 len16 data
                if len(self.buf) < 3:
                    return
                size = (self.buf[1] | self.buf[2] << 8) + 1
                if len(self.buf) < 3 + size:
                    return
                for b in self.buf[3:3 + size]:
                    v = 0
                    for i in range(8):
                        v |= self._clock(self.tms, (b >> i) & 1) << i
                    if op == 0x39:
                        self.rx.append(v)
                del self.buf[:3 + size]
                continue
            if len(self.buf) < 1 + n:
                return
            a = self.buf[1:1 + n]
            del self.buf[:1 + n]
            if op in (0x1B, 0x3B):                      # bits on TDI
                k, v = a[0] + 1, 0
                if k > 8:
                    raise AssertionError("sim: bit shift longer than 8")
                for i in range(k):
                    v = (v >> 1) | (self._clock(self.tms, (a[1] >> i) & 1) << 7)
                if op == 0x3B:
                    self.rx.append(v)
            elif op in (0x4B, 0x6B):                    # TMS bits, TDI = bit 7
                k, v = a[0] + 1, 0
                if k > 7:
                    raise AssertionError("sim: TMS shift longer than 7")
                for i in range(k):
                    self.tms = (a[1] >> i) & 1
                    v = (v >> 1) | (self._clock(self.tms, a[1] >> 7) << 7)
                if op == 0x6B:
                    self.rx.append(v)
            elif op == 0x80:
                self.pins, self.dir = a[0], a[1]
                self.tms = (a[0] >> 3) & 1
            elif op == 0x86:
                self.div = a[0] | a[1] << 8
            elif op == 0xAA:
                self.rx += bytes([0xFA, 0xAA])

    def read(self, n: int) -> bytes:
        if len(self.rx) < n:
            raise TimeoutError(f"sim: wanted {n} bytes, have {len(self.rx)}")
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out


def make_sim_chain(spec: str) -> SimChain:
    """spec: comma separated IDCODEs with optional ':irlen', in AJI position order
    (first entry = position 0 = nearest TDO), e.g. '0x4ba00477:4,0x02d020dd'.
    Use 'none' for a TAP without IDCODE."""
    devs = []
    for item in filter(None, (s.strip() for s in spec.split(","))):
        idc, _, irl = item.partition(":")
        irlen = int(irl) if irl else 10
        idcode = None if idc.lower() in ("none", "bypass") else int(idc, 0)
        idop = 0b1110 if irlen == 4 else 0x006      # ARM DAP vs Altera IDCODE opcode
        devs.append(SimDevice(idcode, irlen, idop))
    return SimChain(devs)
