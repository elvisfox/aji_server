"""AJI ("JTAG Server") protocol server: sessions, locking, command handlers."""
from __future__ import annotations

import asyncio
import collections
import functools
import hashlib
import ipaddress
import logging
import os
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field

from .chain import ChainController, ChainError, Context
from .jtag.engine import mask
from .jtag.tap import Tap
from .link import Link
from .protocol import (AUTH_MD5, AUTH_NONE, CLAIM_OVERLAY_BIT, PROTOCOL_VERSION, SERVER_ALLOW_REMOTE, SIGNATURE,
                       ChainType, Cmd, DrFlags, Err, Feature, ProtocolError, Reader,
                       RtiFlags, Writer)

log = logging.getLogger(__name__)

SERVER_INFO = "pyajiserver 0.1 (USB-Blaster)"
FIRST_OPEN_ID = 0x1000          # keep open ids disjoint from chain ids (UNLOCK_LOCK_DEVICE)
INFINITE = 0x7FFFFFFF


def nbytes(bits: int) -> int:
    return (bits + 7) // 8


# ---------------------------------------------------------------------------
# Shared state
# ---------------------------------------------------------------------------

@dataclass(eq=False)
class OpenHandle:
    id: int
    session: "Session"
    chain: "HwChain"
    position: int | None                  # None = OPEN_ENTIRE_CHAIN
    app: str
    claims: list[tuple[int, int, int]] = field(default_factory=list)
    ctx: Context = field(default_factory=Context)   # IR / overlay values to restore on lock

    @property
    def last_ir(self) -> int | None:
        return None if self.position is None else self.ctx.ir.get(self.position)

    def tap_ctx(self) -> dict[int, Context]:
        return {} if self.position is None else {self.position: self.ctx}


class HwChain:
    """One cable / JTAG chain as presented to clients."""

    def __init__(self, chain_id: int, ctrl: ChainController, hw_name: str = "USB-Blaster",
                 port: str = "USB-0") -> None:
        self.id = chain_id
        self.ctrl = ctrl
        self.hw_name = hw_name
        self.port = port
        self.features = int(Feature.JTAG | Feature.DYNAMIC)
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix=f"jtag{chain_id}")
        self.owner: object = None           # Session (chain lock) or OpenHandle (device lock)
        self.cond = asyncio.Condition()
        self.tag = 0                        # 0 = never scanned
        self.params: dict[str, int] = {"JtagClock": 6_000_000}

    async def run(self, fn, *args):
        loop = asyncio.get_running_loop()
        try:
            return await loop.run_in_executor(self.executor, functools.partial(fn, *args))
        except ChainError:
            raise
        except Exception as e:                  # USB / transport failure
            log.exception("hardware error")
            try:                                # resync cable + TAP state for next time
                await loop.run_in_executor(self.executor, self.ctrl.recover)
            except Exception:                   # noqa: BLE001
                log.exception("recovery failed")
            raise ChainError(Err.BAD_HARDWARE, str(e)) from e

    def held_by(self, session: "Session") -> bool:
        o = self.owner
        return o is session or (isinstance(o, OpenHandle) and o.session is session)

    async def acquire(self, who: object, timeout_ms: int) -> int:
        err = await self._acquire(who, timeout_ms)
        if err == Err.NO_ERROR:
            await self.restore_for(who)
        return err

    async def restore_for(self, who: object) -> None:
        """AJI lock semantics: a device open finds its IR / overlay as it left them."""
        if isinstance(who, OpenHandle) and self.tag:
            await self.run(self.ctrl.restore, who.ctx, who.position)

    async def _acquire(self, who: object, timeout_ms: int) -> int:
        async with self.cond:
            if self.owner is who:
                return Err.LOCKED
            if self.owner is not None:
                if timeout_ms == 0:
                    return Err.CHAIN_IN_USE
                t = None if timeout_ms >= INFINITE else timeout_ms / 1000
                try:
                    await asyncio.wait_for(self.cond.wait_for(lambda: self.owner is None), t)
                except asyncio.TimeoutError:
                    return Err.CHAIN_IN_USE
            self.owner = who
            return Err.NO_ERROR

    async def release(self, who: object) -> int:
        async with self.cond:
            if self.owner is not who:
                return Err.NOT_LOCKED
            self.owner = None
            self.cond.notify_all()
            return Err.NO_ERROR

    async def transfer(self, frm: object, to: object) -> int:
        async with self.cond:
            if self.owner is not frm:
                return Err.NOT_LOCKED
            self.owner = to
        await self.restore_for(to)
        return Err.NO_ERROR


class ServerState:
    def __init__(self, chains: list[HwChain], password: str | None = None) -> None:
        self.chains = {c.id: c for c in chains}
        self.password = password
        self.opens: dict[int, OpenHandle] = {}
        self._next_open = FIRST_OPEN_ID
        self._next_tag = 1
        self.defined: dict[int, tuple[int, str, int]] = {}
        self.defined_tag = 1
        for c in chains:
            c.ctrl.defined = self.defined
        self.t0 = time.monotonic()

    def new_open_id(self) -> int:
        self._next_open += 1
        return self._next_open

    def new_tag(self) -> int:
        self._next_tag = (self._next_tag + 1) & 0xFFFFFFFF or 1
        return self._next_tag

    def timestamp(self) -> int:
        return int((time.monotonic() - self.t0) * 1000) & 0xFFFFFFFF


# ---------------------------------------------------------------------------
# Per-connection session
# ---------------------------------------------------------------------------

class Session:
    def __init__(self, state: ServerState, reader: asyncio.StreamReader,
                 writer: asyncio.StreamWriter) -> None:
        self.state = state
        self.link = Link(reader, writer)
        self.version = 0
        self.batch_error = 0
        self._touched: set[HwChain] = set()
        self._warned_preserve = False
        self.shapes: collections.Counter = collections.Counter()   # scan shapes, logged at exit
        self.handlers = {
            Cmd.USE_PROTOCOL_VERSION: self.h_use_protocol_version,
            Cmd.GET_VERSION_INFO: self.h_get_version_info,
            Cmd.GET_HARDWARE: self.h_get_hardware,
            Cmd.GET_DEFINED_DEVICES: self.h_get_defined_devices,
            Cmd.GET_QUARTUS_DEVICES: self.h_get_quartus_devices,
            Cmd.DEFINE_DEVICE: self.h_define_device,
            Cmd.LOCK_CHAIN: self.h_lock_chain,
            Cmd.UNLOCK_CHAIN: self.h_unlock_chain,
            Cmd.SCAN_CHAIN: self.h_read_chain,
            Cmd.READ_CHAIN: self.h_read_chain,
            Cmd.SET_PARAMETER: self.h_set_parameter,
            Cmd.GET_PARAMETER: self.h_get_parameter,
            Cmd.OPEN_DEVICE: self.h_open_device,
            Cmd.OPEN_ENTIRE_CHAIN: self.h_open_entire_chain,
            Cmd.CLOSE_DEVICE: self.h_close_device,
            Cmd.LOCK_DEVICE: self.h_lock_device,
            Cmd.UNLOCK_DEVICE: self.h_unlock_device,
            Cmd.UNLOCK_LOCK_DEVICE: self.h_unlock_lock_device,
            Cmd.ACCESS_IR: self.h_access_ir,
            Cmd.ACCESS_IR_FIFO: self.h_access_ir_fifo,
            Cmd.ACCESS_DR: self.h_access_dr,
            Cmd.ACCESS_IR_MULTIPLE: self.h_access_ir_multiple,
            Cmd.ACCESS_DR_MULTIPLE: self.h_access_dr_multiple,
            Cmd.ANY_SEQUENCE: self.h_any_sequence,
            Cmd.RUN_TEST_IDLE: self.h_run_test_idle,
            Cmd.TEST_LOGIC_RESET: self.h_test_logic_reset,
            Cmd.DELAY_MICROSECONDS: self.h_delay,
            Cmd.CONTINUE_COMMANDS: self.h_nop,
        }

    # ------------------------------------------------------------ main loop
    async def serve(self) -> None:
        log.info("client connected: %s", self.link.peer)
        reader = asyncio.create_task(self.link.read_loop())
        try:
            if not await self.handshake():
                return
            while (pkt := await self.link.commands.get()) is not None:
                resp = await self.process(pkt)
                self.link.send_command_packet(resp)
                await self.link.drain()
        except (ProtocolError, ConnectionError) as e:
            log.warning("dropping %s: %s", self.link.peer, e)
        finally:
            await self.cleanup()
            reader.cancel()
            self.link.close()
            log.info("client disconnected: %s", self.link.peer)

    def _is_loopback(self) -> bool:
        try:
            return ipaddress.ip_address(self.link.peer[0]).is_loopback
        except (ValueError, TypeError, IndexError):
            return False

    async def handshake(self) -> bool:
        hello = Writer()
        hello.string(SIGNATURE)
        hello.int(PROTOCOL_VERSION)
        if self._is_loopback():
            hello.int(AUTH_NONE)
            self.link.send_command_packet(hello.getvalue())
            await self.link.drain()
            return True
        if not self.state.password:
            log.warning("rejecting remote client %s (no --password set)", self.link.peer)
            return False
        challenge = os.urandom(16)
        hello.int(AUTH_MD5)
        hello.raw(challenge)
        self.link.send_command_packet(hello.getvalue())
        await self.link.drain()
        pkt = await self.link.commands.get()
        if pkt is None:
            return False
        rd = Reader(pkt)
        ok = False
        if rd.next_block() == Cmd.AUTHENTICATE_MD5:
            want = hashlib.md5(challenge + self.state.password.encode("latin-1")).digest()
            ok = rd.raw(16) == want
        w = Writer()
        w.begin_block(Err.NO_ERROR if ok else Err.NOT_PERMITTED)
        self.link.send_command_packet(w.getvalue())
        await self.link.drain()
        if not ok:
            log.warning("authentication failed for %s", self.link.peer)
        return ok

    async def process(self, pkt: bytes) -> bytes:
        rd = Reader(pkt)
        w = Writer()
        first = True
        skipping = False
        while (code := rd.next_block()) is not None:
            if code == Cmd.PING:                       # debug clients prefix a PING
                w.begin_block(Err.NO_ERROR)
                continue
            if first:
                first = False
                if code == Cmd.CONTINUE_COMMANDS and self.batch_error:
                    # Previous packet of this batch failed: the client assumed
                    # success for everything queued after it, so discard all.
                    w.begin_block(self.batch_error)
                    skipping = True
                    continue
                if code != Cmd.CONTINUE_COMMANDS:
                    self.batch_error = 0
            if skipping:
                await self.skip(code, rd)
                continue
            w.begin_block(Err.NO_ERROR)
            err = await self.dispatch(code, rd, w)
            if err:
                w.truncate_block()
                w.set_code(err)
                self.batch_error = err
                skipping = True
        for chain in self._touched:
            try:
                await chain.run(chain.ctrl.flush)
            except ChainError:
                pass
        self._touched.clear()
        return w.getvalue()

    async def dispatch(self, code: int, rd: Reader, w: Writer) -> int:
        try:
            name = Cmd(code).name
        except ValueError:
            name = f"0x{code:02X}"
        handler = self.handlers.get(code)
        if handler is None:
            log.warning("unimplemented command %s (%d body bytes)", name, rd.remaining())
            return Err.UNIMPLEMENTED
        try:
            err = await handler(rd, w)
        except ChainError as e:
            err = e.code
        except (ProtocolError, ConnectionError):
            raise
        except Exception:
            log.exception("error in %s", name)
            err = Err.INTERNAL_ERROR
        log.debug("%s -> %s", name, Err(err).name if err in Err._value2member_map_ else err)
        return int(err)

    async def skip(self, code: int, rd: Reader) -> None:
        """Consume the FIFO data of a command we are not going to execute."""
        f0, f1 = self.link.fifo(0), self.link.fifo(1)
        if code == Cmd.ACCESS_IR_FIFO:
            rd.int(); rd.int(); n = rd.int()
            await f0.read(nbytes(n))
        elif code == Cmd.ACCESS_DR:
            vals = [rd.int() for _ in range(7)]
            batch = rd.int() if rd.remaining() >= 4 else 1
            if vals[4]:
                await f0.read(nbytes(vals[4]) * batch)
        elif code == Cmd.ACCESS_DR_MULTIPLE:
            for it in self._read_dr_multiple(rd)[1]:
                if it[3]:
                    await f0.read(nbytes(it[3]))
        elif code == Cmd.ANY_SEQUENCE:
            rd.int(); n = rd.int()
            await f0.read(nbytes(n))
            await f1.read(nbytes(n))

    async def cleanup(self) -> None:
        if self.shapes:
            log.info("scan shapes this session (count, shape):\n%s", "\n".join(
                f"  {n:8d}  {k}" for k, n in self.shapes.most_common(40)))
        for op in [o for o in self.state.opens.values() if o.session is self]:
            await op.chain.release(op)
            del self.state.opens[op.id]
        for chain in self.state.chains.values():
            await chain.release(self)

    # ------------------------------------------------------------ lookups
    def chain(self, chain_id: int) -> HwChain:
        c = self.state.chains.get(chain_id)
        if c is None:
            raise ChainError(Err.INVALID_CHAIN_ID)
        return c

    def open(self, open_id: int, need_lock: bool = True) -> OpenHandle:
        op = self.state.opens.get(open_id)
        if op is None or op.session is not self:
            raise ChainError(Err.INVALID_OPEN_ID)
        if need_lock:
            if op.chain.owner is not op:
                raise ChainError(Err.NOT_LOCKED)
            self._touched.add(op.chain)
        return op

    def lockable(self, ident: int) -> tuple[HwChain, object]:
        """Resolve an id from UNLOCK_LOCK_DEVICE to (chain, lock owner object)."""
        if ident in self.state.chains:
            return self.state.chains[ident], self
        op = self.open(ident, need_lock=False)
        return op.chain, op

    # ------------------------------------------------------------ server-level commands
    async def h_nop(self, rd: Reader, w: Writer) -> int:
        return Err.NO_ERROR

    async def h_use_protocol_version(self, rd: Reader, w: Writer) -> int:
        self.version = min(rd.int(), PROTOCOL_VERSION)
        w.int(SERVER_ALLOW_REMOTE if self.state.password else 0)
        return Err.NO_ERROR

    async def h_get_version_info(self, rd: Reader, w: Writer) -> int:
        w.string(SERVER_INFO)
        w.int(0)                    # pgm_parts version (unused by client)
        w.string("")                # server path
        return Err.NO_ERROR

    async def h_get_hardware(self, rd: Reader, w: Writer) -> int:
        want = rd.int() if rd.remaining() >= 4 else 0
        if want < 1:
            return Err.UNIMPLEMENTED            # v0 inline format not supported
        data = Writer()
        for c in self.state.chains.values():
            data.int(c.id)
            data.string(c.hw_name)
            data.string(c.port)
            data.int(ChainType.JTAG)
            data.string("")                     # device_name
            if want >= 2:
                data.int(c.features)
        payload = data.getvalue()
        self.link.send_fifo(0, payload)
        w.int(len(self.state.chains))
        w.int(len(payload))
        return Err.NO_ERROR

    async def h_get_defined_devices(self, rd: Reader, w: Writer) -> int:
        tag = rd.int()
        defs = self.state.defined
        w.int(self.state.defined_tag)
        w.int(len(defs))
        if not defs or tag == self.state.defined_tag:
            w.int(0)
            return Err.NO_ERROR
        data = Writer()
        for idcode, (irlen, name, feats) in defs.items():
            data.int(idcode); data.int(irlen); data.int(feats); data.int(0); data.int(0)
            data.string(name)
        payload = data.getvalue()
        self.link.send_fifo(0, payload)
        w.int(len(payload))
        return Err.NO_ERROR

    async def h_get_quartus_devices(self, rd: Reader, w: Writer) -> int:
        w.int(0)
        w.int(0)
        return Err.NO_ERROR

    async def h_define_device(self, rd: Reader, w: Writer) -> int:
        chain_id, pos, idcode, irlen, feats, _mask, _ = (rd.int() for _ in range(7))
        name = rd.string()
        if chain_id == 0:
            if irlen == 0:
                self.state.defined.pop(idcode, None)
            else:
                self.state.defined[idcode] = (irlen, name, feats)
            self.state.defined_tag += 1
            return Err.NO_ERROR
        chain = self.chain(chain_id)
        if not chain.held_by(self):
            return Err.NOT_LOCKED
        await chain.run(chain.ctrl.define, pos, idcode, irlen, name, feats)
        chain.tag = self.state.new_tag()
        return Err.NO_ERROR

    # ------------------------------------------------------------ chain-level commands
    async def h_lock_chain(self, rd: Reader, w: Writer) -> int:
        chain = self.chain(rd.int())
        return await chain.acquire(self, rd.int())

    async def h_unlock_chain(self, rd: Reader, w: Writer) -> int:
        return await self.chain(rd.int()).release(self)

    async def h_read_chain(self, rd: Reader, w: Writer) -> int:
        # The same handler serves SCAN_CHAIN; tell them apart by peeking the code.
        force = rd.data[rd.pos - 4] == Cmd.SCAN_CHAIN
        chain = self.chain(rd.int())
        client_tag = rd.int()
        autoscan = rd.int() if rd.remaining() >= 4 else 0
        if force or (chain.tag == 0 and autoscan):
            if not chain.held_by(self):
                return Err.NOT_LOCKED
            await chain.run(chain.ctrl.scan)
            chain.tag = self.state.new_tag()
            self._touched.add(chain)
        if chain.tag == 0:
            return Err.CHAIN_NOT_CONFIGURED
        devs = chain.ctrl.devices
        w.int(chain.tag)
        w.int(len(devs))
        if client_tag == chain.tag:
            w.int(0)                                # unchanged: client keeps its copy
            return Err.NO_ERROR
        data = Writer()
        for d in devs:
            data.int(d.aji_idcode); data.int(d.irlen); data.int(d.features)
            data.int(0); data.int(0)
            data.string(d.name)
        payload = data.getvalue()
        if devs:
            self.link.send_fifo(0, payload)
        w.int(len(payload) if devs else 0)
        return Err.NO_ERROR

    async def h_set_parameter(self, rd: Reader, w: Writer) -> int:
        chain = self.chain(rd.int())
        name, value = rd.string(), rd.int()
        log.info("SET_PARAMETER %s = %d (stored, not applied)", name, value)
        chain.params[name] = value
        return Err.NO_ERROR

    async def h_get_parameter(self, rd: Reader, w: Writer) -> int:
        chain = self.chain(rd.int())
        name = rd.string()
        if name not in chain.params:
            log.info("GET_PARAMETER %s: unknown", name)
            return Err.UNIMPLEMENTED
        w.int(chain.params[name])
        return Err.NO_ERROR

    async def h_open_device(self, rd: Reader, w: Writer) -> int:
        chain = self.chain(rd.int())
        pos = rd.int()
        n = rd.int()
        claims = []
        if self.version >= 13:
            for _ in range(n):
                claims.append((rd.int(), rd.int(), rd.long()))
        elif self.version >= 2:
            for _ in range(n):
                claims.append((rd.int(), 0, rd.int()))
        else:
            rd.int()
            claims = [(0, 0, rd.int()) for _ in range(n)]
        app = rd.string()
        if not chain.held_by(self):
            return Err.NOT_LOCKED
        if chain.tag == 0:
            return Err.CHAIN_NOT_CONFIGURED
        if pos >= len(chain.ctrl.devices):
            return Err.BAD_TAP_POSITION
        if chain.ctrl.devices[pos].irlen < 2:
            return Err.DEVICE_NOT_CONFIGURED
        # TODO: enforce claim conflicts between opens (AJI_INSTRUCTION_CLAIMED /
        # AJI_CHAINS_CLAIMED).  For now every open is granted.
        op = OpenHandle(self.state.new_open_id(), self, chain, pos, app, claims)
        self.state.opens[op.id] = op
        for ctype, _, value in claims:
            if ctype & 0x2FF == CLAIM_OVERLAY_BIT:          # IR resource with OVERLAY bit
                chain.ctrl.overlay_ir[pos] = value & 0xFFFFFFFF
        log.info("OPEN_DEVICE tap %d by '%s' -> 0x%X, claims %s", pos, app, op.id,
                 [(hex(t), ln, hex(v)) for t, ln, v in claims])
        w.int(op.id)
        return Err.NO_ERROR

    async def h_open_entire_chain(self, rd: Reader, w: Writer) -> int:
        chain = self.chain(rd.int())
        style = rd.int()
        app = rd.string()
        if style != 0:
            return Err.UNIMPLEMENTED
        if not chain.held_by(self):
            return Err.NOT_LOCKED
        op = OpenHandle(self.state.new_open_id(), self, chain, None, app)
        self.state.opens[op.id] = op
        w.int(op.id)
        return Err.NO_ERROR

    async def h_close_device(self, rd: Reader, w: Writer) -> int:
        op = self.open(rd.int(), need_lock=False)
        await op.chain.release(op)
        del self.state.opens[op.id]
        return Err.NO_ERROR

    async def h_lock_device(self, rd: Reader, w: Writer) -> int:
        op = self.open(rd.int(), need_lock=False)
        return await op.chain.acquire(op, rd.int())

    async def h_unlock_device(self, rd: Reader, w: Writer) -> int:
        op = self.open(rd.int(), need_lock=False)
        return await op.chain.release(op)

    async def h_unlock_lock_device(self, rd: Reader, w: Writer) -> int:
        # Overloaded: (open, open), (chain, open) or (open, chain).
        c1, frm = self.lockable(rd.int())
        c2, to = self.lockable(rd.int())
        if c1 is not c2:
            return Err.INVALID_PARAMETER
        return await c1.transfer(frm, to)

    # ------------------------------------------------------------ JTAG access commands
    async def h_access_ir(self, rd: Reader, w: Writer) -> int:
        open_id, instr, _flags = rd.int(), rd.int(), rd.int()
        op = self.open(open_id)
        if op.position is None:
            return Err.INVALID_PARAMETER
        log.debug("ACCESS_IR tap %d <- 0x%03X", op.position, instr)
        cap = await op.chain.run(op.chain.ctrl.access_ir, op.position, instr, op.tap_ctx())
        w.int(cap)
        return Err.NO_ERROR

    def _multi_opens(self, ids: list[int]) -> list[OpenHandle]:
        """Opens for a *_MULTIPLE command: same chain, per-TAP, chain locked by
        one of them (or by another open of this session)."""
        ops = [self.open(i, need_lock=False) for i in ids]
        chain = ops[0].chain
        if any(o.chain is not chain or o.position is None for o in ops):
            raise ChainError(Err.INVALID_PARAMETER)
        owner = chain.owner
        if not (owner in ops or (isinstance(owner, OpenHandle) and owner.session is self)):
            raise ChainError(Err.NOT_LOCKED)
        self._touched.add(chain)
        return ops

    async def h_access_ir_multiple(self, rd: Reader, w: Writer) -> int:
        # Reverse-engineered from Quartus 22.1: flags, n, n x (open_id, instruction).
        # Response: captured IR per TAP (a guess; extra ints are ignored by clients).
        _flags, n = rd.int(), rd.int()
        pairs = [(rd.int(), rd.int()) for _ in range(n)]
        if n == 0:
            return Err.INVALID_PARAMETER
        ops = self._multi_opens([p[0] for p in pairs])
        instrs = {op.position: instr for op, (_, instr) in zip(ops, pairs)}
        if len(instrs) != n:
            return Err.INVALID_PARAMETER
        log.debug("ACCESS_IR_MULTIPLE %s", {p: hex(i) for p, i in instrs.items()})
        ctxs = {op.position: op.ctx for op in ops}
        cap = await ops[0].chain.run(ops[0].chain.ctrl.access_ir_multi, instrs, ctxs)
        for op in ops:
            w.int(cap[op.position])
        return Err.NO_ERROR

    @staticmethod
    def _read_dr_multiple(rd: Reader) -> tuple[int, list[tuple[int, ...]]]:
        # n, flags, n x (open_id, length, write_offset, write_length, read_offset, read_length)
        n, flags = rd.int(), rd.int()
        return flags, [tuple(rd.int() for _ in range(6)) for _ in range(n)]

    async def h_access_dr_multiple(self, rd: Reader, w: Writer) -> int:
        flags, items = self._read_dr_multiple(rd)
        f0 = self.link.fifo(0)
        wdata = [await f0.read(nbytes(it[3])) if it[3] else b"" for it in items]
        if not items:
            return Err.INVALID_PARAMETER
        for _, length, woff, wlen, roff, rlen in items:
            if length == 0 or woff + wlen > length or roff + rlen > length:
                return Err.INVALID_PARAMETER
        ops = self._multi_opens([it[0] for it in items])
        end = Tap.PAUSE_DR if flags & DrFlags.END_PAUSE_DR else Tap.UPDATE_DR
        scan = [(op.position, op.last_ir, it[1],
                 (int.from_bytes(wd, "little") & mask(it[3])) << it[2])
                for op, it, wd in zip(ops, items, wdata)]
        read = any(it[5] for it in items)
        ctrl = ops[0].chain.ctrl
        ctxs = {op.position: op.ctx for op in ops}
        tdos = await ops[0].chain.run(ctrl.access_dr_multi, scan, read, end, ctxs)
        out = bytearray()
        for it, tdo in zip(items, tdos):
            if it[5]:
                out += ((tdo >> it[4]) & mask(it[5])).to_bytes(nbytes(it[5]), "little")
        if out:
            self.link.send_fifo(0, bytes(out))
        if self.version >= 11:
            w.int(self.state.timestamp())
        return Err.NO_ERROR

    async def h_access_ir_fifo(self, rd: Reader, w: Writer) -> int:
        open_id, flags, length = rd.int(), rd.int(), rd.int()
        data = await self.link.fifo(0).read(nbytes(length))
        op = self.open(open_id)
        if op.position is not None or length < 2:
            return Err.INVALID_PARAMETER
        read = bool(flags & 1)
        self.shapes[("IR_FIFO", flags, length, hex(int.from_bytes(data, "little")))] += 1
        tdo = await op.chain.run(op.chain.ctrl.raw_ir, length,
                                 int.from_bytes(data, "little"), read, op.ctx)
        if read:
            self.link.send_fifo(0, tdo.to_bytes(nbytes(length), "little"))
        return Err.NO_ERROR

    async def h_access_dr(self, rd: Reader, w: Writer) -> int:
        open_id, length, flags, woff, wlen, roff, rlen = (rd.int() for _ in range(7))
        batch = rd.int() if rd.remaining() >= 4 else 1
        wb, rb = nbytes(wlen), nbytes(rlen)
        data = await self.link.fifo(0).read(wb * batch) if wlen else b""
        op = self.open(open_id)
        if length == 0 or batch == 0 or woff + wlen > length or roff + rlen > length:
            return Err.INVALID_PARAMETER
        if not flags & DrFlags.UNUSED_0 and wlen < length and not self._warned_preserve:
            # flags=0 asks to preserve unwritten bits (recirculate TDO->TDI),
            # which the USB-Blaster cannot do in one pass.  TODO: exact mode.
            log.warning("ACCESS_DR with preserve semantics: filling unwritten bits with 0")
            self._warned_preserve = True
        end = Tap.PAUSE_DR if flags & DrFlags.END_PAUSE_DR else Tap.UPDATE_DR
        ctrl, pos, ir = op.chain.ctrl, op.position, op.last_ir
        self.shapes[("DR", "chain" if pos is None else pos, length, hex(flags),
                     woff, wlen, roff, rlen, batch)] += 1

        def work() -> bytes:
            out = bytearray()
            for i in range(batch):
                tdi = (int.from_bytes(data[i * wb:(i + 1) * wb], "little") & mask(wlen)) << woff
                if pos is None:
                    tdo = ctrl.raw_dr(length, tdi, rlen > 0, end, op.ctx)
                else:
                    tdo = ctrl.access_dr(pos, ir, length, tdi, rlen > 0, end, op.tap_ctx())
                if rlen:
                    out += ((tdo >> roff) & mask(rlen)).to_bytes(rb, "little")
            return bytes(out)

        out = await op.chain.run(work)
        if rlen:
            self.link.send_fifo(0, out)
        if self.version >= 11:
            w.int(self.state.timestamp())
        return Err.NO_ERROR

    async def h_any_sequence(self, rd: Reader, w: Writer) -> int:
        open_id, n, want_tdo = rd.int(), rd.int(), rd.int()
        tdi = await self.link.fifo(0).read(nbytes(n))
        tms = await self.link.fifo(1).read(nbytes(n))
        op = self.open(open_id)
        tdo = await op.chain.run(op.chain.ctrl.any_sequence, n, int.from_bytes(tdi, "little"),
                                 int.from_bytes(tms, "little"), bool(want_tdo))
        if want_tdo:
            self.link.send_fifo(0, tdo.to_bytes(nbytes(n), "little"))
        return Err.NO_ERROR

    async def h_run_test_idle(self, rd: Reader, w: Writer) -> int:
        open_id, clocks = rd.int(), rd.int()
        flags = rd.int() if rd.remaining() >= 4 else 0
        op = self.open(open_id)
        await op.chain.run(op.chain.ctrl.run_test_idle, clocks,
                           bool(flags & RtiFlags.EXIT_RTI_STATE))
        return Err.NO_ERROR

    async def h_test_logic_reset(self, rd: Reader, w: Writer) -> int:
        op = self.open(rd.int())
        await op.chain.run(op.chain.ctrl.test_logic_reset)
        return Err.NO_ERROR

    async def h_delay(self, rd: Reader, w: Writer) -> int:
        op = self.open(rd.int())
        await op.chain.run(op.chain.ctrl.delay_us, rd.int())
        return Err.NO_ERROR


async def serve(state: ServerState, host: str, port: int) -> None:
    async def on_client(r: asyncio.StreamReader, w: asyncio.StreamWriter) -> None:
        await Session(state, r, w).serve()

    srv = await asyncio.start_server(on_client, host, port)
    log.info("AJI server listening on %s",
             ", ".join(str(s.getsockname()) for s in srv.sockets))
    async with srv:
        await srv.serve_forever()
