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

from . import claims as aji_claims
from .chain import CAPTURED_PARAMS, ChainController, ChainError, Context, captured_text
from .jtag.engine import mask
from .jtag.tap import Tap
from .link import Link
from .protocol import (AUTH_MD5, AUTH_NONE, PROTOCOL_VERSION, SERVER_ALLOW_REMOTE, SIGNATURE,
                       ChainType, Cmd, DrFlags, Err, Feature, ProtocolError, Reader,
                       RtiFlags, Writer)

log = logging.getLogger(__name__)

# TCK of cables whose clock cannot be set: the USB-Blaster (v1) shifts at ~6 MHz
# (its CPLD runs from a 12 MHz clock; two cycles per TCK).
FIXED_TCK = 6_000_000
SERVER_INFO = "pyajiserver 0.1 (USB-Blaster)"
FIRST_OPEN_ID = 0x1000          # keep open ids disjoint from chain ids (UNLOCK_LOCK_DEVICE)
INFINITE = 0x7FFFFFFF


def nbytes(bits: int) -> int:
    return (bits + 7) // 8


# PROGRESS notifications (bits of user data written since the open's lock, as
# aji_register_progress_callback defines them) at most this often.  Quartus shows
# them as the percentage of a configuration; Intel's server sends them too.
PROGRESS_INTERVAL_S = 1.0

# ACCESS_DR_MULTIPLE writes this long or longer are shifted while they arrive
# (streamed) instead of after the whole payload is in: the programmer sends a
# configuration (~13 MB for a 5CEA9) as one such command.
STREAM_MIN_BYTES = 64 << 10
STREAM_CHUNK_BYTES = 32 << 10
# While streaming, read at most this far ahead of the scan.  The backpressure
# keeps the client sending for the whole configuration, and Quartus' client only
# passes PROGRESS on to the GUI while it sends: with all the data read at once
# (it finished in ~2 s), the GUI stayed at the percentage it had then.  Intel's
# server evidently paces the client too: its GUI percentage moves.
STREAM_WINDOW_BYTES = 512 << 10

# Largest FIFO payload a single command may announce.  A full-device SOF is one
# ~100 Mbit DR (~13 MB); anything near 4 Gbit is a broken client request (seen:
# ACCESS_DR with length/write/read = 0xFFFFFFFF and no data).  Refuse it *before*
# reading, or the session blocks on data that never comes while holding the lock.
MAX_FIFO_BYTES = 128 << 20


# ---------------------------------------------------------------------------
# Shared state
# ---------------------------------------------------------------------------

class _NotStreamable(Exception):
    """A long write that must take the buffered path after all."""


@dataclass(eq=False)
class OpenHandle:
    id: int
    session: "Session"
    chain: "HwChain"
    position: int | None                  # None = OPEN_ENTIRE_CHAIN
    app: str
    claims: list[tuple[int, int, int]] = field(default_factory=list)
    # IR / overlay values to restore on lock.  Shared by all opens of one client on
    # a chain: clients select a node through one open and scan through another
    # (OpenOCD), so what must survive is the hardware as *this client* left it.
    ctx: Context = field(default_factory=Context)
    progress_bits: int = 0                # user data written since this open's lock
    progress_sent: float = 0.0            # monotonic time of the last PROGRESS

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
        self.params: dict[str, int] = {"JtagClock": FIXED_TCK}
        # Temporary TCK set by a client through Set_TCK_Frequency_KHz/_Control (Quartus:
        # 100 kHz while it programs fuses).  (owner session, Hz to go back to)
        self.tck_override: tuple[object, int] | None = None
        self.dead = False                   # cable removed (hot-unplug)
        self.seq = 0                        # runs started (speculation checks it)
        self.on_error = None                # called after a hardware error (hot-plug check)

    async def run(self, fn, *args, touches: bool = True):
        """Run fn on the chain's thread.  touches=False: does not change what the
        hardware holds (e.g. a flush), so it does not void a speculative read."""
        if self.dead:
            raise ChainError(Err.BAD_HARDWARE, "cable removed")
        if touches:
            self.seq += 1
        loop = asyncio.get_running_loop()
        try:
            return await loop.run_in_executor(self.executor, functools.partial(fn, *args))
        except ChainError:
            raise
        except Exception as e:                  # USB / transport failure
            if self.dead:
                raise ChainError(Err.BAD_HARDWARE, "cable removed") from e
            log.error("hardware error on chain %d [%s]: %s", self.id, self.port, e)
            log.debug("hardware error details", exc_info=True)
            if self.on_error is not None:
                self.on_error()                 # maybe unplugged: let hot-plug look now
            try:                                # resync cable + TAP state for next time
                await loop.run_in_executor(self.executor, self.ctrl.recover)
            except Exception as e2:             # noqa: BLE001 - e.g. cable unplugged
                log.warning("chain %d [%s]: recovery failed: %s", self.id, self.port, e2)
                log.debug("recovery failure details", exc_info=True)
            raise ChainError(Err.BAD_HARDWARE, str(e)) from e

    async def set_jtag_clock(self, hz: int) -> int:
        """JtagClock: the cable's normal TCK.  While a TCK override is on, it is
        applied when the override ends.  Returns the frequency the cable will use."""
        cable = self.clock_cable()
        if self.tck_override is not None:
            from .cable.usb_blaster import blaster2_clock
            self.tck_override = (self.tck_override[0], hz)
            return blaster2_clock(hz)[0]
        return await self.run(cable.set_clock, hz)

    async def tck_override_on(self, session: object, khz: int) -> int:
        cable = self.clock_cable()
        base = self.tck_override[1] if self.tck_override else cable.clock_hz
        self.tck_override = (session, base)
        hz = await self.run(cable.set_clock, khz * 1000)
        log.info("chain %d [%s]: TCK override %d kHz -> %d Hz (normal %d Hz)",
                 self.id, self.port, khz, hz, base)
        return hz

    async def tck_override_off(self) -> None:
        if self.tck_override is None:
            return
        _, base = self.tck_override
        self.tck_override = None
        hz = await self.run(self.clock_cable().set_clock, base)
        log.info("chain %d [%s]: TCK override off, back to %d Hz", self.id, self.port, hz)

    def clock_cable(self):
        """The cable if its TCK can be set (USB-Blaster II), else None."""
        cable = getattr(getattr(self.ctrl, "e", None), "cable", None)
        supports = getattr(cable, "supports_clock", None)
        return cable if supports is not None and supports() else None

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
        if isinstance(who, OpenHandle):
            who.progress_bits = 0               # progress counts from aji_lock
        if isinstance(who, OpenHandle) and self.tag:
            await self.run(self.ctrl.restore, who.ctx, who.position)

    async def _acquire(self, who: object, timeout_ms: int) -> int:
        async with self.cond:
            if self.dead:
                return Err.BAD_HARDWARE
            if self.owner is who:
                return Err.LOCKED
            if self.owner is not None:
                if timeout_ms == 0:
                    return Err.CHAIN_IN_USE
                t = None if timeout_ms >= INFINITE else timeout_ms / 1000
                try:
                    await asyncio.wait_for(
                        self.cond.wait_for(lambda: self.owner is None or self.dead), t)
                except asyncio.TimeoutError:
                    return Err.CHAIN_IN_USE
                if self.dead:
                    return Err.BAD_HARDWARE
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
    def __init__(self, chains: list[HwChain], password: str | None = None,
                 speculate: bool = False) -> None:
        self.chains: dict[int, HwChain] = {}
        self.password = password
        self.speculate = speculate          # speculative read look-ahead (--speculate)
        self.spec_hits = self.spec_misses = 0   # totals over all sessions
        self.opens: dict[int, OpenHandle] = {}
        self._next_open = FIRST_OPEN_ID
        self._next_tag = 1
        self.defined: dict[int, tuple[int, str, int]] = {}
        self.defined_tag = 1
        for c in chains:
            self.add_chain(c)
        self.t0 = time.monotonic()

    def add_chain(self, chain: HwChain) -> None:
        if chain.id in self.chains or not 0 < chain.id < FIRST_OPEN_ID:
            raise ValueError(f"bad chain id {chain.id}")
        chain.ctrl.defined = self.defined
        self.chains[chain.id] = chain

    async def remove_chain(self, chain: HwChain) -> None:
        """Hot-unplug: forget the chain, drop its opens and locks, close the cable.
        Clients see it vanish from GET_HARDWARE; commands still naming it fail
        (INVALID_CHAIN_ID / INVALID_OPEN_ID / BAD_HARDWARE) instead of hanging."""
        chain.dead = True
        self.chains.pop(chain.id, None)
        for oid in [i for i, o in self.opens.items() if o.chain is chain]:
            del self.opens[oid]
        async with chain.cond:
            chain.owner = None
            chain.cond.notify_all()             # lock waiters wake up and see .dead
        # Close on the chain's own thread, after any operation still running there.
        loop = asyncio.get_running_loop()
        try:
            await loop.run_in_executor(chain.executor, chain.ctrl.e.close)
        except Exception as e:                  # noqa: BLE001 - it is gone anyway
            log.debug("closing removed cable: %s", e)
        chain.executor.shutdown(wait=False)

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
        self.err_extra = b""
        self.contexts: dict[HwChain, Context] = {}     # per chain, shared by our opens
        self.shapes: collections.Counter = collections.Counter()   # scan shapes, logged at exit
        # Speculative look-ahead (--speculate): recent read requests, the scan run
        # ahead of time (key, data, future, expected chain.seq, open), hits/misses.
        self.spec_hist: collections.deque = collections.deque(maxlen=3)
        self.spec: tuple | None = None
        self.spec_hits = self.spec_misses = 0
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
            Cmd.GET_PARAMETER_BLOCK: self.h_get_parameter_block,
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
            self.err_extra = b""
            err = await self.dispatch(code, rd, w)
            if err:
                w.truncate_block()
                w.set_code(err)
                if self.err_extra:              # e.g. blocker info after CHAIN_IN_USE
                    w.raw(self.err_extra)
                self.batch_error = err
                skipping = True
        for chain in self._touched:
            try:
                await chain.run(chain.ctrl.flush, touches=False)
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
            if err == Err.INSTRUCTION_CLAIMED:
                log.info("%s refused: %s", name, e)
        except (ProtocolError, ConnectionError):
            raise
        except Exception:
            log.exception("error in %s", name)
            err = Err.INTERNAL_ERROR
        log.debug("%s -> %s", name, Err(err).name if err in Err._value2member_map_ else err)
        return int(err)

    def progress(self, op: OpenHandle, bits: int) -> None:
        """Account `bits` of user data written through `op`, and tell the client
        (PROGRESS on mux 1) if it has not heard for PROGRESS_INTERVAL_S."""
        if bits <= 0:
            return
        op.progress_bits += bits
        now = time.monotonic()
        if now - op.progress_sent >= PROGRESS_INTERVAL_S:
            op.progress_sent = now
            w = Writer()
            w.begin_block(Cmd.PROGRESS)
            w.int(op.progress_bits & 0xFFFFFFFF)
            self.link.send_notify(w.getvalue())
            if log.isEnabledFor(logging.DEBUG):
                log.debug("PROGRESS %d bits (FIFO %d bytes, socket %d bytes)", op.progress_bits,
                          len(self.link.fifo(0).buf), self.link.socket_backlog())

    async def fifo_read(self, index: int, n: int) -> bytes:
        """Read a command's FIFO payload, refusing impossible sizes up front."""
        if n < 0 or n > MAX_FIFO_BYTES:
            log.warning("refusing command with %d-byte FIFO payload (client bug?)", n)
            raise ChainError(Err.INVALID_PARAMETER, f"FIFO payload of {n} bytes")
        return await self.link.fifo(index).read(n) if n else b""

    async def skip(self, code: int, rd: Reader) -> None:
        """Consume the FIFO data of a command we are not going to execute."""
        try:
            await self._skip(code, rd)
        except ChainError:
            pass                    # impossible size: the client cannot have sent it

    async def _skip(self, code: int, rd: Reader) -> None:
        f0, f1 = 0, 1
        if code == Cmd.ACCESS_IR_FIFO:
            rd.int(); rd.int(); n = rd.int()
            await self.fifo_read(f0, nbytes(n))
        elif code == Cmd.ACCESS_DR:
            vals = [rd.int() for _ in range(7)]
            batch = rd.int() if rd.remaining() >= 4 else 1
            if vals[4]:
                await self.fifo_read(f0, nbytes(vals[4]) * batch)
        elif code == Cmd.ACCESS_DR_MULTIPLE:
            for it in self._read_dr_multiple(rd)[1]:
                if it[3]:
                    await self.fifo_read(f0, nbytes(it[3]))
        elif code == Cmd.ANY_SEQUENCE:
            rd.int(); n = rd.int()
            await self.fifo_read(f0, nbytes(n))
            await self.fifo_read(f1, nbytes(n))

    async def cleanup(self) -> None:
        if self.spec_hits or self.spec_misses:
            log.info("speculative reads this session: %d hits, %d misses",
                     self.spec_hits, self.spec_misses)
        if self.shapes:
            log.info("scan shapes this session (count, shape):\n%s", "\n".join(
                f"  {n:8d}  {k}" for k, n in self.shapes.most_common(40)))
        for op in [o for o in self.state.opens.values() if o.session is self]:
            await op.chain.release(op)
            del self.state.opens[op.id]
        for chain in list(self.state.chains.values()):
            if chain.tck_override is not None and chain.tck_override[0] is self:
                log.warning("chain %d [%s]: client left a TCK override on; ending it",
                            chain.id, chain.port)
                chain.params["Set_TCK_Frequency_Control"] = 0
                try:
                    await chain.tck_override_off()
                except Exception:                   # noqa: BLE001 - cable may be gone
                    log.exception("restoring TCK")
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
        chains = sorted(self.state.chains.values(), key=lambda c: c.id)
        for c in chains:
            data.int(c.id)
            data.string(c.hw_name)
            data.string(c.port)
            data.int(ChainType.JTAG)
            data.string("")                     # device_name
            if want >= 2:
                data.int(c.features)
        payload = data.getvalue()
        self.link.send_fifo(0, payload)
        w.int(len(chains))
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
    # ------------------------------------------------------------ blocker info
    @staticmethod
    def _who(owner: object) -> tuple[str, tuple | None]:
        if isinstance(owner, OpenHandle):
            return owner.app, owner.session.link.peer
        if isinstance(owner, Session):
            return "JTAG chain lock", owner.link.peer
        return "", None

    def _set_blockers(self, blockers: list[tuple[str, tuple | None]]) -> None:
        """Append AJI blocker info (read_blocker_info in libaji_client) to the
        error reply: int n, n x (string app, int ip_ver<<16 | addr_len, addr)."""
        extra = Writer()
        extra.int(len(blockers))
        for app, peer in blockers:
            extra.string(app[:255])
            try:
                ip = ipaddress.ip_address(peer[0]) if peer else None
            except ValueError:
                ip = None
            addr = ip.packed if ip else b""
            extra.int(((ip.version if ip else 0) << 16) | len(addr))
            extra.raw(addr)
        self.err_extra = extra.getvalue()

    async def _acquire(self, chain: HwChain, who: object, timeout: int) -> int:
        err = await chain.acquire(who, timeout)
        if err == Err.CHAIN_IN_USE:
            self._set_blockers([self._who(chain.owner)])
        return err

    async def h_lock_chain(self, rd: Reader, w: Writer) -> int:
        chain = self.chain(rd.int())
        log.debug("LOCK_CHAIN chain %d [%s]", chain.id, chain.port)
        return await self._acquire(chain, self, rd.int())

    async def h_unlock_chain(self, rd: Reader, w: Writer) -> int:
        return await self.chain(rd.int()).release(self)

    async def h_read_chain(self, rd: Reader, w: Writer) -> int:
        # The same handler serves SCAN_CHAIN; tell them apart by peeking the code.
        force = rd.data[rd.pos - 4] == Cmd.SCAN_CHAIN
        chain = self.chain(rd.int())
        client_tag = rd.int()
        autoscan = rd.int() if rd.remaining() >= 4 else 0
        log.debug("%s chain %d [%s] tag %d autoscan %d", "SCAN_CHAIN" if force else "READ_CHAIN",
                  chain.id, chain.port, client_tag, autoscan)
        # Autoscan also rescans a chain nobody has a device open on: the FPGA may
        # have reconfigured behind our back (nCONFIG, boot from flash, power cycle).
        # Its SLD hub then answers only after a Test-Logic-Reset, which the scan
        # does; without it jtagconfig lists no hub.  Opens hold IR / overlay state
        # a reset would destroy, so leave the chain alone while there are any.
        idle = not any(o.chain is chain for o in self.state.opens.values())
        if force or (autoscan and (chain.tag == 0 or (idle and chain.held_by(self)))):
            if not chain.held_by(self):
                return Err.NOT_LOCKED
            before = [(d.idcode, d.irlen, d.name, d.features) for d in chain.ctrl.devices]
            await chain.run(chain.ctrl.scan)
            after = [(d.idcode, d.irlen, d.name, d.features) for d in chain.ctrl.devices]
            if force or chain.tag == 0 or after != before:
                chain.tag = self.state.new_tag()        # clients drop cached device info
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
        if name == "JtagClock" and chain.clock_cable() is not None:
            # Applied between operations on the chain's worker thread; no lock needed
            # (jtagconfig --setparam sends it without one).  The reply is just the status;
            # GET_PARAMETER then reports the frequency actually used.
            if value <= 0:
                return Err.INVALID_PARAMETER
            chain.params[name] = await chain.set_jtag_clock(value)
            log.info("SET_PARAMETER JtagClock = %d -> %d Hz", value, chain.params[name])
            return Err.NO_ERROR
        if name in ("Set_TCK_Frequency_KHz", "Set_TCK_Frequency_Control") \
                and chain.clock_cable() is not None:
            # Quartus' programmer sets KHz = 100 and Control = 1 before programming
            # fuses (e.g. a non-volatile key), and Control = 0 afterwards.
            if name == "Set_TCK_Frequency_KHz" and value <= 0:
                return Err.INVALID_PARAMETER
            chain.params[name] = value
            khz = chain.params.get("Set_TCK_Frequency_KHz")
            control = chain.params.get("Set_TCK_Frequency_Control", 0)
            log.info("SET_PARAMETER %s = %d", name, value)
            if control and khz:
                await chain.tck_override_on(self, khz)
            elif not control:
                await chain.tck_override_off()
            return Err.NO_ERROR
        if name == "JtagClock":
            # USB-Blaster (v1): fixed TCK.  Accept the write, keep reporting the real
            # clock: clients learn the result only by reading it back (GET_PARAMETER).
            log.info("SET_PARAMETER JtagClock = %d: fixed at %d Hz on this cable",
                     value, FIXED_TCK)
            return Err.NO_ERROR
        log.info("SET_PARAMETER %s = %d (stored, not applied)", name, value)
        chain.params[name] = value
        return Err.NO_ERROR

    async def h_get_parameter(self, rd: Reader, w: Writer) -> int:
        chain = self.chain(rd.int())
        name = rd.string()
        if name == "JtagClock":
            cable = chain.clock_cable()
            w.int(cable.clock_hz if cable is not None else FIXED_TCK)
            return Err.NO_ERROR
        if name not in chain.params:
            log.info("GET_PARAMETER %s: unknown", name)
            return Err.UNIMPLEMENTED
        w.int(chain.params[name])
        return Err.NO_ERROR

    async def h_get_parameter_block(self, rd: Reader, w: Writer) -> int:
        # int chain, str name, int valuemax, int valuetx, raw[valuetx] -> int len, raw[len]
        chain = self.chain(rd.int())
        name = rd.string()
        valuemax, valuetx = rd.int(), rd.int()
        tx = rd.raw(valuetx) if valuetx else b""
        if name in CAPTURED_PARAMS:
            value = captured_text(chain.ctrl.captured[name])[:valuemax]
            w.int(len(value))
            w.raw(value)
            return Err.NO_ERROR
        log.info("GET_PARAMETER_BLOCK %s (max %d, sent %d bytes %s): unknown",
                 name, valuemax, valuetx, tx[:32].hex())
        return Err.UNIMPLEMENTED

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
        if not aji_claims.validate(claims):
            return Err.INVALID_PARAMETER
        others = [(o, c) for o in self.state.opens.values()
                  if o.chain is chain and o.position == pos and o.session is not self
                  for c in o.claims]
        hit = aji_claims.open_conflict(claims, [c for _, c in others])
        if hit is not None:
            owner = next(o for o, c in others if c == hit)
            log.info("OPEN_DEVICE tap %d by '%s' refused: claim (0x%X, %d, 0x%X) held by '%s'",
                     pos, app, hit[0], hit[1], hit[2], owner.app)
            self._set_blockers([self._who(owner)])
            return Err.CHAINS_CLAIMED
        op = OpenHandle(self.state.new_open_id(), self, chain, pos, app, claims,
                        ctx=self.contexts.setdefault(chain, Context()))
        self.state.opens[op.id] = op
        for value in aji_claims.overlay_irs(claims):
            chain.ctrl.overlay_ir[pos] = value & 0xFFFFFFFF
        chain.ctrl.overlaid_ir.setdefault(pos, set()).update(
            v & 0xFFFFFFFF for v in aji_claims.overlaid_irs(claims))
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
        op = OpenHandle(self.state.new_open_id(), self, chain, None, app,
                        ctx=self.contexts.setdefault(chain, Context()))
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
        return await self._acquire(op.chain, op, rd.int())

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
        self._check_ir(self._claim_view(op.chain), op.chain.ctrl, op.position, instr)
        cap = await op.chain.run(op.chain.ctrl.access_ir, op.position, instr, op.tap_ctx())
        w.int(cap)
        return Err.NO_ERROR

    # ------------------------------------------------------------ claim checks
    def _claim_view(self, chain: HwChain) -> dict[int, tuple[list, list]]:
        """Snapshot per TAP: (claims held by this client, claims held by others)."""
        view: dict[int, tuple[list, list]] = {}
        for o in self.state.opens.values():
            if o.chain is chain and o.position is not None and o.claims:
                own, others = view.setdefault(o.position, ([], []))
                (own if o.session is self else others).extend(o.claims)
        return view

    @staticmethod
    def _check(view: dict, pos: int, res: int, value: int, length: int | None = None) -> None:
        own, others = view.get(pos, ((), ()))
        if not aji_claims.may_access(own, others, res, value, length):
            kind = "IR" if res == aji_claims.RES_IR else f"overlay[{length}]"
            raise ChainError(Err.INSTRUCTION_CLAIMED,
                             f"tap {pos} {kind} 0x{value:X} claimed by another client")

    def _check_ir(self, view: dict, ctrl: ChainController, pos: int, instr: int) -> None:
        if instr != mask(ctrl.devices[pos].irlen):          # BYPASS is always available
            self._check(view, pos, aji_claims.RES_IR, instr)

    @classmethod
    def _check_dr(cls, view: dict, ctrl: ChainController, pos: int, ir: object,
                  length: int, tdi: int, ctx: Context) -> None:
        """A DR scan through TAP pos: writing the overlay register, or using a
        register whose meaning depends on the overlay value this open selected."""
        if not isinstance(ir, int):
            return
        if ir == ctrl.overlay_ir.get(pos):
            cls._check(view, pos, aji_claims.RES_OVERLAY, tdi & mask(length), length)
        elif ir in ctrl.overlaid_ir.get(pos, ()) and pos in ctx.overlay:
            olen, oval = ctx.overlay[pos]
            cls._check(view, pos, aji_claims.RES_OVERLAY, oval, olen)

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
        view = self._claim_view(ops[0].chain)
        for p, i in instrs.items():
            self._check_ir(view, ops[0].chain.ctrl, p, i)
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

    async def _discard_fifo(self, n: int) -> None:
        while n > 0:
            k = min(n, STREAM_CHUNK_BYTES)
            await self.fifo_read(0, k)
            n -= k

    async def h_access_dr_multiple(self, rd: Reader, w: Writer) -> int:
        flags, items = self._read_dr_multiple(rd)
        if not items:
            return Err.INVALID_PARAMETER
        # The last item's data comes last on the FIFO: a long write there can be
        # shifted while it arrives (a configuration).  Not with TDO to collect.
        last = items[-1]
        stream = (nbytes(last[3]) >= STREAM_MIN_BYTES and not any(it[5] for it in items)
                  and all(0 < it[1] and it[2] + it[3] <= it[1] for it in items))
        if stream:
            wdata = [await self.fifo_read(0, nbytes(it[3])) if it[3] else b""
                     for it in items[:-1]]
            try:
                return await self._dr_multiple_stream(flags, items, wdata, w)
            except _NotStreamable:
                wdata.append(await self.fifo_read(0, nbytes(last[3])))
            except ChainError:
                await self._discard_fifo(nbytes(last[3]))   # keep the FIFO in step
                raise
        else:
            wdata = [await self.fifo_read(0, nbytes(it[3])) if it[3] else b""
                     for it in items]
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
        view = self._claim_view(ops[0].chain)
        for op, (p, ir, length, tdi) in zip(ops, scan):
            self._check_dr(view, ctrl, p, ir, length, tdi, op.ctx)
        tdos = await ops[0].chain.run(ctrl.access_dr_multi, scan, read, end, ctxs)
        out = bytearray()
        for it, tdo in zip(items, tdos):
            if it[5]:
                out += ((tdo >> it[4]) & mask(it[5])).to_bytes(nbytes(it[5]), "little")
        if out:
            self.link.send_fifo(0, bytes(out))
        for op, it in zip(ops, items):
            self.progress(op, it[3])
        if self.version >= 11:
            w.int(self.state.timestamp())
        return Err.NO_ERROR

    async def _dr_multiple_stream(self, flags: int, items: list, wdata: list[bytes],
                                  w: Writer) -> int:
        """ACCESS_DR_MULTIPLE whose last item's write data is shifted as it arrives.
        Raises _NotStreamable (nothing consumed) if the buffered path must be used."""
        ops = self._multi_opens([it[0] for it in items])
        end = Tap.PAUSE_DR if flags & DrFlags.END_PAUSE_DR else Tap.UPDATE_DR
        chain, ctrl = ops[0].chain, ops[0].chain.ctrl
        big_op, (_, blen, bwoff, bwlen, _, _) = ops[-1], items[-1]
        if big_op.last_ir == ctrl.overlay_ir.get(big_op.position):
            raise _NotStreamable                    # overlay writes need their value checked
        scan = [(op.position, op.last_ir, it[1],
                 (int.from_bytes(wd, "little") & mask(it[3])) << it[2])
                for op, it, wd in zip(ops[:-1], items[:-1], wdata)]
        scan.append((big_op.position, big_op.last_ir, blen, 0))
        view = self._claim_view(chain)
        for op, (p, ir, length, tdi) in zip(ops, scan):
            self._check_dr(view, ctrl, p, ir, length, tdi, op.ctx)
        ctxs = {op.position: op.ctx for op in ops}
        for op, it in zip(ops[:-1], items[:-1]):
            self.progress(op, it[3])
        log.debug("ACCESS_DR_MULTIPLE: streaming %d bits", bwlen)
        await chain.run(ctrl.dr_stream_begin, scan, len(scan) - 1, bwoff, bwlen)
        left = bwlen
        fifo = self.link.fifo(0)
        await fifo.set_limit(STREAM_WINDOW_BYTES)
        try:
            while left:
                bits = min(left, STREAM_CHUNK_BYTES * 8)
                data = int.from_bytes(await self.fifo_read(0, nbytes(bits)), "little")
                if left == bits:
                    await chain.run(ctrl.dr_stream_end, data, bits, end, ctxs)
                else:
                    await chain.run(ctrl.dr_stream_data, data, bits)
                left -= bits
                self.progress(big_op, bits)
        except ChainError:
            raise                                   # chain.run has recovered already
        except BaseException:                       # client gone mid-stream
            if not chain.dead:
                try:
                    await chain.run(ctrl.recover)   # leave Shift-DR: Test-Logic-Reset
                except ChainError:
                    pass
            raise
        finally:
            await fifo.set_limit(None)
        if self.version >= 11:
            w.int(self.state.timestamp())
        return Err.NO_ERROR

    async def h_access_ir_fifo(self, rd: Reader, w: Writer) -> int:
        open_id, flags, length = rd.int(), rd.int(), rd.int()
        data = await self.fifo_read(0, nbytes(length))
        op = self.open(open_id)
        if op.position is not None or length < 2:
            return Err.INVALID_PARAMETER
        read = bool(flags & 1)
        self.shapes[("IR_FIFO", flags, length, hex(int.from_bytes(data, "little")))] += 1
        ctrl, tdi = op.chain.ctrl, int.from_bytes(data, "little")
        decoded = ctrl.decode_ir(length, tdi)
        if decoded:
            view = self._claim_view(op.chain)
            for q, instr in decoded.items():
                self._check_ir(view, ctrl, q, instr)
        tdo = await op.chain.run(ctrl.raw_ir, length, tdi, read, op.ctx)
        if read:
            self.link.send_fifo(0, tdo.to_bytes(nbytes(length), "little"))
        return Err.NO_ERROR

    async def h_access_dr(self, rd: Reader, w: Writer) -> int:
        open_id, length, flags, woff, wlen, roff, rlen = (rd.int() for _ in range(7))
        batch = rd.int() if rd.remaining() >= 4 else 1
        data = await self.fifo_read(0, nbytes(wlen) * batch) if wlen else b""
        op = self.open(open_id)
        if length == 0 or batch == 0 or woff + wlen > length or roff + rlen > length:
            return Err.INVALID_PARAMETER
        if not flags & DrFlags.UNUSED_0 and wlen < length and not self._warned_preserve:
            # flags=0 asks to preserve unwritten bits (recirculate TDO->TDI),
            # which the USB-Blaster cannot do in one pass.  TODO: exact mode.
            log.warning("ACCESS_DR with preserve semantics: filling unwritten bits with 0")
            self._warned_preserve = True
        self.shapes[("DR", "chain" if op.position is None else op.position, length, hex(flags),
                     woff, wlen, roff, rlen, batch)] += 1
        key = (open_id, length, flags, woff, wlen, roff, rlen, batch)
        out = await self._spec_take(op, key, data)
        if out is None:
            out = await op.chain.run(self._dr_job(op, *key[1:], data))
        if rlen:
            self.link.send_fifo(0, out)
        self.progress(op, wlen * batch)
        if self.version >= 11:
            w.int(self.state.timestamp())
        if self.state.speculate:
            self._spec_launch(op, key, data)
        return Err.NO_ERROR

    def _dr_job(self, op: OpenHandle, length: int, flags: int, woff: int, wlen: int,
                roff: int, rlen: int, batch: int, data: bytes):
        """The hardware part of an ACCESS_DR, to run on the chain's thread."""
        end = Tap.PAUSE_DR if flags & DrFlags.END_PAUSE_DR else Tap.UPDATE_DR
        ctrl, pos, ir = op.chain.ctrl, op.position, op.last_ir
        view = self._claim_view(op.chain)
        wb, rb = nbytes(wlen), nbytes(rlen)

        def work() -> bytes:
            out = bytearray()
            for i in range(batch):
                tdi = (int.from_bytes(data[i * wb:(i + 1) * wb], "little") & mask(wlen)) << woff
                if pos is None:
                    for q, wr in ctrl.overlay_writes(length, tdi).items():
                        if wr is not None:
                            self._check(view, q, aji_claims.RES_OVERLAY, wr[1], wr[0])
                    for q, qir in enumerate(ctrl.hw_ir):
                        if qir in ctrl.overlaid_ir.get(q, ()):
                            self._check_dr(view, ctrl, q, qir, 0, 0, op.ctx)
                    tdo = ctrl.raw_dr(length, tdi, rlen > 0, end, op.ctx)
                else:
                    self._check_dr(view, ctrl, pos, ir, length, tdi, op.ctx)
                    tdo = ctrl.access_dr(pos, ir, length, tdi, rlen > 0, end, op.tap_ctx())
                if rlen:
                    out += ((tdo >> roff) & mask(rlen)).to_bytes(rb, "little")
            return bytes(out)
        return work

    # ------------------------------------------------------------ speculative reads
    # Clients wait for each read before sending the next (Quartus reads a flash as
    # 65,536 ACCESS_DR of 2108 bits), so every read pays the server's USB time on
    # top of the network round trip.  With --speculate, once three reads of the
    # same shape carry data in an arithmetic progression (as-is or bit-reversed:
    # the flash loader's read command holds an MSB-first address that grows by
    # 256), the predicted next read is run right after replying.  If the client
    # then sends exactly that, and nothing else touched the chain, the reply comes
    # from the result.  A wrong guess has already run one extra scan on the
    # hardware, which cannot be undone: hence off by default.

    @staticmethod
    def _spec_predict(hist, nbits: int) -> int | None:
        if len(hist) < 3 or len({k for k, _ in hist}) != 1:
            return None
        a, b, c = (d for _, d in hist)
        if c - b == b - a:
            nxt = 2 * c - b
            return nxt if 0 <= nxt < (1 << nbits) else None

        def rev(x: int) -> int:
            return int(format(x, f"0{nbits}b")[::-1], 2)
        ra, rb_, rc = rev(a), rev(b), rev(c)
        if rc - rb_ == rb_ - ra:
            nxt = 2 * rc - rb_
            return rev(nxt) if 0 <= nxt < (1 << nbits) else None
        return None

    def _spec_launch(self, op: OpenHandle, key: tuple, data: bytes) -> None:
        _, length, flags, woff, wlen, roff, rlen, batch = key
        if batch != 1 or not rlen or not wlen or op.chain.owner is not op or op.chain.dead:
            self.spec_hist.clear()
            return
        self.spec_hist.append((key, int.from_bytes(data, "little") & mask(wlen)))
        pred = self._spec_predict(self.spec_hist, wlen)
        if pred is None:
            return
        pdata = pred.to_bytes(nbytes(wlen), "little")
        fut = asyncio.ensure_future(op.chain.run(self._dr_job(op, *key[1:], pdata)))
        fut.add_done_callback(lambda f: f.cancelled() or f.exception())  # no "never retrieved"
        self.spec = (key, pdata, fut, op.chain.seq + 1, op)

    async def _spec_take(self, op: OpenHandle, key: tuple, data: bytes) -> bytes | None:
        """The speculative result for this request, or None (run it for real)."""
        if self.spec is None:
            return None
        skey, sdata, fut, seq, sop = self.spec
        self.spec = None
        try:
            out = await fut
        except Exception:                       # noqa: BLE001 - run the real one instead
            out = None
        if (out is not None and skey == key and sdata == data and sop is op
                and op.chain.seq == seq and op.chain.owner is op):
            self.spec_hits += 1
            self.state.spec_hits += 1
            return out
        self.spec_misses += 1
        self.state.spec_misses += 1
        self.spec_hist.clear()
        if self.spec_misses == 1:
            log.info("speculative read mispredicted (an extra scan ran on the hardware)")
        return None

    async def h_any_sequence(self, rd: Reader, w: Writer) -> int:
        open_id, n, want_tdo = rd.int(), rd.int(), rd.int()
        tdi = await self.fifo_read(0, nbytes(n))
        tms = await self.fifo_read(1, nbytes(n))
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


# TCP receive buffer for client connections.  Small, so the client cannot park
# megabytes of a streamed configuration in socket buffers: Quartus' client only
# passes PROGRESS on to the GUI while it is still sending (see STREAM_WINDOW_BYTES).
# 64 KB per ~8 ms round trip still allows ~8 MB/s inbound, far more than a Blaster.
RCVBUF_BYTES = 64 << 10


def _small_rcvbuf(sock) -> None:
    import socket as _s
    try:
        sock.setsockopt(_s.SOL_SOCKET, _s.SO_RCVBUF, RCVBUF_BYTES)
    except OSError as e:                                # noqa: BLE001
        log.debug("SO_RCVBUF: %s", e)


async def serve(state: ServerState, host: str, port: int) -> None:
    async def on_client(r: asyncio.StreamReader, w: asyncio.StreamWriter) -> None:
        sock = w.get_extra_info("socket")
        if sock is not None:
            _small_rcvbuf(sock)
        await Session(state, r, w).serve()

    srv = await asyncio.start_server(on_client, host, port)
    for sock in srv.sockets:                    # accepted sockets inherit it (window scale)
        _small_rcvbuf(sock)
    log.info("AJI server listening on %s",
             ", ".join(str(s.getsockname()) for s in srv.sockets))
    async with srv:
        await srv.serve_forever()
