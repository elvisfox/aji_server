"""Cable hot-plug: keep the server's chains in step with the attached cables.

AJI has no hardware-change notification: clients poll GET_HARDWARE and drop
chains the server stops listing (libaji_client refresh_hardware).  Clients
derive a persistent_id from the chain id, so ids are never reused for another
USB location: a stale id must not silently reach a different board.  A cable
put back into the same socket gets its old chain id and, if free, its old
port name (USB-n) again.  Likewise its JTAG clock (USB-Blaster II): the last
value set is applied again, else the --jtag-clock default.
"""
from __future__ import annotations

import asyncio
import logging
from typing import Callable, Protocol

from .chain import ChainController
from .jtag.engine import JtagEngine
from .server import HwChain, ServerState

log = logging.getLogger(__name__)


class CableInfo(Protocol):
    location: str        # stable key: physical socket
    address: int         # changes when the cable re-enumerates


class CableManager:
    def __init__(self, state: ServerState, discover: Callable[[], list],
                 opener: Callable[[CableInfo], JtagEngine], prefix: str = "USB",
                 hw_name: str = "USB-Blaster", clock_hz: int | None = None) -> None:
        self.state = state
        self.discover = discover            # blocking: returns current CableInfos, in order
        self.opener = opener                # blocking: opens + inits one cable
        self.prefix, self.hw_name = prefix, hw_name
        self.live: dict[str, tuple[HwChain, int]] = {}   # location -> (chain, address)
        self.ids: dict[str, int] = {}       # location -> chain id, kept after unplug
        self.names: dict[str, int] = {}     # location -> last USB-n index
        self.failed: set[str] = set()       # locations whose open failed (logged once)
        self.clock_hz = clock_hz            # TCK for cables that can set it (None: theirs)
        self.clocks: dict[str, int] = {}    # location -> TCK last used, kept after unplug
        self._wake: asyncio.Event | None = None
        self._lock = asyncio.Lock()

    # ------------------------------------------------------------ polling
    async def run(self, interval: float) -> None:
        self._wake = asyncio.Event()
        while True:
            try:
                await asyncio.wait_for(self._wake.wait(), interval)
            except asyncio.TimeoutError:
                pass
            self._wake.clear()
            try:
                await self.sync()
            except Exception:                   # noqa: BLE001 - keep polling
                log.exception("hot-plug scan failed")

    def kick(self) -> None:
        """Check now (e.g. after a USB error: the cable may be gone)."""
        if self._wake is not None:
            self._wake.set()

    async def sync(self) -> None:
        async with self._lock:
            present = {i.location: i for i in await asyncio.to_thread(self.discover)}
            for loc, (chain, addr) in list(self.live.items()):
                info = present.get(loc)
                if info is None:
                    await self._remove(loc, "unplugged")
                elif info.address != addr:
                    await self._remove(loc, "replugged")
            for loc, info in present.items():
                if loc not in self.live:
                    await self._add(info)
            self.failed &= present.keys()       # retry quietly; log again after a replug

    # ------------------------------------------------------------ add / remove
    def _alloc(self, loc: str) -> tuple[int, int]:
        cid = self.ids.get(loc)
        if cid is None:
            cid = max(self.ids.values(), default=0) + 1
        used = {n for c, _ in self.live.values()
                for n in [int(c.port.rsplit("-", 1)[1])]}
        n = self.names.get(loc)
        if n is None or n in used:
            n = next(i for i in range(len(used) + 1) if i not in used)
        return cid, n

    async def _add(self, info: CableInfo) -> None:
        loc = info.location
        try:
            engine = await asyncio.to_thread(self.opener, info)
        except Exception as e:                  # noqa: BLE001
            if loc not in self.failed:
                log.error("cannot open %s: %s (will retry while it stays attached)", info, e)
                self.failed.add(loc)
            else:
                log.debug("still cannot open %s: %s", info, e)
            return
        cable = engine.cable
        want = self.clocks.get(loc, self.clock_hz)
        if want and getattr(cable, "supports_clock", lambda: False)():
            try:
                await asyncio.to_thread(cable.set_clock, want)
            except Exception as e:              # noqa: BLE001
                log.error("cannot set the JTAG clock of %s: %s", info, e)
        cid, n = self._alloc(loc)
        hw_name = getattr(info, "hw_name", None) or self.hw_name    # per cable if it has one
        chain = HwChain(cid, ChainController(engine), hw_name=hw_name,
                        port=f"{self.prefix}-{n}")
        chain.on_error = self.kick
        self.state.add_chain(chain)
        self.ids[loc], self.names[loc] = cid, n
        self.live[loc] = (chain, info.address)
        self.failed.discard(loc)
        log.info("cable added: chain %d %s [%s] = %s", cid, hw_name, chain.port, info)

    async def _remove(self, loc: str, why: str) -> None:
        chain, _ = self.live.pop(loc)
        cable = chain.clock_cable()
        if cable is not None:
            self.clocks[loc] = cable.clock_hz
        log.info("cable %s: chain %d [%s] at %s", why, chain.id, chain.port, loc)
        await self.state.remove_chain(chain)
