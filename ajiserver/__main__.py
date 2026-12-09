"""python -m ajiserver [--cable usb-blaster|sim] [--blaster SEL ...] [--no-hotplug] ..."""
from __future__ import annotations

import argparse
import asyncio
import logging
import sys

from .cable.usb_blaster import MAX_READ_BUDGET, READ_BUDGET, UsbBlasterCable
from .chain import ChainController
from .jtag.engine import JtagEngine
from .protocol import DEFAULT_PORT
from .hotplug import CableManager
from .server import HwChain, ServerState, serve

log = logging.getLogger("ajiserver")

DEFAULT_SIM_CHAIN = "0x02d020dd,0x4ba00477:4"


def _engine(transport, budget: int) -> JtagEngine:
    engine = JtagEngine(UsbBlasterCable(transport, read_budget=budget))
    engine.init()
    return engine


def build_sim_chains(args: argparse.Namespace) -> list[HwChain]:
    from .cable.sim import SimBlasterTransport, make_sim_chain
    return [HwChain(i, ChainController(_engine(SimBlasterTransport(make_sim_chain(spec)),
                                               args.read_budget)),
                    hw_name="USB-Blaster", port=f"SIM-{i - 1}")
            for i, spec in enumerate(args.sim_chain or [DEFAULT_SIM_CHAIN], 1)]


def blaster_manager(args: argparse.Namespace, state: ServerState) -> CableManager:
    """USB-Blasters: all attached, or those matching --blaster (serial or location)."""
    from .cable.ftdi_usb import FtdiUsbTransport, find_blasters
    sels = args.blaster or []
    warned: set[str] = set()

    def discover():
        found = find_blasters()
        if not sels:
            return found
        out = []
        for sel in sels:
            hits = [b for b in found if b.matches(sel)]
            if len(hits) > 1 and sel not in [h.location for h in hits] and sel not in warned:
                log.warning("--blaster %s matches %d cables (serials are not unique); "
                            "using all of them, select by location to pick one", sel, len(hits))
                warned.add(sel)
            out += [h for h in hits if h not in out]
        return out

    def opener(info):
        return _engine(FtdiUsbTransport(location=info.location, latency_ms=args.usb_latency),
                       args.read_budget)

    return CableManager(state, discover, opener, prefix="USB", hw_name="USB-Blaster")


async def amain(args: argparse.Namespace) -> None:
    state = ServerState([], password=args.password, speculate=args.speculate)
    mgr = None
    try:
        if args.cable == "sim":
            for c in build_sim_chains(args):
                state.add_chain(c)
                log.info("chain %d: %s [%s]", c.id, c.hw_name, c.port)
        else:
            mgr = blaster_manager(args, state)
            await mgr.sync()                    # cables present at startup, USB-0.. in order
            if not state.chains:
                if args.no_hotplug:
                    sys.exit("no USB-Blaster could be opened")
                log.warning("no USB-Blaster yet; waiting for one to be plugged in")
            if args.speculate:
                log.warning("speculative reads on: a wrong guess runs an extra scan")
            if not args.no_hotplug:
                asyncio.create_task(mgr.run(args.poll))
                log.info("hot-plug on: checking for cables every %.1f s", args.poll)
        await serve(state, args.host, args.port)
    finally:
        for c in state.chains.values():         # every cable still attached
            try:
                c.ctrl.e.close()
            except Exception:                   # noqa: BLE001
                log.exception("closing cable")


def main() -> None:
    p = argparse.ArgumentParser(prog="ajiserver", description="AJI/JTAG Server for USB-Blaster")
    p.add_argument("--host", default="127.0.0.1",
                   help="bind address (use 0.0.0.0 for remote clients; needs --password)")
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--password", help="password for remote (non-loopback) clients")
    p.add_argument("--cable", choices=["usb-blaster", "sim"], default="usb-blaster")
    p.add_argument("--blaster", "--serial", action="append", metavar="SEL",
                   help="serve only this USB-Blaster: serial number or USB location "
                        "(e.g. 1-1.4.2, see --list); repeat for several. Default: all")
    p.add_argument("--list", action="store_true", help="list attached USB-Blasters and exit")
    p.add_argument("--no-hotplug", action="store_true",
                   help="use only the cables attached at startup (default: cables plugged "
                        "in later are added, unplugged ones removed)")
    p.add_argument("--poll", type=float, default=1.0, metavar="SECONDS",
                   help="how often hot-plug looks for cables (default %(default)s)")
    p.add_argument("--device-table", metavar="FILE",
                   help="device names / IR lengths by IDCODE (see tools/dump_devices.py "
                        "and examples/device_table.tsv); the vendor's programmer GUI "
                        "needs its own names to recognise a device")
    p.add_argument("--read-budget", type=int, default=READ_BUDGET,
                   help="max TDO bytes in flight (default %(default)s, max "
                        f"{MAX_READ_BUDGET}; clones may drop data above ~300, keep them "
                        "at the default; lower it if reads time out or come back wrong)")
    p.add_argument("--usb-latency", type=int, default=1, metavar="MS",
                   help="FTDI latency timer in ms, 1..255 (default %(default)s; higher only "
                        "slows readbacks, try it if an adapter misbehaves)")
    p.add_argument("--speculate", action="store_true",
                   help="speculative read look-ahead: run the predicted next read early "
                        "(e.g. a flash read-out). A wrong guess runs one extra scan on the "
                        "hardware. Off by default")
    p.add_argument("--sim-chain", action="append", metavar="SPEC",
                   help="simulated TAPs, position 0 (nearest TDO) first; repeat for "
                        f"several simulated cables (default {DEFAULT_SIM_CHAIN})")
    p.add_argument("-v", "--verbose", action="count", default=0,
                   help="-v commands, -vv raw packet trace")
    args = p.parse_args()

    level = {0: logging.INFO, 1: logging.DEBUG}.get(args.verbose, 5)
    logging.addLevelName(5, "TRACE")
    logging.basicConfig(level=level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s")

    if args.list:
        from .cable.ftdi_usb import find_blasters
        for n, b in enumerate(find_blasters()):
            print(f"USB-{n}  {b.location:12s} serial {b.serial or '?':10s} "
                  f"bcdDevice {b.bcd_device:04x}  {b.product}")
        return

    if args.device_table:
        from .devices import load_device_table
        try:
            n = load_device_table(args.device_table)
        except (OSError, ValueError) as e:
            p.error(f"--device-table: {e}")
        log.info("device table: %d entries from %s", n, args.device_table)
    if not 1 <= args.read_budget <= MAX_READ_BUDGET:
        p.error(f"--read-budget must be 1..{MAX_READ_BUDGET}: above that Blasters stall")
    if not 1 <= args.usb_latency <= 255:
        p.error("--usb-latency must be 1..255 ms")
    if args.poll <= 0:
        p.error("--poll must be > 0 (use --no-hotplug to disable hot-plug)")
    try:
        asyncio.run(amain(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
