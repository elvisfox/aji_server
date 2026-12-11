"""python -m ajiserver [--cable usb-blaster|sim] [--blaster SEL ...] [--no-hotplug] ...

--cable usb-blaster (the default) serves every USB-Blaster and USB-Blaster II found."""
from __future__ import annotations

import argparse
import asyncio
import logging
import sys

from .cable.usb_blaster import (MAX_READ_BUDGET, MAX_READ_BUDGET_BLASTER2, READ_BUDGET,
                                READ_BUDGET_BLASTER2, UsbBlasterCable)
from .chain import ChainController
from .jtag.engine import JtagEngine
from .protocol import DEFAULT_PORT
from .hotplug import CableManager
from .server import HwChain, ServerState, serve

log = logging.getLogger("ajiserver")

DEFAULT_SIM_CHAIN = "0x02d020dd,0x4ba00477:4"


def _engine(transport, budget: int, copy_tdo: bool = False) -> JtagEngine:
    engine = JtagEngine(UsbBlasterCable(transport, read_budget=budget, copy_tdo=copy_tdo))
    engine.init()
    return engine


def build_sim_chains(args: argparse.Namespace) -> list[HwChain]:
    """Simulated cables: USB-Blasters, or USB-Blaster IIs with --sim-blaster2 (same
    byte stream plus 0x5F and the clock commands, settable JtagClock)."""
    from .cable.sim import SimBlasterTransport, make_sim_chain
    b2 = args.sim_blaster2
    budget = args.read_budget or (READ_BUDGET_BLASTER2 if b2 else READ_BUDGET)
    chains = []
    for i, spec in enumerate(args.sim_chain or [DEFAULT_SIM_CHAIN], 1):
        engine = _engine(SimBlasterTransport(make_sim_chain(spec), blaster2=b2), budget,
                         copy_tdo=b2)
        if b2 and args.jtag_clock:
            engine.cable.set_clock(args.jtag_clock)
        chains.append(HwChain(i, ChainController(engine),
                              hw_name="USB-BlasterII" if b2 else "USB-Blaster",
                              port=f"SIM-{i - 1}"))
    return chains


def find_cables() -> list:
    """USB-Blasters, then USB-Blaster IIs, each in a stable order."""
    from .cable.blaster2_usb import find_blaster2
    from .cable.ftdi_usb import find_blasters
    return find_blasters() + find_blaster2()


def budget_for(args: argparse.Namespace, blaster2: bool) -> int:
    if args.read_budget is None:
        return READ_BUDGET_BLASTER2 if blaster2 else READ_BUDGET
    if not blaster2 and args.read_budget > MAX_READ_BUDGET:
        return MAX_READ_BUDGET              # a larger --read-budget is for Blaster IIs only
    return args.read_budget


def parse_hz(text: str) -> int:
    """'6M', '400k', '1.5M' or plain Hz, as jtagconfig --setparam accepts."""
    t = text.strip().lower().removesuffix("hz")
    mult = {"k": 1_000, "m": 1_000_000}.get(t[-1:], 1)
    num = t[:-1] if mult != 1 else t
    try:
        hz = int(float(num) * mult)
    except ValueError:
        raise argparse.ArgumentTypeError(f"not a frequency: {text!r}") from None
    if hz <= 0:
        raise argparse.ArgumentTypeError("frequency must be > 0")
    return hz


def blaster_manager(args: argparse.Namespace, state: ServerState) -> CableManager:
    """USB-Blasters (v1 and II): all attached, or those matching --blaster (serial or
    location)."""
    from .cable.blaster2_usb import Blaster2UsbTransport
    from .cable.ftdi_usb import FtdiUsbTransport
    sels = args.blaster or []
    warned: set[str] = set()

    def discover():
        found = find_cables()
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
        if getattr(info, "kind", "") == "usb-blaster2":
            return _engine(Blaster2UsbTransport(location=info.location, firmware=args.firmware),
                           budget_for(args, True), copy_tdo=True)
        return _engine(FtdiUsbTransport(location=info.location, latency_ms=args.usb_latency),
                       budget_for(args, False))

    return CableManager(state, discover, opener, prefix="USB", hw_name="USB-Blaster",
                        clock_hz=args.jtag_clock)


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
            if any(not getattr(i, "ready", True) for i in await asyncio.to_thread(find_cables)):
                await asyncio.sleep(3)              # a Blaster II got its firmware: let it
                await mgr.sync()                    # re-enumerate, then open it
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
    p = argparse.ArgumentParser(prog="ajiserver",
                                description="AJI/JTAG Server for USB-Blaster and USB-Blaster II")
    p.add_argument("--host", default="127.0.0.1",
                   help="bind address (use 0.0.0.0 for remote clients; needs --password)")
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--password", help="password for remote (non-loopback) clients")
    p.add_argument("--cable", choices=["usb-blaster", "sim"], default="usb-blaster")
    p.add_argument("--blaster", "--serial", action="append", metavar="SEL",
                   help="serve only this USB-Blaster (v1 or II): serial number or USB location "
                        "(e.g. 1-1.4.2, see --list); repeat for several. Default: all")
    p.add_argument("--list", action="store_true", help="list attached USB-Blasters and exit")
    p.add_argument("--firmware", metavar="HEX",
                   help="USB-Blaster II firmware (blaster_6810.hex in Quartus' bin64), needed "
                        "only for a cable that has none loaded yet; default: looked up under "
                        "$QUARTUS_ROOTDIR")
    p.add_argument("--no-hotplug", action="store_true",
                   help="use only the cables attached at startup (default: cables plugged "
                        "in later are added, unplugged ones removed)")
    p.add_argument("--poll", type=float, default=1.0, metavar="SECONDS",
                   help="how often hot-plug looks for cables (default %(default)s)")
    p.add_argument("--device-table", metavar="FILE",
                   help="device names / IR lengths by IDCODE (see tools/dump_devices.py "
                        "and examples/device_table.tsv); the vendor's programmer GUI "
                        "needs its own names to recognise a device")
    p.add_argument("--jtag-clock", type=parse_hz, metavar="HZ",
                   help="TCK for USB-Blaster IIs, e.g. 6M or 400k: 24M, 16M, or 12M/n "
                        "(12M down to 47k), rounded down. Default: 24M. Clients can change "
                        "it per cable (jtagconfig --setparam <n> JtagClock 6M). The "
                        "USB-Blaster (v1) has a fixed clock")
    p.add_argument("--read-budget", type=int, default=None,
                   help=f"max TDO bytes in flight. USB-Blaster: default {READ_BUDGET}, max "
                        f"{MAX_READ_BUDGET} (clones may drop data above ~300, keep them at "
                        f"the default). USB-Blaster II: default {READ_BUDGET_BLASTER2}, max "
                        f"{MAX_READ_BUDGET_BLASTER2}. Lower it if reads time out or come back "
                        "wrong")
    p.add_argument("--usb-latency", type=int, default=1, metavar="MS",
                   help="FTDI latency timer in ms, 1..255 (default %(default)s; higher only "
                        "slows readbacks, try it if an adapter misbehaves)")
    p.add_argument("--speculate", action="store_true",
                   help="speculative read look-ahead: run the predicted next read early "
                        "(e.g. a flash read-out). A wrong guess runs one extra scan on the "
                        "hardware. Off by default")
    p.add_argument("--sim-blaster2", action="store_true",
                   help="with --cable sim: simulate USB-Blaster IIs (named USB-BlasterII)")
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
        for n, b in enumerate(find_cables()):
            print(f"USB-{n}  {b.location:12s} serial {b.serial or '?':16s} "
                  f"bcdDevice {b.bcd_device:04x}  {b.product}"
                  f"{'' if getattr(b, 'ready', True) else '  (no firmware yet)'}")
        return

    if args.device_table:
        from .devices import load_device_table
        try:
            n = load_device_table(args.device_table)
        except (OSError, ValueError) as e:
            p.error(f"--device-table: {e}")
        log.info("device table: %d entries from %s", n, args.device_table)
    if args.read_budget is not None and not 1 <= args.read_budget <= MAX_READ_BUDGET_BLASTER2:
        p.error(f"--read-budget must be 1..{MAX_READ_BUDGET_BLASTER2}: above that Blasters "
                f"stall (USB-Blasters use at most {MAX_READ_BUDGET})")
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
