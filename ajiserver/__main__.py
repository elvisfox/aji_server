"""python -m ajiserver [--cable usb-blaster|sim] [--blaster SEL ...] [--port 1309] ..."""
from __future__ import annotations

import argparse
import asyncio
import logging
import sys

from .cable.usb_blaster import READ_BUDGET, UsbBlasterCable
from .chain import ChainController
from .jtag.engine import JtagEngine
from .protocol import DEFAULT_PORT
from .server import HwChain, ServerState, serve

log = logging.getLogger("ajiserver")

DEFAULT_SIM_CHAIN = "0x02d020dd,0x4ba00477:4"


def _engine(transport, budget: int) -> JtagEngine:
    engine = JtagEngine(UsbBlasterCable(transport, read_budget=budget))
    engine.init()
    return engine


def build_engines(args: argparse.Namespace) -> list[tuple[JtagEngine, str, str]]:
    """Open every selected cable: [(engine, hardware name, port name)].
    A cable that fails to open is logged and skipped."""
    out = []
    if args.cable == "sim":
        from .cable.sim import SimBlasterTransport, make_sim_chain
        for i, spec in enumerate(args.sim_chain or [DEFAULT_SIM_CHAIN]):
            out.append((_engine(SimBlasterTransport(make_sim_chain(spec)), args.read_budget),
                        "USB-Blaster", f"SIM-{i}"))
        return out

    from .cable.ftdi_usb import FtdiUsbTransport, find_blasters
    found = find_blasters()
    for b in found:
        log.info("found %s", b)
    wanted = found
    if args.blaster:
        wanted = []
        for sel in args.blaster:
            hits = [b for b in found if b.matches(sel)]
            if not hits:
                log.error("--blaster %s: no such USB-Blaster", sel)
            elif len(hits) > 1 and sel not in [h.location for h in hits]:
                log.warning("--blaster %s matches %d cables (serials are not unique); "
                            "using all of them, select by location to pick one", sel, len(hits))
            wanted += [h for h in hits if h not in wanted]
    # Port names follow USB-n in enumeration order, as Intel's server does; the
    # order is by physical location, so a cable keeps its name across restarts.
    for b in wanted:
        n = found.index(b)
        try:
            engine = _engine(FtdiUsbTransport(location=b.location), args.read_budget)
        except Exception as e:                  # noqa: BLE001
            log.error("cannot open %s: %s", b, e)
            continue
        out.append((engine, "USB-Blaster", f"USB-{n}"))
    return out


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
    p.add_argument("--read-budget", type=int, default=READ_BUDGET,
                   help="max TDO bytes in flight (default %(default)s; lower it if reads "
                        "time out, genuine Blasters tolerate up to ~380)")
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

    engines = build_engines(args)
    if not engines:
        sys.exit("no cable could be opened")
    chains = []
    for i, (engine, hw_name, port) in enumerate(engines, 1):
        chains.append(HwChain(i, ChainController(engine), hw_name=hw_name, port=port))
        log.info("chain %d: %s [%s]", i, hw_name, port)
    state = ServerState(chains, password=args.password)
    try:
        asyncio.run(serve(state, args.host, args.port))
    except KeyboardInterrupt:
        pass
    finally:
        for engine, _, _ in engines:
            try:
                engine.close()
            except Exception:               # noqa: BLE001
                log.exception("closing cable")


if __name__ == "__main__":
    main()
