"""python -m ajiserver [--cable usb-blaster|sim] [--port 1309] ..."""
from __future__ import annotations

import argparse
import asyncio
import logging

from .cable.usb_blaster import READ_BUDGET, UsbBlasterCable
from .chain import ChainController
from .jtag.engine import JtagEngine
from .protocol import DEFAULT_PORT
from .server import HwChain, ServerState, serve


def build_engine(args: argparse.Namespace) -> JtagEngine:
    if args.cable == "sim":
        from .cable.sim import SimBlasterTransport, make_sim_chain
        transport = SimBlasterTransport(make_sim_chain(args.sim_chain))
    else:
        from .cable.ftdi_usb import FtdiUsbTransport
        transport = FtdiUsbTransport(serial=args.serial)
    engine = JtagEngine(UsbBlasterCable(transport, read_budget=args.read_budget))
    engine.init()
    return engine


def main() -> None:
    p = argparse.ArgumentParser(prog="ajiserver", description="AJI/JTAG Server for USB-Blaster")
    p.add_argument("--host", default="127.0.0.1",
                   help="bind address (use 0.0.0.0 for remote clients; needs --password)")
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--password", help="password for remote (non-loopback) clients")
    p.add_argument("--cable", choices=["usb-blaster", "sim"], default="usb-blaster")
    p.add_argument("--serial", help="USB-Blaster serial number")
    p.add_argument("--read-budget", type=int, default=READ_BUDGET,
                   help="max TDO bytes in flight (default %(default)s; lower it if reads "
                        "time out, genuine Blasters tolerate up to ~380)")
    p.add_argument("--sim-chain", default="0x02d020dd,0x4ba00477:4",
                   help="simulated TAPs, position 0 (nearest TDO) first")
    p.add_argument("-v", "--verbose", action="count", default=0,
                   help="-v commands, -vv raw packet trace")
    args = p.parse_args()

    level = {0: logging.INFO, 1: logging.DEBUG}.get(args.verbose, 5)
    logging.addLevelName(5, "TRACE")
    logging.basicConfig(level=level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s")

    engine = build_engine(args)
    chain = HwChain(1, ChainController(engine),
                    hw_name="USB-Blaster", port="USB-0" if args.cable != "sim" else "SIM-0")
    state = ServerState([chain], password=args.password)
    try:
        asyncio.run(serve(state, args.host, args.port))
    except KeyboardInterrupt:
        pass
    finally:
        engine.close()


if __name__ == "__main__":
    main()
