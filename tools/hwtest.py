"""USB-Blaster (v1 or II) / Arrow USB Blaster read-path stress test on real hardware
(stop the server first).

Puts every TAP into BYPASS and shifts random data through DR; TDO must equal
TDI delayed by the number of TAPs.  Sweeps the read pipeline depth to find
what the adapter (genuine or clone) tolerates.

    python tools/hwtest.py [--blaster SERIAL|LOCATION] [--budgets 63,126,256] [--bits 8192]
    python tools/hwtest.py --budgets 512,1024,1400 --bits 65536    # a USB-Blaster II
    python tools/hwtest.py --budgets 1024 --clocks 24M,16M,6M,1M    # its TCK settings
    python tools/hwtest.py --blaster AR2E3CW9 --budgets 4096,8192 --clocks 30M,15M,6M
"""
from __future__ import annotations

import argparse
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ajiserver.cable.blaster2_usb import Blaster2UsbTransport  # noqa: E402
from ajiserver.cable.ftdi_usb import FtdiUsbTransport  # noqa: E402
from ajiserver.cable.usb_blaster import UsbBlasterCable  # noqa: E402
from ajiserver.chain import ChainController  # noqa: E402
from ajiserver.jtag.engine import JtagEngine, mask  # noqa: E402
from ajiserver.jtag.tap import Tap  # noqa: E402


def run(budget: int, bits: int, rounds: int, info,
        latency: int, blaster2: bool, clock: int | None = None) -> tuple[bool, float]:
    if getattr(info, "kind", "") == "arrow":
        from ajiserver.cable.arrow import open_transport
        from ajiserver.cable.mpsse import MpsseCable
        cable = MpsseCable(open_transport(info, latency, timeout_s=1.0), read_budget=budget)
    elif blaster2:
        cable = UsbBlasterCable(Blaster2UsbTransport(location=info.location, timeout_s=1.0),
                                read_budget=budget, copy_tdo=True)
    else:
        cable = UsbBlasterCable(FtdiUsbTransport(location=info.location, latency_ms=latency,
                                                 timeout_s=1.0), read_budget=budget)
    e = JtagEngine(cable)
    e.init()
    try:
        if clock:
            cable.set_clock(clock)
        ctrl = ChainController(e)
        devs = ctrl.scan()
        ctrl.access_ir_multi({i: mask(d.irlen) for i, d in enumerate(devs)})   # all BYPASS
        n = len(devs)
        t0 = time.perf_counter()
        for r in range(rounds):
            length = bits + random.randrange(0, 16)     # vary alignment
            v = random.getrandbits(length)
            tdo = e.shift_dr(v, length + n, True, end=Tap.UPDATE_DR)
            if (tdo >> n) & mask(length) != v:
                diff = ((tdo >> n) ^ v) & mask(length)
                print(f"    round {r}: MISMATCH, first bad bit {(diff & -diff).bit_length() - 1}")
                return False, 0.0
        dt = time.perf_counter() - t0
        return True, rounds * bits / dt / 1e3
    except Exception as ex:                      # noqa: BLE001
        print(f"    {type(ex).__name__}: {ex}")
        return False, 0.0
    finally:
        e.close()


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--budgets", default="62,63,64,96,126,128,192,256")
    p.add_argument("--bits", type=int, default=8192)
    p.add_argument("--rounds", type=int, default=20)
    p.add_argument("--blaster", help="serial number or USB location (default: first found)")
    p.add_argument("--latency", type=int, default=1, help="FTDI latency timer, ms (default 1)")
    p.add_argument("--clocks", default="",
                   help="TCK settings to test (USB-Blaster II, Arrow), e.g. 24M,16M,6M,1M")
    a = p.parse_args()
    from ajiserver.__main__ import find_cables
    found = [b for b in find_cables()
             if a.blaster is None or b.matches(a.blaster)]
    if not found:
        sys.exit("no matching cable")
    print(f"testing {found[0]}")
    from ajiserver.__main__ import parse_hz
    blaster2 = getattr(found[0], "kind", "") == "usb-blaster2"
    clocks = [parse_hz(x) for x in a.clocks.split(",") if x] or [None]
    for clock in clocks:
        for b in (int(x) for x in a.budgets.split(",")):
            ok, kbps = run(b, a.bits, a.rounds, found[0], a.latency, blaster2, clock)
            tag = f"clock {clock / 1e6:7.3f} MHz " if clock else ""
            print(f"{tag}budget {b:4d}: {'OK  ' if ok else 'FAIL'} {kbps:8.1f} kbit/s read",
                  flush=True)


if __name__ == "__main__":
    main()
