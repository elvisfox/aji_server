"""USB-Blaster read-path stress test on real hardware (stop the server first).

Puts every TAP into BYPASS and shifts random data through DR; TDO must equal
TDI delayed by the number of TAPs.  Sweeps the read pipeline depth to find
what the adapter (genuine or clone) tolerates.

    python tools/hwtest.py [--budgets 63,126,256] [--bits 8192] [--rounds 20]
"""
from __future__ import annotations

import argparse
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ajiserver.cable.ftdi_usb import FtdiUsbTransport  # noqa: E402
from ajiserver.cable.usb_blaster import UsbBlasterCable  # noqa: E402
from ajiserver.chain import ChainController  # noqa: E402
from ajiserver.jtag.engine import JtagEngine, mask  # noqa: E402
from ajiserver.jtag.tap import Tap  # noqa: E402


def run(budget: int, bits: int, rounds: int) -> tuple[bool, float]:
    cable = UsbBlasterCable(FtdiUsbTransport(timeout_s=1.0), read_budget=budget)
    e = JtagEngine(cable)
    e.init()
    try:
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
    a = p.parse_args()
    for b in (int(x) for x in a.budgets.split(",")):
        ok, kbps = run(b, a.bits, a.rounds)
        print(f"budget {b:4d}: {'OK  ' if ok else 'FAIL'} {kbps:8.1f} kbit/s read", flush=True)


if __name__ == "__main__":
    main()
