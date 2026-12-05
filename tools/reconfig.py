"""Make an Intel FPGA reconfigure from its configuration flash by loading
PULSE_NCONFIG (IR 0x001) over JTAG, through an AJI server.  Useful after JIC
programming on boards without an nCONFIG button (Quartus' "i" step doesn't do it).

    python tools/reconfig.py [host[:port]] [--tap 0]
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from aji_client import AjiClient  # noqa: E402

PULSE_NCONFIG = 0x001
RUN_TEST_IDLE = 0xCA


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("target", nargs="?", default="127.0.0.1:13090")
    p.add_argument("--chain", type=int, default=1)
    p.add_argument("--tap", type=int, default=0, help="chain position (0 = nearest TDO)")
    a = p.parse_args()
    host, _, port = a.target.partition(":")
    c = AjiClient(host, int(port or 1309))
    c.lock_chain(a.chain)
    try:
        _, _, devs = c.read_chain(a.chain, scan=True)
        oid = c.open_device(a.chain, a.tap, [(0, 0, PULSE_NCONFIG)], app="reconfig")
        c.unlock_lock(a.chain, oid)
        c.access_ir(oid, PULSE_NCONFIG)
        c.transact([(RUN_TEST_IDLE, [("i", oid), ("i", 1000), ("i", 0)])])
        c.unlock_lock(oid, a.chain)
        c.close_device(oid)
        print(f"PULSE_NCONFIG sent to tap {a.tap} ({devs[a.tap]['idcode']:08X})")
    finally:
        c.unlock_chain(a.chain)


if __name__ == "__main__":
    main()
