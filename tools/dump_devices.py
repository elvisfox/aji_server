"""Save the device table of the vendor's JTAG server (jtagserver / jtagd) for --device-table.

The vendor's server answers GET_QUARTUS_DEVICES with the devices its tools know:
IDCODE, IR length, features and the name the programmer GUI matches against its
part list (e.g. "5CE(BA9|FA9)").  No cable needs to be attached.  Run it where that
server runs (it accepts local clients without a password):

    python tools/dump_devices.py [host[:port]] [-o device_table.tsv]

The table comes from your own installation of the vendor's software: use it only
as the vendor's license (EULA) allows.  Provided for reference only.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from aji_client import AjiClient  # noqa: E402

from ajiserver.protocol import Cmd, Reader  # noqa: E402


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("target", nargs="?", default="127.0.0.1:1309")
    p.add_argument("-o", "--output", default="device_table.tsv")
    a = p.parse_args()
    host, _, port = a.target.partition(":")
    c = AjiClient(host, int(port or 1309))
    r = c.transact([(Cmd.GET_QUARTUS_DEVICES, [])])[0]
    n, flen = r.int(), r.int()
    f = Reader(c.fifo_take(flen), single_block=True) if flen else None
    lines = [f"# Device table of {c.version_info}, {n} devices.",
             "# For ajiserver --device-table. Use only as the vendor's EULA allows.",
             "# Columns, tab separated: idcode, irlen, features, mask, reserved, name"]
    for _ in range(n):
        idc, irlen, feats, msk, reserved = (f.int() for _ in range(5))
        lines.append(f"{idc:08X}\t{irlen}\t{feats:X}\t{msk:08X}\t{reserved:X}\t{f.string()}")
    Path(a.output).write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"{n} devices from {c.version_info!r} written to {a.output}")


if __name__ == "__main__":
    main()
