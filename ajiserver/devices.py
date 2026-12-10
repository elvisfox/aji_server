"""Known TAPs.  IDCODEs / IR lengths taken from OpenOCD tcl/fpga/altera/*.cfg,
tcl/cpld/altera/*.cfg and tcl/target/altera_fpgasoc*.cfg."""
from __future__ import annotations

ALTERA_MFR = 0x0DD          # IDCODE[11:0] for Altera/Intel PSG (JEDEC 0x6E)
VERSION_MASK = 0x0FFFFFFF   # ignore the 4-bit silicon revision
POSSIBLE_HUB = 4            # AJI_DEVFEAT_POSSIBLE_HUB

NAMES: dict[int, str] = {
    # Cyclone III / IV E / 10 LP share part ids.  Newest family first, as Intel's
    # server does: Quartus uses the first name (e.g. as the JIC's flash-loader device).
    0x020F10DD: "10CL006(Y|Z)/10CL010(Y|Z)/EP3C5/EP3C10/EP4CE6/EP4CE10",
    0x020F20DD: "10CL016(Y|Z)/EP3C16/EP4CE15",
    0x020F30DD: "10CL025(Y|Z)/EP3C25/EP4CE22",
    0x020F40DD: "10CL040(Y|Z)/EP3C40/EP4CE30/EP4CE40",
    0x020F50DD: "10CL055(Y|Z)/EP3C55/EP4CE55",
    0x020F60DD: "10CL080(Y|Z)/EP3C80/EP4CE75",
    0x020F70DD: "10CL120(Y|Z)/EP3C120/EP4CE115",
    # Cyclone V
    0x02B150DD: "5CEA2", 0x02B050DD: "5CEA4", 0x02B220DD: "5CEA5", 0x02B130DD: "5CEA7",
    0x02B140DD: "5CEA9", 0x02B010DD: "5CGXC3", 0x02B120DD: "5CGXC4", 0x02B020DD: "5CGXC5",
    0x02B030DD: "5CGXC7", 0x02B040DD: "5CGXC9",
    0x02D110DD: "5CSEA2/5CSXC2", 0x02D010DD: "5CSEA4/5CSXC4", 0x02D120DD: "5CSEA5/5CSXC5",
    0x02D020DD: "5CSEA6/5CSXC6",
    # MAX 10
    0x031810DD: "10M02", 0x0318A0DD: "10M04", 0x031820DD: "10M08", 0x031830DD: "10M16",
    0x031840DD: "10M25", 0x0318D0DD: "10M40", 0x031850DD: "10M50",
    0x031010DD: "10M02", 0x0310A0DD: "10M04", 0x031020DD: "10M08", 0x031030DD: "10M16",
    0x031040DD: "10M25", 0x0310D0DD: "10M40", 0x031050DD: "10M50",
    # MAX II / V
    0x020A10DD: "EPM240", 0x020A20DD: "EPM570", 0x020A30DD: "EPM1270/5M1270Z",
    0x020A40DD: "EPM2210/5M2210Z", 0x020A50DD: "5M40Z..5M240Z", 0x020A60DD: "5M570Z",
    # HPS debug port (Cyclone V / Arria V / Arria 10 SoC)
    0x0BA00477: "SOCVHPS",           # ARM CoreSight JTAG-DP 0x4BA00477 (revision masked)
}

IRLEN_BY_ID: dict[int, int] = {0x0BA00477: 4}


# Optional device table (--device-table), loaded at startup.  The vendor's
# programmer GUI matches the device *name* the server reports against its own part
# list: names such as "5CE(BA9|FA9)" list the candidate parts, while a name it
# doesn't know makes the device show up as UNKNOWN_<idcode>.
# idcode -> (name, irlen, AJI_DEVFEAT features)
DEVICE_TABLE: dict[int, tuple[str, int, int]] = {}
DEVICE_TABLE_BY_PART: dict[int, tuple[str, int, int]] = {}   # keyed by idcode & VERSION_MASK


def load_device_table(path: str) -> int:
    """Load a device table as written by tools/dump_devices.py: one device per line,
    tab separated: idcode (hex), irlen, features (hex), mask (hex), reserved, name.
    Lines starting with '#' are comments.  Returns the number of entries."""
    table: dict[int, tuple[str, int, int]] = {}
    with open(path, encoding="utf-8") as f:
        for lineno, line in enumerate(f, 1):
            line = line.rstrip("\r\n")
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            cols = line.split("\t")
            if len(cols) < 6:
                raise ValueError(f"{path}:{lineno}: expected 6 tab-separated columns")
            table[int(cols[0], 16)] = (cols[5], int(cols[1]), int(cols[2], 16))
    DEVICE_TABLE.clear()
    DEVICE_TABLE.update(table)
    DEVICE_TABLE_BY_PART.clear()
    # Revision-specific entries (top nibble set) must not shadow the generic one.
    for idc in sorted(table, key=lambda i: (i >> 28) != 0):
        DEVICE_TABLE_BY_PART.setdefault(idc & VERSION_MASK, table[idc])
    return len(table)


def lookup(idcode: int | None) -> tuple[str, int | None, int]:
    """Returns (name, irlen or None if unknown, AJI_DEVFEAT features)."""
    if idcode is None:
        return "", None, 0
    hit = DEVICE_TABLE.get(idcode) or DEVICE_TABLE_BY_PART.get(idcode & VERSION_MASK)
    if hit is not None:
        return hit
    key = idcode & VERSION_MASK
    if key in IRLEN_BY_ID:
        return NAMES.get(key, ""), IRLEN_BY_ID[key], 0
    if (idcode & 0xFFF) == ALTERA_MFR:
        # Every Altera/Intel FPGA and CPLD in OpenOCD's configs uses irlen 10.
        return NAMES.get(key, f"Intel 0x{idcode:08X}"), 10, POSSIBLE_HUB
    return "", None, 0
