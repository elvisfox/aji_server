"""Known TAPs.  IDCODEs / IR lengths taken from OpenOCD tcl/fpga/altera/*.cfg,
tcl/cpld/altera/*.cfg and tcl/target/altera_fpgasoc*.cfg."""
from __future__ import annotations

ALTERA_MFR = 0x0DD          # IDCODE[11:0] for Altera/Intel PSG (JEDEC 0x6E)
VERSION_MASK = 0x0FFFFFFF   # ignore the 4-bit silicon revision

NAMES: dict[int, str] = {
    # Cyclone III / IV E / 10 LP share part ids
    0x020F10DD: "EP4CE6/EP4CE10/EP3C5/EP3C10/10CL006/10CL010",
    0x020F20DD: "EP4CE15/EP3C16/10CL016",
    0x020F30DD: "EP4CE22/EP3C25/10CL025",
    0x020F40DD: "EP4CE30/EP4CE40/EP3C40/10CL040",
    0x020F50DD: "EP4CE55/EP3C55/10CL055",
    0x020F60DD: "EP4CE75/EP3C80/10CL080",
    0x020F70DD: "EP4CE115/EP3C120/10CL120",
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


def lookup(idcode: int | None) -> tuple[str, int | None, bool]:
    """Returns (name, irlen or None if unknown, possible SLD hub)."""
    if idcode is None:
        return "", None, False
    key = idcode & VERSION_MASK
    if key in IRLEN_BY_ID:
        return NAMES.get(key, ""), IRLEN_BY_ID[key], False
    if (idcode & 0xFFF) == ALTERA_MFR:
        # Every Altera/Intel FPGA and CPLD in OpenOCD's configs uses irlen 10.
        return NAMES.get(key, f"Intel 0x{idcode:08X}"), 10, True
    return "", None, False
