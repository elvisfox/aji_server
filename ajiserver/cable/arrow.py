"""Arrow USB Blaster (FT2232H, e.g. on the CYC1000 / MAX1000 boards).

Channel A is the JTAG port (MPSSE, see mpsse.py); channel B is the board's UART and
is left alone.  Only one program can hold channel A at a time.  Two ways to reach it:

* **libusb** (pyusb, ``FtdiUsbTransport``): Linux, macOS, or Windows with channel A
  (interface 0) bound to WinUSB with Zadig.  Found by pyusb, located like the
  USB-Blasters (``bus-port.port``), with a real USB address, so hot-plug sees every
  replug.  The chip buffers only 4 KiB towards the host and nothing reads it while we
  write, so the read budget is kept below that (READ_BUDGET_LIBUSB, see ANALYSIS 2c).
* **D2XX** (``ftd2xx``, ``D2xxTransport``): Windows with FTDI's own driver, the one
  Arrow's software uses.  No Zadig, and Arrow's software keeps working when this server
  is not running.  D2XX lists an FTDI channel that another program has open with empty
  strings, so such a cable is not found until it is free.

pyusb sees every FTDI device, but can read the strings only of one it can reach.  A
device whose strings it can't read is on FTDI's driver: only then is ``ftd2xx``
imported, so neither USB-Blasters nor libusb setups need it.  An exception: on
Windows, once we hold the cable, its strings can't be read through a second handle.
A device at the same location with the same USB address is the same enumeration, so
it is taken to be the Arrow cable seen there before (``_seen``); otherwise hot-plug
would drop the open cable on every poll.

D2XX location: the D2XX location id of channel A (e.g. ``ftdi-181``): the same physical
USB port gives the same id.  D2XX has no USB address, so a cable on D2XX replugged between
two hot-plug polls is not seen as a new device; its old handle then fails and the
cable's recovery reopens it.  Known problem: that first operation fails, and the chain
is kept with its opens and locks instead of being removed and re-added (ANALYSIS 5,
item 11).
"""
from __future__ import annotations

import logging
import time
from dataclasses import dataclass

from .ftdi_usb import FtdiUsbTransport, usb_location

log = logging.getLogger(__name__)

VID_FTDI = 0x0403
ARROW_DESC = b"Arrow USB Blaster"
HW_NAME = "Arrow-USB-Blaster"
OPEN_BY_LOCATION = 4
MPSSE_TYPES = {6: "FT2232H", 7: "FT4232H", 8: "FT232H"}   # D2XX device types
BITMODE_RESET, BITMODE_MPSSE = 0x00, 0x02
# libusb read budget (ANALYSIS 2c): 7680 bytes in flight passed, 8192 stalled.
READ_BUDGET_LIBUSB = 3072
MAX_READ_BUDGET_LIBUSB = 6144
_warned = False
_seen: dict[tuple[str, int], "ArrowInfo"] = {}   # (location, address) -> libusb cable


@dataclass
class ArrowInfo:
    location: str
    serial: str
    product: str
    bcd_device: int = 0
    address: int = 0         # D2XX has none; see the module docstring
    loc_id: int = 0          # D2XX only
    pid: int = 0             # libusb only
    transport: str = "d2xx"  # or "libusb"
    kind: str = "arrow"
    hw_name: str = HW_NAME

    def matches(self, sel: str) -> bool:
        return sel in (self.location, self.serial)

    def __str__(self) -> str:
        return (f"{self.product} serial {self.serial or '?'} at {self.location} "
                f"[{self.transport}]")


def _import_ftd2xx():
    global _warned
    try:
        import ftd2xx
        return ftd2xx
    except Exception as e:                  # noqa: BLE001 - ImportError, or no D2XX library
        if not _warned:
            log.warning("FTDI device found, but ftd2xx is not usable (%s): Arrow USB "
                        "Blasters need 'pip install ftd2xx' (and FTDI's D2XX driver)", e)
            _warned = True
        return None


def find_arrow() -> list[ArrowInfo]:
    """All attached Arrow USB Blasters: those reachable through libusb (by USB
    location), then those on FTDI's driver (by D2XX location id)."""
    import usb.core
    out, on_ftdi_driver = [], False
    devs = sorted(usb.core.find(find_all=True, idVendor=VID_FTDI) or [],
                  key=lambda d: (d.bus, tuple(getattr(d, "port_numbers", None) or ()),
                                 d.address))
    present = set()
    for dev in devs:
        key = (usb_location(dev), dev.address)
        present.add(key)
        try:
            product, serial = dev.product or "", dev.serial_number or ""
        except (usb.core.USBError, ValueError, NotImplementedError):
            if key in _seen:                    # our own open cable (Windows)
                out.append(_seen[key])
            else:
                on_ftdi_driver = True           # strings unreadable: FTDI's driver
            continue
        if product.startswith(ARROW_DESC.decode()):
            info = ArrowInfo(location=key[0], serial=serial, product=product,
                             bcd_device=dev.bcdDevice, address=dev.address,
                             pid=dev.idProduct, transport="libusb")
            _seen[key] = info
            out.append(info)
    for key in set(_seen) - present:            # unplugged or re-enumerated
        del _seen[key]
    if on_ftdi_driver:
        out += _find_d2xx()
    return out


def _find_d2xx() -> list[ArrowInfo]:
    ftd2xx = _import_ftd2xx()
    if ftd2xx is None:
        return []
    out = []
    for i in range(ftd2xx.createDeviceInfoList()):
        d = ftd2xx.getDeviceInfoDetail(i, update=False)
        desc, serial = d["description"], d["serial"]
        if not desc.startswith(ARROW_DESC) or not desc.endswith(b" A"):
            continue
        out.append(ArrowInfo(location=f"ftdi-{d['location']:x}",
                             serial=serial.decode("ascii", "replace").removesuffix("A"),
                             product=desc[:-2].decode("ascii", "replace"),
                             loc_id=d["location"]))
    return sorted(out, key=lambda a: a.loc_id)


def open_transport(info: ArrowInfo, latency_ms: int = 1, timeout_s: float = 2.0):
    """The transport for a cable found by find_arrow (not opened yet)."""
    if info.transport == "libusb":
        return FtdiUsbTransport(vid=VID_FTDI, pid=info.pid, location=info.location,
                                latency_ms=latency_ms, timeout_s=timeout_s, interface=0,
                                mpsse=True, name=info.product or "Arrow USB Blaster")
    return D2xxTransport(info.loc_id, latency_ms, timeout_s)


class D2xxTransport:
    def __init__(self, loc_id: int, latency_ms: int = 1, timeout_s: float = 2.0) -> None:
        self.loc_id = loc_id
        self.latency_ms = latency_ms
        self.timeout_s = timeout_s
        self.dev = None

    def open(self) -> None:
        ftd2xx = _import_ftd2xx()
        if ftd2xx is None:
            raise RuntimeError("ftd2xx is not available")
        try:
            dev = ftd2xx.openEx(self.loc_id, OPEN_BY_LOCATION)
        except ftd2xx.DeviceError as e:
            raise RuntimeError(f"cannot open FTDI device at ftdi-{self.loc_id:x} ({e}); "
                               "is another program (e.g. Arrow's software) using it?") from e
        try:
            kind = dev.getDeviceInfo()["type"]
            if kind not in MPSSE_TYPES:
                raise RuntimeError(f"FTDI device type {kind} has no high-speed MPSSE")
            dev.resetDevice()
            dev.setUSBParameters(65536, 65536)
            dev.setChars(0, 0, 0, 0)
            ms = int(self.timeout_s * 1000)
            dev.setTimeouts(ms, ms)
            dev.setLatencyTimer(self.latency_ms)
            dev.setFlowControl(0x0100, 0, 0)        # RTS/CTS, as FTDI recommends for MPSSE
        except Exception:
            dev.close()
            raise
        self.dev = dev
        log.info("%s opened at ftdi-%x", MPSSE_TYPES[kind], self.loc_id)

    def close(self) -> None:
        if self.dev is not None:
            try:
                self.dev.setBitMode(0, BITMODE_RESET)
            except Exception:                       # noqa: BLE001 - e.g. unplugged
                pass
            try:
                self.dev.close()
            except Exception:                       # noqa: BLE001
                pass
            self.dev = None

    def reset_mpsse(self) -> None:
        self.dev.setBitMode(0, BITMODE_RESET)
        self.dev.setBitMode(0, BITMODE_MPSSE)
        time.sleep(0.01)

    def purge(self) -> None:
        self.dev.purge(3)                           # RX and TX

    def write(self, data: bytes) -> None:
        off = 0
        while off < len(data):
            n = self.dev.write(data[off:off + 65536])
            if n <= 0:
                raise TimeoutError(f"FTDI write: {off} of {len(data)} bytes sent")
            off += n

    def read(self, n: int) -> bytes:
        out = bytearray()
        deadline = time.monotonic() + self.timeout_s
        while len(out) < n:
            out += self.dev.read(n - len(out))      # returns what came within the timeout
            if len(out) < n and time.monotonic() > deadline:
                raise TimeoutError(f"FTDI read: got {len(out)} of {n} bytes")
        return bytes(out)
