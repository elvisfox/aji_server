"""USB-Blaster II transport (Cypress FX2 + CPLD) using pyusb/libusb.

What this adapter needs, as observed on an on-board USB-Blaster II (Cyclone 10 LP
Evaluation Kit, firmware 1.42):

* It speaks the same byte protocol as the USB-Blaster v1 (pin bytes and shift
  blocks), on a vendor interface with bulk OUT endpoint 0x04 and bulk IN endpoint
  0x88 (512-byte packets).  The second interface (0x02 / 0x86) is the System
  Console channel and is not used.
* IN data has no status bytes (unlike the FT245 in the v1).
* TDO is held in the adapter until the host sends the command byte 0x5F ("send
  TDO now", handled by ``UsbBlasterCable(copy_tdo=True)``).  Full 512-byte packets
  are sent without it; 0x5F sends the rest as a short packet, or a zero-length
  packet if nothing is left.  Held TDO survives closing and reopening the device.
* With ~1.5 KiB of TDO waiting unread, the adapter stops taking OUT data, so the
  cable's read budget must stay below that.
* Vendor request 0x94 (IN) returns the firmware revision as a short string.
* The FX2 runs from RAM.  A cable whose firmware is not loaded yet has no JTAG
  endpoints; it gets the firmware image from the Quartus installation
  (``blaster_6810.hex``, Intel HEX), loaded with the FX2's standard RAM-download
  request (0xA0) while the CPU is held in reset, and then re-enumerates.  The
  open that loads it fails with FirmwareLoaded; the hot-plug loop finds the
  re-enumerated cable at the same USB location and opens that.

On Windows, Quartus' own driver for this cable is already WinUSB, so libusb can open
it without Zadig as long as Intel's JTAG server is not using it.
"""
from __future__ import annotations

import logging
import os
import time
from dataclasses import dataclass
from pathlib import Path

from .ftdi_usb import usb_location

log = logging.getLogger(__name__)

VID_ALTERA = 0x09FB
PIDS_BLASTER2 = (0x6010, 0x6810)       # 0x6810: re-enumerated after a firmware load

EP_OUT = 0x04
EP_IN = 0x88
PKT = 512

REQ_READ_REV = 0x94                    # vendor IN: firmware revision string
REQ_FX2_RAM = 0xA0                     # FX2 core: read/write internal RAM
FX2_CPUCS = 0xE600                     # bit 0 = hold the 8051 in reset
FIRMWARE_NAME = "blaster_6810.hex"


def _has_jtag_endpoints(dev) -> bool:
    try:
        cfg = dev.get_active_configuration()
    except Exception:                                   # noqa: BLE001
        try:
            cfg = dev[0]
        except Exception:                               # noqa: BLE001
            return False
    for intf in cfg:
        eps = {ep.bEndpointAddress for ep in intf}
        if EP_OUT in eps and EP_IN in eps:
            return True
    return False


@dataclass
class Blaster2Info:
    location: str
    serial: str
    product: str
    bcd_device: int
    address: int = 0
    ready: bool = True       # False: no firmware yet (no JTAG endpoints)
    kind: str = "usb-blaster2"

    @property
    def hw_name(self) -> str:
        """As Intel's server: an on-board Blaster II goes by the kit's name."""
        return self.product or "USB-BlasterII"

    def matches(self, sel: str) -> bool:
        return sel in (self.location, self.serial)

    def __str__(self) -> str:
        fw = "" if self.ready else " (no firmware)"
        return f"{self.hw_name} serial {self.serial or '?'} at {self.location}{fw}"


def find_blaster2() -> list[Blaster2Info]:
    """All attached USB-Blaster IIs, in a stable order (by bus and port path)."""
    import usb.core
    devs = []
    for pid in PIDS_BLASTER2:
        devs += list(usb.core.find(find_all=True, idVendor=VID_ALTERA, idProduct=pid) or [])
    devs.sort(key=lambda d: (d.bus, tuple(getattr(d, "port_numbers", None) or ()), d.address))
    out = []
    for dev in devs:
        def attr(name: str) -> str:
            try:
                return getattr(dev, name) or ""
            except (usb.core.USBError, ValueError, NotImplementedError):
                return ""
        out.append(Blaster2Info(usb_location(dev), attr("serial_number"), attr("product"),
                                dev.bcdDevice, dev.address, _has_jtag_endpoints(dev)))
    return out


class FirmwareLoaded(RuntimeError):
    """The firmware was loaded; the cable re-enumerates and is opened next time."""


def default_firmware() -> Path | None:
    """blaster_6810.hex from the Quartus installation, if one can be found."""
    roots = [os.environ.get(v) for v in ("QUARTUS_ROOTDIR", "QUARTUS_ROOTDIR_OVERRIDE")]
    cands = []
    for r in filter(None, roots):
        for sub in ("bin64", "linux64", "bin", "macos"):
            cands.append(Path(r) / sub / FIRMWARE_NAME)
    for c in cands:
        if c.is_file():
            return c
    return None


def parse_ihex(text: str) -> list[tuple[int, bytes]]:
    """Data records of an Intel HEX file as (address, bytes), contiguous runs merged.
    Lines that do not start with ':' (comments, disabled records) are ignored."""
    recs: list[tuple[int, bytearray]] = []
    base = 0
    for lineno, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line.startswith(":"):
            continue
        raw = bytes.fromhex(line[1:])
        if len(raw) < 5 or len(raw) != raw[0] + 5:
            raise ValueError(f"ihex line {lineno}: bad length")
        if sum(raw) & 0xFF:
            raise ValueError(f"ihex line {lineno}: bad checksum")
        n, addr, rtype, data = raw[0], (raw[1] << 8) | raw[2], raw[3], raw[4:4 + raw[0]]
        if rtype == 0x00:
            a = base + addr
            if recs and recs[-1][0] + len(recs[-1][1]) == a:
                recs[-1][1].extend(data)
            else:
                recs.append((a, bytearray(data)))
        elif rtype == 0x01:
            break
        elif rtype == 0x02:
            base = int.from_bytes(data, "big") << 4
        elif rtype == 0x04:
            base = int.from_bytes(data, "big") << 16
        # other record types (start addresses) do not apply to the FX2
        del n
    return [(a, bytes(b)) for a, b in recs]


def load_fx2_firmware(dev, image: list[tuple[int, bytes]], chunk: int = 1024) -> None:
    """Hold the FX2 CPU in reset, write the image into its RAM, then let it run."""
    def ram(addr: int, data: bytes) -> None:
        dev.ctrl_transfer(0x40, REQ_FX2_RAM, addr, 0, data, 1000)

    ram(FX2_CPUCS, b"\x01")
    for addr, data in image:
        if addr + len(data) > 0x10000:
            raise ValueError(f"firmware record at 0x{addr:x} is outside the FX2 address space")
        for off in range(0, len(data), chunk):
            ram(addr + off, data[off:off + chunk])
    try:
        ram(FX2_CPUCS, b"\x00")
    except Exception:                                   # noqa: BLE001
        pass            # the device may drop off the bus as soon as the CPU runs


class Blaster2UsbTransport:
    def __init__(self, location: str | None = None, firmware: str | Path | None = None,
                 timeout_s: float = 2.0) -> None:
        """Opens the USB-Blaster II at USB `location` (see usb_location), else the
        first one found."""
        self.location = location
        self.firmware = Path(firmware) if firmware else None
        self.timeout_s = timeout_s
        self.dev = None
        self.revision = ""

    def _find(self):
        import usb.core
        for pid in PIDS_BLASTER2:
            for d in usb.core.find(find_all=True, idVendor=VID_ALTERA, idProduct=pid) or []:
                if self.location is None or usb_location(d) == self.location:
                    return d
        return None

    def _load_firmware(self, dev) -> None:
        fw = self.firmware or default_firmware()
        if fw is None:
            raise RuntimeError("USB-Blaster II has no firmware loaded: pass --firmware "
                               f"<quartus>/bin64/{FIRMWARE_NAME} or set QUARTUS_ROOTDIR")
        log.info("Loading USB-Blaster II firmware from %s", fw)
        load_fx2_firmware(dev, parse_ihex(fw.read_text(encoding="ascii")))
        import usb.util
        usb.util.dispose_resources(dev)
        raise FirmwareLoaded("USB-Blaster II firmware loaded; waiting for it to re-enumerate")

    def open(self) -> None:
        import usb.core
        import usb.util
        dev = self._find()
        if dev is None:
            raise RuntimeError(f"USB-Blaster II {self.location or ''} not found")
        if not _has_jtag_endpoints(dev):
            self._load_firmware(dev)
        try:
            dev.set_configuration()
        except usb.core.USBError:
            pass                                  # already configured
        try:
            usb.util.claim_interface(dev, 0)
        except usb.core.USBError as e:
            raise RuntimeError(f"USB-Blaster II: cannot claim the JTAG interface ({e}); "
                               "is Intel's JTAG server using it?") from e
        self.dev = dev
        try:
            rev = bytes(dev.ctrl_transfer(0xC0, REQ_READ_REV, 0, 0, 16, 500))
            self.revision = rev.split(b"\0")[0].decode("ascii", "replace")
        except usb.core.USBError:
            self.revision = "?"
        log.info("USB-Blaster II opened at %s, firmware %s (bus %s addr %s)",
                 usb_location(dev), self.revision, dev.bus, dev.address)

    def close(self) -> None:
        if self.dev is not None:
            import usb.util
            try:
                usb.util.release_interface(self.dev, 0)
            except Exception:                     # noqa: BLE001
                pass
            usb.util.dispose_resources(self.dev)
            self.dev = None

    # ------------------------------------------------------------ data
    def purge(self) -> None:
        """Drop IN data the adapter has already sent.  Reading also unblocks a
        cable that stalled on unread TDO.  (TDO it still holds is flushed by the
        cable's COPY_TDO before drain().)"""
        self.drain(quiet_s=0.02, max_s=0.5)

    def drain(self, quiet_s: float = 0.03, max_s: float = 1.0) -> int:
        """Read and drop IN data until none has come for quiet_s."""
        import usb.core
        t0 = last = time.monotonic()
        dropped = 0
        while time.monotonic() - t0 < max_s:
            try:
                got = len(self.dev.read(EP_IN, PKT, 10))
            except usb.core.USBTimeoutError:
                got = 0
            if got:
                dropped += got
                last = time.monotonic()
            elif time.monotonic() - last >= quiet_s:
                break
        if dropped:
            log.debug("USB-Blaster II: drained %d stale bytes", dropped)
        return dropped

    def write(self, data: bytes) -> None:
        off = 0
        mv = memoryview(data)
        while off < len(data):
            off += self.dev.write(EP_OUT, mv[off:off + 65536], int(self.timeout_s * 1000))

    def read(self, n: int) -> bytes:
        """Read exactly n bytes.  The caller has made sure n bytes are on their way
        (0x5F sent).  Each request asks for at most what is still expected, rounded
        up to whole packets, because a timed-out request loses what it had received."""
        import usb.core
        out = bytearray()
        deadline = time.monotonic() + self.timeout_s
        while len(out) < n:
            left_s = deadline - time.monotonic()
            if left_s <= 0:
                raise TimeoutError(f"USB-Blaster II read: got {len(out)} of {n} bytes")
            want = n - len(out)
            size = min((want + PKT - 1) // PKT * PKT, 65536)
            try:
                out += bytes(self.dev.read(EP_IN, size, max(1, int(left_s * 1000))))
            except usb.core.USBTimeoutError:
                raise TimeoutError(f"USB-Blaster II read: got {len(out)} of {n} bytes") from None
            # a zero-length packet (an earlier flush that ended on a packet boundary)
            # simply yields nothing here
        if len(out) > n:
            # Out of step (e.g. a late reply to a failed transfer): fail, so the cable
            # discards everything and resyncs.
            raise IOError(f"USB-Blaster II out of sync: {len(out) - n} unexpected bytes")
        return bytes(out)
