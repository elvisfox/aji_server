"""Raw FT245BM transport for the USB-Blaster using pyusb/libusb.

Talks to the FTDI chip directly (no libftdi / pyftdi) so the Altera VID:PID
09FB:6001 needs no special registration.  On Windows the device must be bound
to WinUSB or libusbK (e.g. with Zadig) - this detaches it from Quartus' own
usbblstr driver, which is fine because this server replaces jtagserver.
"""
from __future__ import annotations

import logging
import time
from dataclasses import dataclass

log = logging.getLogger(__name__)

VID_ALTERA = 0x09FB
PID_USB_BLASTER = 0x6001

EP_OUT = 0x02
EP_IN = 0x81
PKT = 64

# FTDI vendor requests
SIO_RESET = 0x00
SIO_SET_LATENCY = 0x09
SIO_SET_BITMODE = 0x0B
RESET_SIO, PURGE_RX, PURGE_TX = 0, 1, 2
FTDI_INDEX = 1                      # interface A
# FTDI latency timer: how long the chip holds back a short (< 62 byte) IN packet.
# Every TDO collection ends with one, so it is the main USB cost of a readback:
# 1 ms (the minimum) roughly halves a 2108-bit readback vs 2 ms (2.7 -> 1.0 ms).
LATENCY_MS = 1


def usb_location(dev) -> str:
    """Physical USB location, e.g. '1-1.4.2' (bus 1, then the port at each hub level).
    Stable across replugging into the same socket, unlike the device address."""
    ports = getattr(dev, "port_numbers", None)
    if ports:
        return f"{dev.bus}-" + ".".join(str(p) for p in ports)
    return f"{dev.bus}-@{dev.address}"          # backend without port paths


@dataclass
class BlasterInfo:
    location: str
    serial: str          # "" if unreadable; not unique: clones copy the genuine 91d28408
    product: str
    bcd_device: int
    address: int = 0     # USB address: changes on every (re)enumeration, i.e. replug

    def matches(self, sel: str) -> bool:
        return sel in (self.location, self.serial)

    def __str__(self) -> str:
        return f"{self.product or 'USB-Blaster'} serial {self.serial or '?'} at {self.location}"


def _sort_key(dev) -> tuple:
    return (dev.bus, tuple(getattr(dev, "port_numbers", None) or ()), dev.address)


def find_blasters(vid: int = VID_ALTERA, pid: int = PID_USB_BLASTER) -> list[BlasterInfo]:
    """All attached USB-Blasters, in a stable order (by bus and port path)."""
    import usb.core
    out = []
    for dev in sorted(usb.core.find(find_all=True, idVendor=vid, idProduct=pid) or [],
                      key=_sort_key):
        def attr(name: str) -> str:
            try:
                return getattr(dev, name) or ""
            except (usb.core.USBError, ValueError, NotImplementedError):
                return ""                       # no permission / not bound on Windows
        out.append(BlasterInfo(usb_location(dev), attr("serial_number"), attr("product"),
                               dev.bcdDevice, dev.address))
    return out


class FtdiUsbTransport:
    def __init__(self, vid: int = VID_ALTERA, pid: int = PID_USB_BLASTER,
                 serial: str | None = None, location: str | None = None,
                 latency_ms: int = LATENCY_MS, timeout_s: float = 2.0) -> None:
        if not 1 <= latency_ms <= 255:
            raise ValueError("latency_ms must be 1..255")
        """Opens the Blaster at USB `location` (see usb_location), else the one
        with `serial`, else the first one found."""
        self.vid, self.pid, self.serial, self.location = vid, pid, serial, location
        self.latency_ms = latency_ms
        self.timeout_s = timeout_s
        self.dev = None

    def _ctrl(self, req: int, value: int) -> None:
        self.dev.ctrl_transfer(0x40, req, value, FTDI_INDEX, None, 1000)

    def open(self) -> None:
        import usb.core                          # pyusb, imported lazily
        kw = {"idVendor": self.vid, "idProduct": self.pid}
        if self.location:
            kw["custom_match"] = lambda d: usb_location(d) == self.location
        elif self.serial:
            kw["serial_number"] = self.serial
        dev = usb.core.find(**kw)
        if dev is None:
            which = self.location or self.serial or f"{self.vid:04x}:{self.pid:04x}"
            raise RuntimeError(f"USB-Blaster {which} not found "
                               "(is it bound to WinUSB/libusbK?)")
        try:
            dev.set_configuration()
        except usb.core.USBError:
            pass                                  # already configured
        self.dev = dev
        self._ctrl(SIO_RESET, RESET_SIO)
        self._ctrl(SIO_SET_LATENCY, self.latency_ms)
        self._ctrl(SIO_SET_BITMODE, 0x0000)       # bit-bang off: plain FIFO mode
        self.purge()
        self._sync_in()
        log.info("USB-Blaster opened at %s (bus %s addr %s)", usb_location(dev), dev.bus,
                 dev.address)

    def _sync_in(self) -> None:
        """Swallow the first IN packet(s) before any TDO is requested.

        Right after the cable enumerates (plug-in, power-up, USB reset), a
        genuine (Terasic) Blaster loses the first IN packet the host reads (seen
        on macOS; consistent with a data-toggle mismatch).  If that packet held
        TDO, the first read came up one byte short ("got 1 of 63 bytes").  The
        FT245 sends a status-only packet every latency period, so read until one
        arrives: whatever gets dropped is then just status.
        """
        import usb.core
        for _ in range(10):
            try:
                if len(self.dev.read(EP_IN, PKT, 50)) >= 2:
                    return
            except usb.core.USBTimeoutError:
                pass
        log.warning("USB-Blaster sent no status packet on open")

    def close(self) -> None:
        if self.dev is not None:
            import usb.util
            usb.util.dispose_resources(self.dev)
            self.dev = None

    def purge(self) -> None:
        self._ctrl(SIO_RESET, PURGE_RX)
        self._ctrl(SIO_RESET, PURGE_TX)

    def drain(self, quiet_s: float = 0.03, max_s: float = 1.0) -> int:
        """Purge, then read and drop data until none has come for quiet_s.
        A single purge is not enough after a stall: the CPLD keeps pushing the
        TDO it was holding for a while after the FIFOs are cleared."""
        import usb.core
        self.purge()
        t0 = last = time.monotonic()
        dropped = 0
        while time.monotonic() - t0 < max_s:
            try:
                raw = bytes(self.dev.read(EP_IN, 4096, 10))
            except usb.core.USBTimeoutError:
                raw = b""
            got = sum(max(0, min(PKT, len(raw) - o) - 2) for o in range(0, len(raw), PKT))
            if got:
                dropped += got
                last = time.monotonic()
            elif time.monotonic() - last >= quiet_s:
                break
        if dropped:
            log.debug("USB-Blaster: drained %d stale bytes", dropped)
        return dropped

    def write(self, data: bytes) -> None:
        off = 0
        while off < len(data):
            off += self.dev.write(EP_OUT, data[off:off + 4096], int(self.timeout_s * 1000))

    def read(self, n: int) -> bytes:
        """Read exactly n payload bytes; each 64-byte IN packet starts with 2 status bytes."""
        import usb.core
        out = bytearray()
        deadline = time.monotonic() + self.timeout_s
        while len(out) < n:
            want = n - len(out)
            npkt = (want + PKT - 3) // (PKT - 2)
            try:
                raw = bytes(self.dev.read(EP_IN, npkt * PKT, 100))
            except usb.core.USBTimeoutError:
                raw = b""
            for off in range(0, len(raw), PKT):
                out += raw[off + 2:off + PKT]
            if len(out) < n and time.monotonic() > deadline:
                raise TimeoutError(f"USB-Blaster read: got {len(out)} of {n} bytes")
        if len(out) > n:
            # We never ask the CPLD for more than we read, so the stream is out of
            # step (e.g. a late reply to a transfer that failed): the data can't be
            # trusted.  Fail, so the cable discards everything and resyncs.
            raise IOError(f"USB-Blaster out of sync: {len(out) - n} unexpected bytes")
        return bytes(out)
