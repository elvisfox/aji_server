"""Raw FTDI transport using pyusb/libusb: the USB-Blaster's FT245BM, and channel A of
an FT2232H in MPSSE mode (Arrow USB Blaster bound to WinUSB, see arrow.py).

Talks to the FTDI chip directly (no libftdi / pyftdi) so the Altera VID:PID
09FB:6001 needs no special registration.  On Windows the device must be bound
to WinUSB or libusbK (e.g. with Zadig) - this detaches it from Quartus' own
usbblstr driver, which is fine because this server replaces jtagserver.  On
Linux a kernel driver bound to the interface (ftdi_sio, for an FT2232H) is
detached.

Every IN packet starts with 2 modem-status bytes; the packet size is the IN
endpoint's (64 on the full-speed FT245BM, 512 on a high-speed FT2232H).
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
BITMODE_RESET, BITMODE_MPSSE = 0x00, 0x02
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
                 latency_ms: int = LATENCY_MS, timeout_s: float = 2.0,
                 interface: int = 0, mpsse: bool = False, name: str = "USB-Blaster") -> None:
        """Opens the device at USB `location` (see usb_location), else the one
        with `serial`, else the first one found.  `interface`: 0 = channel A.
        `mpsse`: MPSSE mode (else FIFO mode, the USB-Blaster's)."""
        if not 1 <= latency_ms <= 255:
            raise ValueError("latency_ms must be 1..255")
        self.vid, self.pid, self.serial, self.location = vid, pid, serial, location
        self.latency_ms = latency_ms
        self.timeout_s = timeout_s
        self.interface, self.mpsse, self.name = interface, mpsse, name
        self.ep_in, self.ep_out, self.pkt = EP_IN, EP_OUT, PKT
        self.dev = None

    def _ctrl(self, req: int, value: int) -> None:
        # FTDI's wIndex for the SIO requests: 1 = channel A, 2 = B, ...
        self.dev.ctrl_transfer(0x40, req, value, self.interface + 1, None, 1000)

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
            raise RuntimeError(f"{self.name} {which} not found "
                               "(is it bound to WinUSB/libusbK?)")
        try:
            if dev.is_kernel_driver_active(self.interface):
                dev.detach_kernel_driver(self.interface)     # Linux: ftdi_sio
        except (NotImplementedError, usb.core.USBError):
            pass                                  # no kernel drivers (Windows), or none bound
        try:
            dev.set_configuration()
        except usb.core.USBError:
            pass                                  # already configured
        intf = dev.get_active_configuration()[(self.interface, 0)]
        for ep in intf:
            if ep.bEndpointAddress & 0x80:
                self.ep_in, self.pkt = ep.bEndpointAddress, ep.wMaxPacketSize
            else:
                self.ep_out = ep.bEndpointAddress
        import usb.util
        usb.util.claim_interface(dev, self.interface)
        self.dev = dev
        self._ctrl(SIO_RESET, RESET_SIO)
        self._ctrl(SIO_SET_LATENCY, self.latency_ms)
        self._ctrl(SIO_SET_BITMODE, BITMODE_RESET)     # bit-bang off: plain FIFO mode
        self.purge()
        self._sync_in()
        log.info("%s opened at %s (bus %s addr %s)", self.name, usb_location(dev), dev.bus,
                 dev.address)

    def reset_mpsse(self) -> None:
        """MPSSE mode, from a reset MPSSE (drops a command left half sent)."""
        self._ctrl(SIO_SET_BITMODE, BITMODE_RESET)
        self._ctrl(SIO_SET_BITMODE, BITMODE_MPSSE << 8)
        time.sleep(0.01)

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
                if len(self.dev.read(self.ep_in, self.pkt, 50)) >= 2:
                    return
            except usb.core.USBTimeoutError:
                pass
        log.warning("%s sent no status packet on open", self.name)

    def close(self) -> None:
        if self.dev is not None:
            import usb.util
            if self.mpsse:
                try:
                    self._ctrl(SIO_SET_BITMODE, BITMODE_RESET)
                except Exception:                 # noqa: BLE001 - e.g. unplugged
                    pass
            try:
                usb.util.release_interface(self.dev, self.interface)
            except Exception:                     # noqa: BLE001
                pass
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
                raw = bytes(self.dev.read(self.ep_in, 8 * self.pkt, 10))
            except usb.core.USBTimeoutError:
                raw = b""
            pkt = self.pkt
            got = sum(max(0, min(pkt, len(raw) - o) - 2) for o in range(0, len(raw), pkt))
            if got:
                dropped += got
                last = time.monotonic()
            elif time.monotonic() - last >= quiet_s:
                break
        if dropped:
            log.debug("%s: drained %d stale bytes", self.name, dropped)
        return dropped

    def write(self, data: bytes) -> None:
        off = 0
        while off < len(data):
            off += self.dev.write(self.ep_out, data[off:off + 4096], int(self.timeout_s * 1000))

    def read(self, n: int) -> bytes:
        """Read exactly n payload bytes; each IN packet starts with 2 status bytes."""
        import usb.core
        out = bytearray()
        pkt = self.pkt
        deadline = time.monotonic() + self.timeout_s
        while len(out) < n:
            want = n - len(out)
            npkt = (want + pkt - 3) // (pkt - 2)
            try:
                raw = bytes(self.dev.read(self.ep_in, npkt * pkt, 100))
            except usb.core.USBTimeoutError:
                raw = b""
            for off in range(0, len(raw), pkt):
                out += raw[off + 2:off + pkt]
            if len(out) < n and time.monotonic() > deadline:
                raise TimeoutError(f"{self.name} read: got {len(out)} of {n} bytes")
        if len(out) > n:
            # We never ask the CPLD for more than we read, so the stream is out of
            # step (e.g. a late reply to a transfer that failed): the data can't be
            # trusted.  Fail, so the cable discards everything and resyncs.
            raise IOError(f"{self.name} out of sync: {len(out) - n} unexpected bytes")
        return bytes(out)
