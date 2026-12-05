"""Raw FT245BM transport for the USB-Blaster using pyusb/libusb.

Talks to the FTDI chip directly (no libftdi / pyftdi) so the Altera VID:PID
09FB:6001 needs no special registration.  On Windows the device must be bound
to WinUSB or libusbK (e.g. with Zadig) - this detaches it from Quartus' own
usbblstr driver, which is fine because this server replaces jtagserver.
"""
from __future__ import annotations

import logging
import time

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


class FtdiUsbTransport:
    def __init__(self, vid: int = VID_ALTERA, pid: int = PID_USB_BLASTER,
                 serial: str | None = None, latency_ms: int = 2,
                 timeout_s: float = 2.0) -> None:
        self.vid, self.pid, self.serial = vid, pid, serial
        self.latency_ms = latency_ms
        self.timeout_s = timeout_s
        self.dev = None

    def _ctrl(self, req: int, value: int) -> None:
        self.dev.ctrl_transfer(0x40, req, value, FTDI_INDEX, None, 1000)

    def open(self) -> None:
        import usb.core                          # pyusb, imported lazily
        kw = {"idVendor": self.vid, "idProduct": self.pid}
        if self.serial:
            kw["serial_number"] = self.serial
        dev = usb.core.find(**kw)
        if dev is None:
            raise RuntimeError(f"USB-Blaster {self.vid:04x}:{self.pid:04x} not found "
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
        log.info("USB-Blaster opened (bus %s addr %s)", dev.bus, dev.address)

    def close(self) -> None:
        if self.dev is not None:
            import usb.util
            usb.util.dispose_resources(self.dev)
            self.dev = None

    def purge(self) -> None:
        self._ctrl(SIO_RESET, PURGE_RX)
        self._ctrl(SIO_RESET, PURGE_TX)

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
            # Should not happen: we never ask the CPLD for more than we read.
            log.warning("USB-Blaster returned %d unexpected bytes", len(out) - n)
        return bytes(out[:n])
