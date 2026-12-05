"""AJI / "JTAG Server" wire protocol, as spoken by intel/libaji_client and Quartus.

Reverse-documented from libaji_client (src/jtag/jtag_message.h, jtag_tcplink.cpp,
jtag_client_link.cpp, jtag_client_chain.cpp, jtag_client_open.cpp).  See
docs/ANALYSIS.md for the full description.

Layering:
  * TCP stream of *packets*:  2-byte big-endian header  ((mux << 12) | (len - 1))
    followed by 1..4096 payload bytes.
  * mux 0  : command / response channel (one request packet -> one response packet)
    mux 1  : asynchronous notifications server->client (PROGRESS, OUTPUT)
    mux 4+n: bulk data FIFO n (n = 0 for TDI / TDO, n = 1 for TMS in ANY_SEQUENCE)
  * mux-0 payload is a sequence of *blocks*: [code, 0, len_hi, len_lo] + body,
    where len includes the 4 header bytes.  Requests carry a command code,
    responses carry an AJI_ERROR code.  Body fields: big-endian u32 ("int"),
    big-endian u64 ("long"), u8-length-prefixed string, raw bytes.
"""
from __future__ import annotations

import enum
import struct

SIGNATURE = "JTAG Server\r\n"
PROTOCOL_VERSION = 13          # AJI_CURRENT_VERSION in libaji_client (Quartus 17.0+)
DEFAULT_PORT = 1309            # IANA "jtag-server"

MUX_CMD = 0
MUX_NOTIFY = 1
MUX_FIFO_BASE = 4              # FIFO n travels on mux (4 + n)
MAX_PACKET = 0x1000            # 12-bit length field, len-1 encoded


class Cmd(enum.IntEnum):
    GET_HARDWARE = 0x80
    ADD_HARDWARE = 0x81
    GET_VERSION_INFO = 0x83
    GET_DEFINED_DEVICES = 0x84
    GET_QUARTUS_DEVICES = 0x89
    PROGRESS = 0x9E
    OUTPUT = 0x9F
    REMOVE_HARDWARE = 0xA1
    LOCK_CHAIN = 0xA2
    UNLOCK_CHAIN = 0xA3
    SCAN_CHAIN = 0xA4
    READ_CHAIN = 0xA5
    DEFINE_DEVICE = 0xA7
    OPEN_DEVICE = 0xA8
    OPEN_ENTIRE_CHAIN = 0xA9
    SET_PARAMETER = 0xAA
    GET_PARAMETER = 0xAB
    GET_PARAMETER_BLOCK = 0xAD
    WATCH_DATA = 0xBE
    CLOSE_DEVICE = 0xC0
    LOCK_DEVICE = 0xC1
    UNLOCK_DEVICE = 0xC2
    ACCESS_IR = 0xC5
    ACCESS_IR_MULTIPLE = 0xC6       # not in libaji_client; seen from Quartus 22.1
    ACCESS_DR = 0xC7
    ACCESS_DR_MULTIPLE = 0xC8       # not in libaji_client; seen from Quartus 22.1
    ANY_SEQUENCE = 0xC9
    RUN_TEST_IDLE = 0xCA
    TEST_LOGIC_RESET = 0xCB
    DELAY_MICROSECONDS = 0xCE
    ACCESS_IR_FIFO = 0xCF
    UNLOCK_LOCK_DEVICE = 0xD3
    AUTHENTICATE_MD5 = 0xF0
    CHECK_PASSWORD = 0xF1
    PING = 0xFD
    USE_PROTOCOL_VERSION = 0xFE
    CONTINUE_COMMANDS = 0xFF


class Err(enum.IntEnum):
    NO_ERROR = 0
    FAILURE = 1
    TIMEOUT = 2
    UNKNOWN_HARDWARE = 32
    INVALID_CHAIN_ID = 33
    LOCKED = 34
    NOT_LOCKED = 35
    CHAIN_IN_USE = 36
    NO_DEVICES = 37
    CHAIN_NOT_CONFIGURED = 38
    BAD_TAP_POSITION = 39
    DEVICE_DOESNT_MATCH = 40
    IR_LENGTH_ERROR = 41
    DEVICE_NOT_CONFIGURED = 42
    CHAINS_CLAIMED = 43
    INVALID_OPEN_ID = 44
    INVALID_PARAMETER = 45
    BAD_TAP_STATE = 46
    TOO_MANY_DEVICES = 47
    IR_MULTIPLE = 48
    BAD_SEQUENCE = 49
    INSTRUCTION_CLAIMED = 50
    MODE_NOT_AVAILABLE = 51
    INVALID_DUMMY_BITS = 52
    FILE_ERROR = 80
    NET_DOWN = 81
    SERVER_ERROR = 82
    NO_MEMORY = 83
    BAD_PORT = 84
    PORT_IN_USE = 85
    BAD_HARDWARE = 86
    BAD_JTAG_CHAIN = 87
    SERVER_ACTIVE = 88
    NOT_PERMITTED = 89
    HARDWARE_DISABLED = 90
    HIERARCHICAL_HUB_NOT_SUPPORTED = 125
    UNIMPLEMENTED = 126
    INTERNAL_ERROR = 127


class ChainType(enum.IntEnum):
    UNKNOWN = 0
    JTAG = 1


class Feature(enum.IntFlag):         # AJI_FEATURE (per hardware chain)
    DUMMY = 0x0001
    DYNAMIC = 0x0002
    SPECIAL = 0x0004
    LED = 0x0100
    BUTTON = 0x0200
    INSOCKET = 0x0400
    JTAG = 0x0800
    SECONDARY = 0x4000
    IDENTIFY = 0x8000


class DevFeat(enum.IntFlag):         # AJI_DEVFEAT (per TAP)
    BAD_IR_CAPTURE = 1
    USER01_BREAK_IR = 2
    POSSIBLE_HUB = 4
    COMMAND_RESPONSE_CHAIN = 8


class DrFlags(enum.IntFlag):
    UNUSED_0 = 1
    UNUSED_0_OMIT = 3
    UNUSED_X = 15
    NO_SHORT = 16
    END_PAUSE_DR = 32
    START_PAUSE_DR = 64
    NO_RESTORE = 128


class RtiFlags(enum.IntFlag):
    ACCURATE_CLOCK = 1
    EXIT_RTI_STATE = 2


class ClaimType(enum.IntEnum):
    IR = 0x0000
    IR_SHARED = 0x0100
    IR_SHARED_OVERLAY = 0x0300
    IR_OVERLAID = 0x0400
    IR_SHARED_OVERLAID = 0x0500
    IR_WEAK = 0x0800
    OVERLAY = 0x0001
    OVERLAY_SHARED = 0x0101
    OVERLAY_WEAK = 0x0801


CLAIM_OVERLAY_BIT = 0x0200     # claim-type bit 9: this IR value selects the overlay register


SERVER_ALLOW_REMOTE = 1
AUTH_NONE = 0
AUTH_MD5 = int(Cmd.AUTHENTICATE_MD5)


class ProtocolError(Exception):
    """Malformed message from the peer.  The connection should be dropped."""


def packet_header(mux: int, length: int) -> bytes:
    if not 1 <= length <= MAX_PACKET:
        raise ValueError(f"bad packet length {length}")
    return (((mux & 0xF) << 12) | (length - 1)).to_bytes(2, "big")


# --------------------------------------------------------------------------
# Message builders / parsers (mirror TXMESSAGE / RXMESSAGE)
# --------------------------------------------------------------------------

class Writer:
    """Builds a mux-0 payload made of blocks."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self._block: int | None = None

    # ---- blocks
    def begin_block(self, code: int) -> None:
        self.end_block()
        self._block = len(self.buf)
        self.buf += bytes((code & 0xFF, 0, 0, 0))

    def set_code(self, code: int) -> None:
        assert self._block is not None
        self.buf[self._block] = code & 0xFF

    def truncate_block(self) -> None:
        """Drop the body written so far in the current block (keep the header)."""
        assert self._block is not None
        del self.buf[self._block + 4:]

    def end_block(self) -> None:
        if self._block is not None:
            n = len(self.buf) - self._block
            if n > 0xFFFF:
                raise ValueError("block too long")
            self.buf[self._block + 2] = n >> 8
            self.buf[self._block + 3] = n & 0xFF
            self._block = None

    # ---- fields
    def int(self, v: int) -> None:
        self.buf += struct.pack(">I", v & 0xFFFFFFFF)

    def long(self, v: int) -> None:
        self.buf += struct.pack(">Q", v & 0xFFFFFFFFFFFFFFFF)

    def string(self, s: str | None) -> None:
        b = (s or "").encode("latin-1", "replace")[:255]
        self.buf.append(len(b))
        self.buf += b

    def raw(self, b: bytes) -> None:
        self.buf += b

    def getvalue(self) -> bytes:
        self.end_block()
        return bytes(self.buf)


class Reader:
    """Parses a mux-0 payload.  Use next_block() to step through blocks."""

    def __init__(self, data: bytes, single_block: bool = False) -> None:
        self.data = data
        self.pos = 0
        self.blockend = len(data) if single_block else 0

    def next_block(self) -> int | None:
        self.pos = self.blockend
        if self.pos >= len(self.data):
            return None
        if self.pos + 4 > len(self.data):
            raise ProtocolError("truncated block header")
        n = (self.data[self.pos + 2] << 8) | self.data[self.pos + 3]
        if n < 4 or self.pos + n > len(self.data):
            raise ProtocolError(f"bad block length {n}")
        code = self.data[self.pos]
        self.blockend = self.pos + n
        self.pos += 4
        return code

    def remaining(self) -> int:
        return self.blockend - self.pos

    def _take(self, n: int) -> bytes:
        if self.pos + n > self.blockend:
            raise ProtocolError("field runs past end of block")
        b = self.data[self.pos:self.pos + n]
        self.pos += n
        return b

    def int(self) -> int:
        return struct.unpack(">I", self._take(4))[0]

    def long(self) -> int:
        return struct.unpack(">Q", self._take(8))[0]

    def string(self) -> str:
        n = self._take(1)[0]
        return self._take(n).decode("latin-1")

    def raw(self, n: int) -> bytes:
        return self._take(n)
