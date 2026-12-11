# AJI server for USB-Blaster (v1 and II) and Arrow USB Blaster: protocol analysis and glue design

Sources analysed (cloned under `ref/`):

* `ref/libaji_client`: intel/libaji_client, the open-source client side of
  Quartus' JTAG Server protocol. Intel no longer maintains it; it implements protocol v13.
* `ref/openocd/src/jtag/drivers/usb_blaster/`: OpenOCD's USB-Blaster driver.
* FTDI application note AN_108 (MPSSE command set), for the Arrow USB Blaster (2c).
  OpenOCD has no configuration for this cable; its pin use was observed (2c).

```
 Quartus / jtagconfig / libaji_client
        │  TCP :1309  (AJI "JTAG Server" protocol v13)
        ▼
 ajiserver.link      packet framing, mux demux (cmd / notify / FIFO streams)
 ajiserver.server    sessions, locks, opens, command handlers   ◄── glue
 ajiserver.chain     per-TAP ops → whole-chain scans (BYPASS padding, IR restore)
 ajiserver.jtag      TAP state machine + engine (cable-agnostic)
 ajiserver.cable     USB-Blaster byte encoder → FT245 (v1) or FX2 (II) over pyusb;
                     MPSSE encoder → FT2232H (Arrow) over pyusb or FTDI's D2XX (ftd2xx)
                     (or simulated Blaster / MPSSE + virtual JTAG chain for tests)
```

---

## 1. AJI wire protocol (from libaji_client)

### 1.1 Transport: `jtag_tcplink.cpp`

* TCP, port **1309** (`JTAG_PORT`). A remote server can be named as `host:port`.
* The stream consists of **packets**: a 2-byte big-endian header `(mux << 12) | (len-1)`, then 1–4096 payload bytes.

| mux | direction | use |
|-----|-----------|-----|
| 0 | both | commands → one response packet (≤ 4096 B, client buffer is 4096) |
| 1 | srv→cli | notifications: `PROGRESS` (bits consumed), `OUTPUT` (log line) |
| 4+n | both | bulk FIFO *n*: n=0 TDI in / TDO out, n=1 TMS (ANY_SEQUENCE only) |

* FIFO data is a strictly ordered stream per mux. Each command that carries
  bulk data takes its bytes from the FIFO stream in command order.
* **Critical:** the client drops each received FIFO packet into the RX FIFO at
  the head of its per-mux queue, which is one buffer per command. A packet larger than the
  remaining space hits `AJI_DEBUG_ASSERT`/NULL. So the server must **packetize
  each command's TDO output separately** and never coalesce two commands. See `Link.send_fifo`.
* FIFO data may arrive before or after the mux-0 response. The client accepts both.
  The server sends FIFO output first, then the response.

### 1.2 Messages: `jtag_message.h`

* A mux-0 payload is a list of **blocks**: `[code, 0, len_hi, len_lo] + body`,
  where `len` includes the header. Request blocks carry a command code, and response
  blocks carry an `AJI_ERROR` code, one per request block and in the same order.
* Body field types: `int` = BE u32, `long` = BE u64, `string` = u8 length + bytes
  (≤255), `raw`.
* **Packing:** with `AJI_PACK_AUTO/MANUAL/STREAM` the client queues many
  commands (up to 64 deferred, 32 outputs) into one packet and *assumes
  success*. A packet that starts with `CONTINUE_COMMANDS` continues the previous
  batch. If a command fails, the client stops reading the remaining response blocks.
  The server mirrors this: after an error it skips the rest of the packet and any
  following `CONTINUE_COMMANDS` packet. It still consumes their FIFO data so the
  streams stay in sync.

### 1.3 Handshake: `AJI_CLIENT::prepare_connection`

```
srv → cli  mux0 (no block header): string "JTAG Server\r\n", int version, int authtype
           [authtype 0xF0: + 16-byte challenge]
cli → srv  (if MD5) AUTHENTICATE_MD5 { raw16 = MD5(challenge || password) }  → resp
cli → srv  USE_PROTOCOL_VERSION{int v} + GET_VERSION_INFO
srv → cli  resp{int server_flags}  resp{string info, int pgm_parts_ver, string server_path}
```
A local client has no password, so loopback connections must get `authtype 0`.
Remote clients get the MD5 challenge.

### 1.4 Commands the server implements (v13 layouts)

| cmd | request body | response body / FIFO |
|-----|--------------|----------------------|
| GET_HARDWARE 0x80 | int want_ver | int n, int fifo_len; FIFO0: n × {int chain_id, str hw_name, str port, int chain_type, str dev_name, int features} |
| LOCK_CHAIN 0xA2 | int chain, int timeout_ms | (CHAIN_IN_USE may add blocker info) |
| UNLOCK_CHAIN 0xA3 | int chain | |
| SCAN_CHAIN 0xA4 / READ_CHAIN 0xA5 | int chain, int tag, int autoscan | int tag, int n, int fifo_len (0 = unchanged); FIFO0: n × {int idcode, int irlen, int devfeat, int 0, int 0, str name} |
| DEFINE_DEVICE 0xA7 | int chain(0=global), int pos, int idcode, int irlen, int feat, int mask, int 0, str name | |
| OPEN_DEVICE 0xA8 | int chain, int pos, int n, n × {int type, int len, long value}, str app | int open_id |
| OPEN_ENTIRE_CHAIN 0xA9 | int chain, int style-1, str app | int open_id |
| LOCK_DEVICE 0xC1 / UNLOCK_DEVICE 0xC2 / CLOSE_DEVICE 0xC0 | int open_id [, int timeout] | |
| UNLOCK_LOCK_DEVICE 0xD3 | int a, int b: (open,open), (chain,open) or (open,chain) | |
| ACCESS_IR 0xC5 | int open, int instr, int flags | int captured_ir |
| ACCESS_IR_FIFO 0xCF (whole chain) | int open, int flags, int len; FIFO0 in | FIFO0 out if flags&1 |
| ACCESS_DR 0xC7 | int open, len, flags, w_off, w_len, r_off, r_len, batch; FIFO0 in: ⌈w_len/8⌉×batch | FIFO0 out ⌈r_len/8⌉×batch; int timestamp (v11+) |
| ANY_SEQUENCE 0xC9 | int open, int n, int want_tdo; FIFO0 TDI, FIFO1 TMS | FIFO0 TDO |
| RUN_TEST_IDLE 0xCA | int open, int clocks, int flags (v12+) | |
| TEST_LOGIC_RESET 0xCB / DELAY_MICROSECONDS 0xCE | int open [, int µs] | |
| SET/GET_PARAMETER 0xAA/0xAB | int chain, str name [, int value] | [int value] |
| GET_DEFINED_DEVICES 0x84, GET_QUARTUS_DEVICES 0x89 | | lists (empty is fine) |

`UNLOCK_LOCK_DEVICE` overloads chain IDs and open IDs, so the server keeps the
two ID spaces disjoint: chains use 1…, opens use 0x1000….

### 1.5 What stays client-side

SLD hub/node discovery (`aji_get_nodes`), node opens (`aji_open_node`), overlay
handling and USER0/USER1 dummy bits are all built on ACCESS_IR/ACCESS_DR in the
client. The server only needs to set `AJI_DEVFEAT_POSSIBLE_HUB` (4) on
Intel FPGA TAPs (IDCODE[11:0] = 0x0DD) so that hub enumeration is attempted.
SignalTap, System Console, In-System Sources & Probes and Virtual JTAG therefore
need nothing extra from the server.

### 1.6 Semantics the server must provide

* **TAP state after operations:** the client tracks `UPDATE_IR` after IR,
  `UPDATE_DR` after DR (or `PAUSE_DR` with `END_PAUSE_DR`), `RUN_TEST_IDLE`
  after RTI and `TEST_LOGIC_RESET` after TLR. `ANY_SEQUENCE` TMS bits are computed
  from that state, so the engine really ends scans in Update-xR rather than parking in RTI.
* **Individual TAP opens:** the other TAPs are put in BYPASS (IR all ones) and
  padded with 1 bit each. Positions count from TDO (pos 0 = nearest TDO).
* **Re-lock restore:** when an open regains the lock, its last instruction is
  restored before the next DR scan (`ChainController.ensure_ir`).
* **DR flags:** `UNUSED_0/0_OMIT/X` let unwritten bits be zero. With `flags=0` the
  unwritten bits must be preserved, which means recirculating TDO→TDI.

---

## 2. USB-Blaster v1 (from OpenOCD `usb_blaster.c`)

The hardware is an FT245BM (USB FIFO, VID:PID 09FB:6001) in front of an EPM7064 CPLD.

* **Bit-bang byte** (b7=0): `b6 READ | b5 LED/OE | b4 TDI | b3 nCS | b2 nCE | b1 TMS | b0 TCK`.
  One TCK takes two bytes (TCK low, then TCK high). With READ, the device returns one byte
  whose bit0 is TDO.
* **Byte-shift** (b7=1): `b6 READ | N (≤63)`, followed by N bytes clocked LSB-first on TDI
  with TMS held. With READ, N TDO bytes come back. This is the only fast path.
* Rules: TCK must be low before a byte-shift block. The last bit of a scan goes out
  bit-banged so TMS can rise (→ Exit1). OpenOCD also keeps each header and its payload inside
  one 64-byte USB packet, and starts with a 2048-TCK "wipeout".
* IN packets carry a 2-byte FTDI modem status per 64-byte packet. This is stripped in
  `FtdiUsbTransport.read`.
* **Flow control:** the FT245BM has 128 B host→device and 384 B device→host
  buffers. If the host keeps writing while TDO read-backs pile up past 384 B, the
  CPLD stalls and the host write blocks, which deadlocks the link. OpenOCD avoids this by reading after
  every 63-byte chunk, which is slow.

**Our encoder** (`ajiserver/cable/usb_blaster.py`) is written from the adapter's behaviour
described above. It is not a translation of OpenOCD's driver, and it differs in three ways:
* No packet-alignment rule. The CPLD reads from a byte FIFO and never sees USB packet
  boundaries. Hardware stress tests pass without the rule (see 4a).
* Resync on open: 64 idle bytes, which complete any half-finished shift block, then a purge.
* TDO reads are pipelined with a hard cap of `read_budget` bytes in flight (default 192), and
  are tracked as segments rather than one entry per byte.

---

## 2a. USB-Blaster II (observed on hardware)

Measured on the on-board USB-Blaster II of a Cyclone 10 LP Evaluation Kit (firmware 1.42).
OpenOCD's `ublast2` access layer was read for the requirements (endpoints, the 0x5F
command, the revision request). Everything below was then checked with our own probes.
`ajiserver/cable/blaster2_usb.py` and the `copy_tdo` mode of `usb_blaster.py` were
written from these observations.

* **Enumeration:** 09FB:6010, composite, firmware already running (bcdDevice 1.42; the
  product string is the kit name, and Intel's server shows the cable under that name).
  Interface 0 is JTAG (bulk OUT 0x04, bulk IN 0x88, 512-byte packets). Interface 1
  (0x02/0x86) is the System Console channel, which is not used. Intel's Windows driver
  is plain **WinUSB**, so libusb opens the cable without Zadig whenever Intel's
  `jtagserver` is not using it. That server does not keep it open while idle.
* **Firmware:** this kit's FX2 boots its firmware from EEPROM. A cable that comes up
  without firmware has no JTAG endpoints. Opening it then loads Quartus'
  `blaster_6810.hex` (`--firmware`, or found under `$QUARTUS_ROOTDIR`) with the FX2's
  RAM-download request 0xA0, holding the CPU in reset through CPUCS (0xE600), and fails
  with `FirmwareLoaded`. The cable is expected to re-enumerate (as 09FB:6810) at the same
  USB location, where hot-plug finds and opens it (at startup the server waits 3 s and
  looks again). **Untested**: the kit's running firmware ignores 0xA0 (no re-enumeration,
  cable unaffected), so this path needs a standalone cable.
* **Discovery:** Blaster IIs are found with the USB-Blasters, by the same hot-plug manager,
  numbered after them (`USB-n`), and selected the same way (`--blaster` serial or
  location). Each one's hardware name is its USB product string.
* **Byte protocol:** identical to the v1 (pin bytes, shift blocks ≤ 63, READ bit). Bit-bang
  reads return TDO in bit 0. The other bits are not zero.
* **IN data:** no FTDI status bytes.
* **TDO is held until the host sends 0x5F.** Each full 512-byte packet goes up on its own.
  0x5F sends the rest as a short packet, or a zero-length packet if nothing is left.
  Held TDO **survives closing and reopening the device**: a first probe that never sent
  0x5F had its 8 bytes delivered to the next program. Resync on open and after errors is
  therefore: drain IN → 64 idle bytes + 0x5F → drain IN.
* **Flow control:** with about 1.5 KiB of TDO unread, the adapter stops taking OUT data
  and the host's write times out. To recover, the host must *read* first, then resync.
  `tools/hwtest.py --cable usb-blaster2`, 10 × 64 kbit BYPASS loopback:

  | read budget | result | read throughput |
  |---|---|---|
  | 64 | OK | 4.4 Mbit/s |
  | 512 / 1024 | OK | 13.9–14.4 Mbit/s |
  | 1400 | OK | 16.9–17.3 Mbit/s |
  | 1536, 2048, 4096 | write stalls, then recovers | – |

  The default budget is 1024, the maximum 1400 (`MAX_READ_BUDGET_BLASTER2`).
* **pyusb pitfall:** a bulk read that times out throws away what it had received.
  `Blaster2UsbTransport.read` never asks for more than is still expected (rounded up to
  whole packets) and gives each request the whole remaining timeout.

## 2b. USB-Blaster II JTAG clock (observed on hardware)

Worked out by talking to the adapter from our own code and observing how it behaves.
The TCK rate was measured by timing long write-only shifts: USB 2.0 is about 10× faster
than 24 MHz TCK, so the timing reflects TCK. Results were checked by reading the
IDCODE and with BYPASS loopback. Bytes with OE (bit 5) clear are commands that take one
argument byte; 0x5F (send TDO) is another.

| Command | Meaning | Evidence |
|---|---|---|
| `19 m` | bit 0: shift blocks and pin bytes run at 16 MHz instead of 24 MHz. Bit 4 must be set: with `19 00`, TDO from the clock generator read back as all ones | shift throughput 22 → 15 MHz; other bits made no difference to it |
| `18 d` | clock generator = 12 MHz / d | `1A` rate = 12/d MHz for every d tried (1, 2, 3, 4, 6, 12, 30, 120) |
| `1A n` / `5A n` | n TCK cycles (1..255) from the generator, TMS/TDI from the last pin byte; `5A` returns n bytes, TDO in bit 0, sampled before each rising edge | IDCODE read at 12, 6 MHz and 100 kHz |

`19`/`18` are adapter state: they stay set across closing and reopening the device.
With `18 00`, `1A` runs extremely slowly (about 3.6 M cycles took minutes), so a divider
of 0 is never used.

Quartus' own JTAG server offers only certain fixed clocks: 24M, 16M and 6M downward;
`jtagconfig --setparam` with 8-12M reads back 6M. We found no reason to limit it that
way, because every divider we tried passed the stress test. So all dividers (d = 1..255) are
deliberately allowed, 12 MHz included.

**Our implementation** (`UsbBlasterCable.set_clock`, `blaster2_clock`): 24 MHz and 16 MHz
use the normal byte stream (at 16 MHz each pin-byte cycle gets an extra low byte, a
conservative choice: pin-byte timing at 16 MHz was not measured). Below 16 MHz every TCK goes through the generator: per byte of TDI, a pin
byte where TDI changes and one `1A`/`5A` per run of equal bits (cached per byte value).
A request is rounded down to 24M, 16M or 12M/d (d = 1..255: 12M, 6M, 4M, 3M, 2.4M, 2M, ...,
47 kHz). The clock is set again on every open (a previous user may have left another
setting) and after a resync. Through `5A` the adapter stalls with fewer TDO bytes waiting: 896 passed and
1024 stalled. The read budget is therefore capped at 768 in this mode.

`tools/hwtest.py --clocks 24M,16M,12M,6M,...,100k --budgets 1024 --bits 65536`: all OK, reads at
14.1 (24M), 10.4 (16M), 1.23 (12M), 1.08 (6M), 0.59 (1M), 0.31 (400k), 0.09 (100k) Mbit/s.
Below 16 MHz throughput is bounded by USB (one TDO byte per bit read, two to three command
bytes per bit), not by TCK. Quartus 25.1 through the server: `jtagconfig --setparam /
--getparam` (10M → 6M before 12M was enabled, 1M, 100k, 24M); SOF at 6M and 1M (6.5 s for
the 10CL025's ~5.6 Mbit, as expected at 1 MHz); hub nodes at 100k; SignalTap at 1M;
System Console ISSP at 400k.

---

## 2c. Arrow USB Blaster (FT2232H MPSSE; observed on hardware, CYC1000, 2026-12-11)

The cable on Arrow's CYC1000 (and, by the same name, MAX1000) boards is an FT2232H
(VID:PID 0403:6010, product `Arrow USB Blaster`, serial `AR` + 6 characters). It is a
plain FTDI MPSSE adapter, with no CPLD and no Altera protocol. Arrow's own software is a
Quartus JTAG server plugin; it was not installed on the test machine, so nothing below
comes from it.

* **Channels.** Channel A (`Arrow USB Blaster A`) is JTAG. Channel B is the board's UART
  (a COM port on Windows) and is left alone.
* **Two backends.** The cable is reached either through FTDI's D2XX library (this bullet
  and the next ones) or through libusb, like the Blasters (the "libusb" bullet below).
  Discovery picks one per cable by the driver it is bound to; the MPSSE encoder is the
  same for both. Both were tested on hardware (4c).
* **Driver (D2XX backend).** Windows binds FTDI's own driver (FTDIBUS), which is what
  Arrow's software uses. We use the same driver through FTDI's D2XX library (`ftd2xx` package), so there is
  no Zadig step, and Arrow's software works again once our server releases the cable.
  pyusb still enumerates the device (VID/PID, bus, ports), but can't read its strings or
  open it. Discovery therefore asks pyusb whether any VID 0x0403 device is present, and
  only then imports `ftd2xx` and lists channels whose description is `Arrow USB Blaster A`.
* **D2XX listing.** A channel opened by *another* process is listed with empty serial,
  description and location (seen for a Digilent cable's channel B). Our own open handle
  doesn't hide the device. A cable held by Arrow's software is therefore not found until
  it is freed. Location ids are per USB port (`0x181` for channel A, `0x182` for B
  here); we use `ftdi-<id>` as the cable's location. D2XX has no USB address, so a replug
  between two hot-plug polls is not seen; the stale handle then fails and the cable's
  recovery reopens it by location. One operation fails on the way, and the chain is not
  removed and re-added as it is for the Blasters (see 4c and item 11 in section 5).
* **Pins** (MPSSE low byte, read with all pins as inputs before driving anything):
  ADBUS0 (TCK) reads 0, everything else 1, so TCK is pulled down and the others pulled
  up. Driving only ADBUS0 TCK, ADBUS1 TDI and ADBUS3 TMS, with ADBUS2 as TDO input, read
  IDCODE 0x020F30DD (10CL025) on the first try. No output enable is needed.
  ADBUS4..7 and the high byte stay inputs.
* **Clock.** TCK = 60 MHz / (2 (1 + d)) with the divide-by-5 off: 30, 15, 10, 7.5, 6 MHz
  ... down to 458 Hz. `tools/hwtest.py --budgets 1024,8192,32768 --bits 262144 --clocks
  30M,15M,10M,7.5M,6M,1M,100k`: all OK, reads at 26.0, 13.9, 9.5, 7.2, 5.8, 0.99,
  0.10 Mbit/s (budget 32768; 8192 is within 1-2%), i.e. bounded by TCK, not USB.
  30 MHz passed on this board, but the default stays at a conservative 6 MHz (as on a
  USB-Blaster); clients can set it per cable.
* **Read pipelining.** The chip holds 4 KiB towards the host, but D2XX reads continuously
  into its own buffer (64 KiB with `FT_SetUSBParameters`). A read budget of 32768 never
  stalled. The default is 8192.
* **libusb backend (WinUSB instead of D2XX)** (2026-12-12). Interface 0 was bound to WinUSB with
  Zadig; interface 1 (the UART) stayed on FTDI's driver and kept its COM port.
  * **Zadig side effect:** its driver package matches the hardware id
    `VID_0403&PID_6010&MI_00`, so Windows also moved another FT2232H on the same PC (a
    Digilent cable) to WinUSB. It had to be switched back by hand in Device Manager
    ("USB Serial Converter A").
  * **Transport:** the USB-Blaster's raw FTDI transport (`FtdiUsbTransport`), extended
    for this: packet size from the IN endpoint (512 here, 64 on the FT245BM), MPSSE bit
    mode and its reset, the interface as a parameter, and detaching a kernel driver
    (`ftdi_sio` on Linux, not tried).
  * **Read pipelining:** here nothing reads while we write, so TDO waiting in the chip
    stalls it and our OUT write times out. `hwtest.py --bits 65536 --rounds 20` at 6 and
    30 MHz: 7680 bytes in flight passed, 8192 stalled (USB write timeout; the next run was
    clean, so recovery works). The default is 3072: reads within 1% (6 MHz) and 3%
    (30 MHz) of the best, 5.7 and 23.9 Mbit/s.
  * **Discovery:** pyusb can read the strings of a device it can open, so the cable is
    found by its product string and gets a USB location (`4-8`) and address, like the
    Blasters; a replug changes the address, so item 11 in section 5 doesn't apply.
    But on Windows, once our server holds the cable, its strings can't be read through a
    second handle: hot-plug then saw the cable as unplugged about once a second
    (unplugged, added, unplugged...), and every Quartus operation failed. Discovery now
    keeps a device whose strings can't be read as the cable seen before when location and
    address are the same (same enumeration).

**Our implementation** (`cable/mpsse.py`, `cable/arrow.py`): byte shifts with
`0x19`/`0x39`, the 1..7 remaining bits with `0x1B`/`0x3B`, and the last bit of a scan
(TMS=1) with `0x4B`/`0x6B`. ANY_SEQUENCE uses `0x4B`/`0x6B` in runs of up to 7 bits with
constant TDI. Bit reads come back top-aligned (`byte >> (8 - n)`). After a failed transfer
the MPSSE may be waiting for the rest of a command. Recovery resets it (bit mode 0, then
MPSSE), purges, checks the bad-command echo (`AA` → `FA AA`), and sets the clock and pins
again; if that fails, it reopens the device. On close the JTAG pins go back to inputs.
The hardware name is `Arrow-USB-Blaster`, taken from Arrow's documentation for its
plugin and not verified against it.

---

## 3. Glue mapping

| AJI operation | engine / cable sequence |
|---------------|-------------------------|
| SCAN_CHAIN | TLR → DR-shift 1s, parse IDCODE(32)/BYPASS(1) bits → IR: shift 1024×0 then 1024×1 and count the zeros, which gives the total IR length and leaves all IRs = BYPASS (never EXTEST) → split by device table, `DEFINE_DEVICE`, or deduce one unknown |
| ACCESS_IR(pos, i) | IR scan of Σirlen bits: i at pos's offset, 1s elsewhere → Update-IR, return pos's captured slice |
| ACCESS_DR(pos) | ensure IR (restore), DR scan of `pre + len + post` bits (pre/post = 1 per BYPASS TAP, 32 per TAP left in IDCODE) → Update-DR / Pause-DR; batch = repeated scans |
| ACCESS_IR_FIFO / ACCESS_DR on whole-chain open | raw IR/DR scan of the given length |
| ANY_SEQUENCE | bit-banged TMS/TDI per clock, state tracked by walking TMS |
| RUN_TEST_IDLE(n) | goto RTI, n clocks via byte-shift (TMS held 0), optionally → Select-DR |
| TEST_LOGIC_RESET | 5×TMS=1 |
| DELAY_MICROSECONDS | flush USB queue, then sleep |

All hardware work for a chain runs on that chain's single worker thread. The asyncio
loop only does networking, so one slow USB transfer never blocks other clients' I/O.
Locks (`LOCK_CHAIN`/`LOCK_DEVICE`, with timeouts) serialize clients on a chain.

---

## 4. Making Quartus use it

1. **Driver:** bind the USB-Blaster to WinUSB or libusbK with Zadig. On Linux, use a udev rule.
   Quartus' own `jtagserver` then no longer sees the cable. That's intended, because this server replaces it.
2. **Option A, replace the local server:** stop the Intel JTAG server (`jtagserver --stop`,
   or stop the "Intel(R) FPGA JTAG Server" Windows service; on Linux `killall jtagd`)
   and run `python -m ajiserver` on 127.0.0.1:1309. Quartus clients connect to
   localhost:1309 and get `authtype 0`.
   Caveat: the client tries to **start** `jtagserver.exe --start` if nothing is listening, so
   start ours first. Setting the service to *Disabled* is the most robust option.
3. **Option B, side by side:** run `python -m ajiserver --host 0.0.0.0 --port 13090 --password X`.
   In Quartus Programmer, open *Hardware Setup → JTAG Settings → Add Server*,
   or run `jtagconfig --addserver <host>:13090 X`. Remote server names with `:port` are
   supported by the client's LOOKUP state. `"localhost"` itself is rejected by
   `add_remote_server`, so use the machine's IP or hostname. Remote connections use MD5 auth.
4. Run with `-v` to log every command. Unknown commands and parameters are logged at
   WARNING/INFO. That's how gaps between libaji_client v13 and newer Quartus
   clients will show up.

---

## 4a. Hardware results (Quartus 22.1std and 25.1std, USB-Blaster clone, Cyclone V 5CEFA9, 2026-12-05)

Setup: the Altera JTAG Server service was left running on 1309 (no admin rights).
Ours ran on `--port 13090 --password test123` and was added with
`jtagconfig --addserver 127.0.0.1:13090 test123`. Quartus shows it as
`USB-Blaster on 127.0.0.1:13090 [USB-0]`. A loopback client got authtype 0.

| Operation | Result | Time |
|---|---|---|
| `jtagconfig -n` (incl. SLD hub nodes) | OK | <1 s |
| `quartus_pgm -o "p;blinky.sof@1"` | OK, design runs | ~20 s |
| `pvi;…jic@1` (Serial Flash Loader: erase, program, CRC verify) | OK | 4 min 16 s |
| `v;…jic@1` | OK, 3 of 3 runs | ~30 s |

Quartus 25.1std Lite, same server and code (no changes were needed), with a test design that
has an ISSP instance and a SignalTap instance:

| Operation | Result |
|---|---|
| `jtagconfig -n` | design hash, `Source/Probe #0`, `Signal Tap #0` |
| SOF load, JIC `pvi` (SFL: erase, program, CRC verify) | OK (JIC 4 min 39 s) |
| System Console `issp` service: read probes, write source | OK, values confirmed on the LEDs and by readback |
| SignalTap: `quartus_stp` `run` + `export_data_log` | OK: trigger, captured edges and counter values all correct |

Findings:
* **Commands beyond v13 that Quartus 22.1 sends** (missing from libaji_client's
  enum, whose gaps line up with them):
  * `0xC6 ACCESS_IR_MULTIPLE`: body `flags, n, n×(open_id, instr)`. The response is one
    int of captured IR per TAP. That response layout is a guess, but Quartus accepts it.
  * `0xC8 ACCESS_DR_MULTIPLE`: body `n, flags, n×(open_id, length, w_off, w_len, r_off, r_len)`.
    Write and read data go per TAP, in order, on FIFO 0. The response carries a timestamp (v11+).
  * The Programmer uses both for the IDCODE check and to send the SOF bitstream.
    Without them, SOF loading fails with "found JTAG ID 0x00000000".
  * `0x88` (body: one int, 0) and `GET_PARAMETER_BLOCK "CapturedDR"`: answered
    UNIMPLEMENTED, and Quartus carries on.
* **SFL traffic** goes through `OPEN_ENTIRE_CHAIN` ("SLD HUB CLIENT") using raw
  `ACCESS_IR_FIFO` (USER1 0x00E / USER0 0x00C) and chain DRs with `flags=NO_SHORT`.
  A full `pvi` makes about 250k IR scans, about 250k small DR scans and about 60k delays.
  It is limited by round trips, not by bandwidth.
* **USB-Blaster read pipeline:**
  * This clone silently **dropped a TDO byte with ~305–320 bytes in flight**. It was clean
    at ≤256 over 150 × 8 kbit reads. The failure was always a short byte count, never a
    flipped bit, which points to the adapter's buffer rather than JTAG signal integrity.
  * The budget is now a hard cap (`--read-budget`, default 192). A read error purges the
    cable and resets the TAP so later operations stay in sync.
  * `tools/hwtest.py` is a BYPASS-loopback stress test to measure another adapter.
* **System Console and SignalTap** use the same mechanism as SFL (`OPEN_ENTIRE_CHAIN` / SLD
  hub, USER0/USER1 scans), so they needed nothing beyond what programming already used.
  The only commands logged as unimplemented were still `0x88` and `GET_PARAMETER_BLOCK`.
* **Quartus' JIC operations:** in `pvi`, `i` means "configure the FPGA with the JIC's
  flash-loader (SFL) image first". It does *not* reboot the FPGA from flash afterwards.
  With `pv` alone, Quartus expects the SFL to be loaded already and fails with "Flash Loader
  IP not loaded".
* **Reconfiguration after JIC:** Quartus never loads PULSE_NCONFIG, so the FPGA keeps
  running the SFL image until a power cycle or an nCONFIG pulse. `tools/reconfig.py` loads
  PULSE_NCONFIG (IR 0x001) through the server, which reboots the FPGA from flash.
  With a correctly generated JIC the design started from flash.

### More tools, server modes and multiple clients (Quartus 25.1, `bringup.sof` with Nios V)

| Test | Result |
|---|---|
| Replace Intel's server: service stopped, ours on `0.0.0.0:1309` | Quartus 22.1 and 25.1 list it as the local `USB-Blaster [USB-0]`, with no registration |
| Remote with password: `jtagconfig --addserver <LAN IP> <pw>` | Right password connects through MD5; wrong one shows "Authentication failure" |
| In-System Memory Content Editor (`quartus_stp`, over the remote entry) | 3 × 4096×64 memories, full read ~550 ms each; write and readback OK |
| In-System Sources & Probes (`quartus_stp` API) | 6 instances, live probe values |
| Nios V: `openocd-cfg-gen` + Intel OpenOCD (`aji_client` driver) | Attach, halt, registers, memory, step, resume |
| Nios V: GDB (`riscv32-unknown-elf-gdb`) through OpenOCD | Hardware breakpoint, step, 64 KB RAM dump, detach |
| Concurrent: OpenOCD+GDB, System Console loop and `quartus_stp` loop | All complete; OpenOCD reports no errors (after the overlay fix below) |
| Kill `quartus_pgm` / System Console / OpenOCD mid-operation | Locks released, next client works (see the note on long scans) |

Findings:
* **Overlay restore (bug found and fixed).** With several clients interleaving, OpenOCD
  read garbage from the Nios V debug module (`dmstatus=0x0`). The AJI lock contract
  (aji.h, `aji_lock`) says the IR **and the overlay register** (the SLD hub's node select,
  written through USER1) are restored to what the open last left. The server now keeps a
  per-open `Context` (IR + overlay value) and per-TAP hardware state. It decodes whole-chain
  raw scans per TAP, and on LOCK_DEVICE / UNLOCK_LOCK_DEVICE it re-shifts the overlay and IR
  if another client changed them. The overlay instruction comes from claims with the
  OVERLAY bit (`0x300`/`0x00E`), with USER1 as the default for possible-hub devices.
  Covered by `tests/test_sim.py::test_overlay_restored_between_clients`.
* **"The modifiable node at index N had been accessed by another program"** (Quartus memory
  editor, error 261020) appears after System Console has touched the memory-editor nodes.
  It happens even when System Console has already exited and `quartus_stp` is a fresh
  process, so the marker evidently lives in the debug nodes themselves. It is Quartus
  detecting another tool, not the server losing data: the data read back is correct.
* **Clients claim per node.** System Console opens each SLD node with node-specific
  OVERLAY claims (shared and exclusive, 16-bit node+vIR values). Quartus' memory editor and
  ISSP use weak claims on everything. Claims are still not enforced (open item 3).
* **Killing a client during a long scan:** the server finishes the operation it is
  executing before it notices the disconnect. For a SOF load that is the rest of the
  bitstream (~12 s), during which other clients wait for the lock. See open item 4.
* **GDB under contention** needs `set remotetimeout 60` (the default is 2 s). When GDB times out
  and cannot detach, it may kill the target, and OpenOCD then resets the Nios V.
* Quartus did not try to start its own server while ours held port 1309 (service set to
  Manual and stopped).

### Claim enforcement (`ajiserver/claims.py`)

Rules (claims from different connections only; opens of one client never conflict):

| When | Rule | Error |
|---|---|---|
| OPEN_DEVICE | an exclusive claim collides with any strong (exclusive or shared) claim on the same TAP value; shared + shared is fine; weak never collides; overlay claims compare length too (0 = any) | `AJI_CHAINS_CLAIMED` + blocker info |
| OPEN_DEVICE | an exclusive claim on the overlay IR (OVERLAY bit without SHARED) | `AJI_INVALID_PARAMETER` |
| IR access, overlay write, overlaid DR access | allowed if the client holds a strong claim on the value; otherwise (weak, or no matching claim) refused only if another client holds an **exclusive** claim | `AJI_INSTRUCTION_CLAIMED` |

How the rules were settled:
* libaji_client refuses *unclaimed* instructions itself (`claimed_class()` returns
  NOCLAIM) and treats strong claims as safe, so the server arbitrates between clients.
* The first version also let *shared* claims block weak access, following aji.h ("a
  subsequent exclusive or shared claim will override a weak claim"). On hardware that
  refused Quartus' memory editor (weak) an overlay value System Console held *shared*. The
  Quartus client then sent a nonsense `ACCESS_DR` (all lengths 0xFFFFFFFF, no data) and
  aborted. So Intel's server evidently does not refuse there, and only exclusive claims
  block weak access now.
* That nonsense command hung the session while it held the chain lock: the server waited
  for 512 MB of FIFO data. FIFO payloads over 128 MB are now refused before reading.
* Whole-chain raw scans (no claims) are decoded per TAP and checked like unclaimed access.
  OpenOCD claims bare virtual-IR values (`0x10`/`0x11`) that don't match the overlay values
  it writes, so unmatched overlay values are not refused outright either.

Hardware results with enforcement on:
* **Interlock:** with OpenOCD attached to the Nios V, the Programmer is refused: "Application
  OpenOCD.… on 127.0.0.1 is using the target device". The cause is OpenOCD's shared claim on
  0x002 against the Programmer's exclusive one. Once OpenOCD exits, programming works.
* The four-client concurrency run, SOF load, JIC verify via SFL, SignalTap, System Console
  read and write, the memory editor, ISSP, GDB and the kill tests all behave as before.
* After `quartus_pgm` is killed mid-load, its claims are released with its connection.
  Until the server has finished the dead client's in-flight scan, though, a new Programmer
  times out with `CHAIN_IN_USE` (error 36) after ~3 s (open item 4).

### Server on macOS, Quartus on Windows over the LAN (2026-12-05)

The Blaster was moved to a Mac (Python 3.14, pyusb + Homebrew libusb, no driver changes).
The server ran there on `0.0.0.0:1309` with a password, and Quartus 25.1 on the PC
registered it with `jtagconfig --addserver <mac-ip> <pw>`. The network round trip was ~5 ms
(Wi-Fi). Intel's own JTAG server kept running on the PC, which doesn't matter.

| Test | Result |
|---|---|
| `tools/hwtest.py` on macOS | Same as Windows: clean at budgets 63/192/256, ~0.8 Mbit/s |
| `jtagconfig -n`, SOF load, JIC verify via SFL | OK (SOF 25 s, JIC verify 66 s) |
| SignalTap capture, System Console read/write | OK; capture decoded correctly |
| Memory editor + ISSP | OK; a full 4096×64 read takes 6.5 s (latency-bound, see below) |
| OpenOCD + GDB (breakpoint, step, 64 KB dump, detach) | OK, 171 s for the whole session |
| Four clients at once; Programmer interlock | OK (231 s); refused while OpenOCD is attached, OK after |

Two bugs, invisible on localhost, showed up over the network. Both are fixed:
* **Replies written in pieces stalled ~55 ms.** A reply with scan data went out as two
  socket writes (FIFO packet, then response packet). About 30% of round trips then took
  ~55 ms instead of ~5 ms (delayed ACK / Nagle interplay between the two segments; the
  server already had TCP_NODELAY). The link now queues a reply's packets and writes them in
  one call. A short OpenOCD sequence went from 20 s to 5 s, and the concurrency run from
  530 s to 231 s.
* **Restore was per open, but clients spread one operation over several opens.** OpenOCD
  selects the hub node through a short-lived `AJI_HUB` open and scans through its own
  open. When another client switched nodes between the two, OpenOCD read garbage
  ("0 triggers", failed breakpoints). The restore context now belongs to the client
  (connection) and is shared by all its opens. Covered by
  `test_overlay_restored_across_opens_of_one_client`.

Performance over a network is bounded by round trips: AJI clients wait for each reply, so
a memory-editor read or a GDB memory dump costs ~1 round trip per few words. Wired
Ethernet (sub-millisecond round trips) should bring it close to local speed.

OpenOCD logs "Hart 0 unexpectedly reset!" during long debug sessions over the network,
even with no other client attached. This is most likely the bringup design resetting a
CPU that has been halted for a long time (e.g. a watchdog); halts last much longer over
Wi-Fi. Unverified, and debugging still works.

### Two cables at once (macOS server, Quartus 25.1 on Windows, 2026-12-09)

Two USB-Blasters on the Mac: `USB-0` at USB location `1-1.4.2` is the old clone (serial
`8aBJHJIN`, bcdDevice 6.00), wired to a 5CEFA9 board with configuration flash; `USB-1` at
`1-1.4.3` is a genuine Terasic Blaster (serial `91d28408`, bcdDevice 4.00), wired to an
identical board without flash. One server process serves both: each cable is an `HwChain`
with its own id, lock, worker thread and per-client contexts, so the two chains run in
parallel and share nothing but the TCP listener.

| Test | Result |
|---|---|
| `jtagconfig -n` | `USB-Blaster on <mac> [USB-0]` and `[USB-1]`, each with its 5CEA9 and hub nodes |
| SOF load on both at once (two `quartus_pgm`) | Both OK, 27 / 28 s (one alone: ~25 s) |
| SignalTap capture on both at once | Both OK, 3-4 s, full 1024-sample buffers |
| JIC verify via SFL on `USB-0` while a SOF loads on `USB-1` | Both OK, 63 s / 27 s |
| JIC verify on `USB-1` (no flash) | Quartus: "Can't recognize silicon ID" (expected); no server errors |
| `tools/reconfig.py --chain 1` | Only the `USB-0` board reboots (from flash, into blinky); `USB-1` keeps running |
| Parallel SOF + SignalTap with `jtagconfig -n` looping alongside | All OK |
| `tools/hwtest.py --blaster` on each, also right after a USB reset | Both clean at budgets 63-256 (after the fix below). At 380 the clone timed out and the genuine one passed |

Notes:
* Cables are identified by USB location (bus + port path), not by serial: the genuine
  Blaster here reports `91d28408`, the serial clones commonly copy. Names `USB-n` follow
  the location order.
* **Rescan on autoscan (bug found and fixed).** After `reconfig.py` rebooted the `USB-0` FPGA
  from flash, `jtagconfig` listed no design hash or hub nodes for it, though the design
  was running; a server restart made them reappear. The server scanned a chain only once, so
  after the FPGA reconfigured behind its back (nCONFIG, boot from flash, power cycle) no
  Test-Logic-Reset reached the TAP, and the new design's SLD hub returned garbage until
  one did. `READ_CHAIN` with autoscan now rescans (which resets the TAPs) whenever no client has a
  device open on the chain; the chain tag changes only if the device list did. With
  opens present the chain is left alone, since a reset would destroy their IR / overlay state.
  Covered by `test_autoscan_rescans_idle_chain`.
* **First read after enumeration lost (bug found and fixed).** The first `hwtest.py` run on
  the genuine Blaster failed with "got 1 of 63 bytes". A USB port reset (same as replugging)
  reproduced it every time (8/8), on the genuine Blaster only, and only for the first
  session; budget 63 had nothing to do with it. Raw reads showed that the first IN packet after
  enumeration is dropped, not delayed: 5 single-byte reads gave 4 bytes, all later reads one for one
  (likely a data-toggle mismatch after configuration). `FtdiUsbTransport.open` now reads
  until one status packet arrives before any TDO is requested. After the fix: 16 reset-then-test runs
  per cable clean, 5 normal runs per cable clean (clone up to budget 256, genuine up to 380),
  and `jtagconfig -n` as the first thing touching both freshly reset cables through the server is OK.

### Read budget 380 stalls a flash verify; recovery after a stall (2026-12-09)

With `--read-budget 380`, a JIC verify through the Serial Flash Loader on the genuine
Blaster failed after ~8 s with `[Errno 60] Operation timed out` (a USB *write* timeout).
The next session then got "47 unexpected bytes" and could not scan the chain.

* **The trigger.** The verify sends ~50,000 write-only 2,108-bit scans to the Serial
  Flash Loader and 99 readback scans of 8,192 bits. A readback longer than the budget
  keeps up to `read_budget` TDO bytes in flight. Following write-only traffic, 350 and
  more filled the adapter's return path and it stopped accepting writes. `tools/hwtest.py`
  (pure readback) had passed at 380, so it does not find this limit. The same pattern on
  BYPASS: 192, 256 and 320 ran clean for 20 s; 350, 372 and 380 stalled within 5 s. Two
  verifies through the server at 320 passed. `--read-budget` is now limited to 320, and the
  default stays 192. Clones lose data from ~300, so keep them at the default.
* **Speed.** The verify ran at the same speed at 192 and 320: its time goes into the writes.
  A full Examine (read-out) of the 16 MB flash is 65,536 readbacks of 2,108 bits, one per
  network round trip: 15.4 min over Wi-Fi (~14 ms per scan).
* **Recovery (bug found and fixed).** After a failed transfer, the cable only purged the FTDI
  FIFOs. The CPLD could still be inside a shift block and take the next commands as shift
  data. The result was stray TDO bytes, and the TAP reset meant to fix things was lost. The
  transport silently dropped surplus bytes, so later reads were misaligned. Now:
  - a surplus is an error ("out of sync");
  - a resync sends 64 idle bytes, then drains until the adapter is quiet;
  - after a failed transfer the resync runs twice, 200 ms apart. Leftovers of the aborted
    write can reach the CPLD after the first one: one resync left the cable out of step in
    2 of 3 forced stalls, two resyncs in none of 7.

### Speculative reads (`--speculate`, off by default; 2026-12-09)

A flash Examine waits for every read before it sends the next, so each read pays the
server's USB time on top of the round trip. The reads are predictable: 400 sampled
read-outs carried `0xC0` (the read command) plus a 24-bit flash address shifted
MSB-first, +256 per read. Bit-reversed over the scan length, that is an ordinary
arithmetic progression.

With `--speculate`, after each read (batch 1, with TDO), the server checks whether the last
three reads have the same fields and data in an arithmetic progression (as-is or
bit-reversed). If so, it runs the predicted next read right away. If the client then sends
exactly that, through the same open, with the chain still locked by it and untouched
(`HwChain.seq`; flushes don't count), the reply comes from the stored result. Otherwise
it is a miss. **A miss has already run one extra scan on the hardware, which cannot be
undone.** For the flash loader that is an extra read, but in general it is not safe,
so the option is off by default. Each session logs its hits and misses.

Measured (budget 320, 1 ms latency timer, over the VPN): Examine 11:45 → 10:37 min
(10.8 → 9.7 ms per read), 65,558 hits and 3 misses (during setup), and the read-out
is byte-identical to one without speculation. Only the server's time can be hidden,
not the round trip, so the gain over a LAN would be larger.

### Progress during configuration: streamed writes (2026-12-09)

The programmer GUI showed no percentage while it configured the FPGA (e.g. loading the
Serial Flash Loader before a flash operation). With Intel's server it does.

* **What Quartus sends.** A configuration is a single `ACCESS_DR_MULTIPLE` whose write data
  is the whole bitstream: 102,871,984 bits (~12.8 MB) for a 5CEA9, 22 s on the Blaster. The
  server used to collect all of it, then shift it out, so nothing could be reported before
  the end.
* **What Intel's server does.** We connected a client to Intel's JTAG server and watched its
  notifications during a configuration. It sends `PROGRESS` (mux 1, block `9E`, one int: bits of
  user data written since the open's lock, as `aji_register_progress_callback` defines it)
  once per second while the data is shifted out. It also sends an empty `PING` (`FD`)
  notification every 30 s, which clients ignore.
* **Streaming.** An `ACCESS_DR_MULTIPLE` whose last item writes ≥ 64 KB and that reads
  nothing now shifts that item while its data arrives, in 32 KB pieces. The bits of the
  other items and BYPASS pads go before or after it in chain order
  (`ChainController.dr_stream_*`, `JtagEngine.shift_dr_*`). Overlay writes and commands
  with TDO keep the buffered path. `PROGRESS` goes out at most once per second. A client
  that disconnects mid-stream now stops the scan at once (Test-Logic-Reset), instead of
  keeping the chain busy for the rest of the bitstream.
* **Backpressure.** With streaming alone, the GUI still stopped at 4%. Quartus had sent all
  12.8 MB in ~2 s, into the server's FIFO buffer, and its client only passes `PROGRESS` on
  to the GUI while it is still sending. While a streamed write runs, the FIFO now stops
  accepting data 512 KB ahead of the scan, and TCP holds the client back. Configuration time
  is unchanged (22 s), and the GUI shows the percentage. The limit applies only while the
  consuming command runs: a command's data can arrive before the command packet, so a
  limit at other times could deadlock.
* **Socket buffers.** Over the VPN the GUI then stopped at ~60%. The rest of the bitstream
  (~5 MB) was still parked in TCP buffers when Quartus finished sending. On the Mac,
  the receive buffer alone held 300–900 KB. Client connections now use a 64 KB receive
  buffer (`RCVBUF_BYTES`, set on the listening socket so the window is small from the
  start). The Mac backlog dropped to 65–105 KB, configuration time is unchanged, and the
  GUI reaches ~91%. The last ~9% is held in the client's send buffer and in flight, which
  the server does not control.

### Where an Examine's time goes; FTDI latency timer (2026-12-09)

A flash Examine (read-out) is 65,536 whole-chain `ACCESS_DR` of 2,108 bits (256 data
bytes each). Quartus sends nothing between them, and each waits for its reply: the
client defers commands with read data only when the application chose manual packing
(`get_txmessage`: `AJI_PACK_AUTO && output_n > 0` → no deferral), so this is up to
Quartus, not the server. Measured per read-out, Mac server, PC client through a VPN
(`ppp0`):

| Part | Time |
|---|---|
| Network round trip (ping: median 8 ms, p90 22 ms) | ~8–10 ms |
| USB, budget 192 / 320, latency timer 2 ms | 4.0 / 2.7 ms |
| USB, budget 192 / 320, latency timer 1 ms | 2.0 / 1.0 ms |
| Python (cProfile) | ~0.15 ms |

Almost all USB time is waiting for read data: the FTDI chip holds back the last short
IN packet until its latency timer expires, and full-speed USB works in 1 ms frames. At
budget 192 a 264-byte readback needs two collections, at 320 one. `--usb-latency`
(default 1 ms, the minimum) sets the timer. 20 s of verify-like traffic with every
readback checked bit by bit: no errors at 1 ms (budgets 192 and 320). Over a LAN
without the VPN, an Examine should take a few minutes instead of 12–15.

### Programmer GUI: chain-test parameters and device names (2026-12-09)

`jtagconfig` and `quartus_pgm -a` worked, but the Quartus 25.1 programmer GUI's Auto
Detect on a good chain said "check your hardware". After each scan the GUI reads four
text parameters through `GET_PARAMETER_BLOCK` (0xAD: `int chain, str name, int
valuemax, int valuetx, raw[valuetx]` → `int len, raw[len]`), and refuses the cable if
they are missing. Their format was taken from Intel's jtagserver 25.1 (a Blaster shared
to the PC with USB/IP), with one 5CEA9 on the chain:

| Parameter | `jtagconfig --debug` label | Intel's reply |
|---|---|---|
| `CapturedDR` | Captured DR after reset | `(02B140DD) [32]` + NUL |
| `CapturedIR` | Captured IR after reset | `(155) [10]` + NUL |
| `CapturedBypass` | Captured Bypass after reset | `(0) [1]` + NUL |
| `NormalBypass` | Captured Bypass chain | `(0) [1]` + NUL |

The format is `(HEX) [N]`: N bits, first bit out = LSB, upper-case hex padded to
⌈N/4⌉ digits. A chain that can't be read gives `()`. `pgm_japi.dll` parses these
("Fail to interpret CapturedDR", "more than three continuous extra bits detected at the
end of the chain"). The scan measures all four: the IDCODE/BYPASS shift gives the DR,
the first bits out of the IR-length shift give the IR capture, and two short DR scans
with every TAP in BYPASS give the last two. Our server's `jtagconfig --debug` output now
matches Intel's.

With that, the GUI listed the device as `UNKNOWN_2B140DD`. It matches the device name
the server reports against its own part list, and expects Intel's names
(`5CE(BA9|FA9)`, i.e. "5CEBA9 or 5CEFA9"), which come from Quartus' device database. The
client doesn't fill in names itself (an empty name stays empty). Intel's server hands
its table out through `GET_QUARTUS_DEVICES` (289 devices in 25.1: idcode, irlen,
features, mask, reserved, name). The project doesn't ship that table:
`--device-table FILE` loads one, `tools/dump_devices.py` saves it from a local Intel
server, and `examples/device_table.tsv` has the single 5CEA9 entry. With it, Auto Detect
offers 5CEFA9 / 5CEBA9 as with Intel's server.

One remaining difference: Intel's server answers `GET_PARAMETER JtagClock` on a
USB-Blaster with an error; ours reports 6 MHz.

### Hot-plug (`ajiserver/hotplug.py`)

AJI has no hardware-change notification. libaji_client polls `GET_HARDWARE` and drops
chains the server no longer lists (`AJI_CLIENT::refresh_hardware`). It derives an
`AJI_HARDWARE.persistent_id` from the chain id. `CableManager` therefore:
* polls the USB bus every `--poll` seconds (default 1) and right after a USB error on any chain;
* keys cables by USB location; a new USB address at a known location (replug between two
  polls) means close and reopen;
* opens new cables off the event loop; a failed open is logged once and retried while the
  cable stays attached (a cable still settling, or one not bound to WinUSB on Windows);
* never reuses a chain id for another location; the same location gets its old id and,
  if free, its old `USB-n` name; otherwise the lowest free name;
* on unplug, removes the chain: its opens are deleted, lock waiters are woken with
  `BAD_HARDWARE`, later commands get `INVALID_CHAIN_ID` / `INVALID_OPEN_ID`, and the cable
  is closed on its own worker thread after any operation still running there.

`--no-hotplug` keeps the startup set. On hardware (macOS), the Terasic Blaster unplugged and
replugged into the same socket was removed within a second and came back as chain 2 /
`USB-1`, with chain 1 unaffected. Resetting an opened device from another process
(`libusb_reset_device`) fails on macOS with "No such device", so replugging can't be
emulated in software there.

---

## 4b. Hardware results: USB-Blaster II (Quartus 25.1std, Cyclone 10 LP Evaluation Kit, 10CL025, 2026-12-11)

Server on Windows, `--port 13090 --password test123 -v`. Intel's JTAG Server service was
left running; it reports the cable as busy while ours holds it. Test design: the blinky
with ISSP and SignalTap, retargeted to the 10CL025 (local only, not in the repository).

| Operation | Result | Time |
|---|---|---|
| `jtagconfig -n` (incl. SLD hub nodes) | OK: `Source/Probe #0`, `Signal Tap #0` | <1 s |
| SOF load | OK | <1 s (+ ~20 s Quartus start-up) |
| System Console `issp`: read probes, write source | OK, blink rate followed the write | |
| SignalTap `run` + `export_data_log` | OK | |
| EPCQ64 examine (`ei`, 8 MiB) | OK, payload identical to an examine through Intel's server | ~20 s |
| JIC `pvi` (SFL: erase, program, CRC verify) | OK | ~17 s |
| `reconfig.py`, then `jtagconfig -n` right away | design from flash, hub nodes listed | |
| Restore of the original flash image (`pvi`), then examine again | OK, payload identical | ~30 s |

Findings:
* **Reconfiguration and the SLD hub:** after `PULSE_NCONFIG` the new design's hub answers
  only after a Test-Logic-Reset. The autoscan rescan of idle chains (see "Hot-plug" and
  `h_read_chain`) covers this: `jtagconfig -n` right after `reconfig.py` lists the
  new design's nodes. No extra rescan is needed in `reconfig.py`.
* **Names:** for IDCODE 0x020F30DD (and the other Cyclone III / IV E / 10 LP part ids)
  Quartus takes the first name in the list, for example as the flash-loader device in an
  examined JIC. The names now list the 10CL part first, as Intel's server does.
* **`-v` on Windows:** the PROGRESS debug line read the socket backlog through `fcntl`,
  which Windows lacks. Every configuration then failed with `INTERNAL_ERROR` ("CONF_DONE
  pin failed to go high"). `Link.socket_backlog` now returns -1 there.

---

### Non-volatile key programming on a simulated 5CEFA9 (Quartus 25.1, 2026-12-11)

No hardware: `--cable sim --sim-blaster2 --sim-chain 0x02b140dd --device-table
examples/device_table.tsv`, which presents a USB-BlasterII with a 5CEFA9 on it. A dummy key
file (two lines, `key1 <64 hex digits>` and `key2 ...`) was turned into an `.ekp` with
`quartus_cpf -e -k test.key:key1:key2 blinky.sof test.ekp`, then:
`quartus_pgm -c "USB-BlasterII on 127.0.0.1:13091 [SIM-0]" -m JTAG -k -o "P;test.ekp@1"`.

* **No AJI command is missing.** The only unknowns are the usual `0x88` and
  `GET_PARAMETER KernelUpdateRequired`.
* **Clock:** Quartus does not use `JtagClock` here. Before the key sequence it sets
  `Set_TCK_Frequency_KHz = 100` and `Set_TCK_Frequency_Control = 1`; afterwards it sets
  `Set_TCK_Frequency_Control = 0`. These were stored without being applied (so the fuse
  sequence ran at 24 MHz). They are now a TCK override on clock-capable cables: on with
  Control = 1, off with Control = 0 or when the client disconnects. A `JtagClock` set
  meanwhile applies once the override ends. The whole sequence (IR 0x13, 0x006, 0x001, 0x00D,
  0x029, 0x317, 0x310, ...) now runs at 100 kHz.
* **Result:** "Verification failed". The simulated TAP knows only IDCODE, BYPASS and USER
  registers, so the key registers read back zeros. Getting past this needs real hardware
  (or a model of the device's key registers).

## 4c. Hardware results: Arrow USB Blaster (Quartus 25.1std, CYC1000, 10CL025YU256C8G, 2026-12-11)

Server on Windows, `--port 13090 --password X -v`, with Intel's JTAG Server service running
(it doesn't touch FTDI cables without Arrow's plugin). Test design: `probe.v`, a design
with **no outputs**, so it is safe whatever the board wiring. Its only pin is PIN_M2 as
the clock input, and an ISSP instance `CNT` reports a 64-bit cycle counter (local only,
not in the repository).

| Operation | Result | Time |
|---|---|---|
| `jtagconfig -n` | `Arrow-USB-Blaster on 127.0.0.1:13090 [USB-0]`, 10CL025, after the SOF: `Source/Probe #0` | <1 s |
| SOF load (`quartus_pgm`) | OK at 6 MHz and at 30 MHz | whole `quartus_pgm` run 1.7 s / 0.9 s |
| System Console `issp`: instance info, probe twice 1 s apart, write and read back the source | OK: 12.002 MHz counted (so PIN_M2 is the 12 MHz oscillator), `0xCAFEF00D` read back | |
| `jtagconfig --setparam 1 JtagClock` 16M / 30M / 6M, `--getparam` | 15M / 30M / 6M | |
| Flash examine (`ei`, as EPCQ16) | OK. Silicon ID 0x14; Quartus accepts it only as EPCQ16 / EPCS16, rejects EPCQ32/64/128 and EPCS64/128 (the board has 16 Mbit). Payload identical at 6 MHz, at 15 MHz and as EPCS16 | ~9 s for 2 MiB |
| JIC `pvi` (SFL: erase, program, CRC verify) of the probe design | OK | ~15 s |
| `reconfig.py`, then `jtagconfig -n` and System Console | design from flash: hub node listed, counter restarted, 12.003 MHz | |
| Restore of the original image (`pvi`), examine again | OK, identical to the backup; `reconfig.py` booted it | |

No hardware errors or resyncs in the server log for the whole session.

Over libusb instead of D2XX (2026-12-12, after binding interface 0 to WinUSB):
`jtagconfig -n`, SOF load, System Console (counter 11.998 MHz, source write/read back),
and a flash examine (~10 s) identical to the backup taken through D2XX.

Hot-plug (D2XX, same session as the table above, server running):

| Case | Result |
|---|---|
| Unplug, wait, plug into the same port | OK, like a Blaster: `cable unplugged`, then `cable added` as chain 1 / `USB-0` again; `jtagconfig -n` works |
| Replug faster than the poll (1 s), forced with D2XX `cyclePort` on the open handle (server stopped, cable driven by a script) | **One operation fails**: the next scan raised `IO_ERROR`, which through the server is `BAD_HARDWARE` for that client. Recovery then saw the MPSSE reset fail, reopened the cable at `ftdi-181`, and the following scan worked |

---

## 5. Risks and open items (in priority order)

1. **Newer Quartus clients:** libaji_client is v13 (Quartus 17.0). The server advertises 13
   and newer clients negotiate down, but Quartus 22.1 still sends 0xC6/0xC8 (now
   implemented) and 0x88 (not implemented); see 4a. SignalTap, System Console
   and Quartus 25.1 work, and Nios V debug works. Virtual JTAG is not tested yet.
   `tools/aji_client.py` can also be pointed at a real jtagd for side-by-side comparison.
2. **`flags=0` preserve semantics** (ACCESS_DR with partial write): currently zero-filled, with a warning.
   An exact implementation needs per-bit read→write round trips, or a capture-then-rewrite
   scheme. Check which Quartus tools actually use `flags=0` with partial windows.
3. **Claims** are enforced (see 4a). The weak-vs-shared rule and the per-connection
   scope are inferred from client behaviour, not from Intel's server code. If a Quartus
   tool reports "Instruction claimed" or "in use" where Intel's server wouldn't, revisit
   `claims.may_access` / `open_conflict`.
4. **Large streaming DR:** solved for `ACCESS_DR_MULTIPLE`, which Quartus uses for
   configurations (see 4a, "Progress during configuration"). A long single `ACCESS_DR`
   or one that also reads is still collected before the scan runs. Programming throughput is
   bounded by Python + USB-Blaster v1 (~4.7 Mbit/s for a configuration).
5. **Error-batch semantics:** the skip-after-error behaviour is inferred from the client.
   Confirm it with a packet capture against a real jtagd (look at the `-vv` trace format).
6. **Blocker info** is sent with `CHAIN_IN_USE` and `CHAINS_CLAIMED`. Quartus shows it.
7. Multiple cables and hot-plug work (see 4a). Not implemented: `ADD/REMOVE_HARDWARE`
   (clients adding cables by hand) and `WATCH_DATA`.
   A board swapped or power-cycled behind a cable is picked up by the next autoscan.
8. **`JtagClock`:** a USB-Blaster II and an Arrow USB Blaster apply it (see 2b, 2c;
   `--jtag-clock` for the start-up value, kept per USB socket across replugs). The `SET_PARAMETER` reply carries only a
   status, so a client learns the rounded value by reading it back with `GET_PARAMETER`
   (as `jtagconfig --getparam` does). On a USB-Blaster (v1), whose TCK is fixed, a write is
   accepted and ignored, and reads always return 6 MHz (its `set_clock` keeps the fixed
   clock, so the server treats every cable alike; the same goes for a TCK override). Intel's jtagserver 25.1 answers
   `GET_PARAMETER JtagClock` on a USB-Blaster with an error instead (`jtagconfig --debug`
   then prints no clock line). The GUI and the tools work either way.
9. Non-volatile key programming (5CEFA9, simulated) issues every command we
   implement and now gets its 100 kHz TCK (see 4b). It is not verified on real
   silicon, and it can't be: the key fuses are one-time programmable.
10. ANY_SEQUENCE is fully bit-banged. Long TMS=0 runs could use byte-shift.
11. **Arrow USB Blaster on D2XX replugged between two hot-plug polls** (see 2c, 4c; over
    libusb the USB address changes and the replug is seen). D2XX gives no USB address, so the hot-plug scan can't tell a quick replug from a cable that stayed.
    The consequences:
    * one operation fails with `BAD_HARDWARE` (the first after the replug), before
      recovery reopens the cable;
    * the chain is kept, not removed and re-added. Clients' opens and locks survive,
      although the board may have been reset or swapped for another one in the same port.
      For a Blaster they are dropped (`INVALID_OPEN_ID`), so clients start over;
    * the hardware list doesn't change, so a client that polls it sees nothing.
    Possible fixes: take the USB address from pyusb, which still enumerates the device
    under FTDI's driver, matched to D2XX by port; or have the cable report a reopen so
    that hot-plug removes and re-adds the chain, as for a replug.
