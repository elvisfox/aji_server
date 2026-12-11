# pyajiserver: Intel JTAG Server (AJI) protocol server for USB-Blaster, USB-Blaster II and Arrow USB Blaster

A Python replacement for Quartus' `jtagserver`/`jtagd` that drives USB-Blasters (v1),
USB-Blaster IIs (including those built into Intel evaluation kits) and Arrow USB Blasters
(on Arrow's CYC1000 / MAX1000 boards), one or several at once. Arrow USB Blasters (FTDI
FT2232H) work through either of two backends: FTDI's own D2XX driver (Windows, no Zadig)
or libusb, like the other cables (see "Arrow USB Blaster" below).
Clients built on `intel/libaji_client`, and Quartus itself, connect to it over TCP
(port 1309 by default).

**Status: early, but working on real hardware.** Tested with Quartus 22.1std and 25.1std,
genuine and clone USB-Blasters and Cyclone V (5CEFA9) boards, with the server on Windows
and on macOS (Quartus connecting over the network), and with the on-board USB-Blaster II
of a Cyclone 10 LP Evaluation Kit (`docs/ANALYSIS.md` 2a, 4b), and with the Arrow USB
Blaster of a CYC1000 through both backends (2c, 4c). The following work:
- `jtagconfig -n`, including the SLD hub nodes;
- SOF loading, with the programmer's progress percentage;
- JIC programming and verification through Quartus' Serial Flash Loader;
- System Console, using In-System Sources & Probes;
- SignalTap capture;
- In-System Memory Content Editor;
- Nios V debugging (Intel OpenOCD + GDB);
- several tools at once;
- several USB-Blasters at once (`USB-0`, `USB-1`, ...), each running independently;
- hot-plug: Blasters plugged in while the server runs are added, unplugged ones removed;
- running as the local server on port 1309;
- remote access with MD5 password authentication.

See `docs/ANALYSIS.md` for the protocol write-up, design, hardware results and open items.

## Quick start

```
git clone --recursive <this repo>      # or: git submodule update --init  (references only)
pip install pyusb                      # + bind a USB-Blaster (v1) to WinUSB with Zadig on Windows;
                                       #   a USB-Blaster II already uses WinUSB: no Zadig needed
pip install ftd2xx                     # only for Arrow USB Blasters on the D2XX backend
                                       #   (FTDI's driver, no Zadig); not for libusb
python -m ajiserver -v                 # all cables (Blasters v1/II, Arrow) on 127.0.0.1:1309
                                       #   (replaces Quartus' server)
python -m ajiserver --list             # attached Blasters: USB-n name, USB location, serial
python -m ajiserver --blaster 1-1.4.2  # serve only some (serial or USB location; repeatable)
python -m ajiserver --no-hotplug       # only the cables attached at startup
python -m ajiserver --port 13090 --password X -v    # side by side with Quartus' own server
jtagconfig --addserver 127.0.0.1:13090 X            # ...and register it with Quartus
python -m ajiserver --cable sim --port 13090 -v     # no hardware: simulated Blaster + chain
python -m ajiserver --cable sim --sim-chain 0x02d020dd --sim-chain 0x02b140dd   # two of them
python -m ajiserver --cable sim --sim-blaster2      # simulated USB-BlasterII (settable clock)
python -m ajiserver --cable sim --sim-arrow         # simulated Arrow USB Blaster (MPSSE)
python tools/aji_client.py 127.0.0.1:13090          # jtagconfig-like probe
python tools/reconfig.py 127.0.0.1:13090            # PULSE_NCONFIG: reboot the FPGA from flash
python tools/hwtest.py [--blaster SEL]  # read-path stress test (server stopped); --budgets
                                       #   is the list of read budgets it sweeps
python tools/hwtest.py --blaster <II> --budgets 512,1024,1400 --bits 65536
python tools/hwtest.py --blaster <II> --budgets 1024 --clocks 24M,16M,6M,1M
python tools/hwtest.py --blaster <Arrow serial> --budgets 8192 --clocks 30M,15M,6M
python tests/test_sim.py               # or: python -m pytest tests -q
```

### Read budget

The server sends reads ahead and collects their TDO later; the read budget is how many
TDO bytes may be in flight. Above its limit an adapter stalls or loses data, and each kind
has its own limit, so each has its own setting: `--read-budget KIND=N` (repeatable), or
`--read-budget N` for every kind, capped at each kind's maximum. If reads time out or come
back wrong, lower it. A higher budget only speeds up long readbacks, not programming.
(`tools/hwtest.py --budgets` is something else: the budgets that test sweeps, to find
these limits.)

| KIND | Adapter | Default | Max | Measured |
|---|---|---|---|---|
| `usb-blaster` | USB-Blaster (v1) | 192 | 320 | genuine: 320 OK, stalls from ~350; clones drop data from ~300, keep them at the default |
| `usb-blaster2` | USB-Blaster II | 1024 | 1400 | stalls at ~1.5 KiB; 768 at clocks below 16M |
| `arrow-d2xx` | Arrow USB Blaster, FTDI's driver | 8192 | 32768 | 32768 OK; 8192 within 1-2% of its speed |
| `arrow-libusb` | Arrow USB Blaster, libusb/WinUSB | 3072 | 6144 | 7680 OK, 8192 stalls |

`--usb-latency` sets the FTDI latency timer (USB-Blaster and Arrow; default 1 ms, the
minimum). Every readback waits for it once, so 1 ms roughly halves the USB time of a
readback compared to 2 ms.

### USB-Blaster II

A USB-Blaster II reads at 14-17 Mbit/s. Only one program can open a Blaster II: Intel's JTAG
server doesn't hold it while idle, but don't use the cable through both servers at once.
Its name is the USB product string, e.g. `Cyclone 10 LP Evaluation Kit`, as with
Intel's server. Its JTAG clock can be set like with Intel's server
(`jtagconfig --setparam <n> JtagClock 6M`, or `--jtag-clock 6M` at start-up): 24M, 16M,
or 12M/n (12M, 6M, 4M, 3M, 2.4M, 2M, ... down to 47k), rounded down. The default is
24M. Below 16M, reads run at about 1 Mbit/s whatever the clock (USB-bound). A Blaster II
that has no firmware yet gets Quartus' `blaster_6810.hex` (`--firmware`, or found under
`$QUARTUS_ROOTDIR`) and is opened once it re-enumerates (untested: the kit used so far
boots its firmware from EEPROM).

### Arrow USB Blaster

An Arrow USB Blaster is an FTDI FT2232H. The server supports **two backends** for it
and picks one per cable by the driver it is bound to; `--list` shows which
(`[d2xx]` or `[libusb]`). Both were tested on a CYC1000 with the same results (see
`docs/ANALYSIS.md` 2c, 4c).
- **D2XX: FTDI's own driver**, the one Windows installs and Arrow's software uses, via
  the `ftd2xx` package. It needs no Zadig, and Arrow's software can use the cable again
  once this server is stopped (only one program can hold it at a time). Its location is
  `ftdi-<id>` (the FTDI location id of its USB port).
- **libusb** (pyusb), like the USB-Blasters: on Linux and macOS (not tried yet),
  or on Windows with "Arrow USB Blaster (Interface 0)", VID:PID `0403:6010`, bound to
  WinUSB with Zadig. Interface 1 is the board's UART: leave it on FTDI's driver. Zadig's
  driver applies to every device with that VID:PID and interface, so another FT2232H
  cable on the PC (e.g. a Digilent one) may move to WinUSB too: switch it back in Device
  Manager ("USB Serial Converter A"). Its location is the USB one, as for the Blasters.

`ftd2xx` is imported only when an FTDI device is on FTDI's driver, so it isn't needed
otherwise. The JTAG clock is 30M/n (30M, 15M, 10M, 7.5M, 6M, ... down to 458 Hz),
rounded down, default 6M; all of these passed the stress test on a CYC1000, 30M
included. It appears as `Arrow-USB-Blaster`, and the board's UART on the second
channel stays a normal COM port.

### Several cables, hot-plug, speculative reads

`--speculate` (off by default) runs a read early when it can predict it, e.g. the
65,536 reads of a flash Examine, and answers from the result if the client then
asks for exactly that. It saves the server's USB time per read (~10% over a VPN,
more on a LAN). A wrong guess has already run one extra scan on the hardware.

Each cable becomes its own chain (chain id 1, 2, ...) named `USB-n` by its position in
`--list`. The list is ordered by physical USB location, so a cable keeps its name as long as
it stays in the same socket. Select cables by location rather than serial: serials are not
unique (`91d28408` is used by genuine Blasters and copied by clones). A cable that fails to
open is logged and skipped.

Hot-plug is on by default: the server looks for cables every second (`--poll`) and right
after a USB error. A new cable is added to the hardware list; an unplugged one disappears,
and its opens and locks are dropped (clients get `INVALID_OPEN_ID` / `BAD_HARDWARE`). Chain
ids are never reused for another socket; a cable put back into the same socket gets its old
chain id and, if free, its old `USB-n` name. The server also starts with no cable attached.
Known problem: an Arrow USB Blaster on FTDI's driver (D2XX) replugged within one poll is
not seen as replugged. The first operation after it fails, and the cable is then
reopened, but clients' opens and locks are kept instead of dropped (`docs/ANALYSIS.md`
section 5, item 11).

## Device names for the programmer GUI

Quartus' programmer GUI recognises a device by the name the JTAG server reports for
it, and expects the names Intel's own server uses, e.g. `5CE(BA9|FA9)` for IDCODE
`02B140DD`. With any other name the device shows up as `UNKNOWN_<idcode>`. This
project doesn't ship Intel's device list: it comes with Quartus and is covered by
Intel's license. `examples/device_table.tsv` has one entry (Cyclone V E A9) to show the
format:

```
python -m ajiserver --device-table examples/device_table.tsv
```

To use the full list from your own Quartus installation, ask Intel's JTAG server for it.
On a machine where Quartus is installed and its JTAG server is running (no cable
needed):

```
python tools/dump_devices.py 127.0.0.1:1309 -o device_table.tsv
python -m ajiserver --device-table device_table.tsv
```

**Disclaimer:** `tools/dump_devices.py` is provided for reference only. The table it
saves is data from Intel's software. Using, copying or sharing it is governed by
Intel's license agreement (EULA) for Quartus, which you must respect at all times.
Don't commit or redistribute the file (`device_table.tsv` is in `.gitignore`).

## Layout

- `ajiserver/protocol.py`: wire format.
- `link.py`: framing and channel multiplexing.
- `server.py`: sessions, locks and command handlers.
- `chain.py`: turns per-TAP operations into whole-chain scans.
- `jtag/`: TAP state machine and engine.
- `cable/`: USB-Blaster encoder (v1 and II), FT245 and FX2 USB transports, MPSSE encoder
  and D2XX transport (Arrow USB Blaster), and simulator.
- `hotplug.py`: adds and removes cables while the server runs.
- `tools/`: test client, hardware utilities, `dump_devices.py`.
- `examples/device_table.tsv`: example `--device-table` file.

## Engineering approach

This project is built by observing behaviour, not by reverse engineering vendor software.

- **No reverse engineering of vendor binaries.** We don't disassemble, decompile or patch
  Quartus, its JTAG server, drivers or adapter firmware. We don't copy vendor code or data:
  the device table, for example, comes from the user's own installation and is not shipped.
- **Open sources are read for requirements, then the code is written independently.**
  See References. Nothing is translated from them, and the project stays BSD-licensed.
- **Observation drives the work.** Behaviour is learned in three ways, and each finding is
  checked before the code relies on it:
  1. *The official client against our server*, on a real or a simulated cable. The server
     logs every command and parameter it receives, so whatever Quartus asks for and we
     don't handle yet shows up in the log. Examples: `0xC6`/`0xC8`, the `Captured*` parameters,
     and `Set_TCK_Frequency_*` for fuse programming.
  2. *Our client against the official server*, to compare its answers with ours
     (`tools/aji_client.py`, `tools/dump_devices.py`). Example: what `jtagconfig` reads back after setting a clock.
  3. *Our own code driving real hardware*, with or without a client attached, and measuring
     what happens. Examples: the USB-Blaster read limits, and the USB-Blaster II commands and
     clock rates (measured by timing long shifts and checking IDCODE reads and loopback).
- **Evidence is written down.** `docs/ANALYSIS.md` records each finding, how it was observed,
  and what was verified on which hardware. The simulator models only behaviour we have
  observed, and the tests run against it.
- **Irreversible operations are tried in simulation only.** Non-volatile key (fuse)
  programming, for example, was exercised against a simulated device.

## References

These projects were studied to build this server. They are included as git submodules
under `ref/`, for reference only. They are not built or imported.

- **[intel/libaji_client](https://github.com/intel/libaji_client)** (MIT): the open-source
  client of the AJI "JTAG Server" protocol. It is the source of the wire format, the
  command layouts and the protocol semantics.
- **[OpenOCD](https://github.com/openocd-org/openocd)** (GPL-2.0-or-later): its USB-Blaster
  driver (`src/jtag/drivers/usb_blaster/`) documents the adapter's byte protocol, and its
  `tcl/` configs list the Intel/Altera IDCODEs and IR lengths.
  Its USB-Blaster II access layer was read for that adapter's requirements (endpoints,
  the 0x5F "send TDO" command, the revision request).
  `ajiserver/cable/usb_blaster.py` and `blaster2_usb.py` contain no OpenOCD code. They were
  written from the adapters' behaviour and verified on hardware.

Commands that Quartus 22.1 sends beyond libaji_client (`0xC6`/`0xC8`) were worked out
from traffic captured with this server.

## License

BSD 3-Clause, see [LICENSE](LICENSE).
