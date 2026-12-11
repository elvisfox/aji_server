"""End-to-end tests against the simulated USB-Blaster.  Run: python -m pytest tests -q
(or just: python tests/test_sim.py)."""
from __future__ import annotations

import asyncio
import random
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from aji_client import AjiClient, AjiError  # noqa: E402

from ajiserver.cable.mpsse import MpsseCable, mpsse_clock  # noqa: E402
from ajiserver.cable.sim import SimBlasterTransport, SimMpsseTransport, make_sim_chain  # noqa: E402
from ajiserver.cable.usb_blaster import UsbBlasterCable  # noqa: E402
from ajiserver.chain import ChainController  # noqa: E402
from ajiserver.jtag.engine import JtagEngine  # noqa: E402
from ajiserver.protocol import Cmd, Err  # noqa: E402
from ajiserver.server import HwChain, ServerState, Session  # noqa: E402

FPGA = 0x02D020DD      # 5CSEA6, irlen 10
HPS = 0x4BA00477       # ARM DAP, irlen 4
SPEC = f"{FPGA:#x},{HPS:#x}:4"       # position 0 = FPGA (nearest TDO)
USER1 = 0x00E


def make_ctrl(spec: str = SPEC, budget: int = 256, blaster2: bool = False,
              arrow: bool = False):
    sim = make_sim_chain(spec)
    if arrow:
        engine = JtagEngine(MpsseCable(SimMpsseTransport(sim), read_budget=budget))
    else:
        engine = JtagEngine(UsbBlasterCable(SimBlasterTransport(sim, blaster2=blaster2),
                                            read_budget=budget, copy_tdo=blaster2))
    engine.init()
    return ChainController(engine), sim


# --------------------------------------------------------------------------- engine level
def test_scan_and_idcodes():
    ctrl, _ = make_ctrl()
    devs = ctrl.scan()
    assert [(d.idcode, d.irlen) for d in devs] == [(FPGA, 10), (HPS, 4)]
    assert devs[0].features & 4 and devs[0].name.startswith("5CSEA6")
    # IDCODE through IR for each TAP, other one in BYPASS
    assert ctrl.access_ir(0, 0x006) == 0b01
    assert ctrl.access_dr(0, 0x006, 32, 0, True, end=8) == FPGA
    assert ctrl.access_ir(1, 0b1110) == 0b01
    assert ctrl.access_dr(1, 0b1110, 32, 0, True, end=8) == HPS


def test_idcode_after_reset_without_ir():
    ctrl, _ = make_ctrl()
    ctrl.scan()
    ctrl.test_logic_reset()
    # want_ir=None: target keeps its post-reset IDCODE, other TAP pads 32 bits
    assert ctrl.access_dr(1, None, 32, 0, True, end=8) == HPS


def test_long_user_register_roundtrip():
    # 2000-bit register forces many byte-shift blocks and several read-budget flushes
    ctrl, sim = make_ctrl(f"{FPGA:#x},{HPS:#x}:4", budget=64)
    sim.devices[0].regs[USER1] = [2000, 0]
    ctrl.scan()
    ctrl.access_ir(0, USER1)
    v1, v2 = random.getrandbits(2000), random.getrandbits(2000)
    ctrl.access_dr(0, USER1, 2000, v1, True, end=8)
    assert ctrl.access_dr(0, USER1, 2000, v2, True, end=8) == v1
    assert ctrl.access_dr(0, USER1, 2000, 0, True, end=8) == v2


def test_blaster2_copy_tdo():
    """USB-Blaster II holds TDO until 0x5F; budgets below and above one 512-byte packet."""
    for budget in (64, 1024):
        ctrl, sim = make_ctrl(budget=budget, blaster2=True)
        sim.devices[0].regs[USER1] = [5000, 0]
        devs = ctrl.scan()
        assert [(d.idcode, d.irlen) for d in devs] == [(FPGA, 10), (HPS, 4)]
        ctrl.access_ir(0, USER1)
        v1, v2 = random.getrandbits(5000), random.getrandbits(5000)
        ctrl.access_dr(0, USER1, 5000, v1, True, end=8)
        assert ctrl.access_dr(0, USER1, 5000, v2, True, end=8) == v1
        assert ctrl.access_dr(0, USER1, 5000, 0, True, end=8) == v2
        assert ctrl.access_ir(1, 0b1110) == 0b01
        assert ctrl.access_dr(1, 0b1110, 32, 0, True, end=8) == HPS


def test_blaster2_clock_modes():
    """Every USB-Blaster II clock mode moves the same data: 24 / 16 MHz through
    shift blocks, 12 MHz / d only through the clock generator (0x1A / 0x5A)."""
    from ajiserver.cable.usb_blaster import blaster2_clock
    for hz, mode, div in ((24_000_000, 0, 0), (16_000_000, 1, 0), (15_000_000, 0, 1),
                          (10_000_000, 0, 2), (5_000_000, 0, 3),
                          (1_000_000, 0, 12), (1_000, 0, 255)):
        assert blaster2_clock(hz)[1:] == (mode, div)
        ctrl, sim = make_ctrl(budget=64, blaster2=True)
        t = ctrl.e.cable.t
        assert ctrl.e.cable.set_clock(hz) == blaster2_clock(hz)[0]
        assert (t.mode, t.div) == (0x10 | mode, div)
        before = dict(t.clocks_by)
        sim.devices[0].regs[USER1] = [1003, 0]
        assert [(d.idcode, d.irlen) for d in ctrl.scan()] == [(FPGA, 10), (HPS, 4)]
        ctrl.access_ir(0, USER1)
        v1, v2 = random.getrandbits(1003), random.getrandbits(1003)
        ctrl.access_dr(0, USER1, 1003, v1, True, end=8)
        assert ctrl.access_dr(0, USER1, 1003, v2, True, end=8) == v1
        ctrl.access_dr(0, USER1, 1003, 0, False, end=8)                  # write-only
        assert ctrl.access_dr(0, USER1, 1003, 0, True, end=8) == 0
        ctrl.e.raw(0b11111, 0, 5, False)                                  # ANY_SEQUENCE
        ctrl.delay_us(1)                                                  # DELAY
        assert ctrl.access_dr(1, 0b1110, 32, 0, True, end=8) == HPS
        used = {k: t.clocks_by[k] - before[k] for k in before}
        if div:
            assert used["shift"] == 0 and used["pin"] == 0 and used["gen"] > 4000, used
        else:
            assert used["gen"] == 0 and used["shift"] > 3000, used


def test_jtagclock_parameter():
    """SET_PARAMETER JtagClock sets a USB-Blaster II's TCK (rounded down to what it
    supports); GET_PARAMETER reports it.  A USB-Blaster (v1) keeps a fixed value."""
    def setp(c, v):
        return c.transact([(Cmd.SET_PARAMETER, [("i", 1), ("s", "JtagClock"), ("i", v)])],
                          check=False)

    def getp(c):
        return c.transact([(Cmd.GET_PARAMETER, [("i", 1), ("s", "JtagClock")])])[0].int()

    st = ServerThread(blaster2=True)
    try:
        c = AjiClient("127.0.0.1", st.port, timeout=5)
        assert getp(c) == 24_000_000
        setp(c, 10_000_000)
        assert getp(c) == 6_000_000                              # rounded down
        t = st.ctrl.e.cable.t
        assert t.div == 2
        setp(c, 400_000)
        assert getp(c) == 400_000 and t.div == 30
        c.lock_chain(1)
        _, _, devs = c.read_chain(1, scan=True)                  # still scans at 400 kHz
        assert [d["idcode"] for d in devs] == [FPGA, HPS]
        c.unlock_chain(1)
        setp(c, 30_000_000)
        assert getp(c) == 24_000_000 and (t.mode, t.div) == (0x10, 0)
        c.s.close()
    finally:
        st.stop()
    st = ServerThread()
    try:
        c = AjiClient("127.0.0.1", st.port, timeout=5)
        assert getp(c) == 6_000_000                              # v1: fixed TCK
        assert setp(c, 1_000_000)                                # write accepted ...
        assert getp(c) == 6_000_000                              # ... read back: still 6 MHz
        c.s.close()
    finally:
        st.stop()


def test_tck_override():
    """Quartus programs fuses (e.g. a non-volatile key) with Set_TCK_Frequency_KHz =
    100 and Set_TCK_Frequency_Control = 1, then Control = 0.  The override applies to
    the cable, ends with Control = 0 or when its client goes away, and a JtagClock set
    meanwhile takes effect afterwards."""
    def setp(c, name, v):
        assert c.transact([(Cmd.SET_PARAMETER, [("i", 1), ("s", name), ("i", v)])],
                          check=False)

    def getp(c):
        return c.transact([(Cmd.GET_PARAMETER, [("i", 1), ("s", "JtagClock")])])[0].int()

    st = ServerThread(blaster2=True)
    try:
        t = st.ctrl.e.cable.t
        c = AjiClient("127.0.0.1", st.port, timeout=5)
        setp(c, "Set_TCK_Frequency_KHz", 100)
        assert t.div == 0                                   # not yet: Control is 0
        setp(c, "Set_TCK_Frequency_Control", 1)
        assert t.div == 120 and getp(c) == 100_000
        c.lock_chain(1)
        _, _, devs = c.read_chain(1, scan=True)             # works at 100 kHz
        assert [d["idcode"] for d in devs] == [FPGA, HPS]
        c.unlock_chain(1)
        setp(c, "JtagClock", 6_000_000)                     # deferred until the end
        assert t.div == 120
        setp(c, "Set_TCK_Frequency_Control", 0)
        assert t.div == 2 and getp(c) == 6_000_000
        setp(c, "Set_TCK_Frequency_Control", 1)             # again, then drop the client
        assert t.div == 120
        c.s.close()
        for _ in range(100):
            if t.div == 2:
                break
            time.sleep(0.02)
        assert t.div == 2                                   # restored on disconnect
    finally:
        st.stop()


def test_mpsse_scans():
    """The MPSSE encoder (Arrow USB Blaster): byte, bit and TMS commands carry every
    scan length, with reads split by a tiny read budget and write-only scans between."""
    for budget in (1, 3, 8192):
        ctrl, sim = make_ctrl(budget=budget, arrow=True)
        assert [(d.idcode, d.irlen) for d in ctrl.scan()] == [(FPGA, 10), (HPS, 4)]
        ctrl.access_ir(0, USER1)
        for n in (1, 2, 7, 8, 9, 15, 16, 17, 63, 64, 65, 1003):
            sim.devices[0].regs[USER1] = [n, 0]
            v1, v2 = random.getrandbits(n), random.getrandbits(n)
            ctrl.access_dr(0, USER1, n, v1, True, end=8)
            assert ctrl.access_dr(0, USER1, n, v2, True, end=8) == v1, (budget, n)
            ctrl.access_dr(0, USER1, n, v1, False, end=8)                # write-only
            assert ctrl.access_dr(0, USER1, n, 0, True, end=8) == v1, (budget, n)
        ctrl.e.raw(0b11111, 0, 5, False)                                  # ANY_SEQUENCE
        ctrl.delay_us(1)
        assert ctrl.access_dr(1, 0b1110, 32, 0, True, end=8) == HPS
        t = ctrl.e.cable.t
        assert (t.pins, t.dir) == (0x08, 0x0B)          # TMS high, TCK/TDI/TMS outputs


def test_mpsse_clock_raw_reads():
    """ANY_SEQUENCE with reads: runs of constant TDI become TMS commands of up to 7
    bits each; TDO comes back top-aligned and is reassembled in order."""
    ctrl, sim = make_ctrl(arrow=True)
    ctrl.scan()
    e = ctrl.e
    e.goto(e.state.__class__.RUN_TEST_IDLE)
    # RTI -> Select-DR -> Capture-DR -> Shift-DR, then 32 bits (TDI varies) with
    # TMS=0, the last with TMS=1 -> Exit1-DR -> Update-DR -> RTI.
    tdi = random.getrandbits(32)
    tms = 0b001 | (1 << 34) | (0b11 << 35)
    tdo, _ = e.raw(tms, tdi << 3, 38, True)
    assert (tdo >> 3) & 0xFFFFFFFF == FPGA                 # IDCODE out while shifting


def test_mpsse_clock_rounding():
    """TCK = 60 MHz / (2 (1 + d)), the fastest one not above the request."""
    for hz, want, div in ((40_000_000, 30_000_000, 0), (30_000_000, 30_000_000, 0),
                          (16_000_000, 15_000_000, 1), (10_000_000, 10_000_000, 2),
                          (7_000_000, 6_000_000, 4), (1_000_000, 1_000_000, 29),
                          (1, 457, 65535)):
        assert mpsse_clock(hz) == (want, div), hz
    ctrl, _ = make_ctrl(arrow=True)
    cable, t = ctrl.e.cable, ctrl.e.cable.t
    assert t.div == 4 and cable.clock_hz == 6_000_000            # default 6 MHz
    assert cable.set_clock(16_000_000) == 15_000_000 and t.div == 1
    assert cable.round_clock(7_000_000) == 6_000_000 and t.div == 1
    assert [d.idcode for d in ctrl.scan()] == [FPGA, HPS]
    v1 = UsbBlasterCable(SimBlasterTransport(make_sim_chain(SPEC)))
    assert v1.round_clock(24_000_000) == 6_000_000 and v1.clock_hz == 6_000_000
    assert v1.set_clock(24_000_000) == 6_000_000 and v1.clock_hz == 6_000_000


def test_mpsse_jtagclock_parameter_and_override():
    def setp(c, name, v):
        assert c.transact([(Cmd.SET_PARAMETER, [("i", 1), ("s", name), ("i", v)])],
                          check=False)

    def getp(c):
        return c.transact([(Cmd.GET_PARAMETER, [("i", 1), ("s", "JtagClock")])])[0].int()

    st = ServerThread(arrow=True)
    try:
        t = st.ctrl.e.cable.t
        c = AjiClient("127.0.0.1", st.port, timeout=5)
        assert getp(c) == 6_000_000
        setp(c, "JtagClock", 7_000_000)
        assert getp(c) == 6_000_000 and t.div == 4
        setp(c, "JtagClock", 10_000_000)
        assert getp(c) == 10_000_000 and t.div == 2
        setp(c, "Set_TCK_Frequency_KHz", 100)
        setp(c, "Set_TCK_Frequency_Control", 1)
        assert getp(c) == 100_000 and t.div == 299
        setp(c, "JtagClock", 16_000_000)                    # deferred until the end
        assert t.div == 299
        c.lock_chain(1)
        _, _, devs = c.read_chain(1, scan=True)
        assert [d["idcode"] for d in devs] == [FPGA, HPS]
        c.unlock_chain(1)
        setp(c, "Set_TCK_Frequency_Control", 0)
        assert getp(c) == 15_000_000 and t.div == 1
        c.s.close()
    finally:
        st.stop()


def test_mpsse_recovers_after_transfer_dies_mid_command():
    """A write that fails half way leaves the MPSSE inside a command waiting for its
    data.  Recovery resets the MPSSE and checks it answers before going on."""
    ctrl, sim = make_ctrl(arrow=True)
    ctrl.scan()
    t = ctrl.e.cable.t
    real = t.write

    stuck, resets = [], []
    real_reset = t.reset_mpsse

    def dying(data):
        real(data[:len(data) // 2])
        stuck.append(bool(t.buf))                   # MPSSE left mid-command
        t.write = real
        raise TimeoutError("sim: write timed out")

    def reset():
        resets.append(1)
        real_reset()
    t.reset_mpsse = reset

    ctrl.access_ir(0, USER1)
    sim.devices[0].regs[USER1] = [4000, 0]
    t.write = dying
    try:
        ctrl.access_dr(0, USER1, 4000, random.getrandbits(4000), True, end=8)
        raise AssertionError("failed transfer not reported")
    except TimeoutError:
        pass
    assert stuck == [True] and resets               # the cable reset the MPSSE
    ctrl.recover()                                  # what the server does next
    assert [d.idcode for d in ctrl.scan()] == [FPGA, HPS]
    ctrl.access_ir(0, USER1)
    v = random.getrandbits(4000)
    ctrl.access_dr(0, USER1, 4000, v, False, end=8)
    assert ctrl.access_dr(0, USER1, 4000, 0, True, end=8) == v


def test_arrow_discovery_keeps_open_cable():
    """On Windows (WinUSB) the strings of a cable we hold can't be read through a
    second handle.  Discovery must still list it (same location, same address), or
    hot-plug drops it on every poll; a replug (new address) must look new, and
    ftd2xx must not be imported for it."""
    import usb.core
    from ajiserver.cable import arrow

    class Dev:
        bus, port_numbers, idProduct, bcdDevice = 4, (8,), 0x6010, 0x0700

        def __init__(self, address, product="Arrow USB Blaster", serial="AR2E3CW9"):
            self.address, self._product, self._serial, self.busy = address, product, serial, False

        def _get(self, v):
            if self.busy:
                raise usb.core.USBError("access denied")
            return v
        product = property(lambda self: self._get(self._product))
        serial_number = property(lambda self: self._get(self._serial))

    attached = [Dev(8)]
    real_find, real_d2xx = usb.core.find, arrow._find_d2xx
    d2xx_calls = []
    usb.core.find = lambda find_all=False, idVendor=None: list(attached)
    arrow._find_d2xx = lambda: d2xx_calls.append(1) or []
    arrow._seen.clear()
    try:
        first = arrow.find_arrow()
        assert [(i.location, i.address, i.serial, i.transport) for i in first] == \
            [("4-8", 8, "AR2E3CW9", "libusb")]
        attached[0].busy = True                          # we opened it
        assert arrow.find_arrow() == first and not d2xx_calls
        attached[:] = [Dev(9)]                           # replugged: new address
        attached[0].busy = True                          # ... and strings unreadable
        assert arrow.find_arrow() == [] and d2xx_calls   # not taken for the old cable
        attached[0].busy = False
        assert [i.address for i in arrow.find_arrow()] == [9]
        attached[:] = [Dev(10, product="Digilent Adept USB Device")]
        assert arrow.find_arrow() == []                  # other FTDI devices ignored
    finally:
        usb.core.find, arrow._find_d2xx = real_find, real_d2xx
        arrow._seen.clear()


def test_read_budget_per_adapter_kind():
    """--read-budget KIND=N sets one adapter kind; a plain N sets every kind, capped at
    each kind's maximum; unset kinds keep their own default."""
    import argparse
    from ajiserver.__main__ import READ_BUDGETS, budget_for, parse_budget

    def args(*vals):
        return argparse.Namespace(read_budget=[parse_budget(v) for v in vals] or None)

    defaults = {k: d for k, (d, _) in READ_BUDGETS.items()}
    assert {k: budget_for(args(), k) for k in READ_BUDGETS} == defaults
    a = args("usb-blaster=256", "ARROW-libusb=4096")
    assert budget_for(a, "usb-blaster") == 256 and budget_for(a, "arrow-libusb") == 4096
    assert budget_for(a, "usb-blaster2") == defaults["usb-blaster2"]
    a = args("1024")                                    # every kind, capped
    assert [budget_for(a, k) for k in ("usb-blaster", "usb-blaster2", "arrow-d2xx",
                                       "arrow-libusb")] == [320, 1024, 1024, 1024]
    a = args("10000", "usb-blaster2=512")               # a kind's own value wins
    assert budget_for(a, "usb-blaster2") == 512 and budget_for(a, "arrow-d2xx") == 10000
    for bad in ("usb-blaster=321", "arrow-libusb=8192", "nope=1", "0", "40000", "x"):
        try:
            parse_budget(bad)
            raise AssertionError(f"accepted {bad!r}")
        except argparse.ArgumentTypeError:
            pass


def test_blaster2_sim_needs_copy_tdo():
    """The simulated Blaster II really withholds TDO from a v1-style cable."""
    sim = make_sim_chain(SPEC)
    engine = JtagEngine(UsbBlasterCable(SimBlasterTransport(sim, blaster2=True)))
    engine.init()
    try:
        engine.shift_dr(0, 64, True)
    except TimeoutError:
        return
    raise AssertionError("read succeeded without 0x5F")


def test_single_unknown_irlen_deduced():
    ctrl, _ = make_ctrl("0x12345679:7,0x02d020dd")
    devs = ctrl.scan()
    assert [d.irlen for d in devs] == [7, 10]


def test_resync_after_transfer_dies_mid_shift_block():
    """A USB error can leave the CPLD inside a shift block.  The cleanup after
    the error must resync it, or the next commands are eaten as shift data
    (seen on hardware as "47 unexpected bytes" and a chain that won't scan)."""
    from ajiserver.cable.usb_blaster import READ, SHIFT
    ctrl, sim = make_ctrl("0x02b140dd")
    ctrl.scan()
    t = ctrl.e.cable.t
    t.write(bytes([SHIFT | READ | 63]) + bytes(16))   # header + 16 of 63 bytes arrived
    ctrl.e.cable._discard()                             # what a failed transfer does
    ctrl.recover()
    assert [d.idcode for d in ctrl.scan()] == [0x02B140DD]
    assert not t.rx and not t.sh_left


# --------------------------------------------------------------------------- server level
class ServerThread:
    """Server on a random port.  One simulated cable per spec (chain ids 1, 2, ...);
    self.ctrl / self.sim are the first one's."""

    def __init__(self, spec: str = SPEC, *more_specs: str, speculate: bool = False,
                 blaster2: bool = False, arrow: bool = False) -> None:
        self.ctrls, self.sims = [], []
        for sp in (spec, *more_specs):
            ctrl, sim = make_ctrl(sp, blaster2=blaster2, arrow=arrow)
            sim.devices[0].regs[USER1] = [64, 0]
            self.ctrls.append(ctrl)
            self.sims.append(sim)
        self.ctrl, self.sim = self.ctrls[0], self.sims[0]
        self.loop = asyncio.new_event_loop()
        ready = threading.Event()

        def run() -> None:
            asyncio.set_event_loop(self.loop)
            state = self.state = ServerState([HwChain(i + 1, c, port=f"SIM-{i}")
                                              for i, c in enumerate(self.ctrls)],
                                             speculate=speculate)

            async def start():
                async def on(r, w):
                    await Session(state, r, w).serve()
                self.srv = await asyncio.start_server(on, "127.0.0.1", 0)
                self.port = self.srv.sockets[0].getsockname()[1]
                ready.set()
            self.loop.run_until_complete(start())
            self.loop.run_forever()
            self.srv.close()
            tasks = asyncio.all_tasks(self.loop)
            for t in tasks:
                t.cancel()
            self.loop.run_until_complete(asyncio.gather(*tasks, return_exceptions=True))
            self.loop.close()

        self.t = threading.Thread(target=run, daemon=True)
        self.t.start()
        ready.wait(5)

    def call(self, coro_fn, *args):
        """Run a coroutine on the server's loop and wait for it."""
        return asyncio.run_coroutine_threadsafe(coro_fn(*args), self.loop).result(10)

    def stop(self) -> None:
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.t.join(5)


def test_protocol_end_to_end():
    st = ServerThread()
    try:
        c = AjiClient("127.0.0.1", st.port)
        assert c.server_version == 13 and "pyajiserver" in c.version_info
        hw = c.get_hardware()
        assert hw == [dict(chain_id=1, hw_name="USB-Blaster", port="SIM-0", chain_type=1,
                           device_name="", features=0x802)]

        # READ_CHAIN needs the chain lock for an autoscan
        try:
            c.read_chain(1)
            raise AssertionError("expected NOT_LOCKED")
        except AjiError as e:
            assert e.code == Err.NOT_LOCKED
        c.lock_chain(1)
        tag, n, devs = c.read_chain(1, scan=True)
        assert n == 2 and [d["idcode"] for d in devs] == [FPGA, HPS]
        assert c.read_chain(1, tag=tag)[2] == []          # unchanged -> no FIFO data

        # open FPGA tap, hand the chain lock over to it (aji_unlock_chain_lock)
        claims = [(0x0000, 0, 0x006), (0x0000, 0, USER1)]
        oid = c.open_device(1, 0, claims)
        assert oid >= 0x1000
        c.unlock_lock(1, oid)

        assert c.access_ir(oid, 0x006) == 0b01
        assert c.access_dr(oid, 32, None, True) == FPGA

        # Packed batch, as AJI_PACK_AUTO/MANUAL would send it: IR + write + read
        val = 0x0123456789ABCDEF
        rs = c.transact([c.ir_cmd(oid, USER1),
                         c.dr_cmd(oid, 64, wlen=64, rlen=0),
                         c.dr_cmd(oid, 64, wlen=0, rlen=64)],
                        fifo0=val.to_bytes(8, "little"))
        assert len(rs) == 3
        assert int.from_bytes(c.fifo_take(8), "little") == val

        # Batched DR (batch=3): three 16-bit scans, data packed per scan
        words = [0x1111, 0x2222, 0x3333]
        c.transact([c.dr_cmd(oid, 64, wlen=16, rlen=16, batch=3)],
                   fifo0=b"".join(x.to_bytes(2, "little") for x in words))
        out = c.fifo_take(6)
        # Each scan reads back what the previous one left.  The read-only scan
        # above used UNUSED_0, so it legitimately clocked zeros into USER1.
        got = [int.from_bytes(out[i:i + 2], "little") for i in (0, 2, 4)]
        assert got == [0, 0x1111, 0x2222], got

        # Error in a batch: later commands skipped, FIFO data still consumed,
        # CONTINUE packet answered with the error, then the link is still in sync.
        rs = c.transact([(Cmd.ACCESS_IR, [("i", 0xDEAD), ("i", 0), ("i", 0)]),
                         c.dr_cmd(oid, 64, wlen=64, rlen=0)],
                        fifo0=bytes(8), check=False)
        assert len(rs) == 1
        rs = c.transact([(Cmd.CONTINUE_COMMANDS, []), c.dr_cmd(oid, 64, wlen=64, rlen=0)],
                        fifo0=bytes(8), check=False)
        assert len(rs) == 1
        assert c.access_ir(oid, 0x006) == 0b01               # still in sync

        # ANY_SEQUENCE: from Update-IR, go to Shift-DR and read 32 bits (IDCODE)
        tms = 0b001 | (1 << 34)                              # Sel-DR, Cap, Shift..., Exit1 on last
        n = 35
        c.transact([(Cmd.ANY_SEQUENCE, [("i", oid), ("i", n), ("i", 1)])],
                   fifo0=bytes(5), fifo1=tms.to_bytes(5, "little"))
        tdo = int.from_bytes(c.fifo_take(5), "little")
        assert (tdo >> 3) & 0xFFFFFFFF == FPGA

        # second client is blocked while the first holds the lock
        c2 = AjiClient("127.0.0.1", st.port)
        try:
            c2.lock_chain(1, timeout=50)
            raise AssertionError("expected CHAIN_IN_USE")
        except AjiError as e:
            assert e.code == Err.CHAIN_IN_USE

        c.unlock_lock(oid, 1)
        c.close_device(oid)
        c.unlock_chain(1)
        c2.lock_chain(1, timeout=50)                         # now free
        c2.unlock_chain(1)
        c.s.close()
        c2.s.close()
    finally:
        st.stop()


def test_overlay_restored_between_clients():
    """AJI lock semantics: each open finds its IR *and* SLD-hub overlay (node
    select) as it left them, even when other clients switched nodes meanwhile.
    Mirrors OpenOCD + System Console + SignalTap sharing one hub."""
    st = ServerThread()
    user0, user1 = 0x00C, 0x00E
    st.sim.devices[0].hub_nodes = {}                     # FPGA (tap 0) has a hub
    st.sim.devices[0].regs[user1] = [32, 0]              # 32-bit overlay register
    hub_claims = [(0x0300, 0, user1), (0x0500, 0, user0)]
    try:
        a = AjiClient("127.0.0.1", st.port)
        b = AjiClient("127.0.0.1", st.port)
        cl = AjiClient("127.0.0.1", st.port)
        a.lock_chain(1)
        a.read_chain(1, scan=True)
        oa = a.open_device(1, 0, hub_claims)
        a.unlock_chain(1)
        b.lock_chain(1)
        ob = b.open_device(1, 0, hub_claims)
        b.unlock_chain(1)
        cl.lock_chain(1)
        oc = cl.transact([(Cmd.OPEN_ENTIRE_CHAIN, [("i", 1), ("i", 0), ("s", "raw")])])[0].int()
        cl.unlock_chain(1)

        def lock(c, o):
            c.transact([(Cmd.LOCK_DEVICE, [("i", o), ("i", 1000)])])

        def unlock(c, o):
            c.transact([(Cmd.UNLOCK_DEVICE, [("i", o)])])

        def select(c, o, node, value):                   # per-TAP open
            c.access_ir(o, user1)
            c.access_dr(o, 32, node, False)
            c.access_ir(o, user0)
            c.access_dr(o, 32, value, False)

        # whole chain: FPGA IR bits 0..9, HPS (irlen 4) bits 10..13 in BYPASS;
        # DR = FPGA register (32) + HPS bypass (1)
        def raw_ir(instr):
            v = instr | (0xF << 10)
            cl.transact([(Cmd.ACCESS_IR_FIFO, [("i", oc), ("i", 0), ("i", 14)])],
                        fifo0=v.to_bytes(2, "little"))

        def raw_dr(value=None):
            wlen = 33 if value is not None else 0
            cl.transact([cl.dr_cmd(oc, 33, wlen=wlen, rlen=33)],
                        fifo0=(value or 0).to_bytes(5, "little") if wlen else b"")
            return int.from_bytes(cl.fifo_take(5), "little") & 0xFFFFFFFF

        lock(a, oa); select(a, oa, 1, 0xAAAA); unlock(a, oa)
        lock(b, ob); select(b, ob, 2, 0xBBBB); unlock(b, ob)
        lock(cl, oc); raw_ir(user1); raw_dr(3); raw_ir(user0); raw_dr(0xCCCC); unlock(cl, oc)

        # each client reads USER0 again without touching IR or overlay
        lock(a, oa); assert a.access_dr(oa, 32, None, True) == 0xAAAA; unlock(a, oa)
        lock(cl, oc); assert raw_dr() == 0xCCCC; unlock(cl, oc)
        lock(b, ob); assert b.access_dr(ob, 32, None, True) == 0xBBBB; unlock(b, ob)
        # (read-only scans shift zeros in, so the nodes read above now hold 0)
        lock(b, ob); b.access_dr(ob, 32, 0x1234, False); unlock(b, ob)
        lock(a, oa); assert a.access_dr(oa, 32, None, True) == 0; unlock(a, oa)
        lock(b, ob); assert b.access_dr(ob, 32, None, True) == 0x1234; unlock(b, ob)
        for c in (a, b, cl):
            c.s.close()
    finally:
        st.stop()


def test_overlay_restored_across_opens_of_one_client():
    """OpenOCD's pattern: select the node with one (short-lived) open, then
    scan USER0 through a *different* open of the same connection.  Another
    client switching nodes in between must not redirect those scans: restore
    what this *client* left, not just what that particular open wrote."""
    st = ServerThread()
    user0, user1 = 0x00C, 0x00E
    st.sim.devices[0].hub_nodes = {}
    st.sim.devices[0].regs[user1] = [32, 0]
    hub = [(0x0300, 0, user1), (0x0500, 0, user0)]
    try:
        a = AjiClient("127.0.0.1", st.port)
        b = AjiClient("127.0.0.1", st.port)

        def opn(cli):
            cli.lock_chain(1)
            try:
                cli.read_chain(1, scan=True)
                return cli.open_device(1, 0, hub)
            finally:
                cli.unlock_chain(1)

        def lock(cli, o):
            cli.transact([(Cmd.LOCK_DEVICE, [("i", o), ("i", 1000)])])

        def unlock(cli, o):
            cli.transact([(Cmd.UNLOCK_DEVICE, [("i", o)])])

        sel, data = opn(a), opn(a)                  # client A: selector + data opens
        ob = opn(b)
        lock(a, sel)                                # A selects node 1 via 'sel'
        a.access_ir(sel, user1); a.access_dr(sel, 32, 1, False); a.access_ir(sel, user0)
        unlock(a, sel)
        a.close_device(sel)
        lock(a, data); a.access_dr(data, 32, 0xA1, False); unlock(a, data)
        lock(b, ob)                                 # client B switches to node 2
        b.access_ir(ob, user1); b.access_dr(ob, 32, 2, False); b.access_ir(ob, user0)
        b.access_dr(ob, 32, 0xB2, False)
        unlock(b, ob)
        lock(a, data)                               # A's data open: still node 1
        assert a.access_dr(data, 32, 0x11, True) == 0xA1
        unlock(a, data)
        assert st.sim.devices[0].hub_nodes[1][1] == 0x11
        assert st.sim.devices[0].hub_nodes[2][1] == 0xB2
        a.s.close(); b.s.close()
    finally:
        st.stop()


def test_claim_rules_unit():
    from ajiserver import claims as C
    excl, shared, weak_all = (0x0000, 0, 0x2), (0x0100, 0, 0x2), (0x0800, 0, 0xFFFFFFFFFFFFFFFF)
    # open time: exclusive vs any strong collides, shared+shared and weak never do
    assert C.open_conflict([excl], [shared]) == shared
    assert C.open_conflict([shared], [excl]) == excl
    assert C.open_conflict([shared], [shared]) is None
    assert C.open_conflict([weak_all], [excl]) is None
    assert C.open_conflict([excl], [weak_all]) is None
    assert C.open_conflict([(0x0001, 16, 0xA008)], [(0x0101, 32, 0xA008)]) is None  # lengths differ
    assert not C.validate([(0x0200, 0, 0xE)]) and C.validate([(0x0300, 0, 0xE)])
    # access time
    IR = C.RES_IR
    assert C.may_access([excl], [shared], IR, 2)                 # own strong claim
    assert C.may_access([weak_all], [shared], IR, 2)             # shared invites weak users
    assert not C.may_access([weak_all], [excl], IR, 2)           # exclusive blocks weak
    assert C.may_access([weak_all], [excl], IR, 3)               # other value is free
    assert C.may_access([], [shared], IR, 2)                     # unclaimed: shared is OK
    assert not C.may_access([], [excl], IR, 2)                   # unclaimed: exclusive blocks
    ov = (0x0001, 16, 0x5008)                                    # exclusive overlay value
    assert not C.may_access([(0x0801, 0, 0xFFFFFFFFFFFFFFFF)], [ov], C.RES_OVERLAY, 0x5008, 16)
    assert C.may_access([(0x0801, 0, 0xFFFFFFFFFFFFFFFF)], [ov], C.RES_OVERLAY, 0x5008, 12)
    assert C.may_access([(0x0801, 0, 0xFFFFFFFFFFFFFFFF)], [(0x0101, 16, 0x5001)],
                        C.RES_OVERLAY, 0x5001, 16)                # shared overlay: OK


def test_claims_between_clients():
    """Open-time (CHAINS_CLAIMED) and access-time (INSTRUCTION_CLAIMED) arbitration
    between connections, incl. Programmer-vs-debugger, weak claims, overlays and
    whole-chain raw access."""
    st = ServerThread()
    user0, user1 = 0x00C, 0x00E
    st.sim.devices[0].hub_nodes = {}
    st.sim.devices[0].regs[user1] = [32, 0]
    WEAK_ALL = 0xFFFFFFFFFFFFFFFF
    hub = [(0x0300, 0, user1), (0x0500, 0, user0)]
    try:
        clients = [AjiClient("127.0.0.1", st.port) for _ in range(4)]
        a, b, c, d = clients
        a.lock_chain(1); a.read_chain(1, scan=True); a.unlock_chain(1)

        def opn(cli, claims):
            cli.lock_chain(1)
            try:
                return cli.open_device(1, 0, claims)
            finally:
                cli.unlock_chain(1)

        def expect(code, fn, *args):
            try:
                fn(*args)
            except AjiError as e:
                assert e.code == code, (e, code)
                return
            raise AssertionError(f"expected {Err(code).name}")

        def lock(cli, o):
            cli.transact([(Cmd.LOCK_DEVICE, [("i", o), ("i", 1000)])])

        def unlock(cli, o):
            cli.transact([(Cmd.UNLOCK_DEVICE, [("i", o)])])

        # --- Programmer (exclusive config IR) vs debugger (shared) ---------------
        prog = opn(a, [(0x0000, 0, 0x002), (0x0000, 0, 0x006)])
        expect(Err.CHAINS_CLAIMED, opn, b, [(0x0100, 0, 0x002)] + hub)
        prog2 = opn(a, [(0x0000, 0, 0x002)])          # same client: no conflict
        weak = opn(b, [(0x0800, 0, WEAK_ALL)] + hub)  # weak never collides at open
        a.close_device(prog)
        a.close_device(prog2)
        prog_keep = opn(a, [(0x0000, 0, 0x002)])      # still blocks the debugger
        # refusal carries blocker info: n, (app name, ip_ver<<16 | len, address)
        b.lock_chain(1)
        rs = b.transact([(Cmd.OPEN_DEVICE, [("i", 1), ("i", 0), ("i", 1), ("i", 0x0100),
                                            ("i", 0), ("l", 0x002), ("s", "dbg")])], check=False)
        b.unlock_chain(1)
        blk = rs[0]
        assert blk.int() == 1 and blk.string() == "aji_client"
        assert blk.int() == (4 << 16) | 4 and blk.raw(4) == bytes([127, 0, 0, 1])
        a.close_device(prog_keep)
        dbg = opn(b, [(0x0100, 0, 0x002)] + hub)       # now the debugger gets in
        expect(Err.CHAINS_CLAIMED, opn, a, [(0x0000, 0, 0x002)])   # and blocks Programmer
        expect(Err.INVALID_PARAMETER, opn, c, [(0x0200, 0, user1)])  # exclusive overlay IR

        # --- IR access: weak/unclaimed are blocked only by exclusive claims -------
        sh5 = opn(c, [(0x0100, 0, 0x005), (0x0000, 0, 0x009)])
        lock(b, weak)
        b.access_ir(weak, 0x005)                                    # weak vs shared: OK
        expect(Err.INSTRUCTION_CLAIMED, b.access_ir, weak, 0x009)   # weak vs exclusive
        b.access_ir(weak, 0x007)                                    # unclaimed by others
        unlock(b, weak)
        d.lock_chain(1)
        whole = d.transact([(Cmd.OPEN_ENTIRE_CHAIN, [("i", 1), ("i", 0), ("s", "raw")])])[0].int()
        d.unlock_chain(1)
        lock(d, whole)

        def raw_ir(instr):        # FPGA bits 0..9, HPS (irlen 4) in BYPASS
            d.transact([(Cmd.ACCESS_IR_FIFO, [("i", whole), ("i", 0), ("i", 14)])],
                       fifo0=(instr | (0xF << 10)).to_bytes(2, "little"))
        raw_ir(0x005)                                               # shared: allowed
        expect(Err.INSTRUCTION_CLAIMED, raw_ir, 0x009)              # exclusive: refused
        unlock(d, whole)

        # --- overlay values --------------------------------------------------------
        own_node = opn(c, [(0x0001, 32, 5)] + hub)                  # exclusive node 5
        lock(b, weak)
        b.access_ir(weak, user1)
        expect(Err.INSTRUCTION_CLAIMED, b.access_dr, weak, 32, 5, False)
        b.access_dr(weak, 32, 7, False)                             # node 7 is free
        b.access_ir(weak, user0)
        b.access_dr(weak, 32, 0x77, False)
        unlock(b, weak)
        opn(d, [(0x0001, 32, 7)] + hub)                             # now someone claims 7
        lock(b, weak)
        expect(Err.INSTRUCTION_CLAIMED, b.access_dr, weak, 32, 0x78, False)  # overlaid
        unlock(b, weak)
        lock(c, own_node)                                           # owner uses node 5
        c.access_ir(own_node, user1); c.access_dr(own_node, 32, 5, False)
        c.access_ir(own_node, user0); c.access_dr(own_node, 32, 0x55, False)
        unlock(c, own_node)
        assert st.sim.devices[0].hub_nodes[5][1] == 0x55
        assert st.sim.devices[0].hub_nodes[7][1] == 0x77
        del dbg, sh5
        for cli in clients:
            cli.s.close()
    finally:
        st.stop()


def test_impossible_fifo_length_does_not_hang():
    """Seen from quartus_stp after a refused overlay write: ACCESS_DR with
    length/write/read = 0xFFFFFFFF and no FIFO data.  Must fail at once and
    leave the session usable (it holds the chain lock)."""
    st = ServerThread()
    try:
        c = AjiClient("127.0.0.1", st.port, timeout=5)
        c.lock_chain(1)
        c.read_chain(1, scan=True)
        oid = c.open_device(1, 0, [(0, 0, 0x006)])
        c.unlock_lock(1, oid)
        bad = (Cmd.ACCESS_DR, [("i", oid), ("i", 0xFFFFFFFF), ("i", 0), ("i", 0),
                               ("i", 0xFFFFFFFF), ("i", 0), ("i", 0xFFFFFFFF), ("i", 1)])
        c.transact([bad], check=False)                  # error reply, not a hang (5 s timeout)
        assert c.access_ir(oid, 0x006) == 0b01           # still in sync
        assert c.access_dr(oid, 32, None, True) == FPGA
        c.s.close()
    finally:
        st.stop()


def test_two_cables_are_independent():
    """Two cables = two chains: listed by GET_HARDWARE, scanned separately, locked
    separately, and an open on one chain cannot touch the other."""
    other = 0x02B140DD                                       # 5CEA9, irlen 10
    st = ServerThread(SPEC, f"{other:#x}")
    try:
        a = AjiClient("127.0.0.1", st.port, timeout=5)
        b = AjiClient("127.0.0.1", st.port, timeout=5)
        hw = a.get_hardware()
        assert [(h["chain_id"], h["port"]) for h in hw] == [(1, "SIM-0"), (2, "SIM-1")]

        a.lock_chain(1)
        b.lock_chain(2, timeout=0)                           # chain 1's lock doesn't block 2
        assert [d["idcode"] for d in a.read_chain(1, scan=True)[2]] == [FPGA, HPS]
        assert [d["idcode"] for d in b.read_chain(2, scan=True)[2]] == [other]
        oa = a.open_device(1, 0, [(0, 0, USER1)])
        ob = b.open_device(2, 0, [(0, 0, USER1)])
        a.unlock_lock(1, oa)
        b.unlock_lock(2, ob)

        # Same TAP position and instruction on both chains, different data.
        a.access_ir(oa, USER1)
        b.access_ir(ob, USER1)
        a.access_dr(oa, 64, 0x1111, False)
        b.access_dr(ob, 64, 0x2222, False)
        assert st.sims[0].devices[0].regs[USER1][1] == 0x1111
        assert st.sims[1].devices[0].regs[USER1][1] == 0x2222
        assert a.access_dr(oa, 64, 0, True) == 0x1111
        assert b.access_dr(ob, 64, 0, True) == 0x2222

        # Exclusive claims are per chain: the same claim on the other chain is fine.
        a.unlock_lock(oa, 1)
        excl = a.open_device(1, 0, [(0, 0, 0x002)], app="pgm")
        b.unlock_lock(ob, 2)
        assert b.open_device(2, 0, [(0, 0, 0x002)], app="pgm")

        # Chain id and open id from different chains don't mix.
        try:
            a.unlock_lock(1, ob)
            raise AssertionError("another client's open accepted")
        except AjiError as e:
            assert e.code == Err.INVALID_OPEN_ID
        oa2 = a.open_device(1, 1, [(0, 0, 0b1110)])
        try:
            b.unlock_lock(2, oa2)
            raise AssertionError("open of another chain accepted")
        except AjiError as e:
            assert e.code == Err.INVALID_OPEN_ID
        a.close_device(excl)

        # A client holding both chains' locks; closing it frees both.
        a.unlock_chain(1)
        b.unlock_chain(2)
        c = AjiClient("127.0.0.1", st.port, timeout=5)
        c.lock_chain(1)
        c.lock_chain(2)
        try:
            a.lock_chain(2, timeout=0)
            raise AssertionError("chain 2 lock not held")
        except AjiError as e:
            assert e.code == Err.CHAIN_IN_USE
        c.s.close()
        a.lock_chain(1, timeout=2000)
        a.lock_chain(2, timeout=2000)
        a.s.close()
        b.s.close()
    finally:
        st.stop()


def test_two_cables_run_concurrently():
    """Long scans on two chains from two clients both finish and stay correct
    (each chain has its own worker thread)."""
    st = ServerThread(SPEC, SPEC)
    for sim in st.sims:
        sim.devices[0].regs[USER1] = [4000, 0]
    errors = []

    def worker(chain_id: int) -> None:
        try:
            c = AjiClient("127.0.0.1", st.port, timeout=20)
            c.lock_chain(chain_id)
            c.read_chain(chain_id, scan=True)
            oid = c.open_device(chain_id, 0, [(0, 0, USER1)])
            c.unlock_lock(chain_id, oid)
            c.access_ir(oid, USER1)
            prev = 0
            for _ in range(5):
                v = random.getrandbits(4000)
                c.access_dr(oid, 4000, v, False)
                got = c.access_dr(oid, 4000, prev, True)
                assert got == v, f"chain {chain_id}: data mismatch"
                prev = got
            c.s.close()
        except Exception as e:                       # noqa: BLE001
            errors.append(e)

    try:
        ts = [threading.Thread(target=worker, args=(i,)) for i in (1, 2)]
        for t in ts:
            t.start()
        for t in ts:
            t.join(60)
        assert not errors, errors
    finally:
        st.stop()


def test_autoscan_rescans_idle_chain():
    """READ_CHAIN with autoscan rescans (with Test-Logic-Reset) a chain no one has
    a device open on, so an FPGA reconfigured behind the server's back gets its
    SLD hub reset.  Tag stays if nothing changed; no rescan while devices are open."""
    st = ServerThread()
    try:
        a = AjiClient("127.0.0.1", st.port, timeout=5)
        b = AjiClient("127.0.0.1", st.port, timeout=5)
        a.lock_chain(1)
        tag, _, devs = a.read_chain(1)                      # autoscan=1, first scan
        assert [d["idcode"] for d in devs] == [FPGA, HPS]
        # Per-position DEFINE_DEVICE survives rescans.
        a.transact([(Cmd.DEFINE_DEVICE, [("i", 1), ("i", 1), ("i", HPS), ("i", 4), ("i", 0),
                                         ("i", 0), ("i", 0), ("s", "MyDAP")])])
        tag = a.read_chain(1, scan=True)[0]

        clocks = st.sim.clocks
        tag2, _, devs = a.read_chain(1)
        assert st.sim.clocks - clocks > 1000, "idle chain not rescanned"
        assert st.sim.state.name == "RUN_TEST_IDLE" and st.sim.devices[0].ir == 0x006
        assert tag2 == tag and devs[1]["name"] == "MyDAP"

        oid = a.open_device(1, 0, [(0, 0, USER1)])          # an open: hands off
        clocks = st.sim.clocks
        assert a.read_chain(1)[0] == tag
        assert st.sim.clocks == clocks
        a.close_device(oid)

        st.sim.devices[0].idcode = 0x02B140DD               # board swapped
        tag3, _, devs = a.read_chain(1)
        assert tag3 != tag and devs[0]["idcode"] == 0x02B140DD
        a.unlock_chain(1)

        # Another client's open also blocks the rescan.
        b.lock_chain(1)
        ob = b.open_device(1, 0, [(0, 0, USER1)])
        b.unlock_chain(1)
        a.lock_chain(1)
        clocks = st.sim.clocks
        a.read_chain(1)
        assert st.sim.clocks == clocks
        a.s.close()
        b.s.close()
    finally:
        st.stop()


def test_captured_parameters():
    """The Quartus GUI reads these GET_PARAMETER_BLOCK text parameters after a
    chain scan.  Format as Intel's jtagserver 25.1 sends them (captured from it
    with one 5CEA9: "(02B140DD) [32]", "(155) [10]", "(0) [1]", "(0) [1]")."""
    st = ServerThread()
    try:
        c = AjiClient("127.0.0.1", st.port, timeout=5)

        def get(name, vmax=3072):
            r = c.transact([(Cmd.GET_PARAMETER_BLOCK, [("i", 1), ("s", name), ("i", vmax),
                                                       ("i", 0)])])[0]
            return r.raw(r.int())

        c.lock_chain(1)
        assert get("CapturedDR") == b"()\0"               # never scanned
        c.read_chain(1)
        # pos 0 = FPGA (IR 10, captures ...01), pos 1 = HPS DAP (IR 4)
        assert get("CapturedDR") == f"({HPS:08X}{FPGA:08X}) [64]".encode() + b"\0"
        assert get("CapturedIR") == b"(0401) [14]\0"
        assert get("CapturedBypass") == b"(0) [2]\0"
        assert get("NormalBypass") == b"(0) [2]\0"
        assert get("CapturedDR", 4) == b"(4BA"             # honours valuemax
        try:
            get("Nope")
            raise AssertionError("unknown parameter accepted")
        except AjiError as e:
            assert e.code == Err.UNIMPLEMENTED
        c.s.close()
    finally:
        st.stop()


def test_device_table():
    """--device-table names (as the vendor's server reports them) override the
    built-in ones, also for other silicon revisions of the same part."""
    from ajiserver import devices
    try:
        assert devices.load_device_table(str(ROOT / "examples" / "device_table.tsv")) == 1
        ctrl, _ = make_ctrl("0x02b140dd,0x12b140dd")       # same part, two revisions
        devs = ctrl.scan()
        assert [(d.name, d.irlen, d.features) for d in devs] == [("5CE(BA9|FA9)", 10, 4)] * 2
        ctrl, _ = make_ctrl(SPEC)                          # not in the table: built-in names
        assert ctrl.scan()[0].name.startswith("5CSEA6")
    finally:
        devices.DEVICE_TABLE.clear()
        devices.DEVICE_TABLE_BY_PART.clear()


def test_progress_notifications():
    """PROGRESS (mux 1) reports the bits of user data written since the open's
    lock; Quartus shows it as the percentage of a configuration."""
    import ajiserver.server as srv
    from ajiserver.protocol import Reader
    old = srv.PROGRESS_INTERVAL_S
    srv.PROGRESS_INTERVAL_S = 0                       # every command, for the test
    st = ServerThread()
    try:
        c = AjiClient("127.0.0.1", st.port, timeout=5)

        def progress():
            out = []
            for data in c.notifications:
                rd = Reader(data)
                assert rd.next_block() == Cmd.PROGRESS
                out.append(Reader(data[rd.pos:rd.blockend], single_block=True).int())
            c.notifications.clear()
            return out

        c.lock_chain(1)
        c.read_chain(1)
        oid = c.open_device(1, 0, [(0, 0, USER1)])
        c.unlock_lock(1, oid)
        c.access_ir(oid, USER1)
        for _ in range(3):
            c.access_dr(oid, 64, 0x1234, False)
        c.access_dr(oid, 64, None, True)              # read only: no user data written
        c.transact([AjiClient.dr_cmd(oid, 64, 64, 0, batch=4)], fifo0=bytes(32))
        assert progress() == [64, 128, 192, 448]
        c.unlock_lock(oid, 1)                         # a new lock starts from zero
        c.unlock_lock(1, oid)
        c.access_dr(oid, 64, 1, False)
        assert progress() == [64]
        c.s.close()
    finally:
        srv.PROGRESS_INTERVAL_S = old
        st.stop()


def _dr_multiple(c, items, data: bytes, check=True):
    """items = (open_id, length, woff, wlen, roff, rlen); data = all write data."""
    fields = [("i", len(items)), ("i", 0)]
    for it in items:
        fields += [("i", v) for v in it]
    return c.transact([(Cmd.ACCESS_DR_MULTIPLE, fields)], fifo0=data, check=check)


def test_streamed_dr_multiple():
    """A long ACCESS_DR_MULTIPLE write (a configuration) is shifted while it
    arrives, with PROGRESS on the way; the other items' bits go before/after it
    in chain order; a client that dies mid-stream leaves a usable chain."""
    import ajiserver.server as srv
    saved = (srv.STREAM_MIN_BYTES, srv.STREAM_CHUNK_BYTES, srv.PROGRESS_INTERVAL_S,
             srv.STREAM_WINDOW_BYTES)
    srv.STREAM_MIN_BYTES, srv.STREAM_CHUNK_BYTES, srv.PROGRESS_INTERVAL_S = 64, 32, 0
    srv.STREAM_WINDOW_BYTES = 40                     # backpressure on every few packets
    st = ServerThread()
    fpga, hps = st.sim.devices
    CFG = 0x002                                      # a plain (non-overlay) instruction
    fpga.regs[CFG] = [3000, 0]                       # the "configuration" register
    hps.regs[0b1000] = [12, 0]                       # a small register on the other TAP
    try:
        c = AjiClient("127.0.0.1", st.port, timeout=5)
        c.lock_chain(1)
        c.read_chain(1)
        of = c.open_device(1, 0, [(0, 0, CFG)])
        oh = c.open_device(1, 1, [(0, 0, 0b1000)])
        c.unlock_lock(1, of)
        c.access_ir(of, CFG)
        c.unlock_lock(of, oh)
        c.access_ir(oh, 0b1000)
        c.notifications.clear()

        big = random.getrandbits(2990)               # bits 5..2994 of the 3000-bit DR
        nb = (2990 + 7) // 8
        # items in FIFO order: small HPS item first, big FPGA item last (streamed);
        # in chain order the FPGA (pos 0) comes first, so the HPS bits follow it.
        _dr_multiple(c, [(oh, 12, 0, 12, 0, 0), (of, 3000, 5, 2990, 0, 0)],
                     (0xABC).to_bytes(2, "little") + big.to_bytes(nb, "little"))
        assert fpga.regs[CFG][1] == big << 5
        assert hps.regs[0b1000][1] == 0xABC
        assert len(c.notifications) >= 3            # several chunks reported
        c.notifications.clear()

        # Reverse: the small item is on the TAP shifted first.
        big2 = random.getrandbits(3000)
        _dr_multiple(c, [(of, 3000, 0, 12, 0, 0), (oh, 12, 0, 12, 0, 0)], bytes(2) + bytes(2))
        hps.regs[0b1000] = [3000, 0]                 # make the HPS item the long one
        _dr_multiple(c, [(of, 3000, 0, 3000, 0, 0), (oh, 3000, 0, 3000, 0, 0)],
                     big2.to_bytes(375, "little") + big.to_bytes(375, "little"))
        assert fpga.regs[CFG][1] == big2 and hps.regs[0b1000][1] == big

        # Die half way through a streamed write: the chain must recover.
        fields = [("i", 1), ("i", 0), ("i", of), ("i", 3000), ("i", 0), ("i", 3000),
                  ("i", 0), ("i", 0)]
        w = __import__("ajiserver.protocol", fromlist=["Writer"]).Writer()
        w.begin_block(Cmd.ACCESS_DR_MULTIPLE)
        for _, v in fields:
            w.int(v)
        c._send(0, w.getvalue())
        c._send(4, bytes(100))                       # 100 of 375 bytes, then gone
        c.s.close()
        d = AjiClient("127.0.0.1", st.port, timeout=5)
        d.lock_chain(1, 3000)
        assert [x["idcode"] for x in d.read_chain(1, scan=True)[2]] == [FPGA, HPS]
        d.s.close()
    finally:
        (srv.STREAM_MIN_BYTES, srv.STREAM_CHUNK_BYTES, srv.PROGRESS_INTERVAL_S,
         srv.STREAM_WINDOW_BYTES) = saved
        st.stop()


def _examine_like(speculate: bool, addrs: list[int]):
    """Whole-chain 65-bit write+read scans (64-bit FPGA register + HPS BYPASS) whose
    data is 0xC0 plus an MSB-first address, as Quartus reads a flash.  The register
    returns what the previous scan wrote, so a scan run early or twice shows."""
    st = ServerThread(speculate=speculate)
    CFG = 0x002
    st.sim.devices[0].regs[CFG] = [64, 0]
    try:
        c = AjiClient("127.0.0.1", st.port, timeout=5)
        c.lock_chain(1)
        c.read_chain(1)
        oid = c.transact([(Cmd.OPEN_ENTIRE_CHAIN, [("i", 1), ("i", 0), ("s", "t")])])[0].int()
        c.unlock_lock(1, oid)
        c.transact([(Cmd.ACCESS_IR_FIFO, [("i", oid), ("i", 0), ("i", 14)])],
                   fifo0=(CFG | 0xF << 10).to_bytes(2, "little"))
        outs = []
        for a in addrs:
            tdi = int(format(a, "024b")[::-1], 2) << 8 | 0xC0   # address, MSB first
            outs.append(c.access_dr(oid, 65, tdi, True))
        c.s.close()
        return outs, st.state.spec_hits, st.state.spec_misses
    finally:
        st.stop()


def test_speculative_reads():
    addrs = [i * 256 for i in range(20)]
    plain, _, _ = _examine_like(False, addrs)
    spec, hits, misses = _examine_like(True, addrs)
    assert spec == plain                     # same replies, scans in the same order
    assert hits == len(addrs) - 3 and misses == 0
    # A break in the pattern: one miss (the guessed scan has run on the hardware).
    _, hits, misses = _examine_like(True, addrs[:10] + [0x4000])
    assert misses == 1 and hits == 10 - 3


class FakeCable:
    def __init__(self, location: str, address: int, spec: str = SPEC) -> None:
        self.location, self.address, self.spec = location, address, spec
        self.closed = False

    def __str__(self) -> str:
        return f"sim cable at {self.location}"


def hotplug_server():
    """Server with no static chains and a CableManager over a fake cable list."""
    from ajiserver.hotplug import CableManager
    st = ServerThread()
    st.call(_drop_all_chains, st.state)
    attached: list[FakeCable] = []

    def opener(info: FakeCable):
        ctrl, sim = make_ctrl(info.spec)
        orig = ctrl.e.close
        def close():
            info.closed = True
            orig()
        ctrl.e.close = close
        info.sim = sim
        return ctrl.e

    mgr = CableManager(st.state, lambda: list(attached), opener, prefix="SIM")
    return st, mgr, attached


async def _drop_all_chains(state):
    for c in list(state.chains.values()):
        await state.remove_chain(c)


def _hw(c):
    return [(h["chain_id"], h["port"]) for h in c.get_hardware()]


def test_hotplug_add_remove_and_stable_ids():
    st, mgr, attached = hotplug_server()
    try:
        c = AjiClient("127.0.0.1", st.port, timeout=5)
        assert _hw(c) == []
        a, b = FakeCable("1-1", 5), FakeCable("1-2", 6, f"{0x02B140DD:#x}")
        attached += [a, b]
        st.call(mgr.sync)
        assert _hw(c) == [(1, "SIM-0"), (2, "SIM-1")]

        c.lock_chain(2)
        assert [d["idcode"] for d in c.read_chain(2, scan=True)[2]] == [0x02B140DD]
        oid = c.open_device(2, 0, [(0, 0, USER1)])
        c.unlock_lock(2, oid)
        c.access_ir(oid, USER1)

        attached.remove(b)                               # unplug while locked and open
        st.call(mgr.sync)
        assert b.closed and _hw(c) == [(1, "SIM-0")]
        for cmd, code in ((lambda: c.access_ir(oid, USER1), Err.INVALID_OPEN_ID),
                          (lambda: c.lock_chain(2), Err.INVALID_CHAIN_ID)):
            try:
                cmd()
                raise AssertionError("command on removed cable accepted")
            except AjiError as e:
                assert e.code == code, e

        # A cable in a new socket gets a new id (never a stale one) and the free name.
        d = FakeCable("1-3", 7)
        attached.append(d)
        st.call(mgr.sync)
        assert _hw(c) == [(1, "SIM-0"), (3, "SIM-1")]
        # The old cable back in its socket: its old id, and the next free name.
        b.address, b.closed = 8, False
        attached.append(b)
        st.call(mgr.sync)
        assert _hw(c) == [(1, "SIM-0"), (2, "SIM-2"), (3, "SIM-1")]
        c.lock_chain(2)
        assert [d["idcode"] for d in c.read_chain(2, scan=True)[2]] == [0x02B140DD]
        c.unlock_chain(2)

        # Replugged between two polls: same socket, new address -> reopened.
        first = a.sim
        a.address = 9
        st.call(mgr.sync)
        assert a.sim is not first and _hw(c) == [(1, "SIM-0"), (2, "SIM-2"), (3, "SIM-1")]
        c.s.close()
    finally:
        st.stop()


def test_hotplug_unplug_wakes_lock_waiters():
    st, mgr, attached = hotplug_server()
    try:
        cab = FakeCable("1-1", 5)
        attached.append(cab)
        st.call(mgr.sync)
        a = AjiClient("127.0.0.1", st.port, timeout=5)
        b = AjiClient("127.0.0.1", st.port, timeout=5)
        a.lock_chain(1)
        result = []

        def waiter():
            try:
                b.lock_chain(1, timeout=0x7FFFFFFF)           # waits forever for a
                result.append("locked")
            except AjiError as e:
                result.append(e.code)

        t = threading.Thread(target=waiter)
        t.start()
        t.join(0.3)
        assert t.is_alive()
        attached.clear()
        st.call(mgr.sync)
        t.join(5)
        assert result == [Err.BAD_HARDWARE]
        try:
            a.unlock_chain(1)
            raise AssertionError("unlock of a removed chain accepted")
        except AjiError as e:
            assert e.code == Err.INVALID_CHAIN_ID
        assert _hw(a) == []                  # session still fine
        a.s.close(); b.s.close()
    finally:
        st.stop()


def test_hotplug_failed_open_is_retried():
    st, mgr, attached = hotplug_server()
    try:
        tries = []
        real = mgr.opener

        def flaky(info):
            tries.append(info.location)
            if len(tries) == 1:
                raise RuntimeError("not ready")
            return real(info)

        mgr.opener = flaky
        attached.append(FakeCable("1-1", 5))
        st.call(mgr.sync)
        assert st.state.chains == {}
        st.call(mgr.sync)
        assert [c.port for c in st.state.chains.values()] == ["SIM-0"]
    finally:
        st.stop()


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok ", name)
