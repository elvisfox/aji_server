"""End-to-end tests against the simulated USB-Blaster.  Run: python -m pytest tests -q
(or just: python tests/test_sim.py)."""
from __future__ import annotations

import asyncio
import random
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from aji_client import AjiClient, AjiError  # noqa: E402

from ajiserver.cable.sim import SimBlasterTransport, make_sim_chain  # noqa: E402
from ajiserver.cable.usb_blaster import UsbBlasterCable  # noqa: E402
from ajiserver.chain import ChainController  # noqa: E402
from ajiserver.jtag.engine import JtagEngine  # noqa: E402
from ajiserver.protocol import Cmd, Err  # noqa: E402
from ajiserver.server import HwChain, ServerState, Session  # noqa: E402

FPGA = 0x02D020DD      # 5CSEA6, irlen 10
HPS = 0x4BA00477       # ARM DAP, irlen 4
SPEC = f"{FPGA:#x},{HPS:#x}:4"       # position 0 = FPGA (nearest TDO)
USER1 = 0x00E


def make_ctrl(spec: str = SPEC, budget: int = 256):
    sim = make_sim_chain(spec)
    engine = JtagEngine(UsbBlasterCable(SimBlasterTransport(sim), read_budget=budget))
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


def test_single_unknown_irlen_deduced():
    ctrl, _ = make_ctrl("0x12345679:7,0x02d020dd")
    devs = ctrl.scan()
    assert [d.irlen for d in devs] == [7, 10]


# --------------------------------------------------------------------------- server level
class ServerThread:
    def __init__(self, spec: str = SPEC) -> None:
        self.ctrl, self.sim = make_ctrl(spec)
        self.sim.devices[0].regs[USER1] = [64, 0]
        self.loop = asyncio.new_event_loop()
        ready = threading.Event()

        def run() -> None:
            asyncio.set_event_loop(self.loop)
            state = ServerState([HwChain(1, self.ctrl, port="SIM-0")])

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


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok ", name)
