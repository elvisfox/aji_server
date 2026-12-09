"""Minimal AJI client reproducing libaji_client's wire format (for tests / probing).

Works against this server and, for comparison, against Quartus' jtagd/jtagserver.

    python tools/aji_client.py [host[:port]]
"""
from __future__ import annotations

import socket
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ajiserver.protocol import (MAX_PACKET, MUX_FIFO_BASE, SIGNATURE, Cmd, Err, Reader,  # noqa: E402
                                Writer, packet_header)


class AjiError(Exception):
    def __init__(self, cmd: str, code: int) -> None:
        name = Err(code).name if code in Err._value2member_map_ else str(code)
        super().__init__(f"{cmd}: {name}")
        self.code = code


def nb(bits: int) -> int:
    return (bits + 7) // 8


class AjiClient:
    def __init__(self, host: str = "127.0.0.1", port: int = 1309, timeout: float = 10) -> None:
        self.s = socket.create_connection((host, port), timeout=timeout)
        self.fifo_rx: dict[int, bytearray] = {}
        self.notifications: list[bytes] = []      # mux-1 packets (PROGRESS, OUTPUT)
        hello = Reader(self._recv_cmd(), single_block=True)
        assert hello.string() == SIGNATURE, "bad signature"
        self.server_version = hello.int()
        auth = hello.int()
        if auth != 0:
            raise RuntimeError("server wants MD5 auth (not implemented in this tool)")
        self.version = min(self.server_version, 13)
        rs = self.transact([(Cmd.USE_PROTOCOL_VERSION, [("i", self.version)]),
                            (Cmd.GET_VERSION_INFO, [])])
        self.server_flags = rs[0].int()
        self.version_info = rs[1].string()

    # ---------------------------------------------------------------- framing
    def _recv_exact(self, n: int) -> bytes:
        b = bytearray()
        while len(b) < n:
            chunk = self.s.recv(n - len(b))
            if not chunk:
                raise ConnectionError("server closed connection")
            b += chunk
        return bytes(b)

    def _recv_packet(self) -> tuple[int, bytes]:
        h = int.from_bytes(self._recv_exact(2), "big")
        return h >> 12, self._recv_exact((h & 0xFFF) + 1)

    def _recv_cmd(self) -> bytes:
        while True:
            mux, data = self._recv_packet()
            if mux == 0:
                return data
            self._other(mux, data)

    def _other(self, mux: int, data: bytes) -> None:
        if mux >= MUX_FIFO_BASE:
            self.fifo_rx.setdefault(mux - MUX_FIFO_BASE, bytearray()).extend(data)
        elif mux == 1:
            self.notifications.append(data)

    def _send(self, mux: int, data: bytes) -> None:
        for off in range(0, len(data), MAX_PACKET):
            chunk = data[off:off + MAX_PACKET]
            self.s.sendall(packet_header(mux, len(chunk)) + chunk)

    def fifo_take(self, n: int, index: int = 0) -> bytes:
        buf = self.fifo_rx.setdefault(index, bytearray())
        while len(buf) < n:
            self._other(*self._recv_packet())
        out = bytes(buf[:n])
        del buf[:n]
        return out

    def transact(self, cmds, fifo0: bytes = b"", fifo1: bytes = b"",
                 check: bool = True) -> list[Reader]:
        """Send one packet of commands (+ FIFO data), return one Reader per response."""
        w = Writer()
        for code, fields in cmds:
            w.begin_block(code)
            for kind, v in fields:
                getattr(w, {"i": "int", "l": "long", "s": "string", "r": "raw"}[kind])(v)
        self._send(0, w.getvalue())
        if fifo0:
            self._send(MUX_FIFO_BASE, fifo0)
        if fifo1:
            self._send(MUX_FIFO_BASE + 1, fifo1)
        data = self._recv_cmd()
        rd = Reader(data)
        out = []
        for code, _ in cmds:
            err = rd.next_block()
            if err is None:
                break
            if err and check:
                raise AjiError(Cmd(code).name, err)
            out.append(Reader(data[rd.pos:rd.blockend], single_block=True))
            if err:
                break
        return out

    # ---------------------------------------------------------------- API
    def get_hardware(self):
        r = self.transact([(Cmd.GET_HARDWARE, [("i", self.version)])])[0]
        n, flen = r.int(), r.int()
        fifo = Reader(self.fifo_take(flen), single_block=True)
        hw = []
        for _ in range(n):
            hw.append(dict(chain_id=fifo.int(), hw_name=fifo.string(), port=fifo.string(),
                           chain_type=fifo.int(), device_name=fifo.string(),
                           features=fifo.int()))
        return hw

    def lock_chain(self, chain_id: int, timeout: int = 1000) -> None:
        self.transact([(Cmd.LOCK_CHAIN, [("i", chain_id), ("i", timeout)])])

    def unlock_chain(self, chain_id: int) -> None:
        self.transact([(Cmd.UNLOCK_CHAIN, [("i", chain_id)])])

    def read_chain(self, chain_id: int, scan: bool = False, tag: int = 0):
        cmd = Cmd.SCAN_CHAIN if scan else Cmd.READ_CHAIN
        r = self.transact([(cmd, [("i", chain_id), ("i", tag), ("i", 1)])])[0]
        tag, n, flen = r.int(), r.int(), r.int()
        devs = []
        if flen:
            f = Reader(self.fifo_take(flen), single_block=True)
            for _ in range(n):
                idc, irlen, feats, _, _ = (f.int() for _ in range(5))
                devs.append(dict(idcode=idc, irlen=irlen, features=feats, name=f.string()))
        return tag, n, devs

    def open_device(self, chain_id: int, pos: int, claims=(), app: str = "aji_client") -> int:
        fields = [("i", chain_id), ("i", pos), ("i", len(claims))]
        for t, ln, v in claims:
            fields += [("i", t), ("i", ln), ("l", v)]
        fields.append(("s", app))
        return self.transact([(Cmd.OPEN_DEVICE, fields)])[0].int()

    def unlock_lock(self, a: int, b: int) -> None:
        self.transact([(Cmd.UNLOCK_LOCK_DEVICE, [("i", a), ("i", b)])])

    def close_device(self, open_id: int) -> None:
        self.transact([(Cmd.CLOSE_DEVICE, [("i", open_id)])])

    @staticmethod
    def ir_cmd(open_id: int, instr: int):
        return (Cmd.ACCESS_IR, [("i", open_id), ("i", instr), ("i", 1)])

    @staticmethod
    def dr_cmd(open_id: int, length: int, wlen: int, rlen: int, flags: int = 1, batch: int = 1):
        return (Cmd.ACCESS_DR, [("i", open_id), ("i", length), ("i", flags), ("i", 0),
                                ("i", wlen), ("i", 0), ("i", rlen), ("i", batch)])

    def access_ir(self, open_id: int, instr: int) -> int:
        return self.transact([self.ir_cmd(open_id, instr)])[0].int()

    def access_dr(self, open_id: int, length: int, write: int | None, read: bool) -> int | None:
        wlen = length if write is not None else 0
        self.transact([self.dr_cmd(open_id, length, wlen, length if read else 0)],
                      fifo0=write.to_bytes(nb(length), "little") if wlen else b"")
        return int.from_bytes(self.fifo_take(nb(length)), "little") if read else None


def main() -> None:
    target = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
    host, _, port = target.partition(":")
    c = AjiClient(host, int(port or 1309))
    print(f"server v{c.server_version}: {c.version_info!r}")
    for hw in c.get_hardware():
        print(f"{hw['chain_id']}) {hw['hw_name']} [{hw['port']}]")
        c.lock_chain(hw["chain_id"])
        try:
            _, _, devs = c.read_chain(hw["chain_id"], scan=True)
            for i, d in enumerate(devs):
                print(f"  {d['idcode']:08X}   {d['name'] or '?'}  (IR {d['irlen']}, "
                      f"feat 0x{d['features']:x})")
        finally:
            c.unlock_chain(hw["chain_id"])


if __name__ == "__main__":
    main()
