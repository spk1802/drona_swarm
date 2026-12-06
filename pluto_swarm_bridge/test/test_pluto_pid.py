import socket
import struct
import threading

from pluto_swarm_bridge import pluto_pid as pp
from pluto_swarm_bridge.pluto_msp import MspParser

DEFAULT = [(40, 10, 30), (40, 10, 30), (150, 70, 50), (128, 0, 30), (80, 0, 0), (30, 2, 5),
           (25, 33, 83), (40, 10, 100), (40, 0, 0), (120, 45, 1), (60, 30, 5)]


def reply(cmd, payload):
    chk = len(payload) ^ cmd
    for b in payload:
        chk ^= b
    return b'$M>' + bytes([len(payload), cmd]) + bytes(payload) + bytes([chk & 0xFF])


class FakeFC:

    def __init__(self, armed=False, table=None, corrupt=False):
        self.table = [tuple(x) for x in (table or DEFAULT)]
        self.armed, self.corrupt = armed, corrupt
        self.sets, self.cmds = 0, []
        self.srv = socket.socket()
        self.srv.bind(('127.0.0.1', 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        c, _ = self.srv.accept()
        p = MspRequestParser()
        with c:
            while True:
                data = c.recv(4096)
                if not data:
                    return
                for cmd, payload in p.feed(data):
                    self.cmds.append(cmd)
                    if cmd == pp.MSP_PID:
                        c.sendall(reply(cmd, pp.encode_pid(self.table)))
                    elif cmd == pp.MSP_STATUS:
                        c.sendall(reply(cmd, struct.pack('<HHHIB', 0, 0, 1, 1 if self.armed else 0, 0)))
                    elif cmd == pp.MSP_SET_PID:
                        self.sets += 1
                        t = pp.decode_pid(payload)
                        if self.corrupt:
                            t[0] = (1, 1, 1)
                        self.table = t


class MspRequestParser(MspParser):

    def feed(self, data):
        return super().feed(data.replace(b'$M<', b'$M>'))


def drone(fc):
    return {'name': 'fake', 'ip': '127.0.0.1', 'port': fc.port}


def test_encode_decode_and_only_level_p_changes():
    t = pp.with_level_p(DEFAULT, 55)
    assert pp.decode_pid(pp.encode_pid(t)) == t
    assert t[pp.PIDLEVEL] == (55, 10, 100)
    assert [x for i, x in enumerate(t) if i != pp.PIDLEVEL] == [x for i, x in enumerate(DEFAULT) if i != pp.PIDLEVEL]
    assert pp.decode_pid(b'\x00' * 32) is None


def test_read_only_never_writes():
    fc = FakeFC()
    assert pp.run_one(drone(fc))
    assert fc.sets == 0 and fc.table == DEFAULT


def test_sets_level_p_and_verifies():
    fc = FakeFC()
    assert pp.run_one(drone(fc), level_p=55)
    assert fc.sets == 1 and fc.table == pp.with_level_p(DEFAULT, 55)
    assert 250 not in fc.cmds


def test_refuses_when_armed_out_of_range_or_bad_readback():
    fc = FakeFC(armed=True)
    assert not pp.run_one(drone(fc), level_p=55) and fc.sets == 0
    fc = FakeFC()
    assert not pp.run_one(drone(fc), level_p=150) and fc.sets == 0
    fc = FakeFC(corrupt=True)
    assert not pp.run_one(drone(fc), level_p=55)


def test_needs_ip_or_only():
    import pytest
    with pytest.raises(SystemExit):
        pp.main([])
