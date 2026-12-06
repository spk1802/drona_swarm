import socket
import struct
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Float64MultiArray

from magis_ros_controller.pluto_msp_bridge import MSP_ANALOG, MSP_SET_RAW_RC, PlutoMSPBridge


def _reply(cmd, payload):
    crc = len(payload) ^ cmd
    for b in payload:
        crc ^= b
    return b'$M>' + bytes([len(payload), cmd]) + payload + bytes([crc])


class FakeFC:

    def __init__(self):
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(('127.0.0.1', 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.counts, self.order = {}, []
        self.running = True
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        conn, _ = self.srv.accept()
        conn.settimeout(0.2)
        buf = bytearray()
        while self.running:
            try:
                data = conn.recv(1024)
            except socket.timeout:
                continue
            if not data:
                break
            buf += data
            while True:
                i = buf.find(b'$M<')
                if i < 0 or len(buf) < i + 6:
                    break
                n, cmd = buf[i + 3], buf[i + 4]
                if len(buf) < i + 6 + n:
                    break
                del buf[:i + 6 + n]
                self.counts[cmd] = self.counts.get(cmd, 0) + 1
                self.order.append(cmd)
                if cmd == MSP_ANALOG:
                    conn.sendall(_reply(MSP_ANALOG, struct.pack('<HHHHBB', 3912, 4150, 123, 412, 74, 0)))
        conn.close()


@pytest.fixture
def setup():
    fc = FakeFC()
    rclpy.init(args=['--ros-args', '-p', f'port:={fc.port}', '-p', 'host:=127.0.0.1', '-p', "auth_key_file:=''", '-p', 'drone_ns:=pluto_9',
                     '--log-level', 'error'])
    node = PlutoMSPBridge()
    yield fc, node
    node.running = False
    fc.running = False
    node.destroy_node()
    rclpy.shutdown()


def test_analog_request_rate_and_battery_topic(setup):
    fc, node = setup
    got = {'battery': None, 'stats': None}
    node.create_subscription(Float64MultiArray, '/pluto_9/battery', lambda m: got.__setitem__('battery', list(m.data)), 10)
    node.create_subscription(Float64MultiArray, '/pluto_9/msp_stats', lambda m: got.__setitem__('stats', list(m.data)), 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    t0 = time.time()
    while time.time() - t0 < 2.5:
        ex.spin_once(timeout_sec=0.05)
    rc, analog = fc.counts.get(MSP_SET_RAW_RC, 0), fc.counts.get(MSP_ANALOG, 0)
    assert rc >= 40
    assert 3 <= analog <= 7 and abs(rc / analog - 12) <= 2
    for i, c in enumerate(fc.order):
        if c == MSP_ANALOG:
            assert fc.order[i - 4:i] == [MSP_SET_RAW_RC, 108, 109, 102]
    assert got['battery'] == [3.912, 4.15, 123.0, 412.0, 74.0, 0.0]
    assert got['stats'] is not None and got['stats'][4] == 3.912
