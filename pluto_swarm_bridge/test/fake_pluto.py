import socket
import struct
import sys
import threading
import time

RAW_IMU, RC, ATTITUDE, ALTITUDE, ANALOG = 102, 105, 108, 109, 110
SET_RAW_RC, SET_COMMAND, SET_ACC_TRIM = 200, 217, 239


def response(cmd, payload):
    chk = len(payload) ^ cmd
    for b in payload:
        chk ^= b
    return b"$M>" + bytes([len(payload), cmd]) + payload + bytes([chk])


class FakePluto:
    def __init__(self, port=0, roll=-12.5, pitch=3.0, heading=270, alt_cm=150,
                 acc=(0, 0, 512), gyro=(10, -20, -164), verbose=False):
        self.verbose = verbose
        self.roll, self.pitch, self.heading, self.alt_cm = roll, pitch, heading, alt_cm
        self.acc, self.gyro = acc, gyro
        self.lock = threading.Lock()
        self.rc = []
        self.commands = []
        self.trims = []
        self.connections = 0
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(4)
        self.srv.settimeout(0.2)
        self.port = self.srv.getsockname()[1]
        self._stop = threading.Event()
        self._last_rc = [1500, 1500, 1000, 1500, 1000, 1000, 1500, 1000]
        threading.Thread(target=self._accept, daemon=True).start()

    def close(self):
        self._stop.set()
        self.srv.close()

    def _reply(self, cmd):
        if cmd == ATTITUDE:
            return response(cmd, struct.pack("<hhh", int(self.roll * 10), int(self.pitch * 10),
                                             int(self.heading)))
        if cmd == ALTITUDE:
            return response(cmd, struct.pack("<ih", int(self.alt_cm), -5))
        if cmd == RAW_IMU:
            return response(cmd, struct.pack("<9h", *self.acc, *self.gyro, 0, 0, 0))
        if cmd == ANALOG:
            return response(cmd, struct.pack("<HHHHBB", 37, 0, 0, 0, 80, 0))
        if cmd == RC:
            return response(cmd, struct.pack("<8H", *self._last_rc))
        return b""

    def _accept(self):
        while not self._stop.is_set():
            try:
                c, _ = self.srv.accept()
            except OSError:
                continue
            self.connections += 1
            threading.Thread(target=self._serve, args=(c,), daemon=True).start()

    def _serve(self, c):
        buf = bytearray()
        c.settimeout(0.2)
        while not self._stop.is_set():
            try:
                data = c.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            buf += data
            out = b""
            while True:
                i = buf.find(b"$M<")
                if i < 0:
                    del buf[:max(0, len(buf) - 2)]
                    break
                del buf[:i]
                if len(buf) < 6 or len(buf) < 6 + buf[3]:
                    break
                n, cmd = buf[3], buf[4]
                p = bytes(buf[5:5 + n])
                chk = n ^ cmd
                for b in p:
                    chk ^= b
                ok = chk == buf[5 + n]
                del buf[:6 + n]
                if not ok:
                    continue
                now = time.monotonic()
                with self.lock:
                    if cmd == SET_RAW_RC and n == 16:
                        self._last_rc = list(struct.unpack("<8H", p))
                        self.rc.append((now, self._last_rc))
                    elif cmd == SET_COMMAND and n == 2:
                        self.commands.append((now, struct.unpack("<H", p)[0]))
                        if self.verbose:
                            print(f"[fake :{self.port}] MSP_SET_COMMAND {self.commands[-1][1]}",
                                  flush=True)
                    elif cmd == SET_ACC_TRIM and n == 4:
                        self.trims.append((now, struct.unpack("<hh", p)))
                out += self._reply(cmd)
            if out:
                try:
                    c.sendall(out)
                except OSError:
                    break
        c.close()

    def rc_frames_since(self, t):
        with self.lock:
            return [r for (ts, r) in self.rc if ts >= t]

    def commands_since(self, t):
        with self.lock:
            return [cmd for (ts, cmd) in self.commands if ts >= t]


def closed_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


if __name__ == "__main__":
    fakes = [FakePluto(int(p), verbose=True) for p in (sys.argv[1:] or ["2323"])]
    print("fake Plutos on 127.0.0.1:" + ", ".join(str(f.port) for f in fakes), flush=True)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
