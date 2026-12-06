import select
import socket
import struct
import threading
import time

from pluto_swarm_bridge import msp_auth

MSP_RAW_IMU = 102
MSP_RC = 105
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109
MSP_ANALOG = 110
MSP_SET_RAW_RC = 200
MSP_SET_COMMAND = 217
MSP_SET_ACC_TRIM = 239

CMD_TAKEOFF, CMD_LAND, CMD_FLIP = 1, 2, 3
ARM_THRESHOLD = 1300
RC_MIN, RC_MAX = 900, 2100


def clamp_rc(v):
    return int(max(RC_MIN, min(RC_MAX, int(v))))


def msp_frame(cmd, payload=b""):
    payload = bytes(payload)
    chk = len(payload) ^ cmd
    for b in payload:
        chk ^= b
    return b"$M<" + bytes([len(payload), cmd]) + payload + bytes([chk & 0xFF])


def u16s(*vals):
    return struct.pack(f"<{len(vals)}H", *[int(v) & 0xFFFF for v in vals])


class MspParser:

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b"$M")
            if i < 0:
                del self.buf[:-1 if self.buf.endswith(b"$") else len(self.buf)]
                return out
            del self.buf[:i]
            if len(self.buf) < 5:
                return out
            if self.buf[2] not in (ord(">"), ord("!")):
                del self.buf[:2]
                continue
            size, cmd = self.buf[3], self.buf[4]
            if len(self.buf) < 6 + size:
                return out
            payload = bytes(self.buf[5:5 + size])
            chk = size ^ cmd
            for b in payload:
                chk ^= b
            ok = (chk & 0xFF) == self.buf[5 + size] and self.buf[2] == ord(">")
            del self.buf[:6 + size]
            if ok:
                out.append((cmd, payload))


def decode(cmd, p):
    try:
        if cmd == MSP_ATTITUDE and len(p) >= 6:
            r, pt, h = struct.unpack_from("<hhh", p)
            return {"roll_deg": r / 10.0, "pitch_deg": pt / 10.0, "heading_deg": float(h)}
        if cmd == MSP_ALTITUDE and len(p) >= 6:
            alt, vario = struct.unpack_from("<ih", p)
            return {"alt_cm": alt, "vario_cms": vario}
        if cmd == MSP_RAW_IMU and len(p) >= 12:
            v = struct.unpack_from("<6h", p)
            return {"acc": v[0:3], "gyro": v[3:6]}
        if cmd == MSP_ANALOG and len(p) >= 10:
            vbat, ma, mah_drawn, mah_rem, soc, warn = struct.unpack_from("<HHHHBB", p)
            return {"vbat_raw": vbat, "current_raw": ma, "mah_drawn": mah_drawn,
                    "mah_remain": mah_rem, "soc": soc, "batt_warn": warn}
        if cmd == MSP_RC and len(p) >= 16:
            return {"rc_echo": list(struct.unpack_from("<8H", p))}
    except struct.error:
        pass
    return {}


class PlutoLink:

    def __init__(self, name, ip, port=23, rate_hz=25.0, rc_timeout=0.5,
                 aux=(1000, 1000, 1500), trims=(0, 0), on_msp=None,
                 slow_polls=(MSP_ANALOG,), slow_every=25, log=print, connect_timeout=2.0,
                 key_file=msp_auth.DEFAULT_KEY_FILE, reply_timeout=3.0):
        self.name, self.ip, self.port = name, ip, int(port)
        self.period = 1.0 / float(rate_hz)
        self.rc_timeout = float(rc_timeout)
        self.aux = tuple(clamp_rc(a) for a in aux)
        self.trim_pitch, self.trim_roll = int(trims[0]), int(trims[1])
        self.on_msp = on_msp
        self.slow_polls, self.slow_every = list(slow_polls), max(1, int(slow_every))
        self.log = log
        self.connect_timeout = connect_timeout
        self.auth_key = msp_auth.key_from_path(key_file)
        self.reply_timeout = float(reply_timeout)
        self._boot_nonce = None
        self._arm_latched_off = False
        self._last_rx = 0.0
        self._lock = threading.Lock()
        self._rc = {"roll": 1500, "pitch": 1500, "throttle": 1000, "yaw": 1500, "aux4": 1000}
        self._pending = []
        self._last_rc_time = None
        self._killed = False
        self._sock = None
        self.connected = False
        self.telemetry, self.telemetry_stamp = {}, 0.0
        self._stop = threading.Event()
        self._land_on_stop = True
        self._thread = threading.Thread(target=self._run, name=f"pluto-{name}", daemon=True)

    def start(self):
        self._thread.start()

    def stop(self, land=True, timeout=3.0):
        self._land_on_stop = land
        self._stop.set()
        self._thread.join(timeout=timeout)

    def set_rc(self, roll=None, pitch=None, yaw=None, throttle=None, aux4=None):
        with self._lock:
            for k, v in (("roll", roll), ("pitch", pitch), ("yaw", yaw), ("throttle", throttle)):
                if v is not None:
                    self._rc[k] = clamp_rc(v)
            if aux4 is not None:
                a = clamp_rc(aux4)
                if a < ARM_THRESHOLD:
                    self._arm_latched_off = False
                self._rc["aux4"] = min(a, 1000) if ((self._killed or self._arm_latched_off) and a >= ARM_THRESHOLD) else a
            self._last_rc_time = time.monotonic()

    def send_command(self, cmd):
        cmd = int(cmd)
        if cmd == 0:
            return
        with self._lock:
            if self._killed and cmd != CMD_LAND:
                self.log(f"[{self.name}] killed: ignoring MSP_SET_COMMAND {cmd}")
                return
            self._pending.append(cmd)

    def kill(self):
        with self._lock:
            self._killed = True
            self._rc["aux4"] = 1000
            self._pending = [c for c in self._pending if c == CMD_LAND]

    @property
    def armed(self):
        with self._lock:
            return self._rc["aux4"] >= ARM_THRESHOLD

    @property
    def killed(self):
        with self._lock:
            return self._killed

    def get_telemetry(self):
        with self._lock:
            return dict(self.telemetry), self.telemetry_stamp

    def _connect(self):
        s = socket.create_connection((self.ip, self.port), timeout=self.connect_timeout)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(1.0)
        try:
            s = msp_auth.SignedSocket.wrap(s, self.auth_key, log=lambda m: self.log(f"[{self.name}] {m}"))
        except msp_auth.AuthError as e:
            s.close()
            raise OSError(f"msp-auth handshake: {e}") from e
        except BaseException:
            s.close()
            raise
        if s.info is not None:
            nonce = s.info["nonce"]
            if self._boot_nonce is not None and nonce != self._boot_nonce:
                with self._lock:
                    self._arm_latched_off = True
                    self._rc["aux4"] = 1000
                    self._pending = []
                self.log(f"[{self.name}] FC rebooted: ARM held off until the controller sends ARM off")
            self._boot_nonce = nonce
        s.sendall(msp_frame(MSP_SET_ACC_TRIM, u16s(self.trim_pitch, self.trim_roll)))
        self._last_rx = time.monotonic()
        return s

    def build_outgoing(self, now, cycle):
        with self._lock:
            if (self._rc["aux4"] >= ARM_THRESHOLD and self._last_rc_time is not None
                    and now - self._last_rc_time > self.rc_timeout and not self._pending):
                self.log(f"[{self.name}] rc_command stale -> MSP LAND")
                self._pending.append(CMD_LAND)
                self._last_rc_time = now
            rc = dict(self._rc)
            cmds, self._pending = self._pending, []
        out = msp_frame(MSP_SET_RAW_RC, u16s(rc["roll"], rc["pitch"], rc["throttle"], rc["yaw"],
                                             self.aux[0], self.aux[1], self.aux[2], rc["aux4"]))
        for c in cmds:
            out += msp_frame(MSP_SET_COMMAND, u16s(c))
            self.log(f"[{self.name}] MSP_SET_COMMAND {c}")
        for c in (MSP_ATTITUDE, MSP_ALTITUDE, MSP_RAW_IMU):
            out += msp_frame(c)
        if self.slow_polls and cycle % self.slow_every == 0:
            out += msp_frame(self.slow_polls[(cycle // self.slow_every) % len(self.slow_polls)])
        return out

    def _close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock, self.connected = None, False

    def _handle(self, cmd, payload):
        fields = decode(cmd, payload)
        if not fields:
            return
        with self._lock:
            self.telemetry.update(fields)
            self.telemetry_stamp = time.monotonic()
        if self.on_msp is not None:
            try:
                self.on_msp(self, cmd, fields)
            except Exception as e:
                self.log(f"[{self.name}] telemetry callback failed: {e}")

    def _run(self):
        parser, cycle, fails = MspParser(), 0, 0
        next_t = time.monotonic()
        while not self._stop.is_set():
            if self._sock is None:
                try:
                    self._sock = self._connect()
                    parser, self.connected, fails = MspParser(), True, 0
                    self.log(f"[{self.name}] connected to {self.ip}:{self.port} "
                             f"(acc trim pitch {self.trim_pitch}, roll {self.trim_roll})")
                    next_t = time.monotonic()
                except OSError as e:
                    self._close()
                    if fails % 10 == 0:
                        self.log(f"[{self.name}] connect {self.ip}:{self.port} failed ({e}); "
                                 "retrying every 1 s")
                    fails += 1
                    self._stop.wait(1.0)
                    continue
            try:
                now = time.monotonic()
                if now >= next_t:
                    next_t = max(next_t + self.period, now)
                    self._sock.sendall(self.build_outgoing(now, cycle))
                    cycle += 1
                r, _, _ = select.select([self._sock], [], [], max(0.0, next_t - time.monotonic()))
                if r:
                    data = self._sock.recv(4096)
                    if not data:
                        raise OSError("connection closed")
                    for cmd, p in parser.feed(data):
                        self._last_rx = time.monotonic()
                        self._handle(cmd, p)
                if time.monotonic() - self._last_rx > self.reply_timeout:
                    raise OSError(f"no reply for {self.reply_timeout:.1f} s (FC reboot?) -> new handshake")
            except (OSError, ValueError) as e:
                self.log(f"[{self.name}] MSP link lost ({e}); reconnecting")
                self._close()
        if self._sock is not None and self._land_on_stop:
            try:
                self._sock.sendall(msp_frame(MSP_SET_COMMAND, u16s(CMD_LAND)))
                self.log(f"[{self.name}] stopping -> MSP LAND sent")
            except OSError:
                pass
        self._close()
