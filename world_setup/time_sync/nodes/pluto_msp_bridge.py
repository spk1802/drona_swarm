#!/usr/bin/env python3
import math
import socket
import threading
import time

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, Imu
from std_msgs.msg import Bool, Empty, Float64MultiArray, Int16MultiArray

from magis_ros_controller import msp_auth
from magis_ros_controller.ros_runtime import check_clock_source, spin_parallel
from magis_ros_controller.sync.delay_comp import next_tx_slot

MSP_RAW_IMU, MSP_ATTITUDE, MSP_ALTITUDE, MSP_ANALOG = 102, 108, 109, 110
MSP_SET_RAW_RC, MSP_SET_COMMAND, MSP_SET_ACC_TRIM = 200, 217, 239
ARMED_RC = 1300


def _u16(v):
    v = int(v) & 0xFFFF
    return [v & 0xFF, v >> 8]


def _packet(cmd, payload=()):
    payload = list(payload)
    pkt = [36, 77, 60, len(payload), cmd] + payload
    crc = 0
    for b in pkt[3:]:
        crc ^= b
    return bytearray(pkt + [crc])


def _s16(lo, hi):
    v = lo + 256 * hi
    return v - 65536 if hi > 127 else v


def extract_frames(buf):
    frames = []
    while True:
        i = buf.find(b'$M')
        if i < 0:
            del buf[:-1]
            return frames
        del buf[:i]
        if len(buf) < 6:
            return frames
        if buf[2] != 62:
            del buf[:2]
            continue
        n, cmd = buf[3], buf[4]
        if len(buf) < n + 6:
            return frames
        payload = bytes(buf[5:5 + n])
        crc = n ^ cmd
        for b in payload:
            crc ^= b
        ok = crc == buf[5 + n]
        del buf[:n + 6]
        if ok:
            frames.append((cmd, payload))


class PlutoMSPBridge(Node):
    def __init__(self, **node_kwargs):
        super().__init__('pluto_msp_bridge', **node_kwargs)
        params = {
            'drone_ns': 'pluto_1',
            'host': '192.168.4.1',
            'port': 23,
            'bind_device': '',
            'bind_ip': '',
            'connect_timeout': 3.0,
            'auth_key_file': msp_auth.DEFAULT_KEY_FILE,
            'topic_prefix': '',
            'rate_hz': 25.0,
            'tx_phase_ms': 0.0,
            'analog_rate_hz': 1.0,
            'trim_roll': 0,
            'trim_pitch': 0,
            'rc_timeout': 0.5,
            'link_timeout': 0.5,
            'reconnect_after': 2.0,
            'reconnect_ground_alt': 0.15,
            'state_timeout': 0.5,
            'aux1': 1000,
            'aux2': 1000,
            'aux3': 1500,
            'acc_lsb_per_g': 512.0,
            'gyro_raw_per_dps': 16.4,
            'acc_signs': [1.0, 1.0, 1.0],
            'gyro_signs': [1.0, 1.0, 1.0],
            'att_signs': [1.0, -1.0, -1.0],
        }
        for k, v in params.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.ns = g('drone_ns').strip('/')
        pre = f'/{self.ns}/{g("topic_prefix")}'
        self.host, self.port = g('host'), int(g('port'))
        self.bind_device, self.bind_ip = str(g('bind_device')), str(g('bind_ip'))
        self.connect_timeout = float(g('connect_timeout'))
        self.auth_key = msp_auth.key_from_path(g('auth_key_file'))
        self.boot_nonce = None
        self.period = 1.0 / float(g('rate_hz'))
        self.tx_phase_s = float(g('tx_phase_ms')) * 1e-3
        ar = float(g('analog_rate_hz'))
        self.analog_every = max(1, round(float(g('rate_hz')) / ar)) if ar > 0 else 0
        self.trims = (int(g('trim_pitch')), int(g('trim_roll')))
        self.rc_timeout = float(g('rc_timeout'))
        self.link_timeout = float(g('link_timeout'))
        self.reconnect_after = float(g('reconnect_after'))
        self.reconnect_ground_alt = float(g('reconnect_ground_alt'))
        self.acc_lsb = float(g('acc_lsb_per_g'))
        self.gyro_div = float(g('gyro_raw_per_dps'))
        self.acc_s = list(g('acc_signs'))
        self.gyro_s = list(g('gyro_signs'))
        self.att_s = list(g('att_signs'))
        self.state_timeout = float(g('state_timeout'))
        self.aux = (int(g('aux1')), int(g('aux2')), int(g('aux3')))

        self.lock = threading.Lock()
        self.tx_lock = threading.Lock()
        self.rc = {'roll': 1500, 'pitch': 1500, 'throttle': 1000, 'yaw': 1500, 'aux4': 1000}
        self.pending_cmd = 0
        self.last_rc_time = None
        self.last_rx_time = None
        self.sent_armed = False
        self.lockout = None
        self.att = None
        self.ekf_z = None
        self.acc_cal = []
        self.battery_warn = 0
        self.rx_counts = {}
        self.estop = False
        self.estop_disarmed = False
        self.tx_cycles = self.rx_frames = self.drops = 0
        self.cycle_sent = None
        self.cycle_answered = True
        self.rtt_ms = float('nan')
        self.vbat_v = float('nan')
        self.sock = None
        self.running = True

        self.imu_pub = self.create_publisher(Imu, pre + 'imu', 10)
        self.att_pub = self.create_publisher(Vector3Stamped, pre + 'magis_attitude_deg', 10)
        self.bat_pub = self.create_publisher(BatteryState, f'/{self.ns}/battery', 10)
        self.link_pub = self.create_publisher(Bool, f'/{self.ns}/msp_link', 10)
        self.stats_pub = self.create_publisher(Float64MultiArray, f'/{self.ns}/msp_stats', 10)
        safety = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Empty, '/failsafe/estop', self.estop_cb, 10,
                                 callback_group=safety)
        self.create_subscription(Empty, '/failsafe/reset', self.reset_cb, 10,
                                 callback_group=safety)
        self.create_subscription(Odometry, f'/{self.ns}/state_estimate', self.state_cb, 10,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(Int16MultiArray, f'/{self.ns}/rc_command', self.rc_cb, 10,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        status_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.1, self.publish_link, callback_group=status_group, clock=steady)
        self.create_timer(10.0, self.log_rates, callback_group=status_group, clock=steady)
        check_clock_source(self)

        self.writer = threading.Thread(target=self.writer_loop, name=f'{self.ns}-msp-tx',
                                       daemon=True)
        self.writer.start()
        iface = self.bind_device or self.bind_ip
        via = f' via {iface}' if iface else ''
        self.get_logger().info(f'MSP bridge -> {self.host}:{self.port}{via}, topics under {pre}')

    def rc_cb(self, msg):
        d = list(msg.data)
        with self.lock:
            if len(d) >= 4:
                self.rc.update(roll=d[0], pitch=d[1], yaw=d[2], throttle=d[3])
            if len(d) >= 5:
                self.rc['aux4'] = d[4]
                if self.lockout == 'ground' and d[4] < ARMED_RC:
                    self.lockout = None
                    self.get_logger().info('controller disarmed -> arming lockout cleared')
            if len(d) >= 6 and d[5] != 0:
                self.pending_cmd = int(d[5])
            self.last_rc_time = time.monotonic()

    def estop_cb(self, _msg):
        with self.lock:
            first = not self.estop
            self.estop = True
            self.pending_cmd = 2
        if first:
            self.get_logger().error('E-STOP -> MSP LAND; no re-arm until /failsafe/reset')

    def reset_cb(self, _msg):
        with self.lock:
            if not self.estop:
                return
            if self.rc['aux4'] >= ARMED_RC:
                self.get_logger().warn('reset ignored: controller still armed')
                return
            self.estop = self.estop_disarmed = False
        self.get_logger().info('E-STOP reset')

    def link_ok(self, now=None):
        now = time.monotonic() if now is None else now
        return (self.sock is not None and self.last_rx_time is not None
                and now - self.last_rx_time <= self.link_timeout)

    def publish_link(self):
        now = time.monotonic()
        self.link_pub.publish(Bool(data=self.link_ok(now)))
        age = now - self.last_rx_time if (self.sock is not None and self.last_rx_time) \
            else float('inf')
        with self.lock:
            data = [self.rtt_ms, float(self.tx_cycles), float(self.rx_frames),
                    float(self.drops), self.vbat_v, min(age, 1e6)]
        self.stats_pub.publish(Float64MultiArray(data=data))

    def log_rates(self):
        with self.lock:
            counts, self.rx_counts = self.rx_counts, {}
        if counts:
            names = {MSP_ATTITUDE: 'att', MSP_RAW_IMU: 'imu',
                     MSP_ANALOG: 'bat'}
            rates = ' '.join(f'{names.get(c, c)}={n / 10.0:.1f}Hz'
                             for c, n in sorted(counts.items()))
            self.get_logger().info(f'MSP rx {rates}')

    def open_socket(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            if self.bind_device:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE,
                             self.bind_device.encode() + b'\0')
            if self.bind_ip:
                s.bind((self.bind_ip, 0))
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            for opt, val in (('TCP_KEEPIDLE', 1), ('TCP_KEEPINTVL', 1), ('TCP_KEEPCNT', 3)):
                if hasattr(socket, opt):
                    s.setsockopt(socket.IPPROTO_TCP, getattr(socket, opt), val)
            s.settimeout(self.connect_timeout)
            s.connect((self.host, self.port))
            s = msp_auth.SignedSocket.wrap(s, self.auth_key, log=self.get_logger().info)
            s.settimeout(0.2)
            return s
        except msp_auth.AuthError as e:
            s.close()
            raise OSError(f'msp-auth handshake: {e}') from e
        except OSError:
            s.close()
            raise

    def connect(self):
        while self.running and rclpy.ok():
            try:
                s = self.open_socket()
                if s.info is not None:
                    nonce = s.info['nonce']
                    if self.boot_nonce is not None and nonce != self.boot_nonce:
                        with self.lock:
                            self.lockout = 'ground'
                        self.get_logger().error('FC rebooted: ARM held off until the controller sends ARM off')
                    self.boot_nonce = nonce
                self.get_logger().info(f'Pluto {self.host}:{self.port} connected')
                s.sendall(_packet(MSP_SET_ACC_TRIM, _u16(self.trims[0]) + _u16(self.trims[1])))
                return s
            except OSError as e:
                hint = ' (bind_device needs CAP_NET_RAW)' if 'ermission' in str(e) else ''
                self.get_logger().warn(f'connect {self.host}:{self.port} failed ({e}){hint}; '
                                       'retrying', throttle_duration_sec=5.0)
                time.sleep(1.0)
        return None

    def drop_link(self, reason):
        self.get_logger().error(f'MSP link lost: {reason}')
        with self.lock:
            if self.sent_armed:
                self.lockout = 'pending'
                self.get_logger().error('link dropped while armed -> on reconnect, no RC '
                                        'until telemetry is back (then EKF height decides)')
            self.sent_armed = False
        s, self.sock = self.sock, None
        if s is not None:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            s.close()

    def writer_loop(self):
        requests = b''.join(_packet(c) for c in (MSP_ATTITUDE, MSP_RAW_IMU))
        analog = bytes(_packet(MSP_ANALOG))
        while self.running and rclpy.ok():
            sock = self.connect()
            if sock is None:
                return
            self.sock = sock
            self.last_rx_time = time.monotonic()
            stop = threading.Event()
            reader = threading.Thread(target=self.reader_loop, args=(sock, stop),
                                      name=f'{self.ns}-msp-rx', daemon=True)
            reader.start()
            next_t, cycle = next_tx_slot(time.monotonic(), self.period, self.tx_phase_s), 0
            if next_t > time.monotonic():
                time.sleep(next_t - time.monotonic())
            try:
                while self.running and not stop.is_set():
                    now = time.monotonic()
                    if now - self.last_rx_time > self.reconnect_after:
                        raise OSError(f'no telemetry for {now - self.last_rx_time:.1f} s')
                    out = self.build_outgoing(now) + requests
                    if self.analog_every and cycle % self.analog_every == 0:
                        out += analog
                    with self.tx_lock:
                        sock.sendall(out)
                    with self.lock:
                        if not self.cycle_answered:
                            self.drops += 1
                        self.tx_cycles += 1
                        self.cycle_sent, self.cycle_answered = time.monotonic(), False
                    cycle += 1
                    next_t += self.period
                    now_after = time.monotonic()
                    if next_t < now_after:
                        next_t = next_tx_slot(now_after, self.period, self.tx_phase_s)
                    time.sleep(max(0.0, next_t - now_after))
                if stop.is_set():
                    raise OSError('connection closed by the drone')
            except OSError as e:
                if self.running:
                    stop.set()
                    self.drop_link(e)
            finally:
                stop.set()
                reader.join(timeout=1.0)

    def reader_loop(self, sock, stop):
        buf = bytearray()
        while not stop.is_set():
            try:
                data = sock.recv(1024)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            buf += data
            frames = extract_frames(buf)
            if frames:
                now = time.monotonic()
                self.last_rx_time = now
                with self.lock:
                    self.rx_frames += len(frames)
                    if not self.cycle_answered and self.cycle_sent is not None:
                        self.rtt_ms = (now - self.cycle_sent) * 1000.0
                        self.cycle_answered = True
                self.resolve_lockout()
            for cmd, payload in frames:
                try:
                    self.handle_msp(cmd, payload)
                except Exception as e:  # noqa: BLE001 -- a bad frame must not kill the link
                    self.get_logger().error(f'MSP {cmd} handler: {e}', throttle_duration_sec=2.0)
        stop.set()

    def build_outgoing(self, now):
        with self.lock:
            if (self.rc['aux4'] >= ARMED_RC and self.last_rc_time is not None
                    and now - self.last_rc_time > self.rc_timeout and self.pending_cmd == 0):
                self.get_logger().error('rc_command stale -> MSP LAND')
                self.pending_cmd = 2
                self.last_rc_time = now
            if self.lockout == 'pending':
                return b''
            rc = dict(self.rc)
            if self.lockout == 'ground':
                rc.update(roll=1500, pitch=1500, yaw=1500, throttle=1000, aux4=1000)
            if self.estop:
                if rc['aux4'] < ARMED_RC:
                    self.estop_disarmed = True
                if self.estop_disarmed:
                    rc.update(roll=1500, pitch=1500, yaw=1500, throttle=1000, aux4=1000)
                else:
                    rc.update(roll=1500, pitch=1500, yaw=1500)
            cmd, self.pending_cmd = self.pending_cmd, 0
            self.sent_armed = rc['aux4'] >= ARMED_RC
        out = _packet(MSP_SET_RAW_RC, _u16(rc['roll']) + _u16(rc['pitch']) + _u16(rc['throttle'])
                      + _u16(rc['yaw']) + _u16(self.aux[0]) + _u16(self.aux[1]) + _u16(self.aux[2])
                      + _u16(rc['aux4']))
        if cmd:
            out += _packet(MSP_SET_COMMAND, _u16(cmd))
            self.get_logger().info(f'MSP_SET_COMMAND {cmd}')
        return out

    def send_land_now(self):
        s = self.sock
        if s is not None:
            with self.tx_lock:
                s.sendall(_packet(MSP_SET_COMMAND, _u16(2)))

    def state_cb(self, msg):
        with self.lock:
            self.ekf_z = (float(msg.pose.pose.position.z), time.monotonic())

    def resolve_lockout(self):
        with self.lock:
            if self.lockout != 'pending':
                return
            z = self.ekf_z
            if z is None or time.monotonic() - z[1] > self.state_timeout \
                    or not math.isfinite(z[0]):
                self.lockout = None
                self.pending_cmd = 2
                self.get_logger().error('reconnected, EKF height unknown -> treat as flying: '
                                        'MSP LAND')
                return
            alt = z[0]
            if alt < self.reconnect_ground_alt:
                self.lockout = 'ground'
                self.get_logger().warn(f'reconnected on the ground ({alt:.2f} m) -> AUX4 held '
                                       'disarmed until the controller sends a disarmed frame')
            else:
                self.lockout = None
                self.pending_cmd = 2
                self.get_logger().error(f'reconnected in the air ({alt:.2f} m) -> MSP LAND')

    def stamp(self):
        return self.get_clock().now().to_msg()

    def handle_msp(self, cmd, p):
        with self.lock:
            self.rx_counts[cmd] = self.rx_counts.get(cmd, 0) + 1
        if cmd == MSP_ATTITUDE and len(p) >= 6:
            roll = _s16(p[0], p[1]) / 10.0
            pitch = _s16(p[2], p[3]) / 10.0
            heading = _s16(p[4], p[5])
            h = math.radians(heading)
            yaw = math.degrees(math.atan2(math.sin(h), math.cos(h)))
            self.att = (self.att_s[0] * roll, self.att_s[1] * pitch, self.att_s[2] * yaw)
            m = Vector3Stamped()
            m.header.stamp = self.stamp()
            m.header.frame_id = f'{self.ns}/base_link'
            m.vector.x, m.vector.y, m.vector.z = self.att
            self.att_pub.publish(m)
        elif cmd == MSP_RAW_IMU and len(p) >= 12:
            raw = [_s16(p[i], p[i + 1]) for i in range(0, 12, 2)]
            acc_raw, gyro_raw = raw[:3], raw[3:6]
            with self.lock:
                armed = self.rc['aux4'] >= ARMED_RC
            if not armed and len(self.acc_cal) < 200:
                norm = math.sqrt(sum(a * a for a in acc_raw))
                if norm > 0:
                    self.acc_cal.append(norm)
                if len(self.acc_cal) == 200:
                    self.acc_lsb = sorted(self.acc_cal)[100]
                    self.get_logger().info(f'accel scale calibrated: {self.acc_lsb:.1f} LSB/g')
            m = Imu()
            m.header.stamp = self.stamp()
            m.header.frame_id = f'{self.ns}/base_link'
            g = 9.80665 / self.acc_lsb
            m.linear_acceleration.x = self.acc_s[0] * acc_raw[0] * g
            m.linear_acceleration.y = self.acc_s[1] * acc_raw[1] * g
            m.linear_acceleration.z = self.acc_s[2] * acc_raw[2] * g
            d = math.radians(1.0) / self.gyro_div
            m.angular_velocity.x = self.gyro_s[0] * gyro_raw[0] * d
            m.angular_velocity.y = self.gyro_s[1] * gyro_raw[1] * d
            m.angular_velocity.z = self.gyro_s[2] * gyro_raw[2] * d
            m.orientation_covariance[0] = -1.0
            self.imu_pub.publish(m)
        elif cmd == MSP_ANALOG and len(p) >= 10:
            mv, ma = p[0] + 256 * p[1], p[2] + 256 * p[3]
            mah_remain, soc, warn = p[6] + 256 * p[7], p[8], p[9]
            m = BatteryState()
            m.header.stamp = self.stamp()
            m.voltage = mv / 1000.0
            m.current = -ma / 1000.0
            m.charge = mah_remain / 1000.0
            m.percentage = min(soc, 100) / 100.0 if soc > 0 or mv == 0 else float('nan')
            m.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            m.power_supply_health = (BatteryState.POWER_SUPPLY_HEALTH_GOOD if warn == 0
                                     else BatteryState.POWER_SUPPLY_HEALTH_UNSPEC_FAILURE)
            m.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
            m.present = mv > 0
            self.bat_pub.publish(m)
            with self.lock:
                self.vbat_v = mv / 1000.0
            if warn != self.battery_warn:
                text = (f'battery warning level {self.battery_warn} -> {warn} '
                        f'({mv / 1000.0:.2f} V, {soc}%)')
                if warn:
                    self.get_logger().warn(text)
                else:
                    self.get_logger().info(text)
                self.battery_warn = warn


def _on_exit(node):
    try:
        node.send_land_now()
        node.get_logger().warn('bridge shutting down -> MSP LAND sent')
    except OSError:
        pass
    node.running = False
    node.writer.join(timeout=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = PlutoMSPBridge()
    spin_parallel(node, num_threads=2, on_exit=_on_exit)


if __name__ == '__main__':
    main()
