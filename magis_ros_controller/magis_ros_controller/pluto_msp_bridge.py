#!/usr/bin/env python3
import math
import select
import threading
import time

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float64MultiArray, Int16MultiArray

from magis_ros_controller import msp_auth
from magis_ros_controller.msp_analog import as_list, parse_analog
from magis_ros_controller.sync.delay_comp import next_tx_slot

MSP_RAW_IMU, MSP_ATTITUDE, MSP_ALTITUDE, MSP_ANALOG = 102, 108, 109, 110
ANALOG_EVERY = 12
MSP_SET_RAW_RC, MSP_SET_COMMAND, MSP_SET_ACC_TRIM = 200, 217, 239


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


class PlutoMSPBridge(Node):
    def __init__(self):
        super().__init__('pluto_msp_bridge')
        params = {
            'drone_ns': 'pluto_1',
            'host': '192.168.4.1',
            'port': 23,
            'topic_prefix': '',
            'rate_hz': 25.0,
            'tx_phase_ms': 0.0,
            'trim_roll': 0,
            'trim_pitch': 0,
            'rc_timeout': 0.5,
            'aux1': 1000,
            'aux2': 1000,
            'aux3': 1500,
            'acc_lsb_per_g': 512.0,
            'gyro_raw_per_dps': 16.4,
            'acc_signs': [1.0, 1.0, 1.0],
            'gyro_signs': [1.0, 1.0, 1.0],
            'att_signs': [1.0, -1.0, -1.0],
            'tof_max': 4.0,
            'auth_key_file': msp_auth.DEFAULT_KEY_FILE,
            'reply_timeout_s': 3.0,
        }
        for k, v in params.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.ns = g('drone_ns').strip('/')
        pre = f'/{self.ns}/{g("topic_prefix")}'
        self.host, self.port = g('host'), int(g('port'))
        self.period = 1.0 / float(g('rate_hz'))
        self.tx_phase_s = float(g('tx_phase_ms')) * 1e-3
        self.trims = (int(g('trim_pitch')), int(g('trim_roll')))
        self.rc_timeout = float(g('rc_timeout'))
        self.acc_lsb = float(g('acc_lsb_per_g'))
        self.gyro_div = float(g('gyro_raw_per_dps'))
        self.acc_s, self.gyro_s, self.att_s = list(g('acc_signs')), list(g('gyro_signs')), list(g('att_signs'))
        self.tof_max = float(g('tof_max'))
        self.aux = (int(g('aux1')), int(g('aux2')), int(g('aux3')))
        self.auth_key = msp_auth.key_from_path(g('auth_key_file'))
        self.reply_timeout = float(g('reply_timeout_s'))
        self.boot_nonce = None
        self.arm_latched_off = False

        self.lock = threading.Lock()
        self.rc = {'roll': 1500, 'pitch': 1500, 'throttle': 1000, 'yaw': 1500, 'aux4': 1000}
        self.pending_cmd = 0
        self.last_rc_time = None
        self.att = None
        self.acc_cal = []
        self.sock = None
        self.tx_cycles = self.rx_frames = self.drops = 0
        self.cycle_sent = None
        self.cycle_answered = True
        self.rtt_ms = float('nan')
        self.last_rx_time = None

        self.imu_pub = self.create_publisher(Imu, pre + 'imu', 10)
        self.tof_pub = self.create_publisher(LaserScan, pre + 'tof', 10)
        self.att_pub = self.create_publisher(Vector3Stamped, pre + 'magis_attitude_deg', 10)
        self.stats_pub = self.create_publisher(Float64MultiArray, f'/{self.ns}/msp_stats', 10)
        self.battery_pub = self.create_publisher(Float64MultiArray, f'/{self.ns}/battery', 10)
        self.batt = None
        self.create_subscription(Int16MultiArray, f'/{self.ns}/rc_command', self.rc_cb, 10)
        self.create_timer(0.1, self.publish_stats)

        self.running = True
        threading.Thread(target=self.io_loop, daemon=True).start()
        self.get_logger().info(f'MSP bridge -> {self.host}:{self.port}, topics under {pre}')

    def rc_cb(self, msg):
        d = list(msg.data)
        with self.lock:
            if len(d) >= 4:
                self.rc.update(roll=d[0], pitch=d[1], yaw=d[2], throttle=d[3])
            if len(d) >= 5:
                self.rc['aux4'] = d[4]
                if self.arm_latched_off and d[4] < 1300:
                    self.arm_latched_off = False
                    self.get_logger().info('ARM off received after the FC reboot: ARM released')
            if len(d) >= 6 and d[5] != 0:
                self.pending_cmd = int(d[5])
            self.last_rc_time = time.time()

    def publish_stats(self):
        now = time.monotonic()
        with self.lock:
            age = now - self.last_rx_time if self.last_rx_time is not None else 1e6
            data = [self.rtt_ms, float(self.tx_cycles), float(self.rx_frames),
                    float(self.drops), self.batt[0] if self.batt else float('nan'), min(age, 1e6)]
        self.stats_pub.publish(Float64MultiArray(data=data))

    def land(self):
        with self.lock:
            self.pending_cmd = 2

    def connect(self):
        while self.running and rclpy.ok():
            try:
                s = msp_auth.SignedSocket.connect(self.host, self.port, self.auth_key, timeout=3.0,
                                                  log=self.get_logger().info)
                if s.info is not None:
                    nonce = s.info['nonce']
                    if self.boot_nonce is not None and nonce != self.boot_nonce:
                        with self.lock:
                            self.arm_latched_off = True
                        self.get_logger().error('FC rebooted: ARM held off until rc_command sends ARM off')
                    self.boot_nonce = nonce
                self.get_logger().info('Pluto connected')
                s.sendall(_packet(MSP_SET_ACC_TRIM, _u16(self.trims[0]) + _u16(self.trims[1])))
                with self.lock:
                    self.last_rx_time = time.monotonic()
                return s
            except (OSError, msp_auth.AuthError) as e:
                self.get_logger().warn(f'connect {self.host}:{self.port} failed ({e}); retrying',
                                       throttle_duration_sec=5.0)
                time.sleep(1.0)
        return None

    def io_loop(self):
        buf = bytearray()
        requests = b''.join(_packet(c) for c in (MSP_ATTITUDE, MSP_ALTITUDE, MSP_RAW_IMU))
        requests_analog = requests + _packet(MSP_ANALOG)
        cycle = 0
        next_t = None
        while self.running and rclpy.ok():
            if self.sock is None:
                self.sock = self.connect()
                buf.clear()
                if self.sock is None:
                    return
                next_t = next_tx_slot(time.monotonic(), self.period, self.tx_phase_s)
            try:
                now = time.monotonic()
                if now >= next_t:
                    cycle += 1
                    self.sock.sendall(self.build_outgoing(time.time())
                                      + (requests_analog if cycle % ANALOG_EVERY == 0 else requests))
                    with self.lock:
                        if not self.cycle_answered:
                            self.drops += 1
                        self.tx_cycles += 1
                        self.cycle_sent, self.cycle_answered = time.monotonic(), False
                    next_t += self.period
                    if next_t <= time.monotonic():
                        next_t = next_tx_slot(time.monotonic(), self.period, self.tx_phase_s)
                r, _, _ = select.select([self.sock], [], [], max(0.0, next_t - time.monotonic()))
                if r:
                    data = self.sock.recv(512)
                    if not data:
                        raise OSError('connection closed')
                    buf += data
                    self.parse(buf)
                with self.lock:
                    silent = self.last_rx_time is not None and time.monotonic() - self.last_rx_time > self.reply_timeout
                if silent:
                    raise OSError(f'no reply for {self.reply_timeout:.1f} s ( FC reboot? ) -> new handshake')
            except OSError as e:
                self.get_logger().error(f'MSP link lost: {e}')
                try:
                    self.sock.close()
                except OSError:
                    pass
                self.sock = None

    def build_outgoing(self, now):
        with self.lock:
            if (self.rc['aux4'] >= 1300 and self.last_rc_time is not None
                    and now - self.last_rc_time > self.rc_timeout and self.pending_cmd == 0):
                self.get_logger().error('rc_command stale -> MSP LAND')
                self.pending_cmd = 2
                self.last_rc_time = now
            rc = dict(self.rc)
            if self.arm_latched_off:
                rc['aux4'] = 1000
            cmd, self.pending_cmd = self.pending_cmd, 0
        out = _packet(MSP_SET_RAW_RC, _u16(rc['roll']) + _u16(rc['pitch']) + _u16(rc['throttle'])
                      + _u16(rc['yaw']) + _u16(self.aux[0]) + _u16(self.aux[1]) + _u16(self.aux[2])
                      + _u16(rc['aux4']))
        if cmd:
            out += _packet(MSP_SET_COMMAND, _u16(cmd))
            self.get_logger().info(f'MSP_SET_COMMAND {cmd}')
        return out

    def parse(self, buf):
        while True:
            i = buf.find(b'$M')
            if i < 0:
                del buf[:-1]
                return
            del buf[:i]
            if len(buf) < 6:
                return
            if buf[2] != 62:
                del buf[:2]
                continue
            n, cmd = buf[3], buf[4]
            if len(buf) < n + 6:
                return
            payload = bytes(buf[5:5 + n])
            crc = n ^ cmd
            for b in payload:
                crc ^= b
            ok = crc == buf[5 + n]
            del buf[:n + 6]
            if ok:
                now = time.monotonic()
                with self.lock:
                    self.last_rx_time = now
                    self.rx_frames += 1
                    if not self.cycle_answered and self.cycle_sent is not None:
                        self.rtt_ms = (now - self.cycle_sent) * 1000.0
                        self.cycle_answered = True
                self.handle_msp(cmd, payload)

    def stamp(self):
        return self.get_clock().now().to_msg()

    def handle_msp(self, cmd, p):
        if cmd == MSP_ANALOG:
            v = parse_analog(p)
            if v is not None:
                data = as_list(v)
                with self.lock:
                    self.batt = data
                self.battery_pub.publish(Float64MultiArray(data=data))
            return
        if cmd == MSP_ATTITUDE and len(p) >= 6:
            roll = _s16(p[0], p[1]) / 10.0
            pitch = _s16(p[2], p[3]) / 10.0
            heading = _s16(p[4], p[5])
            yaw = math.degrees(math.atan2(math.sin(math.radians(heading)), math.cos(math.radians(heading))))
            self.att = (self.att_s[0] * roll, self.att_s[1] * pitch, self.att_s[2] * yaw)
            m = Vector3Stamped()
            m.header.stamp = self.stamp()
            m.header.frame_id = f'{self.ns}/base_link'
            m.vector.x, m.vector.y, m.vector.z = self.att
            self.att_pub.publish(m)
        elif cmd == MSP_ALTITUDE and len(p) >= 6:
            alt = (p[0] + 256 * p[1] + 65536 * p[2] + 16777216 * p[3])
            if alt >= 2 ** 31:
                alt -= 2 ** 32
            alt /= 100.0
            c = 1.0
            if self.att is not None:
                c = max(0.5, math.cos(math.radians(self.att[0])) * math.cos(math.radians(self.att[1])))
            m = LaserScan()
            m.header.stamp = self.stamp()
            m.header.frame_id = f'{self.ns}/tof_link'
            m.range_min, m.range_max = 0.0, self.tof_max
            m.ranges = [max(0.0, alt) / c]
            self.tof_pub.publish(m)
        elif cmd == MSP_RAW_IMU and len(p) >= 12:
            raw = [_s16(p[i], p[i + 1]) for i in range(0, 12, 2)]
            acc_raw, gyro_raw = raw[:3], raw[3:6]
            with self.lock:
                armed = self.rc['aux4'] >= 1300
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


def main(args=None):
    rclpy.init(args=args)
    node = PlutoMSPBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node.sock is not None:
                node.sock.sendall(_packet(MSP_SET_COMMAND, _u16(2)))
                node.sock.close()
                node.get_logger().warn('bridge shutting down -> MSP LAND sent')
        except OSError:
            pass
        node.running = False
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
