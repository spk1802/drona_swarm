#!/usr/bin/env python3
import math
import socket
import threading
import time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField, LaserScan
from actuator_msgs.msg import Actuators
from std_msgs.msg import Int16MultiArray
from geometry_msgs.msg import Vector3Stamped

from drona_controller.firmware.sensor_fusion import SensorFusion
from drona_controller.firmware.attitude_pid import AttitudePIDController
from drona_controller.firmware import magis_model as mm


class MagisFCNode(Node):

    def __init__(self):
        super().__init__('magis_fc_node')
        params = {
            'drone_ns': 'pluto_1',
            'enable_msp_server': True,
            'msp_port': 2323,
            'use_ros_rc': True,
            'ros_aux1': 1000,
            'ros_aux3': 1500,
            'mass': 0.0540,
            'hover_pwm': 1500.0,
            'rc_loss_timeout': 1.5,
            'crash_tilt_deg': 70.0,
            'crash_lateral_g': 1.22,
        }
        for k, v in params.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731

        self.drone_ns = g('drone_ns').strip('/')
        self.fusion = SensorFusion()
        self.controller = AttitudePIDController(mass=float(g('mass')), hover_pwm=float(g('hover_pwm')))
        self.althold = mm.AltHold()
        self.rc_loss_timeout = float(g('rc_loss_timeout'))
        self.crash_tilt = math.radians(float(g('crash_tilt_deg')))
        self.crash_lat = float(g('crash_lateral_g')) * 9.80665

        self.rc_roll = self.rc_pitch = self.rc_yaw = 1500
        self.rc_throttle = 1000
        self.rc_aux1 = int(g('ros_aux1'))
        self.rc_aux3 = int(g('ros_aux3'))
        self.rc_aux4 = 1000
        self.last_rc_time = None
        self.current_command = 0
        self.trim_roll = 0
        self.trim_pitch = 0
        self.armed = False
        self.need_aux_low = False
        self.throttle_stick_armed = False
        self.landing = False
        self.land_t0 = 0.0
        self.land_still_since = None
        self.yaw_hold = 0.0
        self.yaw_stick_was_out = False
        self.headfree_ref = 0.0
        self.last_imu = None
        self.acc_smooth = [0.0, 0.0, 0.0]

        self.create_subscription(Imu, f'/{self.drone_ns}/imu', self.imu_callback, 10)
        self.create_subscription(MagneticField, f'/{self.drone_ns}/magnetic_field', self.mag_callback, 10)
        self.create_subscription(LaserScan, f'/{self.drone_ns}/tof', self.tof_callback, 10)
        if g('use_ros_rc'):
            self.create_subscription(
                Int16MultiArray, f'/{self.drone_ns}/rc_command', self.rc_callback, 10)

        self.motor_pub = self.create_publisher(Actuators, f'/{self.drone_ns}/command/motor_speed', 10)
        self.att_pub = self.create_publisher(Vector3Stamped, f'/{self.drone_ns}/magis_attitude_deg', 10)

        if g('enable_msp_server'):
            threading.Thread(target=self.run_msp_tcp_server, args=(g('msp_port'),), daemon=True).start()

        self.get_logger().info('MagisV2 FC emulator ready')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_rc(self, roll, pitch, throttle, yaw, aux1=None, aux3=None, aux4=None):
        self.rc_roll = int(np.clip(roll + self.trim_roll, 900, 2100))
        self.rc_pitch = int(np.clip(pitch + self.trim_pitch, 900, 2100))
        self.rc_throttle = int(np.clip(throttle, 900, 2100))
        self.rc_yaw = int(np.clip(yaw, 900, 2100))
        if aux1 is not None:
            self.rc_aux1 = int(aux1)
        if aux3 is not None:
            self.rc_aux3 = int(aux3)
        self.last_rc_time = self.now()
        if aux4 is not None:
            self.update_arm_state(aux4)

    def rc_callback(self, msg: Int16MultiArray):
        d = list(msg.data)
        if len(d) >= 4:
            self.set_rc(d[0], d[1], d[3], d[2], aux4=d[4] if len(d) >= 5 else None)
        if len(d) >= 6 and d[5] != 0:
            self.apply_command(int(d[5]))

    def update_arm_state(self, aux4_val: int, force=False):
        self.rc_aux4 = int(aux4_val)
        if self.rc_aux4 < 1300:
            self.need_aux_low = False
        elif self.need_aux_low and not force:
            return
        new_armed = (self.rc_aux4 >= 1300)
        if new_armed and not self.armed:
            if max(abs(self.fusion.est_roll), abs(self.fusion.est_pitch)) > math.radians(15):
                return
            if not force and self.rc_throttle >= 1100:
                return
        if new_armed != self.armed:
            self.armed = new_armed
            self.fusion.armed = new_armed
            self.landing = False
            self.controller.reset()
            self.althold.reset(self.fusion.est_alt * 100.0)
            self.throttle_stick_armed = new_armed
            self.yaw_hold = self.headfree_ref = self.fusion.est_yaw
            self.get_logger().info(f"Magis FC: {'ARMED' if self.armed else 'DISARMED'}")

    def disarm(self, reason):
        if self.armed:
            self.get_logger().warn(f'Magis FC: DISARM ({reason})')
        self.update_arm_state(1000)
        self.need_aux_low = True

    def apply_command(self, cmd):
        if self.landing:
            return
        self.current_command = cmd
        if cmd == 1:
            self.update_arm_state(1500, force=True)
            if self.armed:
                self.throttle_stick_armed = False
                self.althold.set_goal(self.fusion.est_alt * 100.0 + mm.TAKEOFF_HEIGHT_CM)
                self.get_logger().info('Magis FC: TAKE-OFF')
        elif cmd == 2 and self.armed:
            self.start_landing('commanded')

    def start_landing(self, reason):
        if self.landing or not self.armed:
            return
        self.landing = True
        self.land_t0 = self.now()
        self.land_still_since = None
        self.get_logger().info(f'Magis FC: AUTO-LAND ({reason})')

    def imu_callback(self, msg: Imu):
        self.last_imu = msg
        dt = self.fusion.update_imu(msg)
        if dt <= 0.0:
            return
        f = self.fusion

        att_msg = Vector3Stamped()
        att_msg.header = msg.header
        att_msg.vector.x = math.degrees(f.est_roll)
        att_msg.vector.y = math.degrees(f.est_pitch)
        att_msg.vector.z = math.degrees(f.est_yaw)
        self.att_pub.publish(att_msg)

        if not self.armed:
            self.controller.reset()
            self.publish_motors([0.0, 0.0, 0.0, 0.0])
            return
        now = self.now()

        if self.last_rc_time is not None and now - self.last_rc_time > self.rc_loss_timeout:
            self.start_landing('RC lost')
        a = msg.linear_acceleration
        for i, v in enumerate((a.x, a.y, a.z)):
            self.acc_smooth[i] += (v - self.acc_smooth[i]) / 8.0
        if (math.acos(max(-1.0, min(1.0, math.cos(f.est_roll) * math.cos(f.est_pitch)))) > self.crash_tilt
                or abs(self.acc_smooth[0]) > self.crash_lat or abs(self.acc_smooth[1]) > self.crash_lat):
            self.disarm('crash detected')
            self.publish_motors([0.0, 0.0, 0.0, 0.0])
            return

        baro = self.rc_aux3 >= 1300
        mag = 900 <= self.rc_aux1 < 1300
        headfree = 1300 <= self.rc_aux1 < 1700

        thr = self.rc_throttle
        if self.landing:
            t = now - self.land_t0
            thr = max(mm.LAND_THROTTLE_MIN, mm.LAND_THROTTLE_START - mm.LAND_RAMP_RATE * t)
            vel = f.est_vario * 100.0
            if t * 1000 >= mm.LAND_CONFIRM_MIN_MS and vel > mm.LAND_VEL_STOP:
                self.land_still_since = self.land_still_since or now
                if (now - self.land_still_since) * 1000 >= mm.LAND_SETTLE_MS:
                    self.disarm('landed')
                    self.publish_motors([0.0, 0.0, 0.0, 0.0])
                    return
            else:
                self.land_still_since = None
            if t * 1000 >= mm.LAND_TIMEOUT_MS:
                self.disarm('land timeout')
                return

        ground_idle = False
        if baro:
            if self.throttle_stick_armed and thr <= 1500 and self.althold.goal is None:
                ground_idle = True
            else:
                self.throttle_stick_armed = False
            pwm = self.althold.update(dt, thr, f.est_alt * 100.0, f.est_vario * 100.0,
                                      landing=self.landing, ground_idle=ground_idle)
        else:
            pwm = float(np.clip(thr, 1100, 2000))
        if ground_idle:
            pwm = 1100.0

        yaw_out = abs(self.rc_yaw - 1500) >= mm.YAW_STICK_HOLD_BAND
        if (mag or headfree) and not yaw_out:
            if self.yaw_stick_was_out and abs(f.gyro_z) < math.radians(17.0):
                self.yaw_hold = f.est_yaw
                self.yaw_stick_was_out = False
            err = math.degrees(math.atan2(math.sin(self.yaw_hold - f.est_yaw), math.cos(self.yaw_hold - f.est_yaw)))
            des_yaw_rate = math.radians(mm.heading_hold_rate_dps(err))
        else:
            self.yaw_stick_was_out = True
            self.yaw_hold = f.est_yaw
            des_yaw_rate = -math.radians(mm.yaw_stick_to_rate_dps(self.rc_yaw))

        c_roll = mm.stick_to_rccommand(self.rc_roll)
        c_pitch = mm.stick_to_rccommand(self.rc_pitch)
        if headfree:
            diff = -(f.est_yaw - self.headfree_ref)
            cd, sd = math.cos(diff), math.sin(diff)
            c_pitch, c_roll = c_pitch * cd + c_roll * sd, c_roll * cd - c_pitch * sd
        des_roll = math.radians(mm.rccommand_to_angle_deg(c_roll))
        des_pitch = math.radians(mm.rccommand_to_angle_deg(c_pitch))

        motors = self.controller.compute_motors(
            des_roll, des_pitch, des_yaw_rate, pwm,
            f.est_roll, f.est_pitch, f.gyro_x, f.gyro_y, f.gyro_z, dt)
        self.publish_motors(motors)

    def mag_callback(self, msg: MagneticField):
        self.fusion.update_mag(msg)

    def tof_callback(self, msg: LaserScan):
        self.fusion.update_tof(msg)

    def publish_motors(self, speeds):
        msg = Actuators()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.velocity = speeds
        self.motor_pub.publish(msg)

    def run_msp_tcp_server(self, port):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        while rclpy.ok():
            try:
                srv.bind(('0.0.0.0', port))
                break
            except OSError as e:
                self.get_logger().warn(f'MSP server: port {port} busy ({e}); retrying',
                                       throttle_duration_sec=5.0)
                time.sleep(1.0)
        self.get_logger().info(f'MSP server listening on TCP {port}')
        srv.listen(1)
        while rclpy.ok():
            conn, addr = srv.accept()
            buff = []
            try:
                while rclpy.ok():
                    data = conn.recv(128)
                    if not data:
                        break
                    buff.extend(list(data))
                    while len(buff) >= 6:
                        if buff[0] != 36 or buff[1] != 77 or buff[2] != 60:
                            buff.pop(0)
                            continue
                        msg_len = buff[3]
                        if len(buff) < msg_len + 6:
                            break
                        cmd_id = buff[4]
                        payload = buff[5:5 + msg_len]
                        buff = buff[msg_len + 6:]

                        if cmd_id == 200 and msg_len >= 16:
                            ch = [self._u16_from_bytes(payload[k], payload[k + 1]) for k in range(0, 16, 2)]
                            self.set_rc(ch[0], ch[1], ch[2], ch[3], aux1=ch[4], aux3=ch[6], aux4=ch[7])
                        elif cmd_id == 217 and msg_len >= 2:
                            self.apply_command(self._u16_from_bytes(payload[0], payload[1]))
                        elif cmd_id == 239:
                            pass
                        elif cmd_id == 108:
                            r_deci = int(math.degrees(self.fusion.est_roll) * 10)
                            p_deci = int(-math.degrees(self.fusion.est_pitch) * 10)
                            y_deg = int(round(-math.degrees(self.fusion.est_yaw))) % 360
                            pay = self._s16_bytes(r_deci) + self._s16_bytes(p_deci) + self._s16_bytes(y_deg)
                            conn.sendall(self._build_msp_out_packet(108, pay))
                        elif cmd_id == 102 and self.last_imu is not None:
                            imu = self.last_imu
                            a, g = imu.linear_acceleration, imu.angular_velocity
                            acc = [a.x, a.y, a.z]
                            gyr = [g.x, g.y, g.z]
                            pay = []
                            for v in acc:
                                pay += self._s16_bytes(int(v / 9.80665 * 512))
                            for v in gyr:
                                pay += self._s16_bytes(int(math.degrees(v) * mm.GYRO_LSB_PER_DPS))
                            pay += self._s16_bytes(0) * 3
                            conn.sendall(self._build_msp_out_packet(102, pay))
                        elif cmd_id == 109:
                            alt_cm = int(max(0.0, self.fusion.est_alt) * 100)
                            vario_cms = int(self.fusion.est_vario * 100)
                            pay = [alt_cm & 0xFF, (alt_cm >> 8) & 0xFF, (alt_cm >> 16) & 0xFF, (alt_cm >> 24) & 0xFF] + self._s16_bytes(vario_cms)
                            conn.sendall(self._build_msp_out_packet(109, pay))
            except Exception:
                break
            finally:
                conn.close()

    @staticmethod
    def _u16_from_bytes(lsb, msb):
        return lsb + 256 * msb

    @staticmethod
    def _s16_bytes(val):
        val = int(np.clip(val, -32768, 32767))
        if val < 0:
            val += 65536
        return [val & 0xFF, (val >> 8) & 0xFF]

    @staticmethod
    def _build_msp_out_packet(cmd_id, payload_bytes):
        msg_len = len(payload_bytes)
        pkt = [36, 77, 62, msg_len, cmd_id] + payload_bytes
        crc = 0
        for b in pkt[3:]:
            crc ^= b
        pkt.append(crc)
        return bytearray(pkt)


def main(args=None):
    rclpy.init(args=args)
    node = MagisFCNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_motors([0.0, 0.0, 0.0, 0.0])
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
