#!/usr/bin/env python3
import os
import signal

import rclpy
import yaml
from geometry_msgs.msg import Vector3Stamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Empty, Float32MultiArray, Int16MultiArray, UInt8

from pluto_swarm_bridge import msp_auth
from pluto_swarm_bridge.convert import AccCalibrator, attitude_flu, imu_si, slant_range
from pluto_swarm_bridge.pluto_msp import (MSP_ALTITUDE, MSP_ANALOG, MSP_ATTITUDE, MSP_RAW_IMU,
                                          PlutoLink)


def default_drones_file():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("pluto_swarm_bridge"), "config", "drones.yaml")
    except Exception:
        return "drones.yaml"


def load_drones(path):
    with open(path) as f:
        cfg = yaml.safe_load(f) or {}
    out = []
    for d in cfg.get("drones") or []:
        if not d.get("ip"):
            continue
        out.append({"name": str(d["name"]).strip("/"), "ip": str(d["ip"]),
                    "port": int(d.get("port", 23)),
                    "trim_roll": int(d.get("trim_roll", 0)), "trim_pitch": int(d.get("trim_pitch", 0))})
    names = [d["name"] for d in out]
    if len(set(names)) != len(names):
        raise ValueError(f"{path}: duplicate drone names {names}")
    return out


class _Drone:

    def __init__(self, node, cfg):
        self.ns = cfg["name"]
        pre = f"/{self.ns}/"
        self.att = None
        self.cal = AccCalibrator(node.acc_lsb)
        self.att_pub = node.create_publisher(Vector3Stamped, pre + "magis_attitude_deg", 10)
        self.imu_pub = node.create_publisher(Imu, pre + "imu", 10)
        self.tof_pub = node.create_publisher(LaserScan, pre + "tof", 10)
        self.bat_pub = node.create_publisher(Float32MultiArray, pre + "battery", 10)
        self.con_pub = node.create_publisher(Bool, pre + "connected", 10)


class PlutoSwarmBridge(Node):
    def __init__(self, **kwargs):
        super().__init__("pluto_swarm_bridge", **kwargs)
        params = {
            "drones_file": default_drones_file(),
            "rate_hz": 25.0,
            "rc_timeout": 0.5,
            "auth_key_file": msp_auth.DEFAULT_KEY_FILE,
            "aux1": 1000,
            "aux2": 1000,
            "aux3": 1500,
            "acc_lsb_per_g": 512.0,
            "gyro_raw_per_dps": 16.4,
            "acc_signs": [1.0, 1.0, 1.0],
            "gyro_signs": [1.0, 1.0, 1.0],
            "att_signs": [1.0, -1.0, -1.0],
            "tof_max": 4.0,
        }
        for k, v in params.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.acc_lsb = float(g("acc_lsb_per_g"))
        self.gyro_div = float(g("gyro_raw_per_dps"))
        self.acc_s = [float(x) for x in g("acc_signs")]
        self.gyro_s = [float(x) for x in g("gyro_signs")]
        self.att_s = [float(x) for x in g("att_signs")]
        self.tof_max = float(g("tof_max"))

        path = g("drones_file")
        drones = load_drones(path)
        if not drones:
            raise RuntimeError(f"no drones in {path}")

        self.drones, self.links = {}, {}
        log = self.get_logger()
        for d in drones:
            ns = d["name"]
            self.drones[ns] = _Drone(self, d)
            link = PlutoLink(ns, d["ip"], d["port"], rate_hz=float(g("rate_hz")),
                             rc_timeout=float(g("rc_timeout")), key_file=str(g("auth_key_file")),
                             aux=(int(g("aux1")), int(g("aux2")), int(g("aux3"))),
                             trims=(d["trim_pitch"], d["trim_roll"]),
                             on_msp=self._on_msp, log=self._link_log)
            self.links[ns] = link
            self.create_subscription(Int16MultiArray, f"/{ns}/rc_command",
                                     lambda m, l=link: self._on_rc(l, m), 10)
            log.info(f"{ns}: {d['ip']}:{d['port']} trims roll {d['trim_roll']} pitch {d['trim_pitch']}")

        self.create_subscription(UInt8, "/swarm/command", self._on_swarm_cmd, 10)
        self.create_subscription(Empty, "/swarm/kill", self._on_kill, 10)
        self.create_timer(0.5, self._publish_connected)
        for link in self.links.values():
            link.start()
        log.info(f"{len(self.links)} drone(s) from {path}, RC at {float(g('rate_hz')):.0f} Hz")

    def _link_log(self, msg):
        lg = self.get_logger()
        (lg.error if ("stale" in msg or "lost" in msg) else lg.info)(msg)

    def _on_rc(self, link, msg):
        d = list(msg.data)
        if len(d) >= 4:
            link.set_rc(roll=d[0], pitch=d[1], yaw=d[2], throttle=d[3],
                        aux4=d[4] if len(d) >= 5 else None)
        else:
            link.set_rc()
        if len(d) >= 6 and d[5] != 0:
            link.send_command(d[5])

    def _on_swarm_cmd(self, msg):
        self.get_logger().warn(f"/swarm/command {msg.data} -> every drone")
        for link in self.links.values():
            link.send_command(msg.data)

    def _on_kill(self, _):
        self.get_logger().error("/swarm/kill: disarming every drone (no re-arm until restart)")
        for link in self.links.values():
            link.kill()

    def _publish_connected(self):
        for ns, link in self.links.items():
            self.drones[ns].con_pub.publish(Bool(data=bool(link.connected)))

    def _on_msp(self, link, cmd, f):
        dr = self.drones[link.name]
        stamp = self.get_clock().now().to_msg()
        if cmd == MSP_ATTITUDE:
            dr.att = attitude_flu(f["roll_deg"], f["pitch_deg"], f["heading_deg"], self.att_s)
            m = Vector3Stamped()
            m.header.stamp, m.header.frame_id = stamp, f"{dr.ns}/base_link"
            m.vector.x, m.vector.y, m.vector.z = dr.att
            dr.att_pub.publish(m)
        elif cmd == MSP_ALTITUDE:
            m = LaserScan()
            m.header.stamp, m.header.frame_id = stamp, f"{dr.ns}/tof_link"
            m.range_min, m.range_max = 0.0, self.tof_max
            m.ranges = [slant_range(f["alt_cm"], dr.att)]
            dr.tof_pub.publish(m)
        elif cmd == MSP_RAW_IMU:
            lsb = dr.cal.update(f["acc"], link.armed)
            if lsb is not None:
                self.get_logger().info(f"{dr.ns}: accel scale calibrated: {lsb:.1f} LSB/g")
            acc, gyro = imu_si(f["acc"], f["gyro"], dr.cal.acc_lsb, self.gyro_div,
                               self.acc_s, self.gyro_s)
            m = Imu()
            m.header.stamp, m.header.frame_id = stamp, f"{dr.ns}/base_link"
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = acc
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyro
            m.orientation_covariance[0] = -1.0
            dr.imu_pub.publish(m)
        elif cmd == MSP_ANALOG:
            dr.bat_pub.publish(Float32MultiArray(
                data=[float(f["vbat_raw"]), float(f["soc"]), float(f["batt_warn"])]))

    def shutdown_links(self):
        for link in self.links.values():
            link._stop.set()
        for link in self.links.values():
            link.stop(land=True)


def _sigterm(*_):
    raise SystemExit(0)


def main(args=None):
    rclpy.init(args=args)
    signal.signal(signal.SIGTERM, _sigterm)
    node = None
    try:
        node = PlutoSwarmBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        if node is not None:
            node.shutdown_links()
            node.get_logger().warn("bridge shutting down -> MSP LAND sent to connected drones")
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
