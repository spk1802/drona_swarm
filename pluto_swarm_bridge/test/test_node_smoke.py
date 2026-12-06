import time

import pytest

rclpy = pytest.importorskip("rclpy")

from geometry_msgs.msg import Vector3Stamped  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import Imu, LaserScan  # noqa: E402
from std_msgs.msg import Bool, Empty, Float32MultiArray, Int16MultiArray  # noqa: E402

from fake_pluto import FakePluto  # noqa: E402
from pluto_swarm_bridge.pluto_swarm_bridge import PlutoSwarmBridge  # noqa: E402


def test_node_topics_and_rc_order(tmp_path):
    a, b = FakePluto(), FakePluto()
    f = tmp_path / "drones.yaml"
    f.write_text("drones:\n"
                 f"  - {{name: pluto_1, ip: 127.0.0.1, port: {a.port}, trim_roll: 6, trim_pitch: 4}}\n"
                 f"  - {{name: pluto_2, ip: 127.0.0.1, port: {b.port}}}\n")
    rclpy.init()
    bridge = probe = None
    ex = MultiThreadedExecutor()
    try:
        bridge = PlutoSwarmBridge(parameter_overrides=[Parameter("drones_file", value=str(f)),
                                                      Parameter("auth_key_file", value="")])
        probe = rclpy.create_node("probe")
        got = {}

        def keep(key):
            return lambda m: got.setdefault(key, m)
        for ns in ("pluto_1", "pluto_2"):
            probe.create_subscription(Imu, f"/{ns}/imu", keep(f"{ns}/imu"), 10)
            probe.create_subscription(LaserScan, f"/{ns}/tof", keep(f"{ns}/tof"), 10)
            probe.create_subscription(Vector3Stamped, f"/{ns}/magis_attitude_deg",
                                      keep(f"{ns}/att"), 10)
            probe.create_subscription(Bool, f"/{ns}/connected", keep(f"{ns}/con"), 10)
            probe.create_subscription(Float32MultiArray, f"/{ns}/battery", keep(f"{ns}/bat"), 10)
        rc_pub = probe.create_publisher(Int16MultiArray, "/pluto_1/rc_command", 10)
        kill_pub = probe.create_publisher(Empty, "/swarm/kill", 10)
        ex.add_node(bridge)
        ex.add_node(probe)

        def spin_until(cond, timeout=5.0):
            t0 = time.monotonic()
            while time.monotonic() - t0 < timeout and not cond():
                ex.spin_once(timeout_sec=0.05)
            return cond()

        keys = [f"{ns}/{k}" for ns in ("pluto_1", "pluto_2") for k in ("imu", "tof", "att", "con")]
        assert spin_until(lambda: all(k in got for k in keys)), sorted(got)
        assert spin_until(lambda: "pluto_1/bat" in got)

        att, tof, imu = got["pluto_1/att"], got["pluto_1/tof"], got["pluto_1/imu"]
        assert att.header.frame_id == "pluto_1/base_link"
        assert (att.vector.x, att.vector.y) == (-12.5, -3.0) and abs(att.vector.z - 90.0) < 1e-6
        assert tof.header.frame_id == "pluto_1/tof_link" and tof.range_max == 4.0
        assert 1.5 <= tof.ranges[0] < 1.55
        assert imu.orientation_covariance[0] == -1.0
        assert abs(imu.linear_acceleration.z - 9.80665) < 1e-6
        assert [t for _, t in a.trims] == [(4, 6)] and [t for _, t in b.trims] == [(0, 0)]

        rc_pub.publish(Int16MultiArray(data=[1500, 1500, 1500, 1600, 1500, 0]))
        assert spin_until(lambda: a.rc_frames_since(0)[-1][2:4] == [1600, 1500]
                          and a.rc_frames_since(0)[-1][7] == 1500)
        assert b.rc_frames_since(0)[-1][2] == 1000

        kill_pub.publish(Empty())
        assert spin_until(lambda: a.rc_frames_since(0)[-1][7] == 1000)
        rc_pub.publish(Int16MultiArray(data=[1500, 1500, 1500, 1600, 1800, 0]))
        t0 = time.monotonic()
        spin_until(lambda: False, 0.5)
        assert all(r[7] == 1000 for r in a.rc_frames_since(t0))
    finally:
        if bridge is not None:
            t0 = time.monotonic()
            bridge.shutdown_links()

            def landed():
                return 2 in a.commands_since(t0) and 2 in b.commands_since(t0)
            t1 = time.monotonic()
            while time.monotonic() - t1 < 1.0 and not landed():
                time.sleep(0.02)
            assert landed()
            bridge.destroy_node()
        if probe is not None:
            probe.destroy_node()
        rclpy.try_shutdown()
        a.close()
        b.close()
