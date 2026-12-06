#!/usr/bin/env python3

import csv
import math
import os
from collections import deque

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, FluidPressure, Image, Imu, LaserScan, MagneticField

try:
    import cv2
except ImportError:
    cv2 = None

NAN = float("nan")


class RateTracker:

    def __init__(self, window=60):
        self.t = deque(maxlen=window)
        self.lat = deque(maxlen=window)
        self.count = 0

    def update(self, now, latency=None):
        self.t.append(now)
        self.count += 1
        if latency is not None:
            self.lat.append(latency)

    def hz(self):
        if len(self.t) < 2 or self.t[-1] == self.t[0]:
            return 0.0
        return (len(self.t) - 1) / (self.t[-1] - self.t[0])

    def mean_latency_ms(self):
        return 1000.0 * float(np.mean(self.lat)) if self.lat else NAN

    def max_gap_ms(self):
        if len(self.t) < 2:
            return NAN
        return 1000.0 * float(np.max(np.diff(np.array(self.t))))


def patch_stats(depth, v0, v1, u0, u1):
    h, w = depth.shape
    patch = depth[max(0, v0):min(h, v1), max(0, u0):min(w, u1)]
    vals = patch[np.isfinite(patch)]
    if vals.size == 0:
        return NAN, NAN, 0
    return float(np.median(vals)), float(np.std(vals)), int(vals.size)


class SensorDataLogger(Node):
    def __init__(self):
        super().__init__("sensor_data_logger")

        self.declare_parameter("output_dir", "./logs")
        self.declare_parameter("image_topic", "/overhead_cam/image")
        self.declare_parameter("depth_topic", "/overhead_cam/depth_image")
        self.declare_parameter("info_topic", "/overhead_cam/camera_info")
        self.declare_parameter("tof_topic", "/pluto/tof")
        self.declare_parameter("imu_topic", "/pluto/imu")
        self.declare_parameter("baro_topic", "/pluto/air_pressure")
        self.declare_parameter("mag_topic", "/pluto/magnetic_field")
        self.declare_parameter("baro_ref_samples", 50)
        self.declare_parameter("camera_height", 3.0)
        self.declare_parameter("horizontal_fov", 1.21126)
        self.declare_parameter("tof_ground_offset", 0.0)
        self.declare_parameter("depth_min", 0.28)
        self.declare_parameter("depth_max", 10.0)
        self.declare_parameter("depth_is_radial", False)
        self.declare_parameter("max_depth_dt", 0.02)
        self.declare_parameter("detect_marker", True)
        self.declare_parameter("dark_threshold", 60)
        self.declare_parameter("min_blob_area_px", 30)
        self.declare_parameter("save_frame_every_s", 5.0)
        self.declare_parameter("record_raw", False)
        self.declare_parameter("raw_every_n", 1)
        self.declare_parameter("max_raw_frames", 300)

        p = self.get_parameter
        self.out_dir = p("output_dir").value
        self.cam_h = p("camera_height").value
        self.hfov = p("horizontal_fov").value
        self.tof_offset = p("tof_ground_offset").value
        self.depth_min = p("depth_min").value
        self.depth_max = p("depth_max").value
        self.depth_radial = p("depth_is_radial").value
        self.max_depth_dt = p("max_depth_dt").value
        self.detect = p("detect_marker").value and cv2 is not None
        self.dark_thr = p("dark_threshold").value
        self.min_area = p("min_blob_area_px").value
        self.save_every = p("save_frame_every_s").value
        self.baro_ref_n = p("baro_ref_samples").value
        self.raw_every_n = max(1, int(p("raw_every_n").value))
        self.max_raw = int(p("max_raw_frames").value)

        os.makedirs(os.path.join(self.out_dir, "frames"), exist_ok=True)
        if p("detect_marker").value and cv2 is None:
            self.get_logger().warn("cv2 not found: marker detection and PNG saving disabled")

        self._files = {}
        self._w = {}
        self._open("camera_meta", ["t_recv", "t_stamp", "latency_s", "width", "height",
                                   "encoding", "step", "is_bigendian", "byte_offset",
                                   "byte_length", "mean_gray", "frame_id"])
        self._open("depth_meta", ["t_recv", "t_stamp", "latency_s", "width", "height",
                                  "encoding", "step", "byte_offset", "byte_length",
                                  "valid_frac", "center_med_m", "center_std_m",
                                  "corner_med_m", "corner_std_m", "corner_n"])
        self._open("detections", ["t_stamp", "u_px", "v_px", "area_px", "depth_m",
                                  "depth_dt_s", "z_vision", "z_tof", "d_used", "d_source",
                                  "x_w", "y_w"])
        self._open("tof", ["t_recv", "t_stamp", "range_raw", "valid", "roll", "pitch",
                           "height_corrected"])
        self._open("imu", ["t_recv", "t_stamp", "ax", "ay", "az", "gx", "gy", "gz",
                           "qx", "qy", "qz", "qw"])
        self._open("baro", ["t_recv", "t_stamp", "pressure_pa", "height_rel_m"])
        self._open("mag", ["t_recv", "t_stamp", "mx", "my", "mz", "norm_T"])

        self._raw_rgb = self._raw_depth = None
        if p("record_raw").value:
            self._raw_rgb = open(os.path.join(self.out_dir, "camera_frames.bin"), "wb")
            self._raw_depth = open(os.path.join(self.out_dir, "depth_frames.bin"), "wb")
        self._rgb_count = self._rgb_raw_count = 0
        self._depth_count = self._depth_raw_count = 0

        self.K = None
        self.last_height = None
        self.roll = 0.0
        self.pitch = 0.0
        self.have_orientation = False
        self.last_saved_rgb = 0.0
        self.last_saved_depth = 0.0
        self.latest_depth = None
        self.last_depth_info = (NAN, NAN)
        self.stats = {k: RateTracker() for k in ("image", "depth", "tof", "imu", "baro", "mag")}
        self.baro_buf = []
        self.baro_ref = None
        self.baro_height = None
        self.tof_invalid = 0
        self.detect_fail = 0
        self._clock_warned = False

        self.cb_img = MutuallyExclusiveCallbackGroup()
        self.cb_depth = MutuallyExclusiveCallbackGroup()
        self.cb_fast = MutuallyExclusiveCallbackGroup()
        qos_img = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=2)
        qos_fast = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST, depth=200)
        self.create_subscription(Image, p("image_topic").value, self.on_image,
                                 qos_img, callback_group=self.cb_img)
        self.create_subscription(Image, p("depth_topic").value, self.on_depth,
                                 qos_img, callback_group=self.cb_depth)
        self.create_subscription(CameraInfo, p("info_topic").value, self.on_info,
                                 qos_fast, callback_group=self.cb_fast)
        self.create_subscription(LaserScan, p("tof_topic").value, self.on_tof,
                                 qos_fast, callback_group=self.cb_fast)
        self.create_subscription(Imu, p("imu_topic").value, self.on_imu,
                                 qos_fast, callback_group=self.cb_fast)
        self.create_subscription(FluidPressure, p("baro_topic").value, self.on_baro,
                                 qos_fast, callback_group=self.cb_fast)
        self.create_subscription(MagneticField, p("mag_topic").value, self.on_mag,
                                 qos_fast, callback_group=self.cb_fast)
        self.create_timer(1.0, self.print_summary, callback_group=self.cb_fast)
        self.get_logger().info(f"Logging to {os.path.abspath(self.out_dir)} "
                               f"(raw recording {'ON' if self._raw_rgb else 'off'})")

    def _open(self, name, header):
        f = open(os.path.join(self.out_dir, f"{name}.csv"), "w", newline="")
        w = csv.writer(f)
        w.writerow(header)
        self._files[name] = f
        self._w[name] = w

    @staticmethod
    def stamp_to_sec(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def quat_to_roll_pitch(qx, qy, qz, qw):
        roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
        s = max(-1.0, min(1.0, 2 * (qw * qy - qz * qx)))
        return roll, math.asin(s)

    def intrinsics(self, w, h):
        if self.K is not None:
            return self.K
        f = (w / 2.0) / math.tan(self.hfov / 2.0)
        return [f, f, w / 2.0, h / 2.0]

    def check_clock(self, latency):
        if not self._clock_warned and abs(latency) > 1e4:
            self._clock_warned = True
            self.get_logger().warn(
                "Header stamps look like sim time but the ROS clock is wall time. "
                "Bridge /clock (rosgraph_msgs/Clock[gz.msgs.Clock) and set use_sim_time:=true.")

    def want_raw(self, count, raw_count):
        return (count % self.raw_every_n == 0
                and (self.max_raw <= 0 or raw_count < self.max_raw))

    def on_info(self, msg: CameraInfo):
        if self.K is None:
            k = msg.k
            self.K = [k[0], k[4], k[2], k[5]]
            self.get_logger().info(
                f"camera_info: fx={k[0]:.1f} fy={k[4]:.1f} cx={k[2]:.1f} cy={k[5]:.1f} "
                f"size={msg.width}x{msg.height} dist={list(msg.d)}")

    def on_image(self, msg: Image):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        latency = t_recv - t_stamp
        self.stats["image"].update(t_recv, latency)
        self.check_clock(latency)

        if msg.encoding not in ("rgb8", "bgr8"):
            self.get_logger().warn(f"Unexpected RGB encoding {msg.encoding}", throttle_duration_sec=5.0)
            return
        if msg.step < msg.width * 3 or len(msg.data) != msg.height * msg.step:
            self.get_logger().error(
                f"Invalid RGB layout: {msg.width}x{msg.height}, step={msg.step}, "
                f"data length={len(msg.data)} (expected {msg.height * msg.step})")
            return

        self._rgb_count += 1
        byte_offset, byte_length = -1, 0
        if self._raw_rgb is not None and self.want_raw(self._rgb_count, self._rgb_raw_count):
            byte_offset = self._raw_rgb.tell()
            self._raw_rgb.write(msg.data)
            byte_length = len(msg.data)
            self._rgb_raw_count += 1

        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        img = np.ascontiguousarray(arr[:, : msg.width * 3].reshape(msg.height, msg.width, 3))
        if cv2 is not None:
            code = cv2.COLOR_RGB2GRAY if msg.encoding == "rgb8" else cv2.COLOR_BGR2GRAY
            gray = cv2.cvtColor(img, code)
        else:
            gray = img[:, :, 1]

        self._w["camera_meta"].writerow([
            f"{t_recv:.6f}", f"{t_stamp:.6f}", f"{latency:.6f}", msg.width, msg.height,
            msg.encoding, msg.step, msg.is_bigendian, byte_offset, byte_length,
            f"{gray.mean():.2f}", msg.header.frame_id])

        if self.detect:
            self.detect_marker(gray, msg.width, msg.height, t_stamp)

        if cv2 is not None and self.save_every > 0 and (t_recv - self.last_saved_rgb) >= self.save_every:
            self.last_saved_rgb = t_recv
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else img
            cv2.imwrite(os.path.join(self.out_dir, "frames", f"rgb_{t_stamp:.3f}.png"), bgr)

    def on_depth(self, msg: Image):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        latency = t_recv - t_stamp
        self.stats["depth"].update(t_recv, latency)
        self.check_clock(latency)

        if msg.encoding == "32FC1":
            dt, scale = np.float32, 1.0
        elif msg.encoding == "16UC1":
            dt, scale = np.uint16, 0.001
        else:
            self.get_logger().warn(f"Unexpected depth encoding {msg.encoding}", throttle_duration_sec=5.0)
            return
        bpp = np.dtype(dt).itemsize
        if msg.step < msg.width * bpp or len(msg.data) != msg.height * msg.step:
            self.get_logger().error(
                f"Invalid depth layout: {msg.width}x{msg.height}, step={msg.step}, "
                f"data length={len(msg.data)} (expected {msg.height * msg.step})")
            return

        self._depth_count += 1
        byte_offset, byte_length = -1, 0
        if self._raw_depth is not None and self.want_raw(self._depth_count, self._depth_raw_count):
            byte_offset = self._raw_depth.tell()
            self._raw_depth.write(msg.data)
            byte_length = len(msg.data)
            self._depth_raw_count += 1

        raw = np.frombuffer(msg.data, dtype=dt).reshape(msg.height, msg.step // bpp)[:, : msg.width]
        depth = raw.astype(np.float32) * scale
        if dt is np.uint16:
            depth[raw == 0] = np.nan
        depth[~np.isfinite(depth) | (depth < self.depth_min) | (depth > self.depth_max)] = np.nan
        self.latest_depth = (t_stamp, depth)

        h, w = depth.shape
        valid_frac = float(np.isfinite(depth).mean())
        c_med, c_std, _ = patch_stats(depth, h // 2 - 10, h // 2 + 11, w // 2 - 10, w // 2 + 11)
        k_med, k_std, k_n = patch_stats(depth, 20, 61, 20, 61)
        self.last_depth_info = (valid_frac, k_med)

        self._w["depth_meta"].writerow([
            f"{t_recv:.6f}", f"{t_stamp:.6f}", f"{latency:.6f}", msg.width, msg.height,
            msg.encoding, msg.step, byte_offset, byte_length, f"{valid_frac:.4f}",
            f"{c_med:.4f}", f"{c_std:.5f}", f"{k_med:.4f}", f"{k_std:.5f}", k_n])

        if cv2 is not None and self.save_every > 0 and (t_recv - self.last_saved_depth) >= self.save_every:
            self.last_saved_depth = t_recv
            mm = np.clip(np.nan_to_num(depth, nan=0.0) * 1000.0, 0, 65535).astype(np.uint16)
            cv2.imwrite(os.path.join(self.out_dir, "frames", f"depth_{t_stamp:.3f}.png"), mm)

    def depth_at(self, depth, u, v, fx, fy, cx, cy, r=2):
        ui, vi = int(round(u)), int(round(v))
        patch = depth[max(0, vi - r):vi + r + 1, max(0, ui - r):ui + r + 1]
        vals = patch[np.isfinite(patch)]
        if vals.size == 0:
            return NAN
        d = float(np.median(vals))
        if self.depth_radial:
            d /= math.sqrt(1.0 + ((u - cx) / fx) ** 2 + ((v - cy) / fy) ** 2)
        return d

    def detect_marker(self, gray, w, h, t_stamp):
        mask = (gray < self.dark_thr).astype(np.uint8)
        n, _, st, cen = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if n <= 1:
            self.detect_fail += 1
            return
        idx = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        area = int(st[idx, cv2.CC_STAT_AREA])
        if area < self.min_area:
            self.detect_fail += 1
            return
        u, v = cen[idx]
        fx, fy, cx, cy = self.intrinsics(w, h)

        depth_m, depth_dt = NAN, NAN
        ld = self.latest_depth
        if ld is not None:
            depth_dt = abs(t_stamp - ld[0])
            if depth_dt <= self.max_depth_dt and ld[1].shape == (h, w):
                depth_m = self.depth_at(ld[1], u, v, fx, fy, cx, cy)

        z_tof = self.last_height
        if math.isfinite(depth_m):
            d, src = depth_m, "depth"
        elif z_tof is not None:
            d, src = self.cam_h - z_tof, "tof"
        else:
            d, src = self.cam_h, "none"
        z_vision = self.cam_h - depth_m if math.isfinite(depth_m) else NAN

        x_w = (cy - v) * d / fy
        y_w = (cx - u) * d / fx
        self._w["detections"].writerow([
            f"{t_stamp:.6f}", f"{u:.2f}", f"{v:.2f}", area, f"{depth_m:.4f}",
            f"{depth_dt:.4f}", f"{z_vision:.4f}", f"{z_tof if z_tof is not None else NAN:.4f}",
            f"{d:.4f}", src, f"{x_w:.4f}", f"{y_w:.4f}"])

    def on_tof(self, msg: LaserScan):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.stats["tof"].update(t_recv, t_recv - t_stamp)

        r = msg.ranges[0] if len(msg.ranges) else NAN
        valid = math.isfinite(r) and msg.range_min <= r <= msg.range_max
        h_corr = NAN
        if valid:
            h_corr = r * math.cos(self.roll) * math.cos(self.pitch) - self.tof_offset
            self.last_height = h_corr
        else:
            self.tof_invalid += 1

        self._w["tof"].writerow([
            f"{t_recv:.6f}", f"{t_stamp:.6f}", r, int(valid),
            f"{self.roll:.4f}", f"{self.pitch:.4f}", f"{h_corr:.4f}"])

    def on_imu(self, msg: Imu):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.stats["imu"].update(t_recv, t_recv - t_stamp)

        q = msg.orientation
        if (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 0.5:
            self.roll, self.pitch = self.quat_to_roll_pitch(q.x, q.y, q.z, q.w)
            self.have_orientation = True

        a, g = msg.linear_acceleration, msg.angular_velocity
        self._w["imu"].writerow([
            f"{t_recv:.6f}", f"{t_stamp:.6f}", a.x, a.y, a.z, g.x, g.y, g.z,
            q.x, q.y, q.z, q.w])

    def on_baro(self, msg: FluidPressure):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.stats["baro"].update(t_recv, t_recv - t_stamp)
        P = msg.fluid_pressure
        if self.baro_ref is None:
            self.baro_buf.append(P)
            if len(self.baro_buf) >= self.baro_ref_n:
                self.baro_ref = float(np.mean(self.baro_buf))
                self.get_logger().info(f"baro ground reference = {self.baro_ref:.1f} Pa "
                                       f"(sample std {np.std(self.baro_buf):.2f} Pa)")
            h = NAN
        else:
            h = (self.baro_ref - P) / (1.225 * 9.80665)
            self.baro_height = h
        self._w["baro"].writerow([f"{t_recv:.6f}", f"{t_stamp:.6f}", f"{P:.3f}", f"{h:.4f}"])

    def on_mag(self, msg: MagneticField):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.stats["mag"].update(t_recv, t_recv - t_stamp)
        m = msg.magnetic_field
        norm = math.sqrt(m.x ** 2 + m.y ** 2 + m.z ** 2)
        self._w["mag"].writerow([f"{t_recv:.6f}", f"{t_stamp:.6f}", m.x, m.y, m.z, norm])

    def print_summary(self):
        s = self.stats
        vf, kmed = self.last_depth_info
        self.get_logger().info(
            f"rgb {s['image'].hz():5.1f}Hz lat {s['image'].mean_latency_ms():8.1f}ms "
            f"gap {s['image'].max_gap_ms():6.1f}ms | "
            f"depth {s['depth'].hz():5.1f}Hz valid {vf:.2f} corner {kmed:.3f}m | "
            f"tof {s['tof'].hz():5.1f}Hz bad {self.tof_invalid} | "
            f"imu {s['imu'].hz():5.1f}Hz orient={self.have_orientation} | "
            f"baro {s['baro'].hz():4.1f}Hz mag {s['mag'].hz():4.1f}Hz | "
            f"detect_fail {self.detect_fail} | h={self.last_height}")
        for f in self._files.values():
            f.flush()

    def destroy_node(self):
        for f in (self._raw_rgb, self._raw_depth):
            if f is not None:
                f.flush()
                f.close()
        for f in self._files.values():
            f.flush()
            f.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = SensorDataLogger()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.print_summary()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
