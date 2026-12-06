#!/usr/bin/env python3
import array
import os
import sys
import threading
import time

import cv2
import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import webcam_common as wc  # noqa: E402

FIXED = ('device', 'width', 'height', 'fps', 'fourcc')


class WebcamCamera(Node):
    def __init__(self):
        super().__init__('webcam_camera')
        any_type = ParameterDescriptor(dynamic_typing=True)
        self.cfg = {k: self.declare_parameter(k, v, any_type).value for k, v in wc.DEFAULTS.items()}
        profile = wc.parse_profile(self.declare_parameter('color_profile', '', any_type).value)
        if profile:
            self.cfg['width'], self.cfg['height'], self.cfg['fps'] = profile
        info_file = (self.declare_parameter('camera_info_file', '').value
                     or wc.intrinsics_file(self.cfg['width'], self.cfg['height']))
        require = bool(self.declare_parameter('require_calibration', True).value)
        image_topic = self.declare_parameter('image_topic', '/camera/camera/color/image_raw').value
        info_topic = self.declare_parameter('info_topic', '/camera/camera/color/camera_info').value
        self.offset = float(self.declare_parameter('stamp_offset_ms', 0.0).value) * 1e-3
        w, h = int(self.cfg['width']), int(self.cfg['height'])

        intr = wc.load_intrinsics(info_file)
        problem = None
        if intr is None:
            problem = f'no camera calibration: {info_file} does not exist'
        elif (intr['width'], intr['height']) != (w, h):
            problem = (f"{info_file} was calibrated at {intr['width']}x{intr['height']}, the camera runs at {w}x{h}")
        if problem and require:
            raise RuntimeError(f'{problem}. Run `ros2 run cam_testing webcam_checkerboard_calibrate.py '
                               f'--square-mm <size>` at {w}x{h} (WEBCAM.md step 4).')
        self.calibrated = problem is None
        if problem:
            f = 0.75 * w
            intr = {'K': [f, 0.0, w / 2, 0.0, f, h / 2, 0.0, 0.0, 1.0], 'D': [0.0] * 5}
            self.get_logger().error(f'{problem}: publishing a ROUGH camera model. LOOK AT THE PICTURE ONLY, '
                                    'do not calibrate the arena or fly with this.')
        self.info = CameraInfo()
        self.info.header.frame_id = wc.FRAME_ID
        self.info.width, self.info.height = w, h
        self.info.distortion_model = 'plumb_bob'
        self.info.k = intr['K']
        self.info.d = intr['D']
        self.info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        k = intr['K']
        self.info.p = [k[0], 0.0, k[2], 0.0, 0.0, k[4], k[5], 0.0, 0.0, 0.0, 1.0, 0.0]

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=2)
        self.pub_img = self.create_publisher(Image, image_topic, qos)
        self.pub_info = self.create_publisher(CameraInfo, info_topic, qos)

        self.cap = None
        self.device = None
        self.stop = threading.Event()
        self.open()
        self.add_on_set_parameters_callback(self.on_params)
        lens = f' (intrinsics {os.path.basename(info_file)}, fx {k[0]:.1f})' if self.calibrated else ''
        self.get_logger().info(f'publishing {image_topic} and {info_topic}{lens}')
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def open(self):
        selector = self.cfg['device']
        if str(selector).startswith('/') and not str(selector).startswith('/dev/'):
            self.device = str(selector)
        else:
            cam = wc.find_webcam(selector)
            self.device = cam['node']
            self.get_logger().info(f"webcam {self.device}: {cam['name']} (USB {cam['vid']}:{cam['pid']})")
        self.cap = wc.Capture(self.device, int(self.cfg['width']), int(self.cfg['height']), float(self.cfg['fps']),
                              str(self.cfg['fourcc']))
        if self.cap.is_device:
            bad = wc.apply_controls(self.device, self.cfg)
            if bad:
                self.get_logger().warn('settings not applied: ' + ', '.join(bad))
        self.get_logger().info(
            f"{self.cfg['width']}x{self.cfg['height']} @ {float(self.cfg['fps']):.0f} fps; autofocus "
            f"{self.cfg['autofocus']}, focus {self.cfg['focus']}, auto exposure {self.cfg['auto_exposure']}"
            + ('' if self.cfg['auto_exposure'] else f", exposure {self.cfg['exposure_ms']} ms")
            + f", gain {self.cfg['gain']}")

    def on_params(self, params):
        changed = {}
        for p in params:
            if p.name in FIXED or p.name in ('color_profile', 'camera_info_file', 'image_topic', 'info_topic'):
                return SetParametersResult(successful=False, reason=f'{p.name} needs a restart')
            if p.name == 'stamp_offset_ms':
                self.offset = float(p.value) * 1e-3
            elif p.name in wc.DEFAULTS:
                changed[p.name] = p.value
        if changed:
            self.cfg.update(changed)
            if self.cap is not None and self.cap.is_device:
                bad = wc.apply_controls(self.device, self.cfg)
                if bad:
                    self.get_logger().warn('settings not applied: ' + ', '.join(bad))
        return SetParametersResult(successful=True)

    def loop(self):
        n, fails, delays, hw_stamps, t0 = 0, 0, 0.0, 0, time.monotonic()
        while not self.stop.is_set() and rclpy.ok():
            ok, frame, t_cap = self.cap.read() if self.cap else (False, None, None)
            if self.stop.is_set() or not rclpy.ok():
                break
            if not ok or frame is None:
                fails += 1
                if fails % 30 == 20:
                    self.get_logger().error('no frames from the webcam: reopening (replugged? run attach_video.sh)')
                    try:
                        if self.cap:
                            self.cap.release()
                        self.cap = None
                        self.open()
                    except RuntimeError as e:
                        self.get_logger().error(str(e))
                time.sleep(0.05)
                continue
            fails = 0
            now_mono = time.monotonic()
            delay = 0.0 if t_cap is None else now_mono - t_cap
            stamp_ns = self.get_clock().now().nanoseconds - int((delay + self.offset) * 1e9)
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            msg = Image()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 10**9)
            msg.header.frame_id = wc.FRAME_ID
            msg.height, msg.width = rgb.shape[:2]
            msg.encoding = 'rgb8'
            msg.step = msg.width * 3
            msg.data = array.array('B', rgb.tobytes())
            self.info.header.stamp = msg.header.stamp
            try:
                self.pub_info.publish(self.info)
                self.pub_img.publish(msg)
            except Exception:
                break
            n += 1
            delays += delay
            hw_stamps += t_cap is not None
            if now_mono - t0 >= 5.0:
                fps = n / (now_mono - t0)
                src = (f'capture->publish {1000 * delays / max(1, hw_stamps):.0f} ms' if hw_stamps
                       else 'stamped on arrival')
                self.get_logger().info(f'{fps:.1f} fps, {src}')
                if fps < 0.8 * float(self.cfg['fps']):
                    self.get_logger().warn(
                        f"only {fps:.0f} of {float(self.cfg['fps']):.0f} fps. In dim light auto exposure slows the "
                        'camera: add light, or set auto_exposure false with exposure_ms below the frame time.')
                if not self.calibrated:
                    self.get_logger().error('UNCALIBRATED camera model: positions are wrong')
                n, delays, hw_stamps, t0 = 0, 0.0, 0, now_mono

    def close(self):
        self.stop.set()
        for _ in range(3):
            try:
                self.thread.join(timeout=2)
                break
            except KeyboardInterrupt:
                continue
        if self.cap is not None:
            self.cap.release()


def main():
    rclpy.init()
    try:
        node = WebcamCamera()
    except RuntimeError as e:
        print(f'\nwebcam_camera: {e}\n', file=sys.stderr)
        rclpy.try_shutdown()
        sys.exit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
