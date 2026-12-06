#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class ArucoDetect(Node):
    def __init__(self):
        super().__init__('aruco_detect')
        image_topic = self.declare_parameter('image_topic', '/camera/camera/color/image_raw').value
        info_topic = self.declare_parameter('info_topic', '/camera/camera/color/camera_info').value
        dict_name = self.declare_parameter('dictionary', 'DICT_4X4_50').value
        self.marker_length = float(self.declare_parameter('marker_length', 0.10).value)
        self.show = bool(self.declare_parameter('show_window', True).value)

        dict_id = getattr(cv2.aruco, dict_name, None)
        if dict_id is None:
            raise SystemExit(f'Unknown ArUco dictionary "{dict_name}"')
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(dict_id), cv2.aruco.DetectorParameters())

        h = self.marker_length / 2.0
        self.obj_pts = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
        self.K = None
        self.dist = None

        self.bridge = CvBridge()
        self.img_pub = self.create_publisher(Image, '/aruco/debug_image', 1)
        self.pose_pub = self.create_publisher(PoseArray, '/aruco/poses', 1)
        self.create_subscription(CameraInfo, info_topic, self.on_info, 1)
        self.create_subscription(Image, image_topic, self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f'{dict_name}, marker_length={self.marker_length} m, image={image_topic}')

    def on_info(self, msg):
        self.K = np.array(msg.k, np.float64).reshape(3, 3)
        self.dist = np.array(msg.d, np.float64) if len(msg.d) else np.zeros(5)

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        corners, ids, _ = self.detector.detectMarkers(frame)

        poses = PoseArray(header=msg.header)
        if ids is not None and len(ids):
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for c, i in zip(corners, ids.flatten()):
                text = f'id={i}'
                if self.K is not None:
                    ok, rvec, tvec = cv2.solvePnP(
                        self.obj_pts, c.reshape(4, 2), self.K, self.dist,
                        flags=cv2.SOLVEPNP_IPPE_SQUARE)
                    if ok:
                        cv2.drawFrameAxes(frame, self.K, self.dist, rvec, tvec,
                                          self.marker_length * 0.5)
                        poses.poses.append(self.to_pose(rvec, tvec))
                        t = tvec.flatten()
                        text += f' x={t[0]:.2f} y={t[1]:.2f} z={t[2]:.2f} m'
                self.get_logger().info(text, throttle_duration_sec=0.5)
        else:
            self.get_logger().info('no marker', throttle_duration_sec=2.0)

        self.pose_pub.publish(poses)
        self.img_pub.publish(self.bridge.cv2_to_imgmsg(frame, 'bgr8', header=msg.header))
        if self.show:
            cv2.imshow('aruco', frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                raise KeyboardInterrupt

    @staticmethod
    def to_pose(rvec, tvec):
        R, _ = cv2.Rodrigues(rvec)
        w = np.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
        if w > 1e-6:
            q = ((R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w),
                 (R[1, 0] - R[0, 1]) / (4 * w), w)
        else:
            i = int(np.argmax(np.diag(R)))
            j, k = (i + 1) % 3, (i + 2) % 3
            s = 2.0 * np.sqrt(max(1e-12, 1.0 + R[i, i] - R[j, j] - R[k, k]))
            v = [0.0, 0.0, 0.0]
            v[i] = s / 4.0
            v[j] = (R[j, i] + R[i, j]) / s
            v[k] = (R[k, i] + R[i, k]) / s
            q = (v[0], v[1], v[2], (R[k, j] - R[j, k]) / s)
        p = Pose()
        p.position.x, p.position.y, p.position.z = (float(x) for x in tvec.flatten())
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(x) for x in q)
        return p


def main():
    rclpy.init()
    node = ArucoDetect()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
