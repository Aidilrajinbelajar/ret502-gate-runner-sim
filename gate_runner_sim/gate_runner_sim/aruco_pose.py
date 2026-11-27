#!/usr/bin/env python3
"""Deteksi marker ArUco di atas robot dari kamera atas -> pose robot di lapangan."""
import math

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster

TINGGI_MARKER = 0.0555   # tinggi permukaan marker dari lantai (m)
FOV = 1.0472             # cadangan kalau camera_info kosong


class ArucoPose(Node):
    def __init__(self):
        super().__init__('aruco_pose')
        self.declare_parameter('id_marker', 0)
        self.declare_parameter('tinggi_kamera', 1.4)
        self.declare_parameter('offset_yaw_deg', 0.0)
        self.id_marker = self.get_parameter('id_marker').value
        self.z = self.get_parameter('tinggi_kamera').value - TINGGI_MARKER
        self.offset = math.radians(self.get_parameter('offset_yaw_deg').value)

        self.bridge = CvBridge()
        self.info = None
        self.total = 0
        self.berhasil = 0

        kamus = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            param = cv2.aruco.DetectorParameters()
            param.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            param.perspectiveRemoveIgnoredMarginPerCell = 0.3
            param.perspectiveRemovePixelPerCell = 10
            detektor = cv2.aruco.ArucoDetector(kamus, param)
            self.deteksi = detektor.detectMarkers
        else:
            param = cv2.aruco.DetectorParameters_create()
            param.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            param.perspectiveRemoveIgnoredMarginPerCell = 0.3
            param.perspectiveRemovePixelPerCell = 10
            self.deteksi = lambda img: cv2.aruco.detectMarkers(
                img, kamus, parameters=param)

        self.pub_pose = self.create_publisher(PoseStamped, '/robot_pose', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(
            CameraInfo, '/kamera_atas/camera_info', self.cb_info, 1)
        self.create_subscription(
            Image, '/kamera_atas/image_raw', self.cb_gambar, 1)
        self.get_logger().info('aruco_pose siap, menunggu gambar kamera...')
        self.create_timer(5.0, self.lapor)

    def cb_info(self, msg):
        self.info = msg

    def lapor(self):
        if self.total:
            persen = 100.0 * self.berhasil / self.total
            self.get_logger().info(
                f'statistik deteksi: {self.berhasil}/{self.total} frame ({persen:.0f}%)')
        self.total = 0
        self.berhasil = 0

    def cb_gambar(self, msg):
        if self.info is None:
            return
        fx, fy = self.info.k[0], self.info.k[4]
        cx, cy = self.info.k[2], self.info.k[5]
        if fx <= 0:   # cadangan: hitung dari FOV
            fx = fy = (msg.width / 2) / math.tan(FOV / 2)
            cx, cy = msg.width / 2, msg.height / 2

        gray = self.bridge.imgmsg_to_cv2(msg, 'mono8')
        sudut, ids, _ = self.deteksi(gray)
        self.total += 1
        if ids is None or self.id_marker not in ids.flatten():
            self.get_logger().warn('marker tidak terlihat',
                                   throttle_duration_sec=2.0)
            return
        idx = list(ids.flatten()).index(self.id_marker)
        p = sudut[idx].reshape(4, 2)
        self.berhasil += 1

        # posisi: pusat marker, piksel -> meter (sumbu y gambar ke bawah)
        u, v = p.mean(axis=0)
        x = (u - cx) * self.z / fx
        y = (cy - v) * self.z / fy

        # arah: sisi atas marker (sudut 0->1 dan 3->2), dirata-rata
        vx = (p[1][0] - p[0][0]) + (p[2][0] - p[3][0])
        vy = (p[1][1] - p[0][1]) + (p[2][1] - p[3][1])
        yaw = math.atan2(-vy, vx) + self.offset
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))   # rapikan ke -pi..pi

        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = 'lapangan'
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        self.pub_pose.publish(pose)

        t = TransformStamped()
        t.header = pose.header
        t.child_frame_id = 'robot'
        t.transform.translation.x = float(x)
        t.transform.translation.y = float(y)
        t.transform.rotation = pose.pose.orientation
        self.tf.sendTransform(t)

        self.get_logger().info(
            f'robot: x={x:.3f} m  y={y:.3f} m  yaw={math.degrees(yaw):.1f} derajat',
            throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = ArucoPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
