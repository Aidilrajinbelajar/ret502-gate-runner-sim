#!/usr/bin/env python3
"""Deteksi penanda KUNING di atas robot dari kamera atas -> pose robot di lapangan.

Pengganti aruco_pose untuk robot yang marker ArUco-nya diganti plat kuning.
Keluarannya sama persis dengan aruco_pose, jadi node lain tidak perlu diubah:
  /robot_pose  (PoseStamped, frame 'lapangan')
  TF           lapangan -> robot

Posisi : titik berat piksel kuning (piksel -> meter).
Arah   : sumbu utama (PCA) piksel kuning. Plat kuning berupa persegi panjang
         dengan sisi panjang searah depan robot. Sumbu utama hanya memberi
         arah modulo 180 derajat, jadi dari dua kemungkinan (t dan t + 180)
         dipilih yang paling dekat dengan arah sebelumnya. Arah awal adalah
         start_yaw (arah robot saat spawn). Robot paling cepat berputar
         +-0,15 rad per frame (w_maks 1,5 rad/s, kamera 10 Hz), jauh di
         bawah 90 derajat, sehingga pilihan ini tidak akan terbalik.
"""
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster

TINGGI_PENANDA = 0.0555   # tinggi permukaan plat dari lantai (m), sama dengan marker
FOV = 1.0472              # cadangan kalau camera_info kosong
HSV_BAWAH = (15, 80, 80)  # kuning pada skala HSV OpenCV (H 0-179)
HSV_ATAS = (40, 255, 255)


def rapikan(a):
    return math.atan2(math.sin(a), math.cos(a))


def hitung_pose(bgr, fx, fy, cx, cy, z, yaw_acuan, area_min=150):
    """Gambar BGR -> (x, y, yaw, area_piksel) di lapangan, atau None.

    x, y dalam meter (sumbu y gambar ke bawah dibalik), yaw dalam radian.
    yaw_acuan dipakai untuk memilih satu dari dua arah kandidat.
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_BAWAH, HSV_ATAS)
    n, label, stat, _ = cv2.connectedComponentsWithStats(mask)
    if n < 2:
        return None
    k = 1 + int(np.argmax(stat[1:, cv2.CC_STAT_AREA]))      # blob kuning terbesar
    area = int(stat[k, cv2.CC_STAT_AREA])
    if area < area_min:
        return None

    x0, y0 = stat[k, cv2.CC_STAT_LEFT], stat[k, cv2.CC_STAT_TOP]
    w, h = stat[k, cv2.CC_STAT_WIDTH], stat[k, cv2.CC_STAT_HEIGHT]
    v, u = np.nonzero(label[y0:y0 + h, x0:x0 + w] == k)
    X = (u + x0 - cx) * z / fx
    Y = (cy - (v + y0)) * z / fy
    mx, my = X.mean(), Y.mean()
    dx, dy = X - mx, Y - my
    cxx, cyy, cxy = (dx * dx).mean(), (dy * dy).mean(), (dx * dy).mean()

    sel = math.sqrt(((cxx - cyy) / 2) ** 2 + cxy ** 2)
    lam1, lam2 = (cxx + cyy) / 2 + sel, (cxx + cyy) / 2 - sel
    if lam2 <= 0 or lam1 / lam2 < 1.3:
        yaw = yaw_acuan          # bentuk hampir bujur sangkar -> arah tidak bisa dipercaya
    else:
        yaw = 0.5 * math.atan2(2 * cxy, cxx - cyy)           # sumbu panjang
        if abs(rapikan(yaw - yaw_acuan)) > math.pi / 2:       # pilih arah terdekat
            yaw += math.pi
        yaw = rapikan(yaw)
    return float(mx), float(my), yaw, area


class KuningPose(Node):
    def __init__(self):
        super().__init__('kuning_pose')
        self.declare_parameter('tinggi_kamera', 1.4)
        self.declare_parameter('tinggi_penanda', TINGGI_PENANDA)
        self.declare_parameter('start_yaw', 1.5708)     # sama dengan -Y saat spawn
        self.declare_parameter('area_min', 150)
        self.z = (self.get_parameter('tinggi_kamera').value
                  - self.get_parameter('tinggi_penanda').value)
        self.yaw = self.get_parameter('start_yaw').value
        self.area_min = self.get_parameter('area_min').value

        self.bridge = CvBridge()
        self.info = None
        self.total = 0
        self.berhasil = 0

        self.pub_pose = self.create_publisher(PoseStamped, '/robot_pose', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(
            CameraInfo, '/kamera_atas/camera_info', self.cb_info, 1)
        self.create_subscription(
            Image, '/kamera_atas/image_raw', self.cb_gambar, 1)
        self.get_logger().info('kuning_pose siap, menunggu gambar kamera...')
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

        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.total += 1
        hasil = hitung_pose(bgr, fx, fy, cx, cy, self.z, self.yaw, self.area_min)
        if hasil is None:
            self.get_logger().warn('penanda kuning tidak terlihat',
                                   throttle_duration_sec=2.0)
            return
        self.berhasil += 1
        x, y, yaw, _ = hasil
        self.yaw = yaw

        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = 'lapangan'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        self.pub_pose.publish(pose)

        t = TransformStamped()
        t.header = pose.header
        t.child_frame_id = 'robot'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.rotation = pose.pose.orientation
        self.tf.sendTransform(t)

        self.get_logger().info(
            f'robot: x={x:.3f} m  y={y:.3f} m  yaw={math.degrees(yaw):.1f} derajat',
            throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = KuningPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
