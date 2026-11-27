#!/usr/bin/env python3
"""Uji deteksi ArUco: ambil 1 gambar kamera atas, deteksi marker, simpan hasil."""
import math
import os

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

# harus sama dengan tools/buat_world.py
TINGGI_KAMERA = 1.4
TINGGI_MARKER = 0.0555      # tinggi permukaan marker dari lantai (m)
FOV = 1.0472


class UjiAruco(Node):
    def __init__(self):
        super().__init__('uji_aruco')
        self.bridge = CvBridge()
        self.selesai = False
        self.create_subscription(Image, '/kamera_atas/image_raw', self.cb, 1)

    def cb(self, msg):
        if self.selesai:
            return
        self.selesai = True
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        asli = img.copy()
        tinggi_px, lebar_px = img.shape[:2]
        kamus = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            det = cv2.aruco.ArucoDetector(kamus, cv2.aruco.DetectorParameters())
            sudut, ids, _ = det.detectMarkers(img)
        else:
            param = cv2.aruco.DetectorParameters_create()
            sudut, ids, _ = cv2.aruco.detectMarkers(img, kamus, parameters=param)

        print(f'Ukuran gambar: {lebar_px} x {tinggi_px}')
        if ids is None:
            print('TIDAK ADA marker terdeteksi')
            cv2.imwrite(os.path.expanduser('~/uji_aruco.png'), img)
            print('Gambar disimpan: ~/uji_aruco.png')
            return

        fx = (lebar_px / 2) / math.tan(FOV / 2)     # panjang fokus (piksel)
        z = TINGGI_KAMERA - TINGGI_MARKER
        for c, i in zip(sudut, ids.flatten()):
            p = c.reshape(4, 2)
            u, v = p.mean(axis=0)
            x = (u - lebar_px / 2) * z / fx
            y = (tinggi_px / 2 - v) * z / fx
            # arah "sisi atas marker" (sudut 0 -> 1) di sistem lapangan (y ke atas)
            dx, dy = p[1] - p[0]
            ang = math.degrees(math.atan2(-dy, dx))
            sisi = math.dist(p[0], p[1])
            print(f'ID {i}: pusat piksel ({u:.1f}, {v:.1f}), ukuran sisi {sisi:.1f} px')
            print(f'   posisi lapangan: x = {x:.3f} m, y = {y:.3f} m')
            print(f'   sudut sisi atas marker: {ang:.1f} derajat')

        cv2.aruco.drawDetectedMarkers(img, sudut, ids)
        cv2.imwrite(os.path.expanduser('~/uji_aruco.png'), img)
        # potongan bersih di sekitar marker, diperbesar 4x
        u, v = int(u), int(v)
        potong = asli[max(v - 60, 0):v + 60, max(u - 60, 0):u + 60]
        potong = cv2.resize(potong, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
        cv2.imwrite(os.path.expanduser('~/uji_aruco_zoom.png'), potong)
        print('Gambar disimpan: ~/uji_aruco.png dan ~/uji_aruco_zoom.png')


def main():
    rclpy.init()
    node = UjiAruco()
    while rclpy.ok() and not node.selesai:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
