#!/usr/bin/env python3
"""Deteksi gerbang bola hijau-merah dari kamera atas, REALTIME.

Setiap frame kamera dihitung ulang. Frame yang tidak berisi tepat N pasangan
(misalnya bola tertutup tangan atau robot) diabaikan, jadi data valid terakhir
tetap dipakai. Gerbang baru ditulis ulang hanya kalau bergeser lebih dari
ambang_geser, supaya target tidak bergetar karena noise piksel.
"""
import math
import os

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Pose, PoseArray
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray

TINGGI_BOLA = 0.025
FOV = 1.0472


def rapikan(a):
    return math.atan2(math.sin(a), math.cos(a))


class GateDetector(Node):
    def __init__(self):
        super().__init__('gate_detector')
        self.declare_parameter('tinggi_kamera', 1.4)
        self.declare_parameter('jumlah_gerbang', 10)
        self.declare_parameter('lebar_maks', 0.45)
        self.declare_parameter('start_x', -0.55)
        self.declare_parameter('start_y', -0.50)
        self.declare_parameter('ambang_geser', 0.005)   # m
        self.declare_parameter('ambang_putar', 0.05)    # rad
        self.z = self.get_parameter('tinggi_kamera').value - TINGGI_BOLA
        self.n = self.get_parameter('jumlah_gerbang').value
        self.lebar_maks = self.get_parameter('lebar_maks').value
        self.sx = self.get_parameter('start_x').value
        self.sy = self.get_parameter('start_y').value
        self.ambang_geser = self.get_parameter('ambang_geser').value
        self.ambang_putar = self.get_parameter('ambang_putar').value

        self.bridge = CvBridge()
        self.K = None
        self.gerbang = []        # list of (cx, cy, yaw)
        self.sudah_kunci = False

        self.pub_pose = self.create_publisher(PoseArray, '/gate_waypoints', 10)
        self.pub_marker = self.create_publisher(MarkerArray, '/gate_markers', 10)
        self.create_subscription(CameraInfo, '/kamera_atas/camera_info', self.cb_info, 10)
        self.create_subscription(Image, '/kamera_atas/image_raw', self.cb_gambar, 10)
        self.create_timer(0.2, self.terbitkan)
        self.get_logger().info('gate_detector realtime siap')

    def cb_info(self, msg):
        if msg.k[0] > 0:
            self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    # ------------------------------------------------------------- pengolahan
    def cari_blob(self, mask):
        n, _, stat, cent = cv2.connectedComponentsWithStats(mask)
        hasil = []
        for i in range(1, n):
            if 150 <= stat[i, cv2.CC_STAT_AREA] <= 1200:
                hasil.append((float(cent[i][0]), float(cent[i][1])))
        return hasil

    def pasangkan(self, hij, mer):
        kandidat = []
        for i, g in enumerate(hij):
            for j, r in enumerate(mer):
                d = math.dist(g, r)
                if d <= self.lebar_maks:
                    kandidat.append((d, i, j))
        kandidat.sort()
        pakai_g, pakai_r, pasangan = set(), set(), []
        for _, i, j in kandidat:
            if i in pakai_g or j in pakai_r:
                continue
            pakai_g.add(i)
            pakai_r.add(j)
            pasangan.append((i, j))
        return pasangan

    def cb_gambar(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w = bgr.shape[:2]
        if self.K:
            fx, fy, cx, cy = self.K
        else:
            fx = fy = (w / 2) / math.tan(FOV / 2)
            cx, cy = w / 2, h / 2

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        hijau = cv2.inRange(hsv, (40, 120, 40), (80, 255, 255))
        merah = cv2.inRange(hsv, (0, 120, 40), (10, 255, 255)) | \
            cv2.inRange(hsv, (170, 120, 40), (179, 255, 255))
        hij_px = self.cari_blob(hijau)
        mer_px = self.cari_blob(merah)

        if not (len(hij_px) == len(mer_px) == self.n):
            if not self.sudah_kunci:
                self.get_logger().warn(
                    f'blob hijau={len(hij_px)} merah={len(mer_px)}, butuh {self.n}',
                    throttle_duration_sec=3.0)
            return

        def ke_lap(p):
            return ((p[0] - cx) * self.z / fx, (cy - p[1]) * self.z / fy)

        hij = [ke_lap(p) for p in hij_px]
        mer = [ke_lap(p) for p in mer_px]
        pasangan = self.pasangkan(hij, mer)
        if len(pasangan) != self.n:
            if not self.sudah_kunci:
                self.get_logger().warn(
                    f'hanya {len(pasangan)} pasangan dari {self.n}',
                    throttle_duration_sec=3.0)
            return

        daftar = []
        for i, j in pasangan:
            g, r = hij[i], mer[j]
            tx, ty = (g[0] + r[0]) / 2, (g[1] + r[1]) / 2
            lx, ly = g[0] - tx, g[1] - ty
            yaw = math.atan2(-lx, ly)          # F = (Ly, -Lx)
            daftar.append({'x': tx, 'y': ty, 'yaw': yaw,
                           'lebar': math.dist(g, r),
                           'g_px': hij_px[i], 'r_px': mer_px[j]})
        a0 = math.atan2(self.sy, self.sx)
        daftar.sort(key=lambda d: (a0 - math.atan2(d['y'], d['x'])) % (2 * math.pi))
        self.perbarui(daftar, bgr)

    def perbarui(self, daftar, bgr):
        if not self.gerbang:
            self.gerbang = [(d['x'], d['y'], d['yaw']) for d in daftar]
            self.sudah_kunci = True
            self.get_logger().info('gerbang pertama kali terdeteksi:')
            for n, d in enumerate(daftar, start=1):
                self.get_logger().info(
                    f"  {n:2d}  ({d['x']:+.3f}, {d['y']:+.3f})  "
                    f"{math.degrees(d['yaw']):+4.0f} deg  lebar {d['lebar']:.3f} m")
            for n, d in enumerate(daftar, start=1):
                g = tuple(int(v) for v in d['g_px'])
                r = tuple(int(v) for v in d['r_px'])
                m = ((g[0] + r[0]) // 2, (g[1] + r[1]) // 2)
                cv2.line(bgr, g, r, (255, 255, 0), 1)
                cv2.putText(bgr, str(n), (m[0] + 6, m[1] - 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            cv2.imwrite(os.path.expanduser('~/uji_gerbang.png'), bgr)
            return
        for n, d in enumerate(daftar, start=1):
            lama = self.gerbang[n - 1]
            geser = math.hypot(d['x'] - lama[0], d['y'] - lama[1])
            putar = abs(rapikan(d['yaw'] - lama[2]))
            if geser > self.ambang_geser or putar > self.ambang_putar:
                self.gerbang[n - 1] = (d['x'], d['y'], d['yaw'])
                self.get_logger().info(
                    f"gerbang {n} bergeser {geser * 100:.1f} cm -> "
                    f"({d['x']:+.3f}, {d['y']:+.3f}) {math.degrees(d['yaw']):+.0f} deg")

    # ------------------------------------------------------------ penerbitan
    def terbitkan(self):
        if not self.gerbang:
            return
        stamp = self.get_clock().now().to_msg()
        pa = PoseArray()
        pa.header.frame_id = 'lapangan'
        pa.header.stamp = stamp
        for x, y, yaw in self.gerbang:
            p = Pose()
            p.position.x, p.position.y = x, y
            p.orientation.z = math.sin(yaw / 2)
            p.orientation.w = math.cos(yaw / 2)
            pa.poses.append(p)
        self.pub_pose.publish(pa)

        ma = MarkerArray()

        def dasar(ns, mid, tipe):
            m = Marker()
            m.header.frame_id = 'lapangan'
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, mid, tipe, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        bola = dasar('tengah', 0, Marker.SPHERE_LIST)
        bola.scale.x = bola.scale.y = bola.scale.z = 0.03
        bola.color.r, bola.color.g, bola.color.a = 1.0, 1.0, 1.0
        rute = dasar('rute', 0, Marker.LINE_STRIP)
        rute.scale.x = 0.005
        rute.color.g, rute.color.b, rute.color.a = 1.0, 1.0, 1.0
        rute.points.append(Point(x=self.sx, y=self.sy, z=0.01))
        for n, (x, y, _) in enumerate(self.gerbang, start=1):
            bola.points.append(Point(x=x, y=y, z=0.02))
            rute.points.append(Point(x=x, y=y, z=0.01))
            t = dasar('nomor', n, Marker.TEXT_VIEW_FACING)
            t.pose.position.x, t.pose.position.y, t.pose.position.z = x, y, 0.08
            t.scale.z = 0.05
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = str(n)
            ma.markers.append(t)
        ma.markers += [bola, rute]
        self.pub_marker.publish(ma)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GateDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
