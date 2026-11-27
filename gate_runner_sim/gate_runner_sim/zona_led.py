#!/usr/bin/env python3
"""Zona (kotak hijau, biru, finish) + LED robot + badan robot untuk RViz.

Kotak dideteksi dari kamera atas lewat ukurannya yang besar. Dari dua kotak
biru, yang paling dekat titik start adalah finish.

LED robot (3 buah, dipasang di model.sdf dan juga digambar di RViz):
  biru  : menyala saat robot tiba di zona biru, padam setelah melewatinya
  hijau : menyala saat robot tiba di zona hijau, padam setelah melewatinya
  merah : menyala saat robot tiba di finish (hanya merah yang menyala)
Semua LED padam saat /mulai dipanggil. Pemicunya adalah event dari
gate_controller pada topik /zona_tercapai ('mulai', 'biru', 'biru_lewat',
'hijau', 'hijau_lewat', 'finish'), jadi LED selalu sinkron dengan keputusan
controller.
"""
import math
import queue
import shutil
import subprocess
import threading

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Pose, PoseArray
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

TINGGI_ZONA = 0.04
FOV = 1.0472
# Posisi y LED di badan robot (m, robot menghadap +x, y positif = kiri) dan
# warna saat nyala / redup. Harus sama dengan visual led_* di model.sdf.
LED = {
    'biru': {'y': 0.025, 'nyala': (0.1, 0.4, 1.0), 'redup': (0.0, 0.08, 0.3)},
    'hijau': {'y': 0.0, 'nyala': (0.0, 1.0, 0.0), 'redup': (0.0, 0.25, 0.0)},
    'merah': {'y': -0.025, 'nyala': (1.0, 0.0, 0.0), 'redup': (0.3, 0.0, 0.0)},
}


class LedGazebo:
    """Mengubah warna visual led_* di model robot pada Gazebo.

    Memakai servis /world/<world>/visual_config (gz.msgs.Visual) milik sistem
    UserCommands Gazebo. Perintah `gz service` memakan waktu +-1 detik per
    panggilan, jadi dijalankan berurutan di thread tersendiri supaya node
    tidak tersendat.
    """

    def __init__(self, world, logger):
        self.world = world
        self.log = logger
        self.antrean = queue.Queue()
        self.ada_gz = shutil.which('gz') is not None
        if not self.ada_gz:
            self.log.error("perintah 'gz' tidak ditemukan, LED Gazebo tidak "
                           "akan berubah (LED RViz tetap jalan)")
            return
        threading.Thread(target=self._kerja, daemon=True).start()

    def atur(self, nama, nyala):
        if self.ada_gz:
            self.antrean.put((nama, nyala))

    @staticmethod
    def _warna(rgb):
        return f'{{ r: {rgb[0]} g: {rgb[1]} b: {rgb[2]} a: 1.0 }}'

    def _kerja(self):
        while True:
            nama, nyala = self.antrean.get()
            rgb = LED[nama]['nyala' if nyala else 'redup']
            pancar = rgb if nyala else (0.0, 0.0, 0.0)
            req = (f'name: "led_{nama}" parent_name: "base_link" '
                   f'material {{ ambient {self._warna(rgb)} '
                   f'diffuse {self._warna(rgb)} '
                   f'emissive {self._warna(pancar)} }}')
            cmd = ['gz', 'service', '-s', f'/world/{self.world}/visual_config',
                   '--reqtype', 'gz.msgs.Visual',
                   '--reptype', 'gz.msgs.Boolean',
                   '--timeout', '3000', '--req', req]
            try:
                hasil = subprocess.run(cmd, capture_output=True, text=True,
                                       timeout=10)
                if hasil.returncode != 0 or 'true' not in hasil.stdout.lower():
                    self.log.warn(f'LED {nama} gagal diubah di Gazebo: '
                                  f'{(hasil.stdout + hasil.stderr).strip()[:150]}')
            except (subprocess.TimeoutExpired, OSError) as e:
                self.log.warn(f'LED {nama} gagal diubah di Gazebo: {e}')


class ZonaLed(Node):
    def __init__(self):
        super().__init__('zona_led')
        self.declare_parameter('tinggi_kamera', 1.4)
        self.declare_parameter('start_x', -0.55)
        self.declare_parameter('start_y', -0.50)
        self.declare_parameter('panjang_zona', 0.15)
        self.declare_parameter('lebar_zona', 0.10)
        self.declare_parameter('area_min', 3000)
        self.declare_parameter('area_maks', 6000)
        self.declare_parameter('ambang_geser', 0.005)
        self.declare_parameter('nama_world', 'lapangan')
        self.declare_parameter('led_gazebo', True)
        self.z = self.get_parameter('tinggi_kamera').value - TINGGI_ZONA
        self.sx = self.get_parameter('start_x').value
        self.sy = self.get_parameter('start_y').value
        self.pj = self.get_parameter('panjang_zona').value
        self.lb = self.get_parameter('lebar_zona').value
        self.area_min = self.get_parameter('area_min').value
        self.area_maks = self.get_parameter('area_maks').value
        self.ambang = self.get_parameter('ambang_geser').value

        self.bridge = CvBridge()
        self.K = None
        self.zona = {}          # 'biru', 'hijau', 'finish' -> (x, y)
        self.led = 'mati'
        self.nyala = {'biru': False, 'hijau': False, 'merah': False}
        self.led_gz = None
        if self.get_parameter('led_gazebo').value:
            self.led_gz = LedGazebo(self.get_parameter('nama_world').value,
                                    self.get_logger())
            for nama in LED:            # sinkronkan: semua LED padam saat node mulai
                self.led_gz.atur(nama, False)

        self.pub_zona = self.create_publisher(PoseArray, '/zona_waypoints', 10)
        self.pub_zmark = self.create_publisher(MarkerArray, '/zona_markers', 10)
        self.pub_rmark = self.create_publisher(MarkerArray, '/robot_markers', 10)
        self.pub_led = self.create_publisher(String, '/led_warna', 10)
        self.create_subscription(CameraInfo, '/kamera_atas/camera_info', self.cb_info, 10)
        self.create_subscription(Image, '/kamera_atas/image_raw', self.cb_gambar, 10)
        self.create_subscription(String, '/zona_tercapai', self.cb_event, 10)
        self.create_timer(0.1, self.terbitkan)
        self.get_logger().info('zona_led siap')

    def cb_info(self, msg):
        if msg.k[0] > 0:
            self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def blob_besar(self, mask):
        n, _, stat, cent = cv2.connectedComponentsWithStats(mask)
        hasil = []
        for i in range(1, n):
            if self.area_min <= stat[i, cv2.CC_STAT_AREA] <= self.area_maks:
                hasil.append((float(cent[i][0]), float(cent[i][1])))
        return hasil

    def cb_gambar(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w = bgr.shape[:2]
        if self.K:
            fx, fy, cx, cy = self.K
        else:
            fx = fy = (w / 2) / math.tan(FOV / 2)
            cx, cy = w / 2, h / 2
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        hij = self.blob_besar(cv2.inRange(hsv, (40, 120, 40), (80, 255, 255)))
        bir = self.blob_besar(cv2.inRange(hsv, (100, 120, 40), (130, 255, 255)))
        if len(hij) != 1 or len(bir) != 2:
            if len(self.zona) < 3:
                self.get_logger().warn(
                    f'kotak hijau={len(hij)} biru={len(bir)}, butuh 1 dan 2',
                    throttle_duration_sec=3.0)
            return

        def ke_lap(p):
            return ((p[0] - cx) * self.z / fx, (cy - p[1]) * self.z / fy)

        hijau = ke_lap(hij[0])
        biru = sorted((ke_lap(p) for p in bir),
                      key=lambda p: math.hypot(p[0] - self.sx, p[1] - self.sy))
        self.perbarui({'finish': biru[0], 'biru': biru[1], 'hijau': hijau})

    def perbarui(self, baru):
        if len(self.zona) < 3:
            self.zona = dict(baru)
            self.get_logger().info('zona terdeteksi:')
            for nama in ('biru', 'hijau', 'finish'):
                x, y = self.zona[nama]
                self.get_logger().info(f'  {nama:6s} ({x:+.3f}, {y:+.3f})')
            return
        for nama, (x, y) in baru.items():
            lx, ly = self.zona[nama]
            geser = math.hypot(x - lx, y - ly)
            if geser > self.ambang:
                self.zona[nama] = (x, y)
                self.get_logger().info(
                    f'zona {nama} bergeser {geser * 100:.1f} cm -> ({x:+.3f}, {y:+.3f})')

    # ---------------------------------------------------------------- LED
    def cb_event(self, msg):
        """Event dari gate_controller: tiba di zona, selesai melewati, mulai."""
        e = msg.data
        if e == 'mulai':
            self.semua_padam()
        elif e in ('biru', 'hijau'):            # tiba di zona -> LED nyala
            self.atur_led(e, True)
        elif e in ('biru_lewat', 'hijau_lewat'):    # selesai melewati -> LED padam
            self.atur_led(e.replace('_lewat', ''), False)
        elif e == 'finish':                     # hanya merah yang menyala
            self.atur_led('biru', False)
            self.atur_led('hijau', False)
            self.atur_led('merah', True)

    def atur_led(self, nama, nyala):
        """Nyalakan/padamkan satu LED (Gazebo + RViz). Tidak dikirim ulang bila
        statusnya sudah sama."""
        if self.nyala[nama] == nyala:
            return
        self.nyala[nama] = nyala
        self.get_logger().info(
            f"LED {nama} {'nyala' if nyala else 'padam'} "
            f"(biru={self.nyala['biru']}, hijau={self.nyala['hijau']}, "
            f"merah={self.nyala['merah']})")
        if self.led_gz:
            self.led_gz.atur(nama, nyala)
        self.pub_led.publish(String(data=nama if nyala else f'{nama}_padam'))

    def semua_padam(self):
        for nama in LED:
            self.atur_led(nama, False)

    # ------------------------------------------------------- penerbitan RViz
    def marker(self, frame, ns, mid, tipe, stamp=None):
        m = Marker()
        m.header.frame_id = frame
        if stamp is not None:
            m.header.stamp = stamp
        m.ns, m.id, m.type, m.action = ns, mid, tipe, Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def terbitkan(self):
        # badan robot + LED (menempel di frame 'robot', stamp 0 = TF terbaru)
        badan = self.marker('robot', 'robot', 0, Marker.CUBE)
        badan.pose.position.z = 0.02
        badan.scale.x, badan.scale.y, badan.scale.z = 0.12, 0.09, 0.03
        badan.color.r = badan.color.g = badan.color.b = 0.9
        badan.color.a = 1.0
        ra = MarkerArray()
        ra.markers = [badan]
        # tiga LED di bagian depan robot: biru (kiri), hijau, merah (kanan)
        for mid, (nama, konf) in enumerate(LED.items(), start=1):
            led = self.marker('robot', 'robot', mid, Marker.SPHERE)
            led.pose.position.x = 0.052
            led.pose.position.y = konf['y']
            led.pose.position.z = 0.04
            led.scale.x = led.scale.y = led.scale.z = 0.015
            led.color.r, led.color.g, led.color.b = \
                konf['nyala'] if self.nyala[nama] else konf['redup']
            led.color.a = 1.0
            ra.markers.append(led)
        self.pub_rmark.publish(ra)

        if len(self.zona) < 3:
            return
        stamp = self.get_clock().now().to_msg()
        pa = PoseArray()
        pa.header.frame_id = 'lapangan'
        pa.header.stamp = stamp
        za = MarkerArray()
        warna = {'biru': (0.0, 0.3, 1.0), 'hijau': (0.0, 0.8, 0.0),
                 'finish': (0.4, 0.7, 1.0)}
        for k, nama in enumerate(('biru', 'hijau', 'finish')):
            x, y = self.zona[nama]
            p = Pose()
            p.position.x, p.position.y = x, y
            p.orientation.w = 1.0
            pa.poses.append(p)
            kotak = self.marker('lapangan', 'zona', k, Marker.CUBE, stamp)
            kotak.pose.position.x, kotak.pose.position.y = x, y
            kotak.pose.position.z = 0.02
            kotak.scale.x, kotak.scale.y, kotak.scale.z = self.pj, self.lb, 0.04
            kotak.color.r, kotak.color.g, kotak.color.b = warna[nama]
            kotak.color.a = 0.9
            teks = self.marker('lapangan', 'zona_nama', k, Marker.TEXT_VIEW_FACING, stamp)
            teks.pose.position.x, teks.pose.position.y = x, y
            teks.pose.position.z = 0.07
            teks.scale.z = 0.04
            teks.color.r = teks.color.g = teks.color.b = teks.color.a = 1.0
            teks.text = nama.upper()
            za.markers += [kotak, teks]
        self.pub_zona.publish(pa)
        self.pub_zmark.publish(za)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ZonaLed()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
