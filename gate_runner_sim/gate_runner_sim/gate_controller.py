#!/usr/bin/env python3
"""Controller: gerbang 1..N, lalu zona biru, zona hijau, dan finish. REALTIME.

Tiap gerbang punya dua titik tujuan: titik 'masuk' (sedikit sebelum gerbang,
searah jalur) lalu titik tengah gerbang. Setelah gerbang terakhir ada titik
'keluar', lalu tengah zona biru, zona hijau, dan kotak finish. Posisi gerbang
dan zona diperbarui terus dari /gate_waypoints dan /zona_waypoints.
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger

# titik lewat di SAMPING kotak (kotak padat). Offset terhadap pusat kotak:
# (nama, indeks kotak [0 biru, 1 hijau, 2 finish], offset x, offset y, jenis)
TITIK_ZONA = [
    ('zona biru', 0, 0.19, -0.15, 'zona'),
    ('lewat biru', 0, -0.12, -0.15, None),
    ('zona hijau', 1, 0.0, 0.14, 'zona'),
    ('lewat hijau', 1, -0.17, 0.14, None),
    ('finish', 2, 0.19, 0.0, 'zona'),
]


# titik tujuan yang mengirim event ke LED robot (topik /zona_tercapai)
EVENT_LED = {
    'zona biru': 'biru',          # tiba di zona biru   -> LED biru nyala
    'lewat biru': 'biru_lewat',   # selesai melewati    -> LED biru padam
    'zona hijau': 'hijau',
    'lewat hijau': 'hijau_lewat',
    'finish': 'finish',           # LED merah nyala (biru, hijau sudah padam)
}


def rapikan(a):
    return math.atan2(math.sin(a), math.cos(a))


def batasi(nilai, batas):
    return max(-batas, min(batas, nilai))


class GateController(Node):
    def __init__(self):
        super().__init__('gate_controller')
        self.declare_parameter('v_maks', 0.15)             # m/s
        self.declare_parameter('w_maks', 1.5)              # rad/s
        self.declare_parameter('kp_arah', 2.0)
        self.declare_parameter('jarak_masuk', 0.13)        # titik masuk sebelum gerbang (m)
        self.declare_parameter('toleransi_gerbang', 0.04)  # m
        self.declare_parameter('toleransi_masuk', 0.06)    # m
        self.declare_parameter('toleransi_zona', 0.04)     # m
        self.declare_parameter('batas_data', 0.6)          # detik
        self.v_maks = self.get_parameter('v_maks').value
        self.w_maks = self.get_parameter('w_maks').value
        self.kp = self.get_parameter('kp_arah').value
        self.jarak_masuk = self.get_parameter('jarak_masuk').value
        self.tol_gerbang = self.get_parameter('toleransi_gerbang').value
        self.tol_masuk = self.get_parameter('toleransi_masuk').value
        self.tol_zona = self.get_parameter('toleransi_zona').value
        self.batas_data = self.get_parameter('batas_data').value

        self.pose = None        # (x, y, yaw, stamp)
        self.t_gerbang = []     # masuk/gerbang/keluar: (x, y, nama, jenis)
        self.t_zona = []        # zona biru, zona hijau, finish
        self.titik = []         # gabungan keduanya
        self.idx = 0
        self.jalan = False
        self.waktu_mulai = None
        self.jejak = Path()
        self.jejak.header.frame_id = 'lapangan'

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_jejak = self.create_publisher(Path, '/jejak', 10)
        # event untuk LED robot: 'mulai' + nilai EVENT_LED
        self.pub_event = self.create_publisher(String, '/zona_tercapai', 10)
        self.create_subscription(PoseStamped, '/robot_pose', self.cb_pose, 10)
        self.create_subscription(PoseArray, '/gate_waypoints', self.cb_gerbang, 10)
        self.create_subscription(PoseArray, '/zona_waypoints', self.cb_zona, 10)
        self.create_service(Trigger, '/mulai', self.srv_mulai)
        self.create_service(Trigger, '/berhenti', self.srv_berhenti)
        self.create_timer(0.05, self.kendali)    # 20 Hz
        self.get_logger().info(
            'gate_controller siap. Mulai dengan: ros2 service call /mulai std_srvs/srv/Trigger')

    # ---------------------------------------------------------------- data masuk
    def cb_pose(self, msg):
        q = msg.pose.orientation
        yaw = 2 * math.atan2(q.z, q.w)
        self.pose = (msg.pose.position.x, msg.pose.position.y, yaw, msg.header.stamp)
        if self.jalan:
            p = msg.pose.position
            if not self.jejak.poses or math.dist(
                    (p.x, p.y), (self.jejak.poses[-1].pose.position.x,
                                 self.jejak.poses[-1].pose.position.y)) > 0.01:
                self.jejak.poses.append(msg)
                self.pub_jejak.publish(self.jejak)

    def cb_gerbang(self, msg):
        a = self.jarak_masuk
        titik = []
        fx = fy = gx = gy = 0.0
        for n, p in enumerate(msg.poses, start=1):
            yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
            fx, fy = math.cos(yaw), math.sin(yaw)
            gx, gy = p.position.x, p.position.y
            titik.append((gx - a * fx, gy - a * fy, f'masuk {n}', None))
            titik.append((gx, gy, f'gerbang {n}', n))
        if titik:
            titik.append((gx + a * fx, gy + a * fy, 'keluar', None))
            self.t_gerbang = titik
            self.susun()

    def cb_zona(self, msg):
        if len(msg.poses) < 3:
            return
        self.t_zona = [(msg.poses[k].position.x + ox, msg.poses[k].position.y + oy,
                        nama, jenis)
                       for nama, k, ox, oy, jenis in TITIK_ZONA]
        self.susun()

    def susun(self):
        if not self.t_gerbang or not self.t_zona:
            return
        baru = self.t_gerbang + self.t_zona
        if not self.titik:
            self.titik = baru
            self.get_logger().info(f'{len(baru)} titik tujuan siap')
            return
        if len(baru) != len(self.titik):
            self.get_logger().warn('jumlah titik berubah, update diabaikan',
                                   throttle_duration_sec=3.0)
            return
        mulai = self.idx if self.jalan else 0     # yang sudah dilewati tidak dilaporkan
        for k in range(mulai, len(baru)):
            d = math.dist(baru[k][:2], self.titik[k][:2])
            if d > 0.01:
                self.get_logger().info(
                    f'{baru[k][2]} bergeser {d * 100:.1f} cm, target diperbarui')
        self.titik = baru

    # ------------------------------------------------------------------ layanan
    def srv_mulai(self, req, res):
        if not self.t_gerbang:
            res.success, res.message = False, 'gerbang belum diterima dari gate_detector'
        elif not self.t_zona:
            res.success, res.message = False, 'zona belum diterima dari zona_led'
        elif self.pose is None:
            res.success, res.message = False, 'pose robot belum ada (aruco_pose jalan?)'
        else:
            self.idx = 0
            self.jejak.poses.clear()
            self.waktu_mulai = self.get_clock().now()
            self.jalan = True
            self.pub_event.publish(String(data='mulai'))
            res.success, res.message = True, f'mulai: {len(self.titik)} titik tujuan'
        self.get_logger().info(res.message)
        return res

    def srv_berhenti(self, req, res):
        self.jalan = False
        self.berhenti()
        res.success, res.message = True, 'robot dihentikan'
        self.get_logger().info(res.message)
        return res

    def berhenti(self):
        self.pub_cmd.publish(Twist())

    # ------------------------------------------------------------- loop kontrol
    def kendali(self):
        if not self.jalan or self.pose is None:
            return
        x, y, yaw, stamp = self.pose
        umur = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-9
        if umur > self.batas_data:
            self.berhenti()
            self.get_logger().warn(f'pose terlalu lama ({umur:.1f} s), robot berhenti',
                                   throttle_duration_sec=2.0)
            return

        tx, ty, nama, jenis = self.titik[self.idx]
        dx, dy = tx - x, ty - y
        jarak = math.hypot(dx, dy)
        if jenis == 'zona':
            tol = self.tol_zona
        elif jenis is not None:
            tol = self.tol_gerbang
        else:
            tol = self.tol_masuk

        if jarak < tol:
            if jenis is not None or nama == 'keluar':
                self.get_logger().info(
                    f'tiba di {nama}  (jarak ke titik {jarak * 100:.1f} cm)')
            if nama in EVENT_LED:   # zona biru/hijau, lewat biru/hijau, finish -> LED
                self.pub_event.publish(String(data=EVENT_LED[nama]))
            self.idx += 1
            if self.idx >= len(self.titik):
                self.jalan = False
                self.berhenti()
                lama = (self.get_clock().now() - self.waktu_mulai).nanoseconds * 1e-9
                self.get_logger().info(f'SELESAI dalam {lama:.1f} detik')
            return

        err = rapikan(math.atan2(dy, dx) - yaw)
        cmd = Twist()
        cmd.angular.z = batasi(self.kp * err, self.w_maks)
        cmd.linear.x = self.v_maks * max(0.0, 1.0 - abs(err) / 0.9)
        self.pub_cmd.publish(cmd)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GateController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError):
        pass
    finally:
        try:
            node.berhenti()      # jangan tinggalkan robot dengan perintah terakhir
            time.sleep(0.3)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
