# gate_runner_sim

Simulasi navigasi otonom robot *differential drive* berbasis **kamera atas (overhead computer vision)** pada **ROS 2 Jazzy** dan **Gazebo Harmonic**. Robot melewati 10 gerbang pasangan bola hijau–merah secara berurutan, mengunjungi zona biru dan zona hijau, lalu berhenti di kotak finish dengan indikator LED yang berubah sesuai status misi.

> Proyek Middle Semester Exam — Mata Kuliah **Arsitektur Sistem Robot Cerdas (RET502)**
> Program Studi D4 Teknologi Rekayasa Robotika, Jurusan Teknik Elektro, Politeknik Negeri Batam.

## Anggota Kelompok

| No. | Nama |
|-----|------|
| 1 | Yasin Aprian |
| 2 | Nabila Maharani Syawitri |
| 3 | Raja Muhammad Aidilsyah |

## Fitur Utama

- **Estimasi pose robot** dari kamera atas: segmentasi HSV plat kuning + PCA untuk yaw (`kuning_pose`), atau marker ArUco ID 0 (`aruco_pose`).
- **Deteksi 10 gerbang** (bola hijau kiri, bola merah kanan) dan pengurutan melingkar dari titik start (`gate_detector`).
- **Deteksi zona biru, hijau, dan finish** serta kontrol LED robot di Gazebo (`zona_led`).
- **Kontroler proporsional 20 Hz** dengan titik masuk/keluar gerbang (`gate_controller`).
- **Peluncuran bertahap** (`TimerAction`) untuk menghindari *race condition* saat inisialisasi.

## Arsitektur Singkat

```
Gazebo Harmonic ──ros_gz_bridge──► /kamera_atas/image_raw, /camera_info, /clock
                                        │
      ┌─────────────────────────────────┼───────────────────────────┐
      ▼                                 ▼                           ▼
 kuning_pose / aruco_pose          gate_detector                 zona_led
   └► /robot_pose, TF               └► /gate_waypoints            └► /zona_waypoints, /led_warna
                         ╲                │                       ╱
                          ╲               ▼                      ╱
                           └────────► gate_controller ◄─────────┘
                                       └► /cmd_vel, /jejak, /zona_tercapai
                                       (service: /mulai, /berhenti)
```

## Struktur Repositori

```
.
├── README.md
├── LICENSE
├── .gitignore
├── docs/
│   └── SUBMISSION_CHECKLIST.md
└── gate_runner_sim/               # paket ROS 2 (ament_python)
    ├── package.xml · setup.py · setup.cfg
    ├── resource/                  # marker ament index
    ├── config/                    # (kosong; disiapkan untuk berkas *.yaml)
    ├── gate_runner_sim/           # node Python
    │   ├── aruco_pose.py · kuning_pose.py
    │   ├── gate_detector.py · zona_led.py · gate_controller.py
    ├── launch/                    # lapangan.launch.py · semua.launch.py
    ├── models/robot_gerbang/      # model.sdf · model_kuning.sdf · tekstur ArUco
    ├── worlds/                    # lapangan.sdf (aktif) + varian cadangan
    ├── rviz/lapangan.rviz
    ├── tools/                     # buat_world.py · buat_marker.py · uji_aruco.py
    └── test/                      # ament_copyright · flake8 · pep257
```

## Prasyarat

- Ubuntu 24.04 LTS
- ROS 2 Jazzy Jalisco
- Gazebo Harmonic beserta `ros_gz_sim` dan `ros_gz_bridge`
- Paket: `cv_bridge`, `python3-opencv`, `python3-numpy`, `tf2_ros`, `rviz2`

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-cv-bridge ros-jazzy-tf2-ros \
                 ros-jazzy-rviz2 python3-opencv python3-numpy
```

## Instalasi

```bash
mkdir -p ~/gerbang_ws_baru/src && cd ~/gerbang_ws_baru/src
git clone <URL-REPOSITORI-ANDA> .        # paket berada di src/gate_runner_sim
cd ~/gerbang_ws_baru
source /opt/ros/jazzy/setup.bash
colcon build --packages-select gate_runner_sim
source install/setup.bash
```

## Menjalankan Simulasi

**Langkah 0 — bersihkan proses lama (sebelum setiap sesi):**

```bash
pkill -f "ros2 launch"; pkill -f parameter_bridge; pkill -f rviz2; pkill -f "gz sim"; pkill -f ruby
pkill -f "gate_controller|gate_detector|kuning_pose|zona_led"
sleep 2
pgrep -af "gate_|kuning|zona_led|gz|ruby|rviz|parameter_bridge"   # harus kosong
```

**Terminal 1 — launch utama (world, robot, RViz2, seluruh node):**

```bash
cd ~/gerbang_ws_baru && source install/setup.bash
ros2 launch gate_runner_sim semua.launch.py
```

**Terminal 2 — GUI Gazebo (opsional, setelah Terminal 1 berjalan):**

```bash
source /opt/ros/jazzy/setup.bash
gz sim -g
```

**Terminal 3 — memulai misi:**

```bash
source /opt/ros/jazzy/setup.bash && source ~/gerbang_ws_baru/install/setup.bash
ros2 service call /mulai std_srvs/srv/Trigger
# menghentikan robot: ros2 service call /berhenti std_srvs/srv/Trigger
```

**Verifikasi node aktif:**

```bash
ros2 node list      # tiap node harus muncul 1 kali
```

### Argumen Launch

| Argumen | Default | Keterangan |
|---------|---------|------------|
| `gui` | `false` (`semua`) | `true` membuka GUI Gazebo bersama server |
| `rviz` | `true` | Menjalankan RViz2 dengan konfigurasi `lapangan.rviz` |
| `penanda` | `kuning` | `kuning` → plat kuning + PCA; `aruco` → marker ArUco ID 0 |

Contoh: `ros2 launch gate_runner_sim semua.launch.py penanda:=aruco gui:=true`

## Topik dan Service

| Nama | Tipe | Arah / Pemilik |
|------|------|----------------|
| `/kamera_atas/image_raw`, `/kamera_atas/camera_info` | `sensor_msgs/Image`, `CameraInfo` | Gazebo → ROS 2 |
| `/robot_pose` | `geometry_msgs/PoseStamped` | `kuning_pose` / `aruco_pose` |
| `/gate_waypoints`, `/gate_markers` | `PoseArray`, `MarkerArray` | `gate_detector` |
| `/zona_waypoints`, `/zona_markers`, `/robot_markers`, `/led_warna` | `PoseArray`, `MarkerArray`, `String` | `zona_led` |
| `/cmd_vel`, `/jejak`, `/zona_tercapai` | `Twist`, `Path`, `String` | `gate_controller` |
| `/mulai`, `/berhenti` | `std_srvs/Trigger` | `gate_controller` |

## Status LED per Fase Misi

| Fase | Event `/zona_tercapai` | LED |
|------|------------------------|-----|
| Mulai & gerbang 1–10 | `mulai` | Semua padam |
| Zona biru | `biru` → `biru_lewat` | Biru menyala, lalu padam |
| Zona hijau | `hijau` → `hijau_lewat` | Hijau menyala, lalu padam |
| Finish | `finish` | Merah menyala |

## Perkakas (`gate_runner_sim/tools/`)

| Skrip | Fungsi |
|-------|--------|
| `buat_world.py` | Membangkitkan berkas world `lapangan.sdf` |
| `buat_marker.py` | Membuat tekstur marker ArUco (`aruco_id0.png`) |
| `uji_aruco.py` | Menguji deteksi ArUco secara terpisah |

## Berkas World

`worlds/lapangan.sdf` merupakan world aktif yang dipakai oleh launch file. Berkas `lapangan_backup.sdf`, `lapangan_dengan_robot.sdf`, `lapangan_lama.sdf`, dan `lapangan_pagar_lama.sdf` disimpan sebagai arsip versi sebelumnya.

## Pengujian Kualitas Kode

```bash
cd ~/gerbang_ws_baru
colcon test --packages-select gate_runner_sim
colcon test-result --verbose
```

## Lisensi

Didistribusikan di bawah [MIT License](LICENSE).
