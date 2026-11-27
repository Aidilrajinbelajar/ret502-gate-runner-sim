#!/usr/bin/env python3
"""Generator world lapangan 150x150 cm: lantai, bola gerbang, kotak zona."""
import os

# ---------------- PARAMETER (ubah di sini kalau layout berubah) ----------------
LEBAR_GERBANG = 0.26   # jarak bola hijau-merah (m)
RADIUS_BOLA = 0.025    # bola diameter 5 cm

# (x_tengah, y_tengah, arah). arah: 'atas' = robot lewat ke +y,
# 'kanan' = robot lewat ke +x, 'bawah' = robot lewat ke -y
GERBANG = [
    (-0.55, -0.25, 'atas'),
    (-0.45,  0.00, 'atas'),
    (-0.55,  0.25, 'atas'),
    (-0.30,  0.55, 'kanan'),
    (-0.10,  0.55, 'kanan'),
    ( 0.10,  0.55, 'kanan'),
    ( 0.30,  0.55, 'kanan'),
    ( 0.55,  0.25, 'bawah'),
    ( 0.55,  0.00, 'bawah'),
    ( 0.55, -0.25, 'bawah'),
]

# (nama, x, y, warna RGB)
ZONA = [
    ('zona_biru',  0.36, -0.40, (0.0, 0.2, 1.0)),
    ('zona_hijau', 0.12, -0.66, (0.0, 0.8, 0.0)),
    ('finish_biru', -0.52, -0.66, (0.0, 0.2, 1.0)),
]
UKURAN_ZONA = (0.15, 0.10)   # panjang x lebar (m)
TINGGI_KOTAK = 0.04          # kotak padat, tidak boleh diinjak

# 3 bola penanda di samping kotak finish (oranye, supaya tidak dikira gerbang)
ORANYE = (1.0, 0.4, 0.0)
PENANDA_FINISH = [(-0.40, -0.60), (-0.40, -0.66), (-0.40, -0.72)]

HIJAU = (0.0, 0.8, 0.0)
MERAH = (0.9, 0.0, 0.0)
# -------------------------------------------------------------------------------

HEADER = """<?xml version="1.0" ?>
<sdf version="1.10">
  <world name="lapangan">

    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light type="directional" name="matahari">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 3 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.3 -1</direction>
    </light>

    <model name="lantai">
      <static>true</static>
      <pose>0 0 -0.01 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>1.5 1.5 0.02</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>1.5 1.5 0.02</size></box></geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""

FOOTER = """
  </world>
</sdf>
"""


def bola(nama, x, y, rgb):
    r, g, b = rgb
    return f"""
    <model name="{nama}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {RADIUS_BOLA} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><sphere><radius>{RADIUS_BOLA}</radius></sphere></geometry>
        </collision>
        <visual name="visual">
          <geometry><sphere><radius>{RADIUS_BOLA}</radius></sphere></geometry>
          <material>
            <ambient>{r} {g} {b} 1</ambient>
            <diffuse>{r} {g} {b} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def zona(nama, x, y, rgb):
    r, g, b = rgb
    p, l = UKURAN_ZONA
    return f"""
    <model name="{nama}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {TINGGI_KOTAK / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{p} {l} {TINGGI_KOTAK}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{p} {l} {TINGGI_KOTAK}</size></box></geometry>
          <material>
            <ambient>{r} {g} {b} 1</ambient>
            <diffuse>{r} {g} {b} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def cakram(nama, x, y, rgb):
    """Lingkaran datar (visual saja), bisa diinjak robot."""
    r, g, b = rgb
    return f"""
    <model name="{nama}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0.001 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><cylinder><radius>{RADIUS_BOLA}</radius><length>0.002</length></cylinder></geometry>
          <material>
            <ambient>{r} {g} {b} 1</ambient>
            <diffuse>{r} {g} {b} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def posisi_bola(x, y, arah):
    """Hijau selalu di kiri robot, merah di kanan robot."""
    h = LEBAR_GERBANG / 2
    if arah == 'atas':      # robot ke +y, kiri robot = -x
        return (x - h, y), (x + h, y)
    if arah == 'kanan':     # robot ke +x, kiri robot = +y
        return (x, y + h), (x, y - h)
    if arah == 'bawah':     # robot ke -y, kiri robot = +x
        return (x + h, y), (x - h, y)
    raise ValueError(f'arah tidak dikenal: {arah}')


TINGGI_KAMERA = 1.4    # tinggi kamera di atas lantai (m)
RESOLUSI = 800        # gambar persegi RESOLUSI x RESOLUSI piksel
FOV = 1.0472           # 60 derajat
FPS = 10


def kamera():
    """Kamera atas: menghadap ke bawah, atas gambar = +y, kanan gambar = +x."""
    return f"""
    <model name="kamera_atas">
      <static>true</static>
      <pose>0 0 {TINGGI_KAMERA} 0 1.5708 1.5708</pose>
      <link name="link">
        <sensor name="kamera" type="camera">
          <always_on>true</always_on>
          <update_rate>{FPS}</update_rate>
          <topic>kamera_atas/image_raw</topic>
          <camera>
            <horizontal_fov>{FOV}</horizontal_fov>
            <image>
              <width>{RESOLUSI}</width>
              <height>{RESOLUSI}</height>
              <format>R8G8B8</format>
            </image>
            <clip><near>0.1</near><far>5</far></clip>
          </camera>
        </sensor>
      </link>
    </model>"""


def main():
    isi = HEADER
    for i, (x, y, arah) in enumerate(GERBANG, start=1):
        (hx, hy), (mx, my) = posisi_bola(x, y, arah)
        isi += bola(f'bola_hijau_{i}', hx, hy, HIJAU)
        isi += bola(f'bola_merah_{i}', mx, my, MERAH)
    for nama, x, y, rgb in ZONA:
        isi += zona(nama, x, y, rgb)
    for i, (x, y) in enumerate(PENANDA_FINISH, start=1):
        isi += cakram(f'penanda_finish_{i}', x, y, ORANYE)
    isi += kamera()
    isi += FOOTER

    folder = os.path.dirname(os.path.abspath(__file__))
    tujuan = os.path.join(folder, '..', 'worlds', 'lapangan.sdf')
    with open(tujuan, 'w') as f:
        f.write(isi)
    print(f'World ditulis ke {os.path.normpath(tujuan)}')
    print(f'{len(GERBANG)} gerbang, {len(ZONA)} zona')


if __name__ == '__main__':
    main()
