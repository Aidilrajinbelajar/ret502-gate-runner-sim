# Checklist Pengumpulan — RET502 Middle Semester Exam

Proyek: `gate_runner_sim` (ROS 2 Jazzy + Gazebo Harmonic)

## A. Kelengkapan Repositori

- [ ] `README.md` tersedia dan petunjuk instalasi sudah diuji
- [ ] `LICENSE` (MIT) tersedia
- [ ] `.gitignore` tersedia (`build/`, `install/`, `log/` tidak ikut ter-commit)
- [ ] Seluruh isi `gate_runner_sim/` terunggah (node, launch, models, worlds, rviz, tools, test)
- [ ] Folder `config/` terunggah (berisi `.gitkeep`)
- [ ] Tidak ada berkas besar/sementara (rosbag, log, tangkapan layar mentah)

## B. Verifikasi Build dan Eksekusi

- [ ] Klon ulang repositori ke direktori kosong, lalu `colcon build --packages-select gate_runner_sim` sukses
- [ ] `ros2 launch gate_runner_sim semua.launch.py` berjalan tanpa galat
- [ ] `ros2 node list` menampilkan setiap node tepat 1 kali
- [ ] `ros2 service call /mulai std_srvs/srv/Trigger` menggerakkan robot
- [ ] Robot melewati 10 gerbang, mengunjungi zona biru dan hijau, lalu berhenti di finish
- [ ] LED biru → hijau → merah berubah sesuai fase misi
- [ ] `colcon test` dijalankan dan hasilnya dicatat

## C. Dokumen Laporan

- [ ] Laporan proyek (`.docx`/PDF) memuat identitas seluruh anggota kelompok
- [ ] Gambar 4.1–4.5: tangkapan layar hasil simulasi sudah disisipkan
- [ ] Tautan repositori GitHub dicantumkan pada laporan
- [ ] Format penulisan sesuai ketentuan Politeknik Negeri Batam

## D. Pengumpulan

- [ ] Repositori GitHub bersifat *public* (atau akses diberikan kepada dosen)
- [ ] Tautan repositori dikirim melalui kanal yang ditentukan dosen
- [ ] Pengumpulan dilakukan sebelum tenggat

## Catatan untuk Diperiksa Sebelum Unggah

- `package.xml` masih berisi placeholder (`description`, `license`, `maintainer email`: `TODO`), sedangkan `setup.py` sudah mencantumkan `MIT`. Sesuaikan keduanya agar konsisten.
- `package.xml` belum mendeklarasikan seluruh dependensi yang diimpor kode (`nav_msgs`, `std_msgs`, `std_srvs`, `visualization_msgs`, `tf2_ros`, `cv_bridge`). Tambahkan bila `rosdep install` akan digunakan.
