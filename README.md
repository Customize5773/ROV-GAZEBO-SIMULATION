# ROV-GAZEBO-SIMULATION — HYDROships (KKI 2026)

Digital twin ROV **HYDROships** (Tim HYDROships, PPNS) untuk sub-kategori
Remotely Operated Underwater Vehicle (ROV) lomba **KKI 2026**, dibangun di atas
**ROS 2 Humble + Gazebo Fortress**.

Tujuan: mengembangkan & menguji navigasi, kendali, dan misi autonomous ROV di
simulasi sebelum ROV fisik siap.

> **Status: Milestone 1 — Vehicle & Dinamika.** ROV bisa dikendalikan
> bergerak (surge/sway/yaw) dan **menyelam/mengapung** (heave) di kolam
> simulasi. Sensor kamera/QR, arena lomba, gripper, dan autonomy menyusul di
> milestone berikutnya (lihat roadmap di bawah).

## Prasyarat

- Ubuntu 22.04
- ROS 2 **Humble**
- Gazebo **Fortress** (`gz-sim` 6) + paket `ros_gz` (`ros_gz_sim`, `ros_gz_bridge`)
- `xacro`, `robot_state_publisher`, `python3-numpy`

```bash
sudo apt install ros-humble-ros-gz ros-humble-xacro \
                 ros-humble-robot-state-publisher python3-numpy
```

## Build

```bash
cd ROV-GAZEBO-SIMULATION
colcon build --symlink-install
source install/setup.bash
```

## Menjalankan

Dengan GUI Gazebo:

```bash
ros2 launch hydroships_bringup hydroships_sim.launch.py
```

Headless (server saja, untuk cloud/CI):

```bash
ros2 launch hydroships_bringup hydroships_sim.launch.py headless:=true
```

Kendali keyboard **mode manual** (terminal terpisah, setelah `source install/setup.bash`):

```bash
ros2 run hydroships_control teleop_keyboard
```

Tombol: `w/s` surge, `a/d` sway, `i/k` heave (**k = menyelam**), `j/l` yaw,
`u/o` roll, `t/g` pitch, `+/-` besaran, `spasi` stop, `x` keluar.

### Mode STABILIZED (Milestone 2) — depth-hold & heading-hold

Kedalaman & heading ditahan otomatis oleh PID; pilot cukup mengemudi horizontal.

```bash
ros2 launch hydroships_bringup hydroships_stabilized.launch.py
# terminal lain:
ros2 run hydroships_control teleop_stabilized
```

Tombol: `w/s` surge, `a/d` sway, `i/k` **ubah setpoint kedalaman** (k = lebih
dalam), `j/l` **ubah setpoint heading**, `spasi` stop horizontal, `x` keluar.
Gain PID ada di `src/hydroships_control/config/gains.yaml`.

## Verifikasi cepat (smoke test)

Setelah build & source, dari root workspace:

```bash
./scripts/smoke_test.sh
```

Skrip menjalankan sim headless, memerintahkan menyelam, lalu memeriksa posisi Z
pada `/hydroships/odom` menurun (PASS/FAIL).

Cek manual:

```bash
ros2 topic list                       # ada /hydroships/odom, /clock, thruster_*
ros2 topic echo /hydroships/odom      # pose ROV
# perintah menyelam manual:
ros2 topic pub -r 10 /hydroships/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {z: -30.0}}'
```

## Struktur

```
src/
  hydroships_description/  # URDF/xacro model + plugin gz (Thruster/Hydrodynamics/Odometry)
  hydroships_gazebo/       # world kolam, bridge.yaml, sim.launch.py
  hydroships_control/      # allocation, pid, thruster_allocator, stabilizer, teleop*
                           #   config/gains.yaml, test/ (pytest)
  hydroships_bringup/      # launch top-level
docs/
  ARCHITECTURE.md          # diagram sistem + kontrak interface topic (untuk GUI tim)
  thruster_config.md       # geometri & matriks alokasi 6 thruster
scripts/
  smoke_test.sh            # verifikasi menyelam
```

## Roadmap

| Milestone | Tujuan | Status |
|---|---|---|
| **M1 — Vehicle & Dinamika** | Model + hidrodinamika + 6 thruster + teleop; bergerak & menyelam | ✅ |
| **M2 — Kendali & Stabilisasi** | PID depth-hold & heading-hold (stabilizer + teleop_stabilized) | ✅ |
| M3 — Sensor & Persepsi | 2 kamera, IMU, depth sensor, deteksi QR (A/B/C/D) | ⏳ |
| M4 — Arena Lomba | Kolam, gate/obstacle warna, marker QR, payload, docking | ⏳ |
| M5 — Manipulator | Gripper 2-DOF, grasp payload | ⏳ |
| M6 — Autonomy | State machine misi (dive→scan→grab→transfer→dock→release) | ⏳ |
| M7 — Integrasi GUI & Hardware | Sambung ke GUI tim; opsional jembatan MAVROS/ArduSub ke Pixhawk | ⏳ |

## Catatan

- Massa & koefisien hidrodinamika Milestone 1 adalah **placeholder** yang dibuat
  near-neutral (sedikit apung). Penyetelan ke data ROV asli dilakukan di M2.
- GUI/GCS memakai milik tim (repo terpisah). Repo ini menyediakan kontrak
  interface topic ROS 2 standar — lihat `docs/ARCHITECTURE.md`.
