# ABU Robocon 2027 Simulation (`abu_robocon_ws`)

Simulasi arena dan robot untuk **ABU Robocon 2027 ("The Pursuit of Mustika Nusantara")** menggunakan **ROS 2 Humble** dan **Gazebo Classic 11**.

---

## 📁 Struktur Workspace

```text
abu_robocon_ws/
└── src/
    ├── abu_arena_sim/
    │   ├── launch/arena.launch.py
    │   ├── models/robocon2027_arena/
    │   └── worlds/robocon2027.world
    └── abu_robot_description/
        ├── config/
        ├── launch/
        ├── meshes/
        │   ├── br/   # Builder Robot (8 roda + kaki prismatic, otomatis)
        │   └── tr/   # Transporter Robot (4 roda, manual)
        └── urdf/
```

---

## 🚀 Build & Jalankan Simulasi

### 1. Install Dependensi
```bash
sudo apt update && sudo apt install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-teleop-twist-keyboard \
  ros-humble-ros2run \
  ros-humble-ros2topic \
  ros-humble-rqt-graph
```

### 2. Compile Workspace
```bash
cd ~/abu_robocon_ws
colcon build --symlink-install
source install/setup.bash
```

### 3. Launch Arena & Robot (`br` dan `tr`)
```bash
pkill -9 -f gzserver; pkill -9 -f gzclient; sleep 1
ros2 launch abu_arena_sim arena.launch.py
```
> **Catatan:** `sleep 1` digunakan untuk memastikan port `11345` Gazebo benar-benar bersih sebelum proses baru dijalankan.

---

## 🤖 Topik & Sensor Robot

### Builder Robot (`br` — Otomatis, 8 Roda)

| Fungsi | Nama Topik | Tipe Pesan ROS 2 |
| :--- | :--- | :--- |
| **Input Gerak** | `/br/cmd_vel` | `geometry_msgs/msg/Twist` |
| **Odometri** | `/br/odom` | `nav_msgs/msg/Odometry` |
| **IMU** | `/br/imu` | `sensor_msgs/msg/Imu` |
| **2D LiDAR** | `/br/scan` | `sensor_msgs/msg/LaserScan` |

### Transporter Robot (`tr` — Manual, 4 Roda)

| Fungsi | Nama Topik | Tipe Pesan ROS 2 |
| :--- | :--- | :--- |
| **Input Gerak** | `/tr/cmd_vel` | `geometry_msgs/msg/Twist` |
| **Odometri** | `/tr/odom` | `nav_msgs/msg/Odometry` |

---

## 🎮 Teleop (Kontrol Manual)

Buka terminal baru, lalu jalankan perintah sesuai robot yang ingin dikendalikan:

* **Builder Robot (`br`):**
  ```bash
  source /opt/ros/humble/setup.bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/br/cmd_vel
  ```

* **Transporter Robot (`tr`):**
  ```bash
  source /opt/ros/humble/setup.bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/tr/cmd_vel
  ```

---

## 🛠️ Debugging & Visualisasi

* **Cek daftar topik aktif:**
  ```bash
  source /opt/ros/humble/setup.bash
  ros2 topic list
  ```

* **Lihat grafik node & topik:**
  ```bash
  rqt_graph
  ```

---

## 🌿 Alur Kerja Git (Multi-Branch)

Repositori ini dibagi menjadi 4 branch utama sesuai pembagian tugas tim:

| Branch | Fokus Pengembangan |
| :--- | :--- |
| `main` | Kondisi dasar simulasi yang sudah stabil. |
| `gazebo` | Pengembangan arena, *world*, dan *spawn model*. |
| `br_program` | Program **Builder Robot (`br`)** (otomatis, sensor IMU & 2D LiDAR). |
| `tr_program` | Program **Transporter Robot (`tr`)** (manual). |

### Panduan Kolaborasi

1. **Clone repositori pertama kali:**
   ```bash
   git clone <URL_REPO>
   cd abu_robocon_ws
   ```

2. **Pindah ke branch tugas masing-masing:**
   ```bash
   git checkout tr_program   # untuk Transporter Robot (tr)
   # atau
   git checkout br_program   # untuk Builder Robot (br)
   ```

3. **Tarik update terbaru dari branch lain (contoh: mengambil update sensor `br` ke `tr_program`):**
   ```bash
   git fetch --all
   git checkout tr_program
   git merge origin/br_program
   ```

4. **Commit & push perubahan ke branch sendiri:**
   ```bash
   git add .
   git commit -m "feat: deskripsi singkat perubahan"
   git push origin <nama_branch>
   ```
