# ABU Robocon 2027 Simulation (`abu_robocon_ws`)

Simulasi arena dan robot untuk **ABU Robocon 2027 ("The Pursuit of Mustika Nusantara")** menggunakan **ROS 2 Humble** dan **Gazebo Classic 11**.

## Struktur Workspace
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
        │   ├── br/   # Builder Robot (8 roda + kaki prismatic)
        │   └── tr/   # Transporter Robot (4 roda)
        └── urdf/
```

## Build & Jalankan Simulasi

1. **Install dependensi:**
   ```bash
   sudo apt update
   sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-teleop-twist-keyboard
   ```

2. **Compile workspace:**
   ```bash
   cd ~/abu_robocon_ws
   colcon build --symlink-install
   source install/setup.bash
   ```

3. **Launch arena & robot (`br` dan `tr`):**
   ```bash
   pkill -9 -f gzserver; pkill -9 -f gzclient; sleep 1
   ros2 launch abu_arena_sim arena.launch.py
   ```

## Teleop (Kontrol Manual)
Buka terminal baru, lalu jalankan salah satu:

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