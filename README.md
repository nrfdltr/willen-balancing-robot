# WILLEN-V1.1 — Self-Balancing Robot (ROS 2 Lyrical & Gazebo Jetty)

A two-wheeled inverted-pendulum self-balancing robot designed to carry a **Marshall Willen** speaker (310 g), including:
- Complete **interactive Obsidian Parchment handbook** (`willen_balancing_robot.html`): CAD V1.1 blueprint, electronics/PWM simulator, BOM, companion SBC/sensor wiring theory, ROS 2 & Gazebo beginner guide, code map, all verbatim source files, and quick-recreate **Sim Recipes**.
- **ROS 2 Lyrical + Gazebo Jetty** package (`willen_description`): URDF/Xacro model, IMU (200 Hz), wheel encoders, raw torque control, cascade PID + heading hold controller, multi-robot obstacle course, automated 5-trial test runner, and optional modular sensors (Pi Camera RGB, RPLIDAR A1M8 sim).

## Key Specs (WILLEN-V1.1)
| Parameter | Value |
| :--- | :--- |
| Overall envelope | `175 x 75 x 282.5 mm` |
| Total mass | `~1.15 kg` (`1.10-1.20 kg`) |
| Wheels | `Ø65 x 27 mm` (`r = 0.0325 m`), track width `148 mm` |
| Top payload | Marshall Willen (`101.6 x 100.5 x 40.4 mm`, `310 g`) |
| CoG height / Passive roll limit | `~150 mm` / `~26.9 deg` |
| Hardware target | `STM32F103C8T6`, `MPU6050` (200 Hz), `2x GA25-370` (12V, 280 RPM, encoders), `2x DRV8871`, `3S 1300mAh LiPo` |

## Repository Layout
```text
willen-balancing-robot/
├── willen_balancing_robot.html   # Unified interactive handbook (CAD, Electronics, BOM, ROS 2, Code Map, Sim Recipes)
├── cad_benchmarks.csv            # Logged efficiency metrics from scripts/benchmark.py
├── README.md
├── .gitignore
└── willen_description/           # ROS 2 ament_cmake package
    ├── CMakeLists.txt
    ├── package.xml
    ├── config/
    │   ├── gz_bridge.yaml
    │   ├── multi_bridge.yaml
    │   ├── sensor_bridge.yaml
    │   └── willen.rviz
    ├── launch/
    │   ├── display.launch.py
    │   ├── sim.launch.py
    │   ├── multi_sim.launch.py
    │   └── sensor_sim.launch.py
    ├── scripts/
    │   ├── balance_node.py       # Cascade PID + encoder feedback + heading hold + drop guard
    │   ├── benchmark.py          # Repeatable 8 s CSV benchmark
    │   └── repeat_obstacles.py   # N-trial obstacle runner & pass-rate scorecard
    ├── urdf/
    │   ├── willen.urdf.xacro
    │   ├── willen_gazebo.xacro
    │   └── willen_sensors.xacro  # Optional toggles: use_camera, use_lidar, use_depth
    └── worlds/
        ├── willen_world.sdf
        ├── obstacle_world.sdf    # 3 parallel lanes (10 cm ramp drop, 1-wheel ramp, 3 floor bumps)
        └── sensor_world.sdf      # Colored 3D targets + ogre2 Sensors system
```

## Quick Start (Ubuntu 26.04 / WSL2 + ROS 2 Lyrical + Gazebo Jetty)
```bash
# 1. Copy or symlink package into your ROS 2 workspace
mkdir -p ~/willen_ws/src
cp -r willen_description ~/willen_ws/src/
cd ~/willen_ws
colcon build --symlink-install
source install/setup.bash

# 2. Single-robot balance + keyboard driving
# Tab 1 (controller first)
python3 ~/willen_ws/src/willen_description/scripts/balance_node.py
# Tab 2 (Gazebo)
ros2 launch willen_description sim.launch.py
# Tab 3 (keyboard; press 'z' twice first)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### WSL2 Environment Tips
```bash
export QT_QPA_PLATFORM=xcb
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

### Useful Modes
```bash
# RViz2 model viewer only (no gravity)
ros2 launch willen_description display.launch.py

# 3-lane obstacle course (one /cmd_vel drives all 3)
ros2 launch willen_description multi_sim.launch.py

# Automated 5-trial obstacle scorecard
python3 ~/willen_ws/src/willen_description/scripts/repeat_obstacles.py 5

# Optional perception sensors (learning/simulation only)
ros2 launch willen_description sensor_sim.launch.py use_camera:=true use_lidar:=true
ros2 run rqt_image_view rqt_image_view /camera/image_raw
rviz2 --ros-args -p use_sim_time:=true
```

## Logged Results So Far
- **Step 9 Baseline (`v1_baseline`, 8 s hold -> cruise 0.30 m/s -> brake):**
  - Survived: `YES` | Peak `|pitch|`: `3.51 deg` | Peak torque: `0.059 N*m/wheel` | RMS torque: `0.031 N*m/wheel` | Avg mech power: `0.361 W` (2 wheels) | `I^2*R` proxy: `0.0010`
- **Step 10 Hardened Controller (5 trials, Heading Hold + Drop Guard):**
  - `willen_bump` (3x 10 mm floor bumps): **`5/5 survived`** (straight-line tracking fixed)
  - `willen_half` (1-wheel 6 cm ramp): **`5/5 upright — wedged/stuck`** due to `12.5 mm` chassis-vs-ramp overlap at `18.5 mm` ground clearance
  - `willen_jump` (10 cm ramp + vertical drop): **`0/5 survived`** (1.5x wheel diameter exceeds torque/lean recovery headroom)

## Interactive Handbook
Open **`willen_balancing_robot.html`** directly in any browser (fully offline, zero external dependencies).
