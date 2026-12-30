# willen-v1.1 self-balancing robot (ros 2 lyrical + gazebo jetty)

![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical_Luth-blue.svg)
![Gazebo](https://img.shields.io/badge/Gazebo-Jetty_(gz_sim)-green.svg)
![Platform](https://img.shields.io/badge/OS-Ubuntu_26.04_(WSL2)-orange.svg)

two-wheeled inverted-pendulum self-balancing robot simulation built around a marshall willen speaker payload ($310\,\text{g}$), pairing full urdf/xacro modeling, cascade pid + heading-hold control ($200\,\text{Hz}$), multi-robot obstacle testing, and optional perception sensors (rgb camera, 2d lidar).

---

## outline

### willen_description/urdf/ >>>>>robot model & plugins<<<<<
* `willen.urdf.xacro`: parametric dimensions, inertia macros, frame tree (`base_footprint` $\to$ `base_link` $\to$ chassis, speaker, imu, wheels), and optional `topic_prefix` arg for multi-robot namespaces.
* `willen_gazebo.xacro`: wheel friction ($\mu_1 = \mu_2 = 1.0$), colors, `preserveFixedJoint` on `imu_link`, $200\,\text{Hz}$ imu sensor, `JointStatePublisher` (encoders), and `ApplyJointForce` (motor torque).
* `willen_sensors.xacro`: learning-only modular sensor toggles (`use_camera`, `use_lidar`, `use_depth`) — all `false` by default so baseline physics sims stay fast.

### willen_description/worlds/ >>>>>gazebo environments<<<<<
* `willen_world.sdf`: flat $1000\,\text{Hz}$ physics world with `gz-sim-imu-system`.
* `obstacle_world.sdf`: 3 parallel test lanes (`10 cm` ramp drop, 1-wheel `6 cm` ramp, $3\times 10\,\text{mm}$ cable bumps).
* `sensor_world.sdf`: `ogre2` sensors system with colored 3d targets (red box, blue pillar, green block, amber wall).

### willen_description/config/ & launch/ >>>>>bridge & startup<<<<<
* `gz_bridge.yaml` / `multi_bridge.yaml` / `sensor_bridge.yaml`: `ros_gz_bridge` maps translating `gz.msgs.*` $\leftrightarrow$ ros 2 topics.
* `display.launch.py`, `sim.launch.py`, `multi_sim.launch.py`, `sensor_sim.launch.py`: standalone viewers, single-robot sim, 3-lane multi-robot sim, and flag-driven sensor sim.
* `willen.rviz`: saved rviz2 layout (`base_footprint`, `RobotModel`, scaled `TF`).

### willen_description/scripts/ >>>>>control & automation<<<<<
* `balance_node.py`: cascade pid ($200\,\text{Hz}$ imu inner loop + encoder outer loop + velocity ramp + settle latch + heading hold + drop guard + telemetry topics).
* `benchmark.py`: repeatable $8\,\text{s}$ maneuver (hold $2\,\text{s}$ $\to$ cruise $0.30\,\text{m/s}$ $3\,\text{s}$ $\to$ brake $3\,\text{s}$) logging peak/rms torque, mechanical power, and $I^2 R$ proxy to `cad_benchmarks.csv`.
* `repeat_obstacles.py`: automated $N$-trial launcher running `multi_sim.launch.py` ($30\,\text{s}$ drive phase) and printing a `survived / N` pass-rate scorecard with max pitch, max roll, and yaw drift.

### images/ >>>>>step-by-step captures<<<<<
* rviz2, gazebo, `rqt_plot`, 3-lane obstacle progression, `rqt_image_view` fpv camera, 2d lidar scan, and rgb-d `PointCloud2` captures.

---

## robot geometry & specs (willen-v1.1)

| parameter | value |
| :--- | :--- |
| overall envelope | $175 \times 75 \times 282.5\,\text{mm}$ |
| total mass | $\approx 1.15\,\text{kg}$ ($1.10\text{–}1.20\,\text{kg}$) |
| wheels & track width | $\varnothing 65 \times 27\,\text{mm}$ ($r = 0.0325\,\text{m}$), $W = 148\,\text{mm}$ |
| ground clearance | $17\text{–}20\,\text{mm}$ (urdf uses $18.5\,\text{mm}$) |
| payload (top) | marshall willen ($101.6 \times 100.5 \times 40.4\,\text{mm}$, $310\,\text{g}$) |
| cog height / passive roll limit | $\approx 150\,\text{mm}$ / $\approx 26.9^\circ$ |

---

## step-by-step visual results

### 1. urdf model & wsl2 `/tf_static` debug (step 3)

| before: fastdds shm missed `/tf_static` | after: `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` |
| :---: | :---: |
| ![RViz2 missing tf_static](images/step03_rviz_tf_debug.png) | ![RViz2 RobotModel OK](images/step03_rviz_ok.jpg) |

* **symptom:** urdf parsed ok, yet all fixed links (`chassis_link`, `imu_link`, `willen_link`) showed `No transform` while spinning wheels worked on `/tf`.
* **fix:** switching fastdds off wsl2 shared memory (`export FASTDDS_BUILTIN_TRANSPORTS=UDPv4`) restored latched `/tf_static` delivery immediately; `export QT_QPA_PLATFORM=xcb` fixed the initial ogre/glx window crash on wslg.

### 2. gazebo balancing & live telemetry (`rqt_plot`, steps 7–9)

| self-balancing upright in gazebo | live pitch, target lean & torque plot |
| :---: | :---: |
| ![Gazebo self-balancing](images/step07_gazebo_balancing.png) | ![Live rqt_plot while driving](images/step09_rqt_plot_drive.png) |

* **left:** cascade pid holds willen-v1.1 upright on flat ground (`willen_world.sdf`, $200\,\text{Hz}$ imu inner loop + encoder outer loop).
* **right:** `rqt_plot` streaming `/willen/pitch_deg/data`, `/willen/target_pitch_deg/data`, and `/willen/torque_avg/data` while driving via `teleop_twist_keyboard`.

*8-second repeatable test: hold $2\,\text{s}$ $\to$ cruise $0.30\,\text{m/s}$ for $3\,\text{s}$ $\to$ brake & hold $3\,\text{s}$ (`cad_benchmarks.csv`).*

| metric | value | note |
| :--- | :---: | :--- |
| survived | `YES` | stable upright throughout maneuver |
| peak $\|\text{pitch}\|$ | $3.51^\circ$ | smooth ramp & brake lean |
| peak $\|\tau\|$ | $0.059\,\text{N}\cdot\text{m/wheel}$ | peak wheel torque during ramp/brake |
| rms torque ($\tau_{\text{rms}}$) | $0.031\,\text{N}\cdot\text{m/wheel}$ | lower = cooler motor & longer battery |
| avg mech power (2 wheels) | $0.361\,\text{W}$ | total mechanical shaft power |
| $I^2 R$ loss proxy ($\tau_{\text{rms}}^2$) | $0.0010\,(\text{N}\cdot\text{m})^2$ | direct comparison metric across designs |

### 3. 3-lane obstacle course (5 trials, hardened controller — step 10)

| start: 3 parallel lanes | mid-run: climbing & crossing (`willen_half` falling) |
| :---: | :---: |
| ![3-lane obstacle start](images/step10_obstacles_start.jpg) | ![3-lane obstacle mid-run](images/step10_obstacles_mid1.jpg) |
| **top deck & bumps cleared (`willen_half` down)** | **drop-off tip-over (`willen_jump`)** |
| ![3-lane obstacle top deck](images/step10_obstacles_mid2.jpg) | ![3-lane obstacle drop fall](images/step10_obstacles_fall.jpg) |

*wedged case (`willen_half`, upright but stuck at the base of the orange 1-wheel ramp due to 12.5 mm chassis overlap):*

![One-wheel ramp wedged case](images/step10_obstacles_stuck.jpg)

**hardened gains:** `kp = 3.5`, `kd = 0.50`, `kv = 0.018`, `kx = 0.003`, `k_heading = 0.35`, `max_lean = 15°`, `max_torque = 1.4 N·m`, drop guard at `|θ| > 12.6°`.

| lane / robot | obstacle | outcome (5 trials) | root cause |
| :--- | :--- | :---: | :--- |
| `willen_bump` | 3 × 10 mm cable bumps | **`5/5` survived** | heading hold cancels asymmetric yaw drift |
| `willen_half` | 1-wheel 6 cm ramp (~22° roll) | **falls or gets stuck** | some runs fall onto the ramp (sequence above); others wedge upright at 12.5 mm chassis overlap (`5/5` upright in hardened batch) |
| `willen_jump` | 10 cm ramp + vertical drop | **`0/5` survived** | drop is 1.5× wheel diameter; impact exceeds lean/torque headroom |

* **why `willen_half` fails (either falling or stuck):** no motor actively controls roll (left–right tilt); a 6 cm one-wheel lift (~22° roll) sits near the ~26.9° passive roll limit, and the ramp's inner edge (`y = 0.040 m`) overlaps the chassis bottom (`y = 0.0525 m`) by 12.5 mm with only 18.5 mm clearance.
* **solutions:** shift the narrow ramp outward (`y = 0.09 → 0.115 m`) for a tire-only test; increase ground clearance, widen track width, or lower CoG height on real hardware.

### 4. simulated rgb camera, 2d lidar & rgb-d depth cloud (steps 11–13)

| fpv camera at spawn (`rqt_image_view`) | fpv camera mid-drive (near obstacles) |
| :---: | :---: |
| ![FPV camera at spawn](images/step11_fpv_camera_start.png) | ![FPV camera mid-drive](images/step11_fpv_camera_drive.png) |

*rviz2 live 2d `LaserScan` (`/scan`) paired with gazebo sim — red dots trace the red box, blue pillar, green block, and amber back wall with occlusion shadows:*

![RViz2 2D LiDAR scan](images/step12_rviz_lidar_scan.png)
![RViz2 2D LiDAR side-by-side with Gazebo](images/step12_rviz_gazebo_lidar.png)

*rviz2 live 3d `PointCloud2` (`/depth_cam/points`, `RGB8`) — full colored depth reconstruction with crisp occlusion cutouts on the back wall:*

| full 3d point cloud cone (spawn) | point cloud mid-drive vs gazebo sim |
| :---: | :---: |
| ![Depth camera 3D point cloud](images/step13_depth_pointcloud.png) | ![Depth point cloud side-by-side with Gazebo](images/step13_depth_gazebo_sidebyside.png) |

* **note:** launch rviz2 with `--ros-args -p use_sim_time:=true` so `/scan` and `/depth_cam/points` timestamps match gazebo simulation clock instead of wall time.

---

## usage & reproduction

### 1. setup (ubuntu 26.04 / wsl2 + ros 2 lyrical + gazebo jetty)
```bash
git clone https://github.com/nrfdltr/willen-balancing-robot.git
mkdir -p ~/willen_ws/src
cp -r willen-balancing-robot/willen_description ~/willen_ws/src/
cd ~/willen_ws
colcon build --symlink-install
source install/setup.bash
```

### 2. required wsl2 environment variables (`~/.bashrc`)
```bash
source /opt/ros/lyrical/setup.bash
source ~/willen_ws/install/setup.bash
export QT_QPA_PLATFORM=xcb
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

### 3. reproduce each milestone (open separate ubuntu tabs)

**a. rviz2 model viewer only (no gravity — step 3)**
```bash
ros2 launch willen_description display.launch.py
```

**b. single-robot balance + keyboard drive (steps 4–8)**
```bash
# tab 1 (start controller first so it catches spawn)
python3 ~/willen_ws/src/willen_description/scripts/balance_node.py
# tab 2
ros2 launch willen_description sim.launch.py
# tab 3 (press 'z' twice first, then drive with i / , / j / l / k)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**c. live telemetry plot & 8 s benchmark (step 9)**
```bash
# tab 3 (trailing /data required for Float64 in ros 2 rqt_plot)
ros2 run rqt_plot rqt_plot /willen/pitch_deg/data /willen/target_pitch_deg/data /willen/torque_avg/data
# tab 4
python3 ~/willen_ws/src/willen_description/scripts/benchmark.py v1_baseline
```

**d. 3-lane obstacle course & 5-trial auto-runner (step 10)**
```bash
# manual 3-lane drive (tab 1 + teleop in tab 2)
ros2 launch willen_description multi_sim.launch.py
# automated 5-trial scorecard (close gazebo first)
python3 ~/willen_ws/src/willen_description/scripts/repeat_obstacles.py 5
```

**e. optional perception sensors: rgb camera, 2d lidar & rgb-d depth (steps 11–13)**
```bash
# tab 1
python3 ~/willen_ws/src/willen_description/scripts/balance_node.py
# tab 2 — rgb + 2d lidar
ros2 launch willen_description sensor_sim.launch.py use_camera:=true use_lidar:=true
# tab 2 (alt) — rgb-d depth camera (point cloud)
ros2 launch willen_description sensor_sim.launch.py use_camera:=false use_lidar:=false use_depth:=true
# tab 3 (fpv camera)
ros2 run rqt_image_view rqt_image_view /camera/image_raw
# tab 4 (rviz2: Fixed Frame = base_footprint | Add LaserScan /scan or PointCloud2 /depth_cam/points)
rviz2 --ros-args -p use_sim_time:=true
```

---

## references

* **tutorial foundation:** josh newans, *articulated robotics — building a mobile robot (ros 2)*, [youtube](https://www.youtube.com/playlist?list=PLunhqkrRNRhYAffV8JDiFOatQXuU-NnxT) & [`articubot_one`](https://github.com/joshnewans/articubot_one).
* **ros 2 & gazebo docs:** [docs.ros.org (lyrical)](https://docs.ros.org/en/lyrical/Installation.html) and [gazebosim.org (jetty)](https://gazebosim.org/docs).
* **control intuition:** brian douglas (*pid control*), steve brunton (*inverted pendulum on a cart*).
