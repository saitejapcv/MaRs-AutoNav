# Caterpillar Autonomy Challenge (Shaastra 2027) — Rover Autonomy Stack

Autonomous navigation and mission execution stack for the 4WD skid-steer lunar excavation rover competing in the **Shaastra 2027 Caterpillar Autonomy Challenge**.

---

## Quickstart

```bash
# 1. Build workspace (caterpillar_challenge + custom RotationShimController overlay)
cd /home/yashvant/Desktop/MaRs-Caterpillar
colcon build --symlink-install --allow-overriding nav2_rotation_shim_controller
source install/setup.bash

# 2. Launch complete simulation, perception, localization & Nav2 stack
ros2 launch caterpillar_challenge cat_simulation.launch.py

# OR launch Real-Rover Competition Stack (encoderless ZED 2i VIO, use_sim_time:=false)
ros2 launch caterpillar_challenge cat_real_rover.launch.py

# 3. Run hands-free autonomous mission (1 cycle test or 2 cycles default)
ros2 run caterpillar_challenge mission_manager.py --ros-args -p num_cycles:=1
```

In RViz, you can also use the **2D Goal Pose** tool (or press `G`) to send ad-hoc goals; the rover will autonomously plan and navigate around boulders and craters.

---

## File Overview

### 1. Launch Files (`src/launch/`)
* **`cat_simulation.launch.py`**: Master simulation launch file bringing up Ignition Gazebo arena, robot state publisher, controllers, localization, perception, Nav2, and RViz2.
* **`cat_real_rover.launch.py`**: Real-rover competition launch file (`use_sim_time:=false`) bringing up `robot_state_publisher`, encoderless ZED 2i VIO EKF + ArUco localization (`use_zed_vio:=true`), ZED hazard perception, Nav2, and optional RViz2 with configurable ZED topic arguments.
* **`cat_navigation.launch.py`**: Nav2 stack bringup (`SmacPlannerHybrid` REEDS_SHEPP, custom `RotationShimController` wrapping `RegulatedPurePursuitController`, sand-adapted BT `nav2_sand_bt.xml`, costmaps, lifecycle manager, and `cmd_vel_relay`).
* **`cat_localization.launch.py`**: State estimation bringup (`robot_localization` EKF node + `aruco_localizer`); supports simulation wheel-odom mode (`use_zed_vio:=false` -> `ekf.yaml`) and real-rover ZED 2i VIO mode (`use_zed_vio:=true` -> `ekf_zed_vio.yaml`) with remappable topics.
* **`cat_perception.launch.py`**: Launches `terrain_hazard_filter` for crater/boulder detection and perimeter keepout generation (configurable `input_cloud_topic` and `imu_topic`).
* **`view_rover.launch.py`**: Standalone lightweight visualizer for inspecting rover URDF and TF frames in RViz.

### 2. Python Nodes (`src/scripts/`)
* **`mission_manager.py`**: Orchestrates hands-free autonomous round-trip cycles (Outbound slalom with `0.15 m` breadcrumb recording $\to$ Excavation `[CLAW STUB]` $\to$ loop-pruned closed-loop reverse retrace to the Western apron $\to$ Berm staging & target approach $\to$ Dump `[CLAW STUB]`, with configurable event-day Berm/Excavation coordinates).
* **`aruco_localizer.py`**: Detects Starting Zone wall ArUco markers via OpenCV PnP, publishes initial pose lock, and broadcasts continuous `map -> odom` TF at 30 Hz.
* **`terrain_hazard_filter.py`**: IMU-leveled, map-referenced hazard classifier; segments boulders ($>+9\text{ cm}$) and craters ($<-10\text{ cm}$), masks rover wheels, strips physical walls (Rule 3/4 compliance), and generates synthetic `0.04 m` virtual perimeter keepouts.
* **`skid_steer_controller.py`**: 4WD skid-steer drive node converting `/cmd_vel` to paired wheel velocities with sand slip compensation.
* **`cmd_vel_relay.py`**: Bridges Nav2 `/cmd_vel` output to `diff_drive_base_controller/cmd_vel_unstamped`.
* **`teleop_keyboard.py`**: Keyboard teleoperation script for manual rover drive testing.

### 3. Configuration (`src/config/`)
* **`nav2_params.yaml`**: Nav2 configuration (`SmacPlannerHybrid` `REEDS_SHEPP` SE(2) planner with `0.40 m` min turning radius, custom `RotationShimController` wrapping `RegulatedPurePursuitController` with `0°–45°` forward / `45°–135°` spot-turn / `135°–180°` reverse handoff, `smoother_server`, `behavior_server`, and persistent `10 m × 6 m` global & `4 m × 4 m` rolling local costmaps).
* **`ekf.yaml`**: `robot_localization` EKF (simulation / wheel-encoder mode) fusing wheel speed ($v_x$) with IMU angular velocity ($\omega_z$) and acceleration ($a_x$); compass/magnetometer strictly disabled.
* **`ekf_zed_vio.yaml`**: `robot_localization` EKF (real-rover encoderless competition mode) fusing ZED 2i Visual-Inertial Odometry ($v_x, v_y, \omega_z$) with IMU $\omega_z$ and $a_x$; requires ZED wrapper `publish_tf: false`.
* **`ros2_controllers.yaml`**: `ros2_control` configuration for `joint_state_broadcaster` and `diff_drive_base_controller`.
* **`cat_rover.rviz`**: Pre-configured RViz layout displaying arena costmaps, point clouds, TF tree, and the 2D Goal Pose tool.

### 4. Robot Description (`src/description/`)
* **`cat_rover.urdf.xacro`**: Complete rover URDF/Xacro with 4 cleated wheels, compliant prismatic droop suspension, fixed zero-tilt front ZED 2i stereo camera, and 6-DOF IMU.
* **`cat_rover_properties.xacro`**: Physical constants (`825.11 mm` wheelbase, `632 mm` track width, `300 mm` diameter / `100 mm` width cleated wheels, `410 × 410 × 210 mm` chassis from `300 mm` to `510 mm` height (`405 mm` center), front camera at `450 mm` height and `0°` tilt, masses, and materials).
* **`meshes/cleated_wheel.obj`**: 3D mesh of the cleated sand wheels.
* **`generate_wheel_mesh.py`**: Procedural script generating `cleated_wheel.obj`.

### 5. World & Simulation Assets (`src/worlds/`)
* **`cat_arena.sdf`**: Ignition Gazebo world for the $9\text{ m} \times 5\text{ m}$ sand arena with 3 ArUco wall markers and enclosure walls.
* **`models/cat_terrain.obj`**: 3D terrain mesh containing 4 deep, wide craters.
* **`models/boulder_1.obj` – `4.obj`**: 3D meshes of positive boulder obstacles.
* **`textures/cat_sand_diffuse.png`**: High-resolution sand surface texture with crater shading.
* **`textures/aruco_tag_0.png` – `2.png`**: ArUco `DICT_4X4_50` marker textures mounted on Starting Zone walls.
* **`generate_arena_assets.py`**: Procedural generation script for arena terrain and boulders.

### 6. Behavior Trees (`src/behavior_trees/`)
* **`nav2_sand_bt.xml`**: Active Nav2 `NavigateToPose` Behavior Tree (1 Hz Smac Hybrid-A* replanning, `BackUp`/`Wait`/`Spin` + local costmap recovery while preserving mapped hazards in `global_costmap`).
* **`cat_mission_tree.xml`**: BehaviorTree.CPP v4 XML visualizable in **Groot / Groot2** representing the complete 2-cycle hands-free mission (Start Lock $\to$ Outbound Slalom $\to$ Excavate $\to$ Return Slalom $\to$ Relocalize $\to$ Berm Dump).

### 7. Custom Nav2 Controller Overlay (`nav2_overlay/`)
* **`nav2_rotation_shim_controller/`**: Cloned from Nav2 `1.1.20` (Humble) and extended with `max_angular_dist_threshold` (`2.3562 rad` / `135°`):
  * **`0° – 45°`** (`<= 0.7854 rad`): Passes straight to `RegulatedPurePursuitController` (normal forward tracking).
  * **`45° – 135°`** (`0.7854 .. 2.3562 rad`): Performs collision-checked in-place spot rotation until aligned within `angular_disengage_threshold` (`0.45 rad` / `~26°`).
  * **`135° – 180°`** (`> 2.3562 rad`): Skips spot rotation and hands control directly to `RegulatedPurePursuitController` (`allow_reversing: true`) for reverse driving.
