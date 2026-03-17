# DELTA - Autonomous Mobile Robot Platform

A ROS 2-based autonomous mobile robot system for map-based navigation in Gazebo, including global path planning, waypoint mission generation, and closed-loop path tracking.

## Repository Architecture

The workspace is organized into ROS 2 packages that cover simulation, localization, planning, tracking, and evaluation:

```
delta_ws/
|-- delta_bringup        # Gazebo bringup, robot spawn, topic bridge, localization launch wrappers
|-- delta_description    # Robot URDF/Xacro model, sensors, and ros2_control interfaces
|-- delta_ekf            # Custom EKF for odometry fusion (wheel odom + IMU)
|-- delta_gazebo         # Gazebo worlds, occupancy maps, and RViz configs
|-- delta_measure        # Metrics logging for map-based runs
|-- delta_nav            # Start gate and TTC emergency brake monitor
|-- delta_path_planner   # Global planners (Dijkstra, Best First, ARA*) + waypoints generator
`-- delta_path_tracking  # Path tracking controllers (Pure Pursuit, Stanley, MPC)
```

## Package Descriptions

### **delta_bringup**
Handles simulation startup and low-level command routing. It launches Gazebo, spawns the robot, loads controllers, and bridges Gazebo topics to ROS 2.

**Nodes/Processes launched via bringup:**
- `robot_state_publisher`: Publishes TF from the robot model.
- `ros_gz_sim create`: Spawns the robot in Gazebo.
- `ros_gz_bridge parameter_bridge`: Bridges `/clock`, `/scan`, `/imu`, and `/ground_truth_pose`.
- `controller_manager spawner`: Starts `diffdrive_controller` and `joint_broadcaster_controller`.
- `joy_node`, `teleop_node`, `twist_mux`: Merge joystick, navigation, and safety commands to `/diffdrive_controller/cmd_vel`.

**Launch Files:**
- `gz_spawn.launch.py`: Main simulation launch (world selection + spawn + bridge + controllers).
- `rsp.launch.py`: Robot state publisher only.
- `amcl_localization.launch.py`: Starts map server + AMCL localization stack.
- `slam_localization.launch.py`: Starts `slam_toolbox` in localization mode with a serialized map.
- `slam_mapping.launch.py`: Starts `slam_toolbox` in online mapping mode.

### **delta_description**
Contains the robot model and sensor descriptions for differential-drive simulation.

**Key Files:**
- `robot.urdf.xacro`: Main differential-drive model.
- `ackerman_robot.urdf.xacro`: Ackermann variant.
- `ros2_control.xacro`: ros2_control interface and controller setup.
- `lidar.xacro`, `imu.xacro`, `depth_camera.xacro`: Sensor blocks.

### **delta_ekf**
Implements a custom 2D EKF node that fuses wheel odometry and IMU yaw-rate.

**Nodes:**
- `ekf_node`: Tracks `[x, y, yaw, v, omega]`, publishes `/ekf/odometry`, and broadcasts `odom -> base_link` TF.

**Launch Files:**
- `ekf.launch.py`: Starts the EKF pipeline with `config/ekf.yaml`.

### **delta_path_planner**
Implements global planners over occupancy maps and an optional waypoint mission generator.

**Nodes:**
- `dijkstra_node`: Grid shortest-path planner with obstacle inflation and optional waypoint mode.
- `best_first_node`: Heuristic planner (`manhattan`/`euclidean`) with optional near-obstacle avoidance.
- `ara_node`: Anytime Repairing A* planner with epsilon schedule and optional debug path markers.
- `waypoints_node`: Builds start-goal waypoint pairs from RViz (`/goal_pose`) or a JSON file and publishes to `/waypoints_topic`.

**Launch Files:**
- `delta_single_path.launch.py`: Main map-based stack launcher (Gazebo + EKF + one selected planner + localization + optional waypoints).
- `delta_paths.launch.py`: Launches all planners for side-by-side comparison.

### **delta_path_tracking**
Implements path-following controllers that consume planned paths and output navigation commands.

**Nodes:**
- `pure_pursuit_node`: Adaptive pure pursuit controller for `/planned_path`.
- `stanley_node`: Stanley controller with cross-track and heading error regulation.
- `mpc_node`: Experimental MPC controller (not included in race launch files).

**Launch Files:**
- `pure_pursuit_race.launch.py`: Pure Pursuit + TTC brake node + optional RViz.
- `stanley_race.launch.py`: Stanley + TTC brake node + optional RViz.

### **delta_nav**
Provides startup gating and runtime safety supervision.

**Nodes:**
- `start_controller`: Publishes `/start` from keyboard (`s` + enter) or joystick input.
- `ttc_break_node`: Monitors LiDAR and commanded velocity to publish emergency brake state (`/brake_active`), warning (`/brake_warn`), direction hint (`/dir_brake`), and safety command (`/cmd_ttc`).

### **delta_gazebo**
Contains simulation assets and visualization configuration.

**Assets:**
- `worlds/`: `DemoRaceTrack.sdf`, `RaceTrack.sdf`, `RaceTrackObs.sdf`, and other test worlds.
- `maps/`: Occupancy maps (`.yaml` + `.pgm`) and serialized SLAM maps (`.posegraph` + `.data`).
- `config/`: RViz presets and Gazebo-ROS bridge config.

### **delta_measure**
Logs experiment metrics for map-based evaluations.

**Nodes:**
- `map_metrics_node`: Logs trajectory, commanded speed, brake events, path points, and tracking errors (`/cross_track_error`, `/heading_error`, `/delta`).
- `metrics_node`: Legacy metrics logger kept for compatibility.

---

## Running Map-Based Navigation

This project is centered on two launch stages:
1. `delta_single_path.launch.py` (planning + localization + simulation orchestration)
2. Controller launch (`pure_pursuit_race.launch.py` or `stanley_race.launch.py`)

### Prerequisites
From the workspace root:

```bash
cd ~/mapBased_methods_diffdrive
colcon build
source install/setup.bash
```

### Step 1: Configure World, Map, and Waypoints

Before running, verify these key files:

- `delta_bringup/launch/gz_spawn.launch.py`
  - Select Gazebo world via `gz_world = maze[index]`.
- `delta_bringup/launch/slam_localization.launch.py`
  - Default serialized map for SLAM localization mode (`map_file_name`).
- `delta_bringup/config/nav2_params.yaml`
  - AMCL map server map (`map_server.ros__parameters.yaml_filename`).
- `delta_path_planner/launch/delta_single_path.launch.py`
  - Waypoints JSON path (`waypoints_file`) and planner selection (`planner_index`).

Note: Several defaults are absolute paths under `/home/santy-estrada/mrad_ws_2601_delta/...`. Update them if your workspace path differs.

### Step 2: Launch Planning + Localization Stack

In **Terminal 1**:

```bash
source install/setup.bash
ros2 launch delta_path_planner delta_single_path.launch.py \
  use_sim_time:=true \
  planner_index:=2 \
  use_waypoints:=true \
  use_start:=false \
  use_amcl:=false \
  inflate_radius:=0.65
```

Launch arguments:
- `planner_index`: `0=dijkstra`, `1=best_first`, `2=ara`.
- `use_waypoints`: if `true`, planner consumes `/waypoints_topic`; otherwise it uses `/goal_pose`.
- `use_amcl`: if `true`, launches AMCL; if `false`, launches SLAM localization mode.
- `inflate_radius`: obstacle inflation radius passed to planners.

### Step 3: Launch a Tracking Controller

In **Terminal 2**, choose one controller:

**Pure Pursuit**
```bash
source install/setup.bash
ros2 launch delta_path_tracking pure_pursuit_race.launch.py
```

**Stanley**
```bash
source install/setup.bash
ros2 launch delta_path_tracking stanley_race.launch.py
```

Both controller launches include `ttc_break_node` for safety and can start RViz.

### Step 4: Start the Run

In **Terminal 3**:

```bash
source install/setup.bash
ros2 run delta_nav start_controller
```

Press **`s`** and then **enter** to publish `/start` and begin controller motion.

### Step 5 (Optional): Record Map-Based Metrics

In **Terminal 4**:

```bash
source install/setup.bash
ros2 run delta_measure map_metrics_node --ros-args -p path_topic:=/planned_path
```

This logger stores CSV outputs with:
- Real velocity commands and pose.
- Accumulated traveled distance.
- Brake events.
- Planned path samples.
- Tracking errors (`heading_error`, `cross_track_error`, `delta`).

---

## Example Complete Workflow

```bash
# Terminal 1: Planner stack (Gazebo + EKF + selected planner + localization)
ros2 launch delta_path_planner delta_single_path.launch.py planner_index:=2 use_waypoints:=true

# Terminal 2: Tracking controller
ros2 launch delta_path_tracking pure_pursuit_race.launch.py

# Terminal 3: Start signal (press 's' + enter)
ros2 run delta_nav start_controller

# Terminal 4: Optional map metrics
ros2 run delta_measure map_metrics_node --ros-args -p path_topic:=/planned_path
```

This sequence is the recommended baseline for the current map-based DELTA project.