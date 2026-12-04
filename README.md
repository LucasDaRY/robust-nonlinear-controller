# Robust Nonlinear Controller (SMC) for TurtleBot3
This ROS 2 Humble package implements a **Sliding Mode Controller (SMC)** for a TurtleBot3 Burger. The robot tracks a dynamically generated parametric trajectory. It uses **MOLA-LO** for LiDAR SLAM and the corrected `map -> base_footprint` pose, ensuring robust state estimation against wheel slip.

## Global Architecture
The control loop is completely decoupled and relies on three custom ROS 2 nodes running simultaneously:
1. **`trajectory_node`**: The parametric trajectory generator. It uses symbolic math (`sympy`) to compute the desired position, velocity, and acceleration at any given time $t$. It waits for the robot's first pose message before starting its timer to prevent desynchronization. It publishes on `/desired_trajectory` and `/desired_path`, and provides the `/reset_trajectory` service used after a recovery.
2. **`odom_node`**: The state estimator bridge. It looks up the MOLA-LO `map -> base_footprint` transform, converts the quaternion into a simple 2D Yaw angle, and publishes a clean `Pose2D` on `/robot_pose`.
3. **`smc_node`**: The core controller. It subscribes to both `/robot_pose` and `/desired_trajectory`. It calculates the tracking errors, applies the Sliding Mode Control mathematical law, and publishes velocity commands to `/cmd_vel`. It also saves the live trajectory data to a CSV file for post-process plotting.

An optional fourth node can be enabled for robustness experiments:
4. **`recovery_supervisor`**: Detects a displacement (jump in `/odom` in simulation, or MOLA pose-quality loss / pose jump / path deviation on the real robot), disables tracking, stops the robot, relocalizes locally, realigns its heading, resets the trajectory, and resumes tracking. In this mode `odom_node` is replaced by the supervisor, `smc_node` publishes to `/cmd_vel_smc`, and the supervisor forwards commands to `/cmd_vel`.
   * Simulation (`recovery_params.yaml`): freezes `map -> odom`, drives back to the nearest reachable path point, then resumes.
   * Real robot (`recovery_mola_params.yaml`): uses `/lidar_odometry/pose` and `/lidar_odometry/pose_quality`, calls `/relocalize_near_pose` around the last good pose, then resumes at the nearest path point without driving back. The robot must be placed within ~1 m and oriented within 45° of its previous pose, then left stationary for about 1 s.
---

## Prerequisites & Installation

### Dependencies
Install the Python libraries. *(Note: `numpy<2` is enforced to prevent compatibility issues with ROS 2's default matplotlib).*
```bash
pip install sympy pandas matplotlib "numpy<2"
```

MOLA-LO must be available in a separate colcon workspace, by default `~/mola_ws`, with at least:
* `mola_lidar_odometry`
* `mola_state_estimation_simple`

If `mola_state_estimation_simple` is missing, build it from source:
```bash
cd ~/mola_ws/src
git clone https://github.com/MOLAorg/mola_state_estimation.git
cd ~/mola_ws
colcon build --packages-select mola_state_estimation_simple
```

The launch wrapper uses `config/mola_lidar2d_points.yaml`, a copy of MOLA's 2D pipeline whose local map is `mola::IncrementalPointCloud` instead of `mrpt::maps::CVoxelMap`. MRPT 3.6's Bonxai voxel grid cannot be copied, which makes MOLA's local-map publisher fail with `Bonxai voxel grid copy not implemented`; the point-map variant fixes that and still publishes `/lidar_odometry/localmap_points`.

### Build
Build the main workspace with the helper script:
```bash
scripts/build_workspace.sh
```
---

## Environment
Load ROS 2 Humble, the DDS settings, the main workspace, and the MOLA workspace with:
```bash
source scripts/enter.sh
```
The MOLA workspace defaults to `~/mola_ws`; override it with `MOLA_WS=/path/to/workspace` before sourcing.
---

## Launch Files
The project features four distinct launch files tailored for different use cases. All launch files automatically handle the required delays to ensure Gazebo and DDS are fully initialized before the control loop starts.
### 1. `drawn_trajectory_simulation.launch.py` (Recommended for Dev)
Runs a lightweight, headless Gazebo server in the background and opens **RViz2** for 3D visualization. It displays the robot, the TF frames, the MOLA local map, and draws the desired path in real-time.
```bash
ros2 launch rnc_demo drawn_trajectory_simulation.launch.py
```
### 2. `simulation.launch.py` (Full Physics GUI)
Runs the full **Gazebo Client (GUI)**. Useful if you want to visually inspect the physical interactions, add obstacles, or check for wheel slip in the 3D world.
```bash
ros2 launch rnc_demo simulation.launch.py
```
MOLA visualization can be enabled alongside Gazebo:
```bash
# Project RViz with the MOLA local map and desired path
ros2 launch rnc_demo simulation.launch.py use_project_rviz:=true

# MOLA's own RViz configuration
ros2 launch rnc_demo simulation.launch.py use_rviz:=true

# MOLA's native ImGui GUI
ros2 launch rnc_demo simulation.launch.py use_mola_gui:=true
```
The native MOLA GUI uses GLFW and needs X11; `simulation.launch.py` forces X11 only when `use_mola_gui:=true` is set, avoiding the `glfwCreateWindow failed` error under Wayland.
### 3. `real_robot.launch.py` (Physical Deployment)
To be used when the physical TurtleBot3 is powered on and connected to the same Wi-Fi network. This file launches MOLA-LO, RViz2, and the control nodes with local relocalization recovery enabled by default. (Gazebo and spawn nodes are excluded). Do not run Cartographer on the robot at the same time.
```bash
ros2 launch rnc_demo real_robot.launch.py
```
The real-robot recovery uses `recovery_mola_params.yaml`, `mola_forward_odom:=false`, and `/cmd_vel_smc` by default. To use the previous `odom_node`-only pipeline, pass `enable_recovery:=false`.
### 4. `displacement_test.launch.py` (Teleport Robustness Test)
Starts the simulation with the recovery supervisor, the Gazebo teleport actuator, and a Tkinter control window. Click **Déplacement aléatoire** (or one of the quick offset buttons) to teleport the robot while it tracks the trajectory. The supervisor logs its state on `/recovery_status` (`STOPPING -> SETTLING -> RECOVERING -> ALIGNING -> RESUMING -> TRACKING`).
```bash
ros2 launch rnc_demo displacement_test.launch.py use_project_rviz:=true
```
By default this launch uses `mola_forward_odom:=false` so MOLA relies only on LiDAR and does not receive the odometry jump; pass `mola_forward_odom:=true` to compare both behaviors. The first detected displacement freezes the `map -> odom` transform (`freeze_map_odom: true`), so the SMC keeps a stable reference while MOLA continues publishing its own map for RViz. Use `use_gui:=false` for a headless test.
---

## Configuration
Control tuning parameters are exposed in YAML files inside the `config/` directory:
* **`smc_params.yaml`**: Tune the SMC behavior.
* **`mola_lidar2d_points.yaml`**: MOLA 2D LiDAR pipeline used by `mola_slam.launch.py`.
* **`recovery_params.yaml`**: Simulation recovery (odometry jump, frozen `map -> odom`, drive-back to path).
* **`recovery_mola_params.yaml`**: Real-robot recovery (MOLA pose/quality, local relocalization, resume at nearest path point).
* **`sim_displacement_params.yaml`**: Gazebo entity name, displacement defaults, and tracking gating for the teleport actuator.
---

## Plotting Results
During execution, `smc_node` continuously logs the desired and actual trajectories. Once the trajectory is complete, it safely closes `trajectory_data.csv`.
To generate a high-quality Matplotlib graph for academic reporting and performance validation, run:
```bash
python3 plot_trajectory.py
```
This will display the plot and save it as `trajectory_result.png` in your workspace.
