# Sliding Mode Control (SMC) for TurtleBot3 Burger

Project of LAMOULLER Clément, DAVID Lucas, PARIZOT Luan & FERRIER Simon in 5A Rob Engineering

A **ROS 2 Humble** (Ubuntu 22.04) implementation of a non-linear **Sliding Mode Controller (SMC with a PID sliding surface)** for robust trajectory tracking on a **TurtleBot3 Burger**, based on Riera et al. (*Eng. Proc.* 2024).

The package combines an **EKF pose estimation pipeline (`rf2o_laser_odometry` + IMU)** to detect wheel slip and external pushes, a continuous non-linear control law with adaptive reaching gain, automatic 20 Hz CSV logging, and a UHD plotting script.

## 1. System Architecture

```
  /scan (360° LiDAR) ──► [ rf2o_laser_odometry ] ──► /odom_rf2o (x, y) ──┐
                                                                         ├──► [ EKF (robot_localization) ] ──► /odometry/filtered
  /imu (Gyroscope) ──────────────────────────────────► /imu (ψ, ω_z) ────┘                                            │
                                                                                                                      ▼
  /cmd_vel (v, ω) ◄────────────────────────────────────────────────────────── [ smc_controller ] ◄── Desired trajectory hd(t)
                                                                                      │
                                                                                      ├──► ~/smc_logs/latest_run.csv
                                                                                      └──► /smc/desired_pose, /smc/tracking_error

```

### Package Contents

* `tb3_smc_tracker/smc_controller.py`: Main node implementing the SMC law, automatic trajectory alignment at startup, equivalent ($u_a$) and reaching ($u_d$) control computation, simulated disturbance injection (Gazebo only), and 20 Hz CSV data logging.

* `tb3_smc_tracker/trajectory_visualizer.py`: Publishes desired, EKF-estimated, and Gazebo ground-truth paths as `nav_msgs/Path` topics for RViz2.

* `config/ekf.yaml`: Extended Kalman Filter (`robot_localization`) configuration fusing `/odom_rf2o` position $(x, y)$ and `/imu` yaw/yaw-rate $(\psi, \dot{\psi})$.

* `config/smc_params.yaml`: Reference trajectory parameters (figure-8 Lissajous curve), SMC gains, simulated disturbance profile, and TurtleBot3 Burger kinematic limits.

* `launch/gazebo_sim.launch.py`: Full simulation launch file (Gazebo + `smc_arena.world` + `rf2o` + EKF + SMC with automatic disturbances enabled + RViz2).

* `launch/real_robot.launch.py`: Real hardware launch file (`rf2o` + EKF + SMC + RViz2).

* `worlds/smc_arena.world`: $4\text{ m} \times 4\text{ m}$ enclosed Gazebo environment with asymmetric geometric landmarks for LiDAR scan-matching.

* `plot_smc_logs.py`: Python script generating a 16:9 UHD (3840×2160) analysis figure from CSV logs.

## 2. Prerequisites & Build

### 1. Install ROS 2 Humble & Python Dependencies

```bash
sudo apt update
sudo apt install -y \
  ros-humble-robot-localization \
  ros-humble-turtlebot3-gazebo \
  ros-humble-gazebo-ros-pkgs \
  python3-numpy python3-pandas python3-matplotlib
```

### 2. Clone `rf2o_laser_odometry` into `src/`

`ros-humble-rf2o-laser-odometry` is not always packaged in standard `apt` repositories. Clone the ROS 2 branch directly into your workspace `src/` folder so `colcon` builds it cleanly alongside `tb3_smc_tracker` (the launch files also include an automatic fallback installer if missing):

```bash
cd ~/robust_nonlinear_controller/src
git clone --branch ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git
```

### 3. Build the Workspace

```bash
cd ~/robust_nonlinear_controller
colcon build --symlink-install
source install/setup.bash
```

## 3. Running in Gazebo Simulation

### Launch Simulation

```bash
export TURTLEBOT3_MODEL=burger
source ~/robust_nonlinear_controller/install/setup.bash
ros2 launch tb3_smc_tracker gazebo_sim.launch.py
```

The controller waits 2.0 s for `rf2o` and the EKF to stabilize, aligns the trajectory origin and heading with the robot's initial pose (with a configurable initial lateral offset), executes one full lap, and stops automatically.

### Automatic Simulated Disturbances (Enabled by Default)

In `gazebo_sim.launch.py`, `sim_disturbance.enabled` is set to `True` by default (while remaining `false` in `smc_params.yaml` for the real robot). Two smooth half-sine velocity disturbances are automatically injected during the run to test disturbance rejection without manual intervention:

* **Disturbance 1 ($t \in [15.0\text{ s},\; 17.5\text{ s}]$):** $\Delta v = -0.14\text{ m/s}$, $\Delta \omega = +0.55\text{ rad/s}$
* **Disturbance 2 ($t \in [35.0\text{ s},\; 37.5\text{ s}]$):** $\Delta v = +0.10\text{ m/s}$, $\Delta \omega = -0.60\text{ rad/s}$

*(Optional) Manual External Force Injection:* If you also want to manually apply a pure external lateral push (simulating wheel slip) in a second terminal during simulation, run:

```bash
ros2 service call /gazebo/apply_body_wrench gazebo_msgs/srv/ApplyBodyWrench "{
  body_name: 'burger::base_footprint',
  reference_frame: 'world',
  wrench: {force: {x: 0.0, y: 2.5, z: 0.0}},
  duration: {sec: 0, nanosec: 400000000}
}"
```

## 4. Running on the Real TurtleBot3 Burger

### 1. On the Robot's Raspberry Pi (via SSH)

```bash
export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID=<YOUR_GROUP_ID>
ros2 launch turtlebot3_bringup robot.launch.py
```

### 2. On the Control PC (Ubuntu 22.04)

```bash
export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID=<YOUR_GROUP_ID>
source ~/robust_nonlinear_controller/install/setup.bash
ros2 launch tb3_smc_tracker real_robot.launch.py
```

### Experimental Best Practices

* **LiDAR Environment:** Operate near fixed geometric features (walls, boxes, table legs) so `rf2o` scan-matching has reliable constraints.

* **Applying Disturbances:** Push the robot by its **bottom plate** (under the horizontal LiDAR scan plane) so you never occlude the laser beams during a push.

* **Pre-Run RViz2 Check:** Before starting tracking, push the robot by hand (\~50 cm) and verify that the blue `EKF_Odometry` arrow moves in the exact same physical direction.

## 5. Data Logging & Plotting

During every run (Gazebo or real robot), `smc_controller` automatically logs all signals at **20 Hz** to `~/smc_logs/smc_run_YYYYMMDD_HHMMSS.csv` and copies the latest run to `~/smc_logs/latest_run.csv`:

| Category | Logged CSV Columns | 
| ----- | ----- | 
| **State (`x`)** | `x_est`, `y_est`, `psi_est`, `vx_est`, `vy_est`, `wz_est` (EKF); `x_wheel`, `y_wheel`, `psi_wheel` (`/odom`); `x_gt`, `y_gt`, `psi_gt` (Gazebo ground truth) | 
| **Outputs (`y`)** | `hx`, `hy` (look-ahead point $h = [x + a\cos\psi, y + a\sin\psi]^T$), `err_x`, `err_y`, `err_norm`, `sx`, `sy` (PID sliding surface) | 
| **Trajectory (`hd`)** | `xd`, `yd`, `psid`, `vxd`, `vyd` | 
| **Inputs (`u`)** | `ua_v`, `ua_w` (equivalent control), `ud_v`, `ud_w` (reaching control), `v_cmd`, `w_cmd` (controller commands) | 
| **Disturbances (`d`)** | `dist_v_sim`, `dist_w_sim` (injected Gazebo pulses), `dist_x_est`, `dist_y_est`, `dist_norm_est` ($\hat{d} = \dot{h}_{\text{meas}} - J(\psi)u_{\text{cmd}}$), `wheel_slip_norm` (cumulative EKF vs. wheel odometry drift) | 

### Generate UHD Plots

```bash
# Plot the most recent run
python3 ~/smc_logs/plot_smc_logs.py

# Or plot a specific CSV file
python3 ~/smc_logs/plot_smc_logs.py ~/smc_logs/smc_run_20261209_103000.csv
```

The 16:9 UHD figure (`.png`, 3840×2160 px) is saved next to the `.csv` file.

## 6. Control Law Summary (SMC)

Using the off-axis kinematic model at distance $a$ ahead of the wheel axle:

$$
\dot{h} = J(\psi)\,u, \qquad J(\psi) = \begin{bmatrix} \cos\psi & -a\sin\psi \\ \sin\psi & a\cos\psi \end{bmatrix}, \qquad u = \begin{bmatrix} v \\ \omega \end{bmatrix}
$$

Given the tracking error $\tilde{p} = h_d - h$, the PID sliding surface is defined as:

$$
s = \lambda_p \tilde{p} + \lambda_i \int_0^t \tilde{p}(\tau)\,\mathrm{d}\tau + \lambda_d \dot{\tilde{p}}
$$

The complete control law sums the continuous equivalent term $u_a$ (maintaining $\dot{s} = 0$) and the smoothed adaptive reaching term $u_d$ (ensuring $\dot{V} = s^T \dot{s} < 0$ without chattering):

$$
u_{\text{SMC}} = \underbrace{J^{-1}(\psi)\left[\dot{h}_d + \frac{\lambda_i}{\lambda_p}\tilde{p} + \frac{\lambda_d}{\lambda_p}\ddot{\tilde{p}}\right]}_{u_a} + \underbrace{J^{-1}(\psi)\,k_{\text{eff}}\tanh\!\left(\frac{s}{\varepsilon}\right)}_{u_d}
$$
