import csv
from datetime import datetime
from fractions import Fraction
import math
import os
import shutil
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray
from gazebo_msgs.msg import ModelStates


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class SMCControllerNode(Node):
    """Non-linear Sliding Mode Controller (Riera et al., Eng. Proc. 2024) with full CSV logging."""

    def __init__(self):
        super().__init__('smc_controller')

        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('log_dir', os.path.expanduser('~/smc_logs'))

        self.declare_parameter('trajectory.amp_x', 0.5)
        self.declare_parameter('trajectory.amp_y', 0.5)
        self.declare_parameter('trajectory.freq_mult_x', 2.0)
        self.declare_parameter('trajectory.freq_mult_y', 1.0)
        self.declare_parameter('trajectory.offset_y', -0.7)
        self.declare_parameter('trajectory.omega', 0.11)
        self.declare_parameter('trajectory.initial_lateral_offset', 0.0)
        self.declare_parameter('trajectory.align_to_robot_start', True)
        self.declare_parameter('trajectory.num_laps', 1.0)

        self.declare_parameter('smc.a', 0.12)
        self.declare_parameter('smc.lambda_p', 1.0)
        self.declare_parameter('smc.lambda_i', 0.55)
        self.declare_parameter('smc.lambda_d', 0.000001)
        self.declare_parameter('smc.k', 0.12)
        self.declare_parameter('smc.k_adapt', 8.0)
        self.declare_parameter('smc.k_max_mult', 2.5)
        self.declare_parameter('smc.epsilon', 0.14)
        self.declare_parameter('smc.integral_limit', 0.18)
        self.declare_parameter('smc.anti_windup_radius', 0.09)
        self.declare_parameter('smc.deriv_filter_alpha', 0.80)
        self.declare_parameter('smc.pos_filter_alpha', 0.0)

        self.declare_parameter('obstacle_avoidance.enabled', True)
        self.declare_parameter('obstacle_avoidance.detection_radius', 0.20)
        self.declare_parameter('obstacle_avoidance.min_valid_range', 0.12)
        self.declare_parameter('obstacle_avoidance.avoid_linear_vel', 0.05)
        self.declare_parameter('obstacle_avoidance.avoid_angular_vel', 0.5)

        self.declare_parameter('limits.min_linear_vel', 0.015)
        self.declare_parameter('limits.max_linear_vel', 0.22)
        self.declare_parameter('limits.max_angular_vel', 0.95)
        self.declare_parameter('limits.max_linear_accel', 0.45)
        self.declare_parameter('limits.max_angular_accel', 3.0)

        self.rate = float(self.get_parameter('control_rate').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.log_dir = str(self.get_parameter('log_dir').value)

        self.amp_x = float(self.get_parameter('trajectory.amp_x').value)
        self.amp_y = float(self.get_parameter('trajectory.amp_y').value)
        self.kx = float(self.get_parameter('trajectory.freq_mult_x').value)
        self.ky = float(self.get_parameter('trajectory.freq_mult_y').value)
        self.offset_y = float(self.get_parameter('trajectory.offset_y').value)
        self.omega = float(self.get_parameter('trajectory.omega').value)
        self.lat_offset = float(self.get_parameter('trajectory.initial_lateral_offset').value)
        self.align_to_start = bool(self.get_parameter('trajectory.align_to_robot_start').value)
        self.num_laps = float(self.get_parameter('trajectory.num_laps').value)

        self.a = float(self.get_parameter('smc.a').value)
        self.lambda_p = float(self.get_parameter('smc.lambda_p').value)
        self.lambda_i = float(self.get_parameter('smc.lambda_i').value)
        self.lambda_d = float(self.get_parameter('smc.lambda_d').value)
        self.k = float(self.get_parameter('smc.k').value)
        self.k_adapt = float(self.get_parameter('smc.k_adapt').value)
        self.k_max_mult = float(self.get_parameter('smc.k_max_mult').value)
        self.epsilon = float(self.get_parameter('smc.epsilon').value)
        self.int_limit = float(self.get_parameter('smc.integral_limit').value)
        self.aw_radius = float(self.get_parameter('smc.anti_windup_radius').value)
        self.alpha = float(self.get_parameter('smc.deriv_filter_alpha').value)
        self.pos_alpha = float(self.get_parameter('smc.pos_filter_alpha').value)

        self.obs_enabled = bool(self.get_parameter('obstacle_avoidance.enabled').value)
        self.obs_radius = float(self.get_parameter('obstacle_avoidance.detection_radius').value)
        self.obs_min_range = float(self.get_parameter('obstacle_avoidance.min_valid_range').value)
        self.obs_v = float(self.get_parameter('obstacle_avoidance.avoid_linear_vel').value)
        self.obs_w = float(self.get_parameter('obstacle_avoidance.avoid_angular_vel').value)

        self.v_min = float(self.get_parameter('limits.min_linear_vel').value)
        self.v_max = float(self.get_parameter('limits.max_linear_vel').value)
        self.w_max = float(self.get_parameter('limits.max_angular_vel').value)
        self.a_lin_max = float(self.get_parameter('limits.max_linear_accel').value)
        self.a_ang_max = float(self.get_parameter('limits.max_angular_accel').value)

        self.total_duration = self.num_laps * self._compute_lap_duration()

        # EKF state
        self.x = 0.0
        self.y = 0.0
        self.psi = 0.0
        self.vx_body = 0.0
        self.vy_body = 0.0
        self.wz_body = 0.0
        self.odom_received = False

        # Raw wheel odometry state (for slip logging)
        self.wheel_x = float('nan')
        self.wheel_y = float('nan')
        self.wheel_psi = float('nan')
        self.wheel_init = None
        self.ekf_init = None

        # Gazebo ground-truth state (NaN on real robot)
        self.gt_x = float('nan')
        self.gt_y = float('nan')
        self.gt_psi = float('nan')

        self.obstacle_detected = False

        # Subscriptions
        self.create_subscription(Odometry, self.odom_topic, self.odom_callback, 10)
        self.create_subscription(Odometry, '/odom', self.wheel_odom_callback, 10)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.gazebo_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.desired_pose_pub = self.create_publisher(PoseStamped, '/smc/desired_pose', 10)
        self.error_pub = self.create_publisher(Float64MultiArray, '/smc/tracking_error', 10)

        # Controller internal variables
        self.err_prev = None
        self.err_dot_prev = np.zeros(2)
        self.err_dot_filt = np.zeros(2)
        self.err_ddot_filt = np.zeros(2)
        self.err_int = np.zeros(2)
        self.prev_v_cmd = 0.0
        self.prev_w_cmd = 0.0
        self.dist_filt = np.zeros(2)

        self.first_odom_time = None
        self.initialized = False
        self.trajectory_completed = False
        self.start_time = None
        self.last_time = None
        self.traj_origin = np.zeros(2)
        self.traj_rot = np.eye(2)

        # CSV Logger initialization
        os.makedirs(self.log_dir, exist_ok=True)
        stamp_str = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.csv_path = os.path.join(self.log_dir, f'smc_run_{stamp_str}.csv')
        self.latest_csv_path = os.path.join(self.log_dir, 'latest_run.csv')
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            't',
            # State (EKF + Wheel + Gazebo GT)
            'x_est', 'y_est', 'psi_est', 'vx_est', 'vy_est', 'wz_est',
            'x_wheel', 'y_wheel', 'psi_wheel',
            'x_gt', 'y_gt', 'psi_gt',
            # Outputs & Errors
            'hx', 'hy', 'err_x', 'err_y', 'err_norm', 'sx', 'sy',
            # Trajectory
            'xd', 'yd', 'psid', 'vxd', 'vyd',
            # Inputs
            'ua_v', 'ua_w', 'ud_v', 'ud_w', 'v_raw', 'w_raw', 'v_cmd', 'w_cmd', 'obstacle_active',
            # Disturbances
            'dist_x_est', 'dist_y_est', 'dist_norm_est', 'wheel_slip_norm'
        ])

        self.create_timer(1.0 / self.rate, self.control_loop)
        self.get_logger().info(f'SMC controller started. Logging to {self.csv_path}')

    def odom_callback(self, msg: Odometry):
        raw_x = msg.pose.pose.position.x
        raw_y = msg.pose.pose.position.y
        if not self.odom_received or self.pos_alpha <= 0.0:
            self.x = raw_x
            self.y = raw_y
        else:
            self.x = self.pos_alpha * self.x + (1.0 - self.pos_alpha) * raw_x
            self.y = self.pos_alpha * self.y + (1.0 - self.pos_alpha) * raw_y
        self.psi = yaw_from_quaternion(msg.pose.pose.orientation)
        self.vx_body = msg.twist.twist.linear.x
        self.vy_body = msg.twist.twist.linear.y
        self.wz_body = msg.twist.twist.angular.z
        self.odom_received = True

    def wheel_odom_callback(self, msg: Odometry):
        self.wheel_x = msg.pose.pose.position.x
        self.wheel_y = msg.pose.pose.position.y
        self.wheel_psi = yaw_from_quaternion(msg.pose.pose.orientation)

    def gazebo_callback(self, msg: ModelStates):
        for i, name in enumerate(msg.name):
            if 'burger' in name:
                self.gt_x = msg.pose[i].position.x
                self.gt_y = msg.pose[i].position.y
                self.gt_psi = yaw_from_quaternion(msg.pose[i].orientation)
                return

    def scan_callback(self, msg: LaserScan):
        if not self.obs_enabled:
            self.obstacle_detected = False
            return

        angle = msg.angle_min
        hits = 0
        for r in msg.ranges:
            if math.isfinite(r) and self.obs_min_range <= r < self.obs_radius:
                if math.cos(angle) >= 0.0:
                    hits += 1
                    if hits >= 3:
                        self.obstacle_detected = True
                        return
            angle += msg.angle_increment

        self.obstacle_detected = False

    def _compute_lap_duration(self) -> float:
        fx = Fraction(str(self.kx)).limit_denominator(100)
        fy = Fraction(str(self.ky)).limit_denominator(100)
        period_cycles = math.lcm(fx.denominator, fy.denominator) / math.gcd(fx.numerator, fy.numerator)
        return period_cycles * (2.0 * math.pi / self.omega)

    def _raw_trajectory(self, t: float):
        wx = self.kx * self.omega
        wy = self.ky * self.omega
        x = self.amp_x * math.sin(wx * t)
        y = self.amp_y * math.cos(wy * t) + self.offset_y
        xd = self.amp_x * wx * math.cos(wx * t)
        yd = -self.amp_y * wy * math.sin(wy * t)
        return np.array([x, y]), np.array([xd, yd])

    def _setup_trajectory_alignment(self, robot_x: float, robot_y: float, robot_psi: float):
        p0, v0 = self._raw_trajectory(0.0)
        psi_traj0 = math.atan2(v0[1], v0[0])

        if self.align_to_start:
            d_psi = robot_psi - psi_traj0
            c, s = math.cos(d_psi), math.sin(d_psi)
            self.traj_rot = np.array([[c, -s], [s, c]])
            normal_vec = np.array([math.sin(robot_psi), -math.cos(robot_psi)])
            desired_start = np.array([robot_x, robot_y]) + self.lat_offset * normal_vec
            self.traj_origin = desired_start - (self.traj_rot @ p0)
        else:
            self.traj_rot = np.eye(2)
            self.traj_origin = np.zeros(2)

    def get_desired_state(self, t: float):
        p_raw, v_raw = self._raw_trajectory(t)
        return self.traj_origin + (self.traj_rot @ p_raw), self.traj_rot @ v_raw

    def control_loop(self):
        if not self.odom_received:
            return

        x, y, psi = self.x, self.y, self.psi
        now = self.get_clock().now()

        if self.first_odom_time is None:
            self.first_odom_time = now
            return

        if not self.initialized:
            if (now - self.first_odom_time).nanoseconds * 1e-9 < 2.0:
                return
            self._setup_trajectory_alignment(x, y, psi)
            self.ekf_init = np.array([x, y])
            if math.isfinite(self.wheel_x):
                self.wheel_init = np.array([self.wheel_x, self.wheel_y])
            self.start_time = now
            self.last_time = now
            self.initialized = True
            self.get_logger().info(f'Trajectory aligned at ({x:+.2f}, {y:+.2f}). Tracking started.')
            return

        t = (now - self.start_time).nanoseconds * 1e-9
        if t >= self.total_duration:
            self.prev_v_cmd = 0.0
            self.prev_w_cmd = 0.0
            self.cmd_pub.publish(Twist())
            if not self.trajectory_completed:
                self.trajectory_completed = True
                self.csv_file.flush()
                shutil.copyfile(self.csv_path, self.latest_csv_path)
                self.get_logger().info(f'Lap completed in {t:.1f} s. Saved log to {self.latest_csv_path}')
            return

        dt = (now - self.last_time).nanoseconds * 1e-9
        if dt < 1e-4:
            return
        self.last_time = now

        hd, hd_dot = self.get_desired_state(t)
        psid = math.atan2(hd_dot[1], hd_dot[0])
        h = np.array([x + self.a * math.cos(psi), y + self.a * math.sin(psi)])
        err = hd - h
        err_norm = float(np.linalg.norm(err))

        if self.err_prev is None:
            self.err_prev = err.copy()

        # Kinematic Jacobian J(psi)
        J = np.array([
            [math.cos(psi), -self.a * math.sin(psi)],
            [math.sin(psi),  self.a * math.cos(psi)]
        ])

        if self.obstacle_detected:
            ua = np.zeros(2)
            ud = np.zeros(2)
            U = np.array([self.obs_v, self.obs_w])
            v_cmd = float(self.obs_v)
            w_cmd = float(self.obs_w)
            self.prev_v_cmd = v_cmd
            self.prev_w_cmd = w_cmd
            s = np.zeros(2)
            self.err_prev = err.copy()
        else:
            if err_norm < self.aw_radius:
                self.err_int = np.clip(self.err_int + err * dt, -self.int_limit, self.int_limit)

            raw_err_dot = (err - self.err_prev) / dt
            self.err_dot_filt = self.alpha * self.err_dot_filt + (1.0 - self.alpha) * raw_err_dot
            err_dot = self.err_dot_filt

            raw_err_ddot = (err_dot - self.err_dot_prev) / dt
            self.err_ddot_filt = self.alpha * self.err_ddot_filt + (1.0 - self.alpha) * raw_err_ddot
            err_ddot = np.clip(self.err_ddot_filt, -0.5, 0.5)

            self.err_prev = err.copy()
            self.err_dot_prev = err_dot.copy()

            s = self.lambda_p * err + self.lambda_i * self.err_int + self.lambda_d * err_dot

            J_inv = np.array([
                [math.cos(psi), math.sin(psi)],
                [-math.sin(psi) / self.a, math.cos(psi) / self.a]
            ])

            k_mult = min(1.0 + self.k_adapt * max(0.0, err_norm - 0.04), self.k_max_mult)
            k_eff = self.k * k_mult

            term_ua = hd_dot + (self.lambda_i / self.lambda_p) * err + (self.lambda_d / self.lambda_p) * err_ddot
            ua = J_inv @ term_ua
            ud = J_inv @ (k_eff * np.tanh(s / self.epsilon))
            U = ua + ud

            ramp = min(t / 2.0, 1.0)
            target_v = float(np.clip(ramp * U[0], ramp * self.v_min, self.v_max))
            target_w = float(np.clip(ramp * U[1], -self.w_max, self.w_max))

            dv_max = self.a_lin_max * dt
            dw_max = self.a_ang_max * dt
            v_cmd = float(np.clip(target_v, self.prev_v_cmd - dv_max, self.prev_v_cmd + dv_max))
            w_cmd = float(np.clip(target_w, self.prev_w_cmd - dw_max, self.prev_w_cmd + dw_max))

            self.prev_v_cmd = v_cmd
            self.prev_w_cmd = w_cmd

        cmd = Twist()
        cmd.linear.x = v_cmd
        cmd.angular.z = w_cmd
        self.cmd_pub.publish(cmd)

        # Estimate kinematic disturbance: d_hat = h_dot_measured - J(psi) * u_cmd
        vx_world = self.vx_body * math.cos(psi) - self.vy_body * math.sin(psi)
        vy_world = self.vx_body * math.sin(psi) + self.vy_body * math.cos(psi)
        h_dot_meas = np.array([
            vx_world - self.a * self.wz_body * math.sin(psi),
            vy_world + self.a * self.wz_body * math.cos(psi)
        ])
        h_dot_nom = J @ np.array([v_cmd, w_cmd])
        raw_dist = h_dot_meas - h_dot_nom
        self.dist_filt = 0.7 * self.dist_filt + 0.3 * raw_dist
        dist_norm = float(np.linalg.norm(self.dist_filt))

        # Cumulative slip / push displacement between EKF and raw wheel odometry
        if self.wheel_init is not None and math.isfinite(self.wheel_x):
            ekf_disp = np.array([x, y]) - self.ekf_init
            wheel_disp = np.array([self.wheel_x, self.wheel_y]) - self.wheel_init
            slip_norm = float(np.linalg.norm(ekf_disp - wheel_disp))
        else:
            slip_norm = float('nan')

        # Write synchronized log row
        self.csv_writer.writerow([
            f'{t:.4f}',
            f'{x:.5f}', f'{y:.5f}', f'{psi:.5f}',
            f'{vx_world:.5f}', f'{vy_world:.5f}', f'{self.wz_body:.5f}',
            f'{self.wheel_x:.5f}', f'{self.wheel_y:.5f}', f'{self.wheel_psi:.5f}',
            f'{self.gt_x:.5f}', f'{self.gt_y:.5f}', f'{self.gt_psi:.5f}',
            f'{h[0]:.5f}', f'{h[1]:.5f}',
            f'{err[0]:.5f}', f'{err[1]:.5f}', f'{err_norm:.5f}',
            f'{s[0]:.5f}', f'{s[1]:.5f}',
            f'{hd[0]:.5f}', f'{hd[1]:.5f}', f'{psid:.5f}',
            f'{hd_dot[0]:.5f}', f'{hd_dot[1]:.5f}',
            f'{ua[0]:.5f}', f'{ua[1]:.5f}', f'{ud[0]:.5f}', f'{ud[1]:.5f}',
            f'{U[0]:.5f}', f'{U[1]:.5f}', f'{v_cmd:.5f}', f'{w_cmd:.5f}',
            int(self.obstacle_detected),
            f'{self.dist_filt[0]:.5f}', f'{self.dist_filt[1]:.5f}',
            f'{dist_norm:.5f}', f'{slip_norm:.5f}'
        ])
        self.csv_file.flush()

        # Publish visualization messages
        des_msg = PoseStamped()
        des_msg.header.stamp = now.to_msg()
        des_msg.header.frame_id = self.frame_id
        des_msg.pose.position.x = float(hd[0])
        des_msg.pose.position.y = float(hd[1])
        qx, qy, qz, qw = quaternion_from_yaw(psid)
        des_msg.pose.orientation.x = qx
        des_msg.pose.orientation.y = qy
        des_msg.pose.orientation.z = qz
        des_msg.pose.orientation.w = qw
        self.desired_pose_pub.publish(des_msg)

        err_msg = Float64MultiArray()
        err_msg.data = [float(err[0]), float(err[1]), err_norm]
        self.error_pub.publish(err_msg)

    def close_logs(self):
        if not self.csv_file.closed:
            self.csv_file.flush()
            self.csv_file.close()
            shutil.copyfile(self.csv_path, self.latest_csv_path)


def main(args=None):
    rclpy.init(args=args)
    node = SMCControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.close_logs()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()