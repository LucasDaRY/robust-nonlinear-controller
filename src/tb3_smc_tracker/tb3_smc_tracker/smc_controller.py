from fractions import Fraction
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import Float64MultiArray
import tf2_ros


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class SMCControllerNode(Node):
    def __init__(self):
        super().__init__('smc_controller')

        # Déclaration des paramètres YAML
        self.declare_parameter('control_rate', 30.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        self.declare_parameter('trajectory.amp_x', 0.5)
        self.declare_parameter('trajectory.amp_y', 0.5)
        self.declare_parameter('trajectory.freq_mult_x', 2.0)
        self.declare_parameter('trajectory.freq_mult_y', 1.0)
        self.declare_parameter('trajectory.offset_y', -0.7)
        self.declare_parameter('trajectory.omega', 0.12)
        self.declare_parameter('trajectory.initial_lateral_offset', 0.10)
        self.declare_parameter('trajectory.align_to_robot_start', True)
        self.declare_parameter('trajectory.num_laps', 1.0)

        self.declare_parameter('smc.a', 0.08)
        self.declare_parameter('smc.lambda_p', 1.6)
        self.declare_parameter('smc.lambda_i', 0.35)
        self.declare_parameter('smc.lambda_d', 0.15)
        self.declare_parameter('smc.k', 0.18)
        self.declare_parameter('smc.epsilon', 0.08)
        self.declare_parameter('smc.integral_limit', 0.5)
        self.declare_parameter('smc.deriv_filter_alpha', 0.65)

        self.declare_parameter('limits.max_linear_vel', 0.22)
        self.declare_parameter('limits.max_angular_vel', 2.84)

        # Lecture des paramètres
        self.rate = self.get_parameter('control_rate').value
        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.amp_x = self.get_parameter('trajectory.amp_x').value
        self.amp_y = self.get_parameter('trajectory.amp_y').value
        self.kx = self.get_parameter('trajectory.freq_mult_x').value
        self.ky = self.get_parameter('trajectory.freq_mult_y').value
        self.offset_y = self.get_parameter('trajectory.offset_y').value
        self.omega = self.get_parameter('trajectory.omega').value
        self.lat_offset = self.get_parameter('trajectory.initial_lateral_offset').value
        self.align_to_start = self.get_parameter('trajectory.align_to_robot_start').value
        self.num_laps = self.get_parameter('trajectory.num_laps').value

        self.a = self.get_parameter('smc.a').value
        self.lambda_p = self.get_parameter('smc.lambda_p').value
        self.lambda_i = self.get_parameter('smc.lambda_i').value
        self.lambda_d = self.get_parameter('smc.lambda_d').value
        self.k = self.get_parameter('smc.k').value
        self.epsilon = self.get_parameter('smc.epsilon').value
        self.int_limit = self.get_parameter('smc.integral_limit').value
        self.alpha = self.get_parameter('smc.deriv_filter_alpha').value

        self.v_max = self.get_parameter('limits.max_linear_vel').value
        self.w_max = self.get_parameter('limits.max_angular_vel').value

        self.lap_duration = self._compute_lap_duration()
        self.total_duration = self.num_laps * self.lap_duration

        # TF2 Listener pour récupérer la pose fusionnée (LiDAR + IMU + Encodeurs)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.desired_pose_pub = self.create_publisher(PoseStamped, '/smc/desired_pose', 10)
        self.estimated_pose_pub = self.create_publisher(PoseStamped, '/smc/estimated_pose', 10)
        self.error_pub = self.create_publisher(Float64MultiArray, '/smc/tracking_error', 10)

        # États internes du SMC
        self.err_prev = np.zeros(2)
        self.err_dot_prev = np.zeros(2)
        self.err_dot_filt = np.zeros(2)
        self.err_ddot_filt = np.zeros(2)
        self.err_int = np.zeros(2)

        self.initialized = False
        self.trajectory_completed = False
        self.start_time = None
        self.last_time = None

        # Transformation de recalage pour garantir un départ parallèle à 10 cm
        self.traj_origin = np.zeros(2)
        self.traj_rot = np.eye(2)

        self.timer = self.create_timer(1.0 / self.rate, self.control_loop)
        self.get_logger().info(
            f'Contrôleur SMC initialisé (durée cible : {self.total_duration:.2f} s pour {self.num_laps} tour). '
            'En attente de la fusion TF map -> base_footprint...'
        )

    def _compute_lap_duration(self) -> float:
        """Calcule la période exacte d'un tour fermé de la courbe paramétrée."""
        fx = Fraction(str(self.kx)).limit_denominator(100)
        fy = Fraction(str(self.ky)).limit_denominator(100)
        period_cycles = math.lcm(fx.denominator, fy.denominator) / math.gcd(fx.numerator, fy.numerator)
        return period_cycles * (2.0 * math.pi / self.omega)

    def _raw_trajectory(self, t: float):
        """Calcule la position et la vitesse brutes sur la courbe paramétrée."""
        wx = self.kx * self.omega
        wy = self.ky * self.omega

        x = self.amp_x * math.sin(wx * t)
        y = self.amp_y * math.cos(wy * t) + self.offset_y

        xd = self.amp_x * wx * math.cos(wx * t)
        yd = -self.amp_y * wy * math.sin(wy * t)

        return np.array([x, y]), np.array([xd, yd])

    def _setup_trajectory_alignment(self, robot_x: float, robot_y: float, robot_psi: float):
        """Positionne le départ de la trajectoire parallèlement au robot, à `initial_lateral_offset`."""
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
        hd = self.traj_origin + (self.traj_rot @ p_raw)
        hd_dot = self.traj_rot @ v_raw
        return hd, hd_dot

    def lookup_robot_pose(self):
        try:
            trans = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.05)
            )
            x = trans.transform.translation.x
            y = trans.transform.translation.y
            psi = yaw_from_quaternion(trans.transform.rotation)
            return x, y, psi
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None

    def control_loop(self):
        pose = self.lookup_robot_pose()
        if pose is None:
            return

        x, y, psi = pose
        now = self.get_clock().now()

        if not self.initialized:
            self._setup_trajectory_alignment(x, y, psi)
            self.start_time = now
            self.last_time = now
            self.initialized = True
            self.get_logger().info(
                f'Pose initiale acquise ({x:.3f}, {y:.3f}, {psi:.3f} rad). '
                f'Trajectoire alignée parallèlement à {self.lat_offset*100:.1f} cm.'
            )
            return

        t = (now - self.start_time).nanoseconds * 1e-9

        # Arrêt propre une fois le nombre de tours effectué
        if t >= self.total_duration:
            self.cmd_pub.publish(Twist())
            if not self.trajectory_completed:
                self.trajectory_completed = True
                self.get_logger().info(
                    f'Trajectoire terminée ({self.num_laps} tour en {t:.2f} s). Arrêt du robot.'
                )
            return

        dt = (now - self.last_time).nanoseconds * 1e-9
        if dt < 1e-4:
            return
        self.last_time = now

        self.hd, hd_dot = self.get_desired_state(t)

        # Point de contrôle déporté à distance 'a' devant l'essieu
        self.h = np.array([
            x + self.a * math.cos(psi),
            y + self.a * math.sin(psi)
        ])

        # --- Loi de commande par modes glissants (SMC) ---
        err = self.hd - self.h

        self.err_int = np.clip(self.err_int + err * dt, -self.int_limit, self.int_limit)

        raw_err_dot = (err - self.err_prev) / dt
        self.err_dot_filt = self.alpha * self.err_dot_filt + (1.0 - self.alpha) * raw_err_dot
        err_dot = self.err_dot_filt

        raw_err_ddot = (err_dot - self.err_dot_prev) / dt
        self.err_ddot_filt = self.alpha * self.err_ddot_filt + (1.0 - self.alpha) * raw_err_ddot
        err_ddot = np.clip(self.err_ddot_filt, -1.0, 1.0)

        self.err_prev = err.copy()
        self.err_dot_prev = err_dot.copy()

        s = self.lambda_p * err + self.lambda_i * self.err_int + self.lambda_d * err_dot

        J_inv = np.array([
            [math.cos(psi), math.sin(psi)],
            [-math.sin(psi) / self.a, math.cos(psi) / self.a]
        ])

        term_ua = hd_dot + (self.lambda_i / self.lambda_p) * err + (self.lambda_d / self.lambda_p) * err_ddot
        ua = J_inv @ term_ua
        ud = J_inv @ (self.k * np.tanh(s / self.epsilon))
        U = ua + ud

        v_cmd = float(np.clip(U[0], -self.v_max, self.v_max))
        w_cmd = float(np.clip(U[1], -self.w_max, self.w_max))

        cmd = Twist()
        cmd.linear.x = v_cmd
        cmd.angular.z = w_cmd
        self.cmd_pub.publish(cmd)

        # Publication des poses et erreurs pour visualisation
        stamp = now.to_msg()

        des_msg = PoseStamped()
        des_msg.header.stamp = stamp
        des_msg.header.frame_id = self.map_frame
        des_msg.pose.position.x = float(self.hd[0])
        des_msg.pose.position.y = float(self.hd[1])
        des_heading = math.atan2(hd_dot[1], hd_dot[0])
        qx, qy, qz, qw = quaternion_from_yaw(des_heading)
        des_msg.pose.orientation.x = qx
        des_msg.pose.orientation.y = qy
        des_msg.pose.orientation.z = qz
        des_msg.pose.orientation.w = qw
        self.desired_pose_pub.publish(des_msg)

        est_msg = PoseStamped()
        est_msg.header.stamp = stamp
        est_msg.header.frame_id = self.map_frame
        est_msg.pose.position.x = float(x)
        est_msg.pose.position.y = float(y)
        qx, qy, qz, qw = quaternion_from_yaw(psi)
        est_msg.pose.orientation.x = qx
        est_msg.pose.orientation.y = qy
        est_msg.pose.orientation.z = qz
        est_msg.pose.orientation.w = qw
        self.estimated_pose_pub.publish(est_msg)

        err_msg = Float64MultiArray()
        err_msg.data = [float(err[0]), float(err[1]), float(np.linalg.norm(err))]
        self.error_pub.publish(err_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SMCControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()