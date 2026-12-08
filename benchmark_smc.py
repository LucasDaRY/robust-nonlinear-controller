#!/usr/bin/env python3
import csv
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float64MultiArray


def yaw_from_q(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class SMCBenchmarkNode(Node):
    def __init__(self, duration: float = 25.0):
        super().__init__('smc_benchmark_node')
        self.duration = duration
        self.t0 = time.monotonic()

        self.stamps = {
            '/scan': [],
            '/odom': [],
            '/odom_rf2o': [],
            '/imu': [],
            '/odometry/filtered': [],
            '/cmd_vel': [],
            '/smc/tracking_error': [],
        }

        self.wheel_poses = []   # (t, x, y, yaw)
        self.rf2o_poses = []    # (t, x, y, yaw)
        self.ekf_poses = []     # (t, x, y, yaw, vx, wz)
        self.imu_yaws = []      # (t, yaw, wz)
        self.cmds = []          # (t, v, w)
        self.errors = []        # (t, ex, ey, enorm)

        self.create_subscription(LaserScan, '/scan', self._cb_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._cb_wheel, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_rf2o', self._cb_rf2o, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self._cb_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self._cb_ekf, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cb_cmd, 10)
        self.create_subscription(Float64MultiArray, '/smc/tracking_error', self._cb_err, 10)

        self.create_timer(0.2, self._check_timeout)
        print(f'[Benchmark] Enregistrement en cours pendant {self.duration:.0f} s (Ctrl+C pour arrêter plus tôt)...', flush=True)

    def _now(self) -> float:
        return time.monotonic() - self.t0

    def _cb_scan(self, msg: LaserScan):
        self.stamps['/scan'].append(self._now())

    def _cb_wheel(self, msg: Odometry):
        t = self._now()
        self.stamps['/odom'].append(t)
        p = msg.pose.pose.position
        self.wheel_poses.append((t, p.x, p.y, yaw_from_q(msg.pose.pose.orientation)))

    def _cb_rf2o(self, msg: Odometry):
        t = self._now()
        self.stamps['/odom_rf2o'].append(t)
        p = msg.pose.pose.position
        self.rf2o_poses.append((t, p.x, p.y, yaw_from_q(msg.pose.pose.orientation)))

    def _cb_imu(self, msg: Imu):
        t = self._now()
        self.stamps['/imu'].append(t)
        self.imu_yaws.append((t, yaw_from_q(msg.orientation), msg.angular_velocity.z))

    def _cb_ekf(self, msg: Odometry):
        t = self._now()
        self.stamps['/odometry/filtered'].append(t)
        p = msg.pose.pose.position
        tw = msg.twist.twist
        self.ekf_poses.append((t, p.x, p.y, yaw_from_q(msg.pose.pose.orientation), tw.linear.x, tw.angular.z))

    def _cb_cmd(self, msg: Twist):
        t = self._now()
        self.stamps['/cmd_vel'].append(t)
        self.cmds.append((t, msg.linear.x, msg.angular.z))

    def _cb_err(self, msg: Float64MultiArray):
        t = self._now()
        self.stamps['/smc/tracking_error'].append(t)
        if len(msg.data) >= 3:
            self.errors.append((t, msg.data[0], msg.data[1], msg.data[2]))

    def _check_timeout(self):
        if self._now() >= self.duration:
            raise KeyboardInterrupt

    @staticmethod
    def _path_length(poses):
        if len(poses) < 2:
            return 0.0
        dist = 0.0
        for i in range(1, len(poses)):
            dist += math.hypot(poses[i][1] - poses[i - 1][1], poses[i][2] - poses[i - 1][2])
        return dist

    @staticmethod
    def _max_step(poses):
        if len(poses) < 2:
            return 0.0
        return max(
            math.hypot(poses[i][1] - poses[i - 1][1], poses[i][2] - poses[i - 1][2])
            for i in range(1, len(poses))
        )

    def save_csv_and_print_report(self):
        csv_path = '/tmp/smc_benchmark.csv'
        with open(csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['topic', 't', 'v1', 'v2', 'v3', 'v4'])
            for t, x, y, yaw in self.wheel_poses:
                writer.writerow(['wheel_odom', f'{t:.4f}', f'{x:.4f}', f'{y:.4f}', f'{yaw:.4f}', ''])
            for t, x, y, yaw in self.rf2o_poses:
                writer.writerow(['rf2o_odom', f'{t:.4f}', f'{x:.4f}', f'{y:.4f}', f'{yaw:.4f}', ''])
            for t, x, y, yaw, vx, wz in self.ekf_poses:
                writer.writerow(['ekf_odom', f'{t:.4f}', f'{x:.4f}', f'{y:.4f}', f'{yaw:.4f}', f'{wz:.4f}'])
            for t, v, w in self.cmds:
                writer.writerow(['cmd_vel', f'{t:.4f}', f'{v:.4f}', f'{w:.4f}', '', ''])
            for t, ex, ey, en in self.errors:
                writer.writerow(['tracking_error', f'{t:.4f}', f'{ex:.4f}', f'{ey:.4f}', f'{en:.4f}', ''])

        elapsed = max(self._now(), 1e-3)
        print('\n================ SMC REAL-ROBOT BENCHMARK REPORT ================')
        print(f'Durée mesurée : {elapsed:.2f} s | CSV complet : {csv_path}\n')

        print('--- 1. FREQUENCES & JITTER DES TOPICS ---')
        for topic, ts in self.stamps.items():
            if len(ts) >= 2:
                dts = np.diff(ts)
                hz = 1.0 / np.mean(dts)
                print(f'{topic:<22}: {hz:6.1f} Hz | dt_mean={np.mean(dts)*1000:5.1f} ms | dt_max={np.max(dts)*1000:6.1f} ms (n={len(ts)})')
            else:
                print(f'{topic:<22}: AUCUN MESSAGE RECU (n={len(ts)})')

        print('\n--- 2. LOCALISATION (ROUES vs RF2O vs EKF vs IMU) ---')
        d_wheel = self._path_length(self.wheel_poses)
        d_rf2o = self._path_length(self.rf2o_poses)
        d_ekf = self._path_length(self.ekf_poses)
        print(f'Distance parcourue -> Roues (/odom): {d_wheel:.3f} m | RF2O: {d_rf2o:.3f} m | EKF: {d_ekf:.3f} m')
        print(f'Saut max entre 2 échantillons -> RF2O: {self._max_step(self.rf2o_poses)*100:.1f} cm | EKF: {self._max_step(self.ekf_poses)*100:.1f} cm')

        if self.ekf_poses:
            ekf_arr = np.array(self.ekf_poses)
            print(f'EKF std(x, y, yaw) : ({np.std(ekf_arr[:,1]):.4f} m, {np.std(ekf_arr[:,2]):.4f} m, {math.degrees(np.std(ekf_arr[:,3])):.2f} deg)')
            print(f'EKF pose finale    : x={ekf_arr[-1,1]:+.3f} m, y={ekf_arr[-1,2]:+.3f} m, yaw={math.degrees(ekf_arr[-1,3]):+.1f} deg')
        if self.wheel_poses:
            wh_arr = np.array(self.wheel_poses)
            print(f'Roues pose finale  : x={wh_arr[-1,1]:+.3f} m, y={wh_arr[-1,2]:+.3f} m, yaw={math.degrees(wh_arr[-1,3]):+.1f} deg')
        if self.imu_yaws:
            imu_arr = np.array(self.imu_yaws)
            dyaw_imu = math.degrees(wrap_angle(imu_arr[-1, 1] - imu_arr[0, 1]))
            print(f'IMU variation cap  : {dyaw_imu:+.1f} deg | wz_std={np.std(imu_arr[:,2]):.4f} rad/s')

        print('\n--- 3. COMMANDE SMC (/cmd_vel) & CHATTERING ---')
        if self.cmds:
            cmd_arr = np.array(self.cmds)
            v = cmd_arr[:, 1]
            w = cmd_arr[:, 2]
            dt_c = np.maximum(np.diff(cmd_arr[:, 0]), 1e-3)
            dw_dt = np.abs(np.diff(w)) / dt_c
            sign_flips = int(np.sum((w[1:] * w[:-1]) < -0.05))
            flip_rate = sign_flips / elapsed
            pct_v_zero = 100.0 * np.mean(v <= 0.005)
            pct_v_sat = 100.0 * np.mean(v >= 0.215)
            pct_w_sat = 100.0 * np.mean(np.abs(w) >= 2.5)
            print(f'v_lin (m/s)   : min={np.min(v):.3f} | mean={np.mean(v):.3f} | max={np.max(v):.3f} | clamp_0={pct_v_zero:.1f}% | sat_max={pct_v_sat:.1f}%')
            print(f'w_ang (rad/s) : min={np.min(w):+.3f} | mean={np.mean(w):+.3f} | max={np.max(w):+.3f} | std={np.std(w):.3f} | sat_max={pct_w_sat:.1f}%')
            print(f'Chattering    : {sign_flips} inversions de signe ({flip_rate:.2f} flips/s) | jerk angulaire moyen={np.mean(dw_dt):.2f} rad/s^2')
        else:
            print('Aucune commande /cmd_vel reçue.')

        print('\n--- 4. ERREUR DE SUIVI (/smc/tracking_error) ---')
        if self.errors:
            err_arr = np.array(self.errors)
            en = err_arr[:, 3]
            rms = float(np.sqrt(np.mean(en ** 2)))
            print(f'Erreur norme  : init={en[0]:.3f} m | mean={np.mean(en):.3f} m | RMS={rms:.3f} m | max={np.max(en):.3f} m | fin={en[-1]:.3f} m')
            print(f'Erreur axes   : mean(|ex|)={np.mean(np.abs(err_arr[:,1])):.3f} m | mean(|ey|)={np.mean(np.abs(err_arr[:,2])):.3f} m')
        else:
            print('Aucune erreur /smc/tracking_error reçue.')
        print('=================================================================\n', flush=True)


def main():
    rclpy.init()
    node = SMCBenchmarkNode(duration=25.0)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_csv_and_print_report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()