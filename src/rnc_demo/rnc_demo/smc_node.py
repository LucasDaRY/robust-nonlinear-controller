#!/usr/bin/env python3
import math
import os

import numpy as np
import rclpy
from geometry_msgs.msg import Pose2D, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray


class SMCNode(Node):
    def __init__(self):
        super().__init__('smc_node')

        self.declare_parameter('lambda_p', 1.0)
        self.declare_parameter('lambda_i', 0.5)
        self.declare_parameter('lambda_d', 0.000001)
        self.declare_parameter('k', 0.05)
        self.declare_parameter('a', 0.05)
        self.declare_parameter('epsilon', 0.05)
        self.declare_parameter('v_max', 0.15)
        self.declare_parameter('w_max', 1.5)
        self.declare_parameter('int_max', 1.0)
        self.declare_parameter('max_dt', 0.2)
        self.declare_parameter('pose_timeout', 0.5)
        self.declare_parameter('traj_timeout', 0.5)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('tracking_topic', '/tracking_enabled')
        self.declare_parameter(
            'csv_path',
            os.path.expanduser('~/robust_nonlinear_controller/trajectory_data.csv'))

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.sub_pose = self.create_subscription(
            Pose2D, '/robot_pose', self.pose_cb, 10)
        self.sub_traj = self.create_subscription(
            Float64MultiArray, '/desired_trajectory', self.traj_cb, 10)
        self.sub_tracking = self.create_subscription(
            Bool,
            self.get_parameter('tracking_topic').value,
            self.tracking_cb, latched)
        self.pub_cmd = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10)
        self.tracking_enabled = True

        self.h = np.zeros((2, 1))
        self.psi = 0.0
        self.hd = np.zeros((2, 1))
        self.hd_dot = np.zeros((2, 1))
        self.hd_ddot = np.zeros((2, 1))

        self.is_finished = False

        self.err_int = np.zeros((2, 1))
        self.err_prev = np.zeros((2, 1))
        self.err_dot_prev = np.zeros((2, 1))

        self.last_pose_time = None
        self.last_traj_time = None
        self.last_time = self.get_clock().now()
        self.timer = self.create_timer(0.05, self.control_loop)

        self.csv_path = os.path.expanduser(
            self.get_parameter('csv_path').value)
        self.csv_file = None
        self.open_csv()

    def open_csv(self):
        directory = os.path.dirname(self.csv_path)
        if directory:
            os.makedirs(directory, exist_ok=True)

        try:
            self.csv_file = open(self.csv_path, 'w', buffering=1)
            self.csv_file.write("x_des,y_des,x_real,y_real\n")
            self.get_logger().info(f"Saving trajectory data to {self.csv_path}")
        except OSError as exc:
            self.csv_file = None
            self.get_logger().error(
                f"Could not open trajectory CSV {self.csv_path}: {exc}")

    def close_csv(self):
        if self.csv_file is not None and not self.csv_file.closed:
            self.csv_file.close()

    def pose_cb(self, msg):
        a = self.get_parameter('a').value
        self.psi = msg.theta
        self.h[0, 0] = msg.x + a * math.cos(self.psi)
        self.h[1, 0] = msg.y + a * math.sin(self.psi)
        self.last_pose_time = self.get_clock().now()

    def traj_cb(self, msg):
        self.hd[0, 0] = msg.data[0]
        self.hd[1, 0] = msg.data[1]
        self.hd_dot[0, 0] = msg.data[2]
        self.hd_dot[1, 0] = msg.data[3]
        self.hd_ddot[0, 0] = msg.data[4]
        self.hd_ddot[1, 0] = msg.data[5]
        self.is_finished = (msg.data[6] == 1.0)
        self.last_traj_time = self.get_clock().now()

    def tracking_cb(self, msg):
        if self.tracking_enabled == msg.data:
            return
        self.tracking_enabled = msg.data
        self.reset_control_state()
        self.get_logger().info(
            f"Tracking {'enabled' if msg.data else 'disabled'}")

    def publish_stop(self):
        self.pub_cmd.publish(Twist())

    def reset_control_state(self):
        self.err_int = np.zeros((2, 1))
        self.err_prev = np.zeros((2, 1))
        self.err_dot_prev = np.zeros((2, 1))

    def is_stale(self, now, last_time, timeout):
        if last_time is None:
            return True
        return (now - last_time).nanoseconds / 1e9 > timeout

    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        if dt <= 0.0:
            return
        self.last_time = now

        if not self.tracking_enabled:
            self.reset_control_state()
            return

        pose_timeout = self.get_parameter('pose_timeout').value
        traj_timeout = self.get_parameter('traj_timeout').value
        if (self.is_stale(now, self.last_pose_time, pose_timeout)
                or self.is_stale(now, self.last_traj_time, traj_timeout)):
            self.reset_control_state()
            self.publish_stop()
            return

        max_dt = self.get_parameter('max_dt').value
        if dt > max_dt:
            self.reset_control_state()
            self.publish_stop()
            return

        if self.is_finished:
            self.publish_stop()
            self.close_csv()
            return

        if self.csv_file is not None and not self.csv_file.closed:
            self.csv_file.write(
                f"{self.hd[0, 0]},{self.hd[1, 0]},"
                f"{self.h[0, 0]},{self.h[1, 0]}\n")

        lambda_p = self.get_parameter('lambda_p').value
        lambda_i = self.get_parameter('lambda_i').value
        lambda_d = self.get_parameter('lambda_d').value
        k = self.get_parameter('k').value
        a = self.get_parameter('a').value
        epsilon = self.get_parameter('epsilon').value
        v_max = self.get_parameter('v_max').value
        w_max = self.get_parameter('w_max').value
        int_max = self.get_parameter('int_max').value

        if a <= 0.0:
            self.get_logger().error('Parameter a must be strictly positive')
            self.publish_stop()
            return

        err = self.hd - self.h
        err_dot = (err - self.err_prev) / dt
        err_ddot = (err_dot - self.err_dot_prev) / dt
        self.err_int += err * dt
        if int_max > 0.0:
            self.err_int = np.clip(self.err_int, -int_max, int_max)

        s = lambda_p * err + lambda_i * self.err_int + lambda_d * err_dot

        J_inv = np.array([
            [np.cos(self.psi), np.sin(self.psi)],
            [-np.sin(self.psi) / a, np.cos(self.psi) / a],
        ])

        term_ua = (
            self.hd_dot
            + (lambda_i / lambda_p) * err
            + (lambda_d / lambda_p) * err_ddot
        )
        ua = J_inv @ term_ua
        ud = J_inv @ (k * np.tanh(s / epsilon))

        U = ua + ud

        self.err_prev = err
        self.err_dot_prev = err_dot

        twist = Twist()
        twist.linear.x = float(np.clip(U[0, 0], -v_max, v_max))
        twist.angular.z = float(np.clip(U[1, 0], -w_max, w_max))
        self.pub_cmd.publish(twist)

    def destroy_node(self):
        self.close_csv()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SMCNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
