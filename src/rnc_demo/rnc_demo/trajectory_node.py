#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Pose2D, PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
import sympy as sp


class TrajectoryNode(Node):
    def __init__(self):
        super().__init__('trajectory_node')

        self.declare_parameter('a', 0.05)
        self.declare_parameter('frame_id', 'map')

        self.pub_cmd = self.create_publisher(Float64MultiArray, '/desired_trajectory', 10)
        self.pub_path = self.create_publisher(Path, '/desired_path', 10)

        self.sub_pose = self.create_subscription(Pose2D, '/robot_pose', self.pose_cb, 10)
        self.reset_srv = self.create_service(
            Trigger, '/reset_trajectory', self.reset_trajectory_cb)
        self.robot_ready = False
        self.current_pose = None

        self.timer_cmd = self.create_timer(0.05, self.timer_cb)
        self.timer_path = self.create_timer(1.0, self.publish_path)

        self.t0 = None
        self.initial_pose = None
        self.control_start = None
        self.alignment_angle = 0.0

        self.omega = 0.1
        self.t_max = 2.0 * math.pi / self.omega
        t_sym = sp.Symbol('t')

        x_sym = 0.5 * sp.sin(2.0 * self.omega * t_sym)
        y_sym = 0.5 * sp.cos(self.omega * t_sym) - 0.7

        x_dot_sym = sp.diff(x_sym, t_sym)
        y_dot_sym = sp.diff(y_sym, t_sym)
        x_ddot_sym = sp.diff(x_dot_sym, t_sym)
        y_ddot_sym = sp.diff(y_dot_sym, t_sym)

        self.get_x = sp.lambdify(t_sym, x_sym, 'math')
        self.get_y = sp.lambdify(t_sym, y_sym, 'math')
        self.get_dx = sp.lambdify(t_sym, x_dot_sym, 'math')
        self.get_dy = sp.lambdify(t_sym, y_dot_sym, 'math')
        self.get_ddx = sp.lambdify(t_sym, x_ddot_sym, 'math')
        self.get_ddy = sp.lambdify(t_sym, y_ddot_sym, 'math')

        self.curve_start = (self.get_x(0.0), self.get_y(0.0))
        self.curve_tangent_angle = math.atan2(
            self.get_dy(0.0), self.get_dx(0.0))

    def pose_cb(self, msg):
        self.current_pose = (msg.x, msg.y, msg.theta)
        if self.robot_ready:
            return

        a = self.get_parameter('a').value
        theta = msg.theta

        self.initial_pose = (msg.x, msg.y, theta)
        self.control_start = (
            msg.x + a * math.cos(theta),
            msg.y + a * math.sin(theta),
        )
        self.alignment_angle = theta - self.curve_tangent_angle
        self.robot_ready = True

        self.get_logger().info(
            f"Robot detected at x={msg.x:.3f}, y={msg.y:.3f}, "
            f"theta={theta:.3f}; trajectory aligned")

    def reset_trajectory_cb(self, _request, response):
        if not self.robot_ready or self.current_pose is None:
            response.success = False
            response.message = 'trajectory is not initialized'
            return response

        x, y, _theta = self.current_pose
        best_t = 0.0
        best_distance = float('inf')
        steps = max(1, int(self.t_max / 0.05) + 1)
        for index in range(steps + 1):
            t_sim = min(index * 0.05, self.t_max)
            x_d, y_d = self.transform_position(
                self.get_x(t_sim), self.get_y(t_sim))
            distance = (x_d - x) ** 2 + (y_d - y) ** 2
            if distance < best_distance:
                best_distance = distance
                best_t = t_sim

        now = self.get_clock().now().nanoseconds / 1e9
        self.t0 = now - best_t
        self.get_logger().info(
            f"Trajectory reset at t={best_t:.2f}s "
            f"(distance={math.sqrt(best_distance):.3f}m)")
        response.success = True
        response.message = f'resume at t={best_t:.2f}'
        return response

    def transform_position(self, x, y):
        dx = x - self.curve_start[0]
        dy = y - self.curve_start[1]
        cos_a = math.cos(self.alignment_angle)
        sin_a = math.sin(self.alignment_angle)

        return (
            self.control_start[0] + cos_a * dx - sin_a * dy,
            self.control_start[1] + sin_a * dx + cos_a * dy,
        )

    def transform_vector(self, vx, vy):
        cos_a = math.cos(self.alignment_angle)
        sin_a = math.sin(self.alignment_angle)

        return (
            cos_a * vx - sin_a * vy,
            sin_a * vx + cos_a * vy,
        )

    def publish_path(self):
        if not self.robot_ready:
            return

        frame_id = self.get_parameter('frame_id').value
        path_msg = Path()
        path_msg.header.frame_id = frame_id
        path_msg.header.stamp = self.get_clock().now().to_msg()

        for i in range(1000):
            t_sim = i * 0.5
            if t_sim > self.t_max:
                break

            x, y = self.transform_position(
                self.get_x(t_sim), self.get_y(t_sim))

            pose = PoseStamped()
            pose.header.frame_id = frame_id
            pose.header.stamp = path_msg.header.stamp
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0

            path_msg.poses.append(pose)

        self.pub_path.publish(path_msg)

    def timer_cb(self):
        current_time = self.get_clock().now().nanoseconds / 1e9

        if current_time <= 0.0 or not self.robot_ready:
            return

        if self.t0 is None:
            self.t0 = current_time
            self.get_logger().info("Robot detected. Starting trajectory.")

        t = current_time - self.t0

        if t >= self.t_max:
            t = self.t_max
            stop_flag = 1.0
        else:
            stop_flag = 0.0

        x_d, y_d = self.transform_position(
            self.get_x(t), self.get_y(t))
        x_d_dot, y_d_dot = self.transform_vector(
            self.get_dx(t), self.get_dy(t))
        x_d_ddot, y_d_ddot = self.transform_vector(
            self.get_ddx(t), self.get_ddy(t))

        msg = Float64MultiArray()
        msg.data = [
            x_d, y_d,
            x_d_dot, y_d_dot,
            x_d_ddot, y_d_ddot,
            stop_flag,
        ]
        self.pub_cmd.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryNode()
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
