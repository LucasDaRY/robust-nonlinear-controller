#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


class GroundTruthNode(Node):
    def __init__(self):
        super().__init__('ground_truth_node')

        self.declare_parameter('robot_model_name', 'burger')
        self.model_name = self.get_parameter('robot_model_name').value

        self.pub_path = self.create_publisher(Path, '/ground_truth_path', 10)

        self._path_msg = Path()
        self._path_msg.header.frame_id = 'map'
        self._last_pub_ns = 0

        self.sub = self.create_subscription(
            ModelStates,
            '/gazebo/model_states',
            self.model_states_cb,
            10,
        )

        self.get_logger().info(
            f"GroundTruthNode started — tracking model '{self.model_name}'"
        )

    def model_states_cb(self, msg: ModelStates):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self._last_pub_ns < 50_000_000:  # 20 Hz max
            return

        try:
            idx = msg.name.index(self.model_name)
        except ValueError:
            return

        self._last_pub_ns = now_ns

        stamped = PoseStamped()
        stamped.header.frame_id = 'map'
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.pose = msg.pose[idx]

        self._path_msg.poses.append(stamped)
        self._path_msg.header.stamp = stamped.header.stamp
        self.pub_path.publish(self._path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()