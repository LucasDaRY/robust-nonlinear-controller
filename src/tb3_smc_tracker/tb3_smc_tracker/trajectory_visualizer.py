import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from gazebo_msgs.msg import ModelStates


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class TrajectoryVisualizerNode(Node):
    """Publishes desired, EKF-estimated, and Gazebo ground-truth paths in odom frame for RViz2."""

    def __init__(self):
        super().__init__('trajectory_visualizer')

        self.declare_parameter('publish_rate', 15.0)
        self.declare_parameter('max_path_points', 2500)
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('robot_model_name', 'burger')
        self.declare_parameter('gazebo_spawn_x', 0.0)
        self.declare_parameter('gazebo_spawn_y', 0.0)
        self.declare_parameter('gazebo_spawn_yaw', 0.0)

        self.rate = float(self.get_parameter('publish_rate').value)
        self.max_pts = int(self.get_parameter('max_path_points').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.model_name = str(self.get_parameter('robot_model_name').value)
        self.spawn_x = float(self.get_parameter('gazebo_spawn_x').value)
        self.spawn_y = float(self.get_parameter('gazebo_spawn_y').value)
        self.spawn_yaw = float(self.get_parameter('gazebo_spawn_yaw').value)

        self.desired_path = Path()
        self.desired_path.header.frame_id = self.frame_id

        self.estimated_path = Path()
        self.estimated_path.header.frame_id = self.frame_id

        self.gt_path = Path()
        self.gt_path.header.frame_id = self.frame_id

        self.desired_pub = self.create_publisher(Path, '/smc/desired_path', 10)
        self.estimated_pub = self.create_publisher(Path, '/smc/estimated_path', 10)
        self.gt_pub = self.create_publisher(Path, '/smc/ground_truth_path', 10)

        self.create_subscription(PoseStamped, '/smc/desired_pose', self.desired_cb, 10)
        self.create_subscription(Odometry, self.odom_topic, self.odom_filtered_cb, 10)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.gazebo_cb, 10)

        self.create_timer(1.0 / self.rate, self.publish_paths)

    def _append_pose(self, path_msg: Path, pose_stamped: PoseStamped):
        if len(path_msg.poses) > 0:
            last = path_msg.poses[-1].pose.position
            cur = pose_stamped.pose.position
            if math.hypot(cur.x - last.x, cur.y - last.y) < 0.005:
                return
        path_msg.poses.append(pose_stamped)
        if len(path_msg.poses) > self.max_pts:
            path_msg.poses.pop(0)

    def desired_cb(self, msg: PoseStamped):
        self._append_pose(self.desired_path, msg)

    def odom_filtered_cb(self, msg: Odometry):
        ps = PoseStamped()
        ps.header = msg.header
        ps.header.frame_id = self.frame_id
        ps.pose = msg.pose.pose
        self._append_pose(self.estimated_path, ps)

    def gazebo_cb(self, msg: ModelStates):
        idx = -1
        for i, name in enumerate(msg.name):
            if self.model_name in name:
                idx = i
                break
        if idx < 0:
            return

        gz_pose = msg.pose[idx]
        dx = gz_pose.position.x - self.spawn_x
        dy = gz_pose.position.y - self.spawn_y
        c = math.cos(-self.spawn_yaw)
        s = math.sin(-self.spawn_yaw)

        ps = PoseStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = self.frame_id
        ps.pose.position.x = c * dx - s * dy
        ps.pose.position.y = s * dx + c * dy
        qx, qy, qz, qw = quaternion_from_yaw(yaw_from_quaternion(gz_pose.orientation) - self.spawn_yaw)
        ps.pose.orientation.x = qx
        ps.pose.orientation.y = qy
        ps.pose.orientation.z = qz
        ps.pose.orientation.w = qw

        self._append_pose(self.gt_path, ps)

    def publish_paths(self):
        stamp = self.get_clock().now().to_msg()
        if self.desired_path.poses:
            self.desired_path.header.stamp = stamp
            self.desired_pub.publish(self.desired_path)
        if self.estimated_path.poses:
            self.estimated_path.header.stamp = stamp
            self.estimated_pub.publish(self.estimated_path)
        if self.gt_path.poses:
            self.gt_path.header.stamp = stamp
            self.gt_pub.publish(self.gt_path)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryVisualizerNode()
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