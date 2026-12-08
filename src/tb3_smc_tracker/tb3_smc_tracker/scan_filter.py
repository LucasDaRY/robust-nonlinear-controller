import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFilterNode(Node):
    """Sanitizes LaserScan messages for rf2o_laser_odometry (REP-117 compliance)."""

    def __init__(self):
        super().__init__('scan_filter')

        self.declare_parameter('input_topic', '/scan')
        self.declare_parameter('output_topic', '/scan_clean')
        self.declare_parameter('min_range', 0.12)
        self.declare_parameter('max_range', 3.5)

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.min_range = float(self.get_parameter('min_range').value)
        self.max_range = float(self.get_parameter('max_range').value)

        # Use SensorDataQoS (Best Effort) to match TurtleBot3 LDS-01/02 and rf2o
        self.sub = self.create_subscription(
            LaserScan,
            input_topic,
            self.scan_callback,
            qos_profile_sensor_data
        )
        self.pub = self.create_publisher(
            LaserScan,
            output_topic,
            qos_profile_sensor_data
        )

    def scan_callback(self, msg: LaserScan):
        clean_msg = LaserScan()
        clean_msg.header = msg.header
        clean_msg.angle_min = msg.angle_min
        clean_msg.angle_max = msg.angle_max
        clean_msg.angle_increment = msg.angle_increment
        clean_msg.time_increment = msg.time_increment
        clean_msg.scan_time = msg.scan_time
        clean_msg.range_min = self.min_range
        clean_msg.range_max = self.max_range

        # Replace 0.0, NaN, Inf, and out-of-bounds rays with finite max_range - 0.01
        # so rf2o spatial range gradients never diverge
        fallback_range = self.max_range - 0.01
        clean_ranges = []
        for r in msg.ranges:
            if not math.isfinite(r) or r <= self.min_range or r >= self.max_range:
                clean_ranges.append(fallback_range)
            else:
                clean_ranges.append(float(r))

        clean_msg.ranges = clean_ranges
        clean_msg.intensities = list(msg.intensities) if msg.intensities else []
        self.pub.publish(clean_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScanFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()