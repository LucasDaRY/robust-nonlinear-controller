#!/usr/bin/env python3
import math

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from geometry_msgs.msg import Pose, Quaternion, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String


def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quaternion(yaw):
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


class SimDisplacementNode(Node):
    def __init__(self):
        super().__init__('sim_displacement_node')

        self.declare_parameter('entity_name', 'burger')
        self.declare_parameter('reference_frame', 'world')
        self.declare_parameter('get_state_service', '/get_entity_state')
        self.declare_parameter('set_state_service', '/set_entity_state')
        self.declare_parameter('command_topic', '/sim_displacement_command')
        self.declare_parameter('status_topic', '/sim_displacement_status')
        self.declare_parameter('tracking_topic', '/desired_trajectory')
        self.declare_parameter('require_tracking', True)
        self.declare_parameter('tracking_timeout', 1.0)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('auto_start_delay', 10.0)
        self.declare_parameter('dx', 0.3)
        self.declare_parameter('dy', 0.2)
        self.declare_parameter('dz', 0.0)
        self.declare_parameter('dyaw', 0.5)
        self.declare_parameter('hold_time', 0.0)
        self.declare_parameter('hold_rate', 10.0)

        self.entity_name = self.get_parameter('entity_name').value
        self.reference_frame = self.get_parameter('reference_frame').value
        self.require_tracking = self.get_parameter('require_tracking').value
        self.tracking_timeout = self.get_parameter('tracking_timeout').value
        self.hold_rate = self.get_parameter('hold_rate').value

        self.get_client = self.create_client(
            GetEntityState,
            self.get_parameter('get_state_service').value)
        self.set_client = self.create_client(
            SetEntityState,
            self.get_parameter('set_state_service').value)

        self.status_pub = self.create_publisher(
            String, self.get_parameter('status_topic').value, 10)
        self.tracking_sub = self.create_subscription(
            Float64MultiArray,
            self.get_parameter('tracking_topic').value,
            self.tracking_cb, 10)
        self.command_sub = self.create_subscription(
            Float64MultiArray,
            self.get_parameter('command_topic').value,
            self.command_cb, 10)

        self.busy = False
        self.pending = None
        self.last_tracking_time = None
        self.auto_start_time = None
        self.auto_triggered = False
        self.last_status = None

        self.target_pose = None
        self.origin_z = 0.0
        self.hold_until = 0.0
        self.hold_inflight = False
        self.holding = False

        self.service_timer = self.create_timer(0.5, self.service_timer_cb)
        self.hold_timer = self.create_timer(
            1.0 / max(self.hold_rate, 1.0), self.hold_timer_cb)

        self.publish_status('idle')
        self.get_logger().info(
            f'Displacement actuator ready for entity {self.entity_name}')

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def publish_status(self, status):
        if status == self.last_status:
            return
        self.last_status = status
        self.status_pub.publish(String(data=status))

    def tracking_fresh(self):
        if self.last_tracking_time is None:
            return False
        return self.now_s() - self.last_tracking_time <= self.tracking_timeout

    def tracking_cb(self, _msg):
        self.last_tracking_time = self.now_s()
        if self.get_parameter('auto_start').value and self.auto_start_time is None:
            self.auto_start_time = self.now_s()
            self.get_logger().info('Automatic displacement timer armed')

    def command_cb(self, msg):
        if self.busy:
            self.get_logger().warning('Displacement ignored: actuator is busy')
            self.publish_status('busy')
            return

        if len(msg.data) < 4:
            self.get_logger().error(
                'Command must contain dx, dy, dz, dyaw and optional hold_time')
            self.publish_status('error')
            return

        values = list(msg.data[:5])
        if len(values) == 4:
            values.append(0.0)

        if self.require_tracking and not self.tracking_fresh():
            self.get_logger().warning(
                'Displacement ignored: trajectory tracking is not active')
            self.publish_status('waiting_tracking')
            return

        if not (self.get_client.service_is_ready()
                and self.set_client.service_is_ready()):
            self.pending = values
            self.get_logger().warning(
                'Gazebo state services not ready, command queued')
            self.publish_status('waiting_services')
            return

        self.start_displacement(*values)

    def service_timer_cb(self):
        if self.busy:
            return

        if self.pending is not None:
            if self.require_tracking and not self.tracking_fresh():
                self.publish_status('waiting_tracking')
                return
            if not (self.get_client.service_is_ready()
                    and self.set_client.service_is_ready()):
                self.publish_status('waiting_services')
                return
            values = self.pending
            self.pending = None
            self.start_displacement(*values)
            return

        if not self.get_parameter('auto_start').value:
            return
        if self.auto_triggered or self.auto_start_time is None:
            return
        if not self.tracking_fresh():
            return
        if not (self.get_client.service_is_ready()
                and self.set_client.service_is_ready()):
            return
        delay = self.get_parameter('auto_start_delay').value
        if self.now_s() - self.auto_start_time < delay:
            return

        self.auto_triggered = True
        self.start_displacement(
            self.get_parameter('dx').value,
            self.get_parameter('dy').value,
            self.get_parameter('dz').value,
            self.get_parameter('dyaw').value,
            self.get_parameter('hold_time').value)

    def start_displacement(self, dx, dy, dz, dyaw, hold_time):
        self.busy = True
        self.publish_status('moving')
        self.get_logger().info(
            f'Requesting current state for {self.entity_name}')

        request = GetEntityState.Request()
        request.name = self.entity_name
        request.reference_frame = self.reference_frame
        future = self.get_client.call_async(request)
        future.add_done_callback(
            lambda done: self.get_state_cb(done, dx, dy, dz, dyaw, hold_time))

    def get_state_cb(self, future, dx, dy, dz, dyaw, hold_time):
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f'GetEntityState failed: {exc}')
            self.finish('error')
            return

        if response is None or not response.success:
            self.get_logger().error(
                f'GetEntityState failed for {self.entity_name}')
            self.finish('error')
            return

        pose = response.state.pose
        yaw = quaternion_to_yaw(pose.orientation)
        self.origin_z = pose.position.z

        target = Pose()
        target.position.x = pose.position.x + dx
        target.position.y = pose.position.y + dy
        target.position.z = pose.position.z + dz
        target.orientation = yaw_to_quaternion(yaw + dyaw)
        self.target_pose = target

        self.get_logger().info(
            f'Displacing {self.entity_name} from '
            f'({pose.position.x:.3f}, {pose.position.y:.3f}, '
            f'{pose.position.z:.3f}, {yaw:.3f}) by '
            f'({dx:.3f}, {dy:.3f}, {dz:.3f}, {dyaw:.3f})')

        request = SetEntityState.Request()
        request.state = EntityState()
        request.state.name = self.entity_name
        request.state.pose = target
        request.state.twist = Twist()
        request.state.reference_frame = self.reference_frame
        future = self.set_client.call_async(request)
        future.add_done_callback(
            lambda done: self.set_state_cb(done, hold_time))

    def set_state_cb(self, future, hold_time):
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f'SetEntityState failed: {exc}')
            self.finish('error')
            return

        if response is None or not response.success:
            self.get_logger().error(
                f'SetEntityState failed for {self.entity_name}')
            self.finish('error')
            return

        if (hold_time > 0.0 and self.target_pose is not None
                and abs(self.target_pose.position.z - self.origin_z) > 1e-6):
            self.holding = True
            self.hold_until = self.now_s() + hold_time
            self.hold_inflight = False
            self.publish_status('holding')
            self.get_logger().info(
                f'Holding displaced pose for {hold_time:.1f}s')
            return

        self.finish('done')

    def hold_timer_cb(self):
        if not self.holding or self.target_pose is None:
            return
        if self.hold_inflight:
            return

        place = self.now_s() >= self.hold_until
        target = Pose()
        target.position.x = self.target_pose.position.x
        target.position.y = self.target_pose.position.y
        target.position.z = (
            self.origin_z if place else self.target_pose.position.z)
        target.orientation = self.target_pose.orientation

        request = SetEntityState.Request()
        request.state = EntityState()
        request.state.name = self.entity_name
        request.state.pose = target
        request.state.twist = Twist()
        request.state.reference_frame = self.reference_frame
        self.hold_inflight = True
        future = self.set_client.call_async(request)
        future.add_done_callback(
            lambda done: self.hold_state_cb(done, place))

    def hold_state_cb(self, future, place):
        self.hold_inflight = False
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f'Hold SetEntityState failed: {exc}')
            self.holding = False
            self.finish('error')
            return

        if response is None or not response.success:
            self.get_logger().error(
                f'Hold SetEntityState failed for {self.entity_name}')
            self.holding = False
            self.finish('error')
            return

        if place:
            self.holding = False
            self.finish('done')

    def finish(self, status):
        self.busy = False
        self.holding = False
        self.hold_inflight = False
        self.pending = None
        self.publish_status(status)
        if status == 'done':
            self.get_logger().info('Displacement completed')
        else:
            self.get_logger().error('Displacement failed')


def main(args=None):
    rclpy.init(args=args)
    node = SimDisplacementNode()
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
