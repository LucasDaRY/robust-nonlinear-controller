#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Pose2D, PoseWithCovarianceStamped, Twist
from mola_msgs.srv import RelocalizeNearPose
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def compose_pose(transform, pose):
    cos_a = math.cos(transform[2])
    sin_a = math.sin(transform[2])
    return (
        transform[0] + cos_a * pose[0] - sin_a * pose[1],
        transform[1] + sin_a * pose[0] + cos_a * pose[1],
        normalize_angle(transform[2] + pose[2]),
    )


def inverse_pose(pose):
    cos_a = math.cos(pose[2])
    sin_a = math.sin(pose[2])
    return (
        -cos_a * pose[0] - sin_a * pose[1],
        sin_a * pose[0] - cos_a * pose[1],
        normalize_angle(-pose[2]),
    )


def pose_from_poses(parent, child):
    return compose_pose(parent, inverse_pose(child))


def transform_to_pose(transform):
    q = transform.transform.rotation
    return (
        transform.transform.translation.x,
        transform.transform.translation.y,
        quaternion_to_yaw(q),
    )


class RecoverySupervisor(Node):
    def __init__(self):
        super().__init__('recovery_supervisor')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('path_topic', '/desired_path')
        self.declare_parameter('cmd_vel_input_topic', '/cmd_vel_smc')
        self.declare_parameter('cmd_vel_output_topic', '/cmd_vel')
        self.declare_parameter('tracking_topic', '/tracking_enabled')
        self.declare_parameter('detected_topic', '/displacement_detected')
        self.declare_parameter('status_topic', '/recovery_status')
        self.declare_parameter('robot_pose_topic', '/robot_pose')
        self.declare_parameter('reset_service', '/reset_trajectory')
        self.declare_parameter('detection_mode', 'odom_jump')
        self.declare_parameter('pose_source', 'tf')
        self.declare_parameter('resume_mode', 'path_return')
        self.declare_parameter('mola_pose_topic', '/lidar_odometry/pose')
        self.declare_parameter(
            'pose_quality_topic', '/lidar_odometry/pose_quality')
        self.declare_parameter('relocalize_service', '/relocalize_near_pose')
        self.declare_parameter('quality_timeout', 1.0)
        self.declare_parameter('quality_lost_threshold', 0.15)
        self.declare_parameter('quality_lost_duration', 0.3)
        self.declare_parameter('quality_good_threshold', 0.5)
        self.declare_parameter('quality_good_duration', 0.5)
        self.declare_parameter('pose_jump_distance', 0.20)
        self.declare_parameter('pose_jump_yaw', 0.5)
        self.declare_parameter('pose_jump_max_dt', 0.3)
        self.declare_parameter('relocalize_translation_sigma', 0.75)
        self.declare_parameter('relocalize_yaw_sigma', 0.5)
        self.declare_parameter('relocalize_retry_period', 1.0)
        self.declare_parameter('relocalize_timeout', 15.0)
        self.declare_parameter('max_relocalization_shift', 1.5)
        self.declare_parameter('max_relocalization_yaw', 0.785)
        self.declare_parameter('resume_deviation_grace', 10.0)
        self.declare_parameter('jump_distance', 0.15)
        self.declare_parameter('jump_yaw', 0.5)
        self.declare_parameter('jump_z', 0.08)
        self.declare_parameter('jump_max_dt', 0.3)
        self.declare_parameter('deviation_threshold', 0.25)
        self.declare_parameter('deviation_duration', 0.5)
        self.declare_parameter('stop_time', 0.3)
        self.declare_parameter('settle_time', 1.0)
        self.declare_parameter('settle_speed', 0.02)
        self.declare_parameter('settle_timeout', 4.0)
        self.declare_parameter('ground_z_tolerance', 0.06)
        self.declare_parameter('recovery_v_max', 0.12)
        self.declare_parameter('recovery_w_max', 1.0)
        self.declare_parameter('recovery_k_v', 1.0)
        self.declare_parameter('recovery_k_w', 1.5)
        self.declare_parameter('recovery_tolerance', 0.05)
        self.declare_parameter('recovery_yaw_tolerance', 0.15)
        self.declare_parameter('recovery_timeout', 20.0)
        self.declare_parameter('align_timeout', 5.0)
        self.declare_parameter('resume_timeout', 3.0)
        self.declare_parameter('max_recovery_distance', 2.0)
        self.declare_parameter('resume_lookahead', 0.0)
        self.declare_parameter('cmd_timeout', 0.3)
        self.declare_parameter('freeze_map_odom', True)

        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.freeze_map_odom = self.get_parameter('freeze_map_odom').value
        self.detection_mode = self.get_parameter('detection_mode').value
        self.pose_source = self.get_parameter('pose_source').value
        self.resume_mode = self.get_parameter('resume_mode').value
        self.quality_timeout = self.get_parameter('quality_timeout').value
        self.quality_lost_threshold = self.get_parameter(
            'quality_lost_threshold').value
        self.quality_lost_duration = self.get_parameter(
            'quality_lost_duration').value
        self.quality_good_threshold = self.get_parameter(
            'quality_good_threshold').value
        self.quality_good_duration = self.get_parameter(
            'quality_good_duration').value
        self.pose_jump_distance = self.get_parameter(
            'pose_jump_distance').value
        self.pose_jump_yaw = self.get_parameter('pose_jump_yaw').value
        self.pose_jump_max_dt = self.get_parameter('pose_jump_max_dt').value
        self.relocalize_retry_period = self.get_parameter(
            'relocalize_retry_period').value
        self.relocalize_timeout = self.get_parameter(
            'relocalize_timeout').value
        self.max_relocalization_shift = self.get_parameter(
            'max_relocalization_shift').value
        self.max_relocalization_yaw = self.get_parameter(
            'max_relocalization_yaw').value

        if self.pose_source not in ('tf', 'mola_pose'):
            self.get_logger().warning(
                f'Unknown pose_source {self.pose_source!r}; using tf')
            self.pose_source = 'tf'
        if self.resume_mode not in ('path_return', 'nearest'):
            self.get_logger().warning(
                f'Unknown resume_mode {self.resume_mode!r}; using path_return')
            self.resume_mode = 'path_return'

        qos_latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.pose_pub = self.create_publisher(
            Pose2D,
            self.get_parameter('robot_pose_topic').value, 10)
        self.cmd_pub = self.create_publisher(
            Twist,
            self.get_parameter('cmd_vel_output_topic').value, 10)
        self.tracking_pub = self.create_publisher(
            Bool,
            self.get_parameter('tracking_topic').value, qos_latched)
        self.detected_pub = self.create_publisher(
            Bool,
            self.get_parameter('detected_topic').value, qos_latched)
        self.status_pub = self.create_publisher(
            String,
            self.get_parameter('status_topic').value, qos_latched)

        self.odom_sub = self.create_subscription(
            Odometry,
            self.get_parameter('odom_topic').value,
            self.odom_cb, 10)
        self.path_sub = self.create_subscription(
            Path,
            self.get_parameter('path_topic').value,
            self.path_cb, 10)
        self.cmd_sub = self.create_subscription(
            Twist,
            self.get_parameter('cmd_vel_input_topic').value,
            self.cmd_cb, 10)
        self.reset_client = self.create_client(
            Trigger,
            self.get_parameter('reset_service').value)

        self.mola_pose_sub = None
        self.quality_sub = None
        self.relocalize_client = None
        if self.pose_source == 'mola_pose' or self.detection_mode == 'mola':
            self.mola_pose_sub = self.create_subscription(
                Odometry,
                self.get_parameter('mola_pose_topic').value,
                self.mola_pose_cb, 10)
        if self.detection_mode == 'mola':
            self.quality_sub = self.create_subscription(
                Float32,
                self.get_parameter('pose_quality_topic').value,
                self.quality_cb, 10)
            self.relocalize_client = self.create_client(
                RelocalizeNearPose,
                self.get_parameter('relocalize_service').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.state = 'INIT'
        self.state_start = self.now_s()
        self.settle_enter_time = None
        self.settle_stable_time = None
        self.recovery_start = None
        self.align_start = None
        self.resume_start = None
        self.relocalize_start = None
        self.last_relocalize_request = None
        self.relocalize_future = None
        self.relocalize_accepted = None
        self.last_warning_time = 0.0

        self.odom_pose = None
        self.odom_z = 0.0
        self.odom_speed = 0.0
        self.last_odom = None
        self.last_odom_time = None
        self.mola_pose = None
        self.mola_pose_time = None
        self.last_mola_pose = None
        self.last_mola_pose_time = None
        self.pose_quality = None
        self.last_quality_time = None
        self.quality_low_since = None
        self.quality_good_since = None
        self.last_good_pose = None
        self.map_pose = None
        self.last_map_odom = None
        self.frozen_map_odom = None
        self.pose_frozen = False
        self.path_points = []
        self.path_ready = False
        self.deviation_start = None
        self.deviation_ignore_until = 0.0
        self.recovery_anchor = None
        self.recovery_target = None
        self.last_cmd = None
        self.last_cmd_time = None
        self.tracking_enabled = False
        self.displacement_detected = False
        self.last_status = None
        self.reset_future = None

        self.publish_tracking(False)
        self.publish_detected(False)
        self.publish_status('INIT')
        self.publish_stop()

        self.pose_timer = self.create_timer(1.0 / 30.0, self.pose_timer_cb)
        self.control_timer = self.create_timer(1.0 / 20.0, self.control_timer_cb)

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def publish_tracking(self, enabled):
        self.tracking_enabled = enabled
        self.tracking_pub.publish(Bool(data=enabled))

    def publish_detected(self, detected):
        self.displacement_detected = detected
        self.detected_pub.publish(Bool(data=detected))

    def publish_status(self, status):
        if status == self.last_status:
            return
        self.last_status = status
        self.status_pub.publish(String(data=status))

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def publish_cmd(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def warn_unavailable(self, message):
        now = self.now_s()
        if now - self.last_warning_time >= 5.0:
            self.get_logger().warning(message)
            self.last_warning_time = now

    def quality_is_fresh(self):
        if self.last_quality_time is None:
            return False
        return self.now_s() - self.last_quality_time <= self.quality_timeout

    def quality_is_good_now(self):
        if self.detection_mode != 'mola':
            return True
        if self.pose_quality is None or not self.quality_is_fresh():
            return False
        return self.pose_quality >= self.quality_good_threshold

    def quality_good(self):
        if self.detection_mode != 'mola':
            return True
        if not self.quality_is_good_now():
            return False
        now = self.now_s()
        if self.quality_good_since is None:
            self.quality_good_since = now
            return False
        return now - self.quality_good_since >= self.quality_good_duration

    def odom_cb(self, msg):
        pose = msg.pose.pose
        x = pose.position.x
        y = pose.position.y
        z = pose.position.z
        yaw = quaternion_to_yaw(pose.orientation)
        now = self.now_s()

        if self.last_odom is not None and self.last_odom_time is not None:
            dt = now - self.last_odom_time
            if dt > 0.0:
                distance = math.hypot(x - self.last_odom[0], y - self.last_odom[1])
                dyaw = abs(normalize_angle(yaw - self.last_odom[2]))
                dz = abs(z - self.last_odom[3])
                self.odom_speed = distance / dt
                if (self.detection_mode == 'odom_jump'
                        and self.state == 'TRACKING'
                        and dt <= self.get_parameter('jump_max_dt').value):
                    if (distance > self.get_parameter('jump_distance').value
                            or dyaw > self.get_parameter('jump_yaw').value
                            or dz > self.get_parameter('jump_z').value):
                        self.trigger_detection('odom_jump')

        self.odom_pose = (x, y, yaw)
        self.odom_z = z
        self.last_odom = (x, y, yaw, z)
        self.last_odom_time = now

    def mola_pose_cb(self, msg):
        pose = msg.pose.pose
        x = pose.position.x
        y = pose.position.y
        yaw = quaternion_to_yaw(pose.orientation)
        now = self.now_s()

        jumped = False
        if (self.detection_mode == 'mola'
                and self.state == 'TRACKING'
                and self.last_mola_pose is not None
                and self.last_mola_pose_time is not None):
            dt = now - self.last_mola_pose_time
            if 0.0 < dt <= self.pose_jump_max_dt:
                distance = math.hypot(
                    x - self.last_mola_pose[0], y - self.last_mola_pose[1])
                dyaw = abs(normalize_angle(yaw - self.last_mola_pose[2]))
                if (distance > self.pose_jump_distance
                        or dyaw > self.pose_jump_yaw):
                    jumped = True

        self.mola_pose = (x, y, yaw)
        self.mola_pose_time = now
        if self.pose_source == 'mola_pose':
            self.map_pose = (x, y, yaw)

        if jumped:
            self.trigger_detection('mola_pose_jump')

        self.last_mola_pose = (x, y, yaw)
        self.last_mola_pose_time = now

    def quality_cb(self, msg):
        self.pose_quality = float(msg.data)
        self.last_quality_time = self.now_s()

        if self.state != 'TRACKING':
            self.quality_low_since = None
            if self.pose_quality >= self.quality_good_threshold:
                if self.quality_good_since is None:
                    self.quality_good_since = self.last_quality_time
            else:
                self.quality_good_since = None
            return

        now = self.last_quality_time
        if self.pose_quality < self.quality_lost_threshold:
            self.quality_good_since = None
            if self.quality_low_since is None:
                self.quality_low_since = now
            elif now - self.quality_low_since >= self.quality_lost_duration:
                self.trigger_detection('mola_quality_lost')
        else:
            self.quality_low_since = None
            if self.pose_quality >= self.quality_good_threshold:
                if self.quality_good_since is None:
                    self.quality_good_since = now
            else:
                self.quality_good_since = None

    def path_cb(self, msg):
        self.path_points = [
            (pose.pose.position.x, pose.pose.position.y)
            for pose in msg.poses
        ]
        self.path_ready = len(self.path_points) > 0

    def cmd_cb(self, msg):
        if self.state != 'TRACKING':
            return
        self.last_cmd = msg
        self.last_cmd_time = self.now_s()
        self.cmd_pub.publish(msg)

    def lookup_map_odom(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.odom_frame, Time())
            return transform_to_pose(transform)
        except TransformException:
            return None

    def lookup_map_base(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time())
            return transform_to_pose(transform)
        except TransformException:
            return None

    def pose_timer_cb(self):
        now = self.now_s()
        if self.pose_source == 'mola_pose':
            if self.mola_pose is None:
                self.warn_unavailable('MOLA pose unavailable')
                return
            map_pose = self.mola_pose
        else:
            if self.odom_pose is None:
                return

            if self.pose_frozen and self.frozen_map_odom is not None:
                map_pose = compose_pose(self.frozen_map_odom, self.odom_pose)
            else:
                map_odom = self.lookup_map_odom()
                if map_odom is not None:
                    self.last_map_odom = map_odom
                    map_pose = compose_pose(map_odom, self.odom_pose)
                else:
                    map_base = self.lookup_map_base()
                    if map_base is None:
                        self.warn_unavailable(
                            f'TF {self.map_frame} -> {self.odom_frame} '
                            f'or {self.map_frame} -> {self.base_frame} '
                            f'unavailable')
                        return
                    map_pose = map_base
                    self.last_map_odom = pose_from_poses(
                        map_pose, self.odom_pose)

        self.map_pose = map_pose
        pose_msg = Pose2D()
        pose_msg.x = map_pose[0]
        pose_msg.y = map_pose[1]
        pose_msg.theta = map_pose[2]
        self.pose_pub.publish(pose_msg)

        if self.state == 'INIT':
            if self.path_ready:
                self.state = 'TRACKING'
                self.state_start = now
                self.deviation_start = None
                self.quality_low_since = None
                self.quality_good_since = None
                self.last_good_pose = (
                    self.map_pose if self.quality_is_good_now() else None)
                self.publish_tracking(True)
                self.publish_detected(False)
                self.publish_status('TRACKING')
                self.get_logger().info('Tracking supervision active')
        elif self.state == 'TRACKING':
            if self.quality_is_good_now():
                self.last_good_pose = self.map_pose
            if (self.detection_mode == 'mola'
                    and self.last_quality_time is not None
                    and now - self.last_quality_time > self.quality_timeout):
                self.trigger_detection('mola_quality_stale')
                return
            self.check_deviation()

    def nearest_path_point(self, x, y):
        best_index = 0
        best_distance = float('inf')
        for index, point in enumerate(self.path_points):
            distance = math.hypot(point[0] - x, point[1] - y)
            if distance < best_distance:
                best_distance = distance
                best_index = index
        return best_index, best_distance

    def check_deviation(self):
        if not self.path_ready or self.map_pose is None:
            self.deviation_start = None
            return
        if self.now_s() < self.deviation_ignore_until:
            self.deviation_start = None
            return

        _index, distance = self.nearest_path_point(
            self.map_pose[0], self.map_pose[1])
        if distance <= self.get_parameter('deviation_threshold').value:
            self.deviation_start = None
            return

        now = self.now_s()
        if self.deviation_start is None:
            self.deviation_start = now
            return

        if now - self.deviation_start >= self.get_parameter(
                'deviation_duration').value:
            self.trigger_detection('path_deviation')

    def trigger_detection(self, reason):
        if self.state != 'TRACKING':
            return

        now = self.now_s()
        if self.last_good_pose is not None:
            self.recovery_anchor = self.last_good_pose
        else:
            self.recovery_anchor = self.map_pose

        self.publish_stop()
        self.publish_tracking(False)
        self.publish_detected(True)
        self.state = 'STOPPING'
        self.state_start = now
        self.deviation_start = None
        self.deviation_ignore_until = 0.0
        self.quality_low_since = None
        self.quality_good_since = None
        self.last_cmd = None
        self.last_cmd_time = None

        if self.freeze_map_odom:
            if self.last_map_odom is not None:
                self.frozen_map_odom = self.last_map_odom
            elif self.map_pose is not None and self.odom_pose is not None:
                self.frozen_map_odom = pose_from_poses(
                    self.map_pose, self.odom_pose)
            self.pose_frozen = self.frozen_map_odom is not None

        self.publish_status('STOPPING')
        self.get_logger().warning(
            f'Displacement detected ({reason}); stopping robot')

    def settled(self):
        if self.detection_mode == 'mola':
            if self.settle_enter_time is None:
                return False
            return self.now_s() - self.settle_enter_time >= self.get_parameter(
                'settle_time').value

        if self.odom_speed > self.get_parameter('settle_speed').value:
            self.settle_stable_time = None
            return False
        if self.odom_z > self.get_parameter('ground_z_tolerance').value:
            self.settle_stable_time = None
            return False

        now = self.now_s()
        if self.settle_stable_time is None:
            self.settle_stable_time = now
            return False
        return now - self.settle_stable_time >= self.get_parameter(
            'settle_time').value

    def select_recovery_target(self):
        if not self.path_ready or self.map_pose is None:
            return False

        index, _distance = self.nearest_path_point(
            self.map_pose[0], self.map_pose[1])
        lookahead = self.get_parameter('resume_lookahead').value
        if lookahead > 0.0:
            travelled = 0.0
            while index < len(self.path_points) - 1:
                step = math.hypot(
                    self.path_points[index + 1][0] - self.path_points[index][0],
                    self.path_points[index + 1][1] - self.path_points[index][1])
                if travelled + step > lookahead:
                    break
                travelled += step
                index += 1

        target_x, target_y = self.path_points[index]
        if index < len(self.path_points) - 1:
            next_x, next_y = self.path_points[index + 1]
            target_yaw = math.atan2(next_y - target_y, next_x - target_x)
        elif index > 0:
            prev_x, prev_y = self.path_points[index - 1]
            target_yaw = math.atan2(target_y - prev_y, target_x - prev_x)
        else:
            target_yaw = self.map_pose[2]

        distance = math.hypot(
            target_x - self.map_pose[0], target_y - self.map_pose[1])
        if distance > self.get_parameter('max_recovery_distance').value:
            return False

        self.recovery_target = (target_x, target_y, target_yaw)
        self.get_logger().info(
            f'Recovery target x={target_x:.3f}, y={target_y:.3f}, '
            f'yaw={target_yaw:.3f}, distance={distance:.3f}')
        return True

    def begin_path_recovery(self):
        if not self.select_recovery_target():
            self.abort('no reachable path target')
            return

        now = self.now_s()
        self.align_start = now
        if self.resume_mode == 'nearest':
            self.state = 'ALIGNING'
            self.publish_status('ALIGNING')
        else:
            self.state = 'RECOVERING'
            self.recovery_start = now
            self.publish_status('RECOVERING')

    def start_relocalization(self):
        if self.relocalize_client is None:
            self.abort('relocalization service unavailable')
            return
        if self.recovery_anchor is None:
            self.abort('missing relocalization anchor')
            return

        self.state = 'RELOCALIZING'
        self.relocalize_start = self.now_s()
        self.last_relocalize_request = None
        self.relocalize_accepted = None
        self.quality_good_since = None
        self.publish_status('RELOCALIZING')
        self.get_logger().info(
            'Requesting local relocalization near last good pose')

    def validate_recovery_pose(self):
        if self.recovery_anchor is None or self.map_pose is None:
            return False
        distance = math.hypot(
            self.map_pose[0] - self.recovery_anchor[0],
            self.map_pose[1] - self.recovery_anchor[1])
        dyaw = abs(normalize_angle(
            self.map_pose[2] - self.recovery_anchor[2]))
        if (distance > self.max_relocalization_shift
                or dyaw > self.max_relocalization_yaw):
            self.get_logger().warning(
                f'Relocalized pose rejected: shift={distance:.3f} m, '
                f'dyaw={dyaw:.3f} rad')
            return False
        return True

    def request_relocalization(self):
        now = self.now_s()
        if self.recovery_anchor is None:
            self.abort('missing relocalization anchor')
            return
        if not self.relocalize_client.service_is_ready():
            self.warn_unavailable('relocalization service unavailable')
            self.last_relocalize_request = now
            return

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = self.map_frame
        pose_msg.pose.pose.position.x = self.recovery_anchor[0]
        pose_msg.pose.pose.position.y = self.recovery_anchor[1]
        qx, qy, qz, qw = yaw_to_quaternion(self.recovery_anchor[2])
        pose_msg.pose.pose.orientation.x = qx
        pose_msg.pose.pose.orientation.y = qy
        pose_msg.pose.pose.orientation.z = qz
        pose_msg.pose.pose.orientation.w = qw

        sigma_t = self.get_parameter(
            'relocalize_translation_sigma').value
        sigma_yaw = self.get_parameter('relocalize_yaw_sigma').value
        covariance = [0.0] * 36
        covariance[0] = sigma_t * sigma_t
        covariance[7] = sigma_t * sigma_t
        covariance[14] = 1e-4
        covariance[21] = 1e-4
        covariance[28] = 1e-4
        covariance[35] = sigma_yaw * sigma_yaw
        pose_msg.pose.covariance = covariance

        request = RelocalizeNearPose.Request()
        request.pose = pose_msg
        self.relocalize_future = self.relocalize_client.call_async(request)
        self.relocalize_future.add_done_callback(self.relocalize_cb)
        self.last_relocalize_request = now
        self.relocalize_accepted = None
        self.get_logger().info(
            f'Relocalization seed x={self.recovery_anchor[0]:.3f}, '
            f'y={self.recovery_anchor[1]:.3f}')

    def relocalize_cb(self, future):
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().warning(f'Relocalization call failed: {exc}')
            return
        if response is None:
            self.get_logger().warning('Relocalization returned no response')
            return
        self.relocalize_accepted = bool(response.accepted)
        if not self.relocalize_accepted:
            self.get_logger().warning('Relocalization request rejected')

    def recover_step(self):
        now = self.now_s()
        if now - self.recovery_start > self.get_parameter(
                'recovery_timeout').value:
            self.abort('recovery timeout')
            return

        if self.recovery_target is None or self.map_pose is None:
            self.abort('missing recovery target')
            return

        target_x, target_y, _target_yaw = self.recovery_target
        dx = target_x - self.map_pose[0]
        dy = target_y - self.map_pose[1]
        distance = math.hypot(dx, dy)
        heading = normalize_angle(math.atan2(dy, dx) - self.map_pose[2])

        if distance <= self.get_parameter('recovery_tolerance').value:
            self.publish_stop()
            self.state = 'ALIGNING'
            self.align_start = now
            self.publish_status('ALIGNING')
            return

        if abs(heading) > 1.2:
            linear = 0.0
        else:
            linear = min(
                self.get_parameter('recovery_k_v').value * distance,
                self.get_parameter('recovery_v_max').value)
        angular = max(
            -self.get_parameter('recovery_w_max').value,
            min(self.get_parameter('recovery_w_max').value,
                self.get_parameter('recovery_k_w').value * heading))
        self.publish_cmd(linear, angular)

    def align_step(self):
        now = self.now_s()
        if now - self.align_start > self.get_parameter('align_timeout').value:
            self.abort('alignment timeout')
            return

        if self.recovery_target is None or self.map_pose is None:
            self.abort('missing alignment target')
            return

        target_yaw = self.recovery_target[2]
        error = normalize_angle(target_yaw - self.map_pose[2])
        if abs(error) <= self.get_parameter(
                'recovery_yaw_tolerance').value:
            self.publish_stop()
            self.call_reset_trajectory()
            return

        angular = max(
            -self.get_parameter('recovery_w_max').value,
            min(self.get_parameter('recovery_w_max').value,
                self.get_parameter('recovery_k_w').value * error))
        self.publish_cmd(0.0, angular)

    def call_reset_trajectory(self):
        if not self.reset_client.service_is_ready():
            self.abort('reset service unavailable')
            return

        request = Trigger.Request()
        self.reset_future = self.reset_client.call_async(request)
        self.reset_future.add_done_callback(self.reset_cb)
        self.state = 'RESUMING'
        self.resume_start = self.now_s()
        self.publish_status('RESUMING')

    def reset_cb(self, future):
        if self.state != 'RESUMING':
            return
        try:
            response = future.result()
        except Exception as exc:
            self.abort(f'reset failed: {exc}')
            return
        if response is None or not response.success:
            self.abort('reset rejected')
            return

        now = self.now_s()
        self.state = 'TRACKING'
        self.state_start = now
        self.deviation_start = None
        self.deviation_ignore_until = now + self.get_parameter(
            'resume_deviation_grace').value
        self.quality_low_since = None
        self.quality_good_since = None
        self.last_good_pose = (
            self.map_pose if self.quality_is_good_now() else None)
        self.last_cmd = None
        self.last_cmd_time = None
        self.publish_tracking(True)
        self.publish_detected(False)
        self.publish_status('TRACKING')
        self.get_logger().info('Trajectory reset, tracking resumed')

    def abort(self, reason):
        self.publish_stop()
        self.publish_tracking(False)
        self.publish_detected(True)
        self.state = 'ABORTED'
        self.state_start = self.now_s()
        self.last_cmd = None
        self.last_cmd_time = None
        self.publish_status(f'ABORTED: {reason}')
        self.get_logger().error(f'Recovery aborted: {reason}')

    def control_timer_cb(self):
        now = self.now_s()

        if self.state == 'INIT':
            self.publish_stop()
            return

        if self.state == 'TRACKING':
            timeout = self.get_parameter('cmd_timeout').value
            if (self.last_cmd is None or self.last_cmd_time is None
                    or now - self.last_cmd_time > timeout):
                self.publish_stop()
            return

        if self.state == 'STOPPING':
            self.publish_stop()
            if now - self.state_start >= self.get_parameter('stop_time').value:
                self.state = 'SETTLING'
                self.settle_enter_time = now
                self.settle_stable_time = None
                self.publish_status('SETTLING')
            return

        if self.state == 'SETTLING':
            self.publish_stop()
            if now - self.settle_enter_time > self.get_parameter(
                    'settle_timeout').value:
                self.abort('settling timeout')
                return
            if not self.settled():
                return

            if self.detection_mode == 'mola' and not self.quality_good():
                self.start_relocalization()
                return

            self.begin_path_recovery()
            return

        if self.state == 'RELOCALIZING':
            self.publish_stop()
            if self.quality_good():
                if not self.validate_recovery_pose():
                    self.abort('relocalized pose outside expected range')
                    return
                self.get_logger().info('Local relocalization succeeded')
                self.begin_path_recovery()
                return

            if now - self.relocalize_start > self.relocalize_timeout:
                self.abort('relocalization timeout')
                return

            if (self.last_relocalize_request is None
                    or now - self.last_relocalize_request
                    >= self.relocalize_retry_period):
                self.request_relocalization()
            return

        if self.state == 'RECOVERING':
            self.recover_step()
            return

        if self.state == 'ALIGNING':
            self.align_step()
            return

        if self.state == 'RESUMING':
            self.publish_stop()
            if now - self.resume_start > self.get_parameter(
                    'resume_timeout').value:
                self.abort('reset timeout')
            return

        if self.state == 'ABORTED':
            self.publish_stop()


def main(args=None):
    rclpy.init(args=args)
    node = RecoverySupervisor()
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
