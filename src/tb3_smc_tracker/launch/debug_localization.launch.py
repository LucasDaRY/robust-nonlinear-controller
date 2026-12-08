import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('tb3_smc_tracker')

    smc_params = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_share, 'config', 'smc_params.yaml'),
        description='Path to the parameter YAML file'
    )
    declare_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock'
    )

    # 1. Sanitize /scan into /scan_clean (replaces 0.0 / Inf / NaN with finite max_range)
    scan_filter_node = Node(
        package='tb3_smc_tracker',
        executable='scan_filter',
        name='scan_filter',
        output='screen',
        parameters=[
            smc_params,
            {'use_sim_time': use_sim_time}
        ]
    )

    # 2. 2D LiDAR Odometry (rf2o) at 5 Hz
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[{
            'laser_scan_topic': '/scan_clean',
            'odom_topic': '/odom_rf2o',
            'publish_tf': False,
            'base_frame_id': 'base_footprint',
            'odom_frame_id': 'odom',
            'init_pose_from_topic': '',
            'freq': 5.0,
            'use_sim_time': use_sim_time,
        }]
    )

    # Wait 2.0 s so base_footprint -> base_scan static TF is available before rf2o starts
    delayed_rf2o = TimerAction(
        period=2.0,
        actions=[rf2o_node]
    )

    # 3. Extended Kalman Filter (publishes map -> odom and /odometry/filtered)
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(pkg_share, 'config', 'ekf.yaml'),
            {'use_sim_time': use_sim_time}
        ]
    )

    # 4. Trajectory Visualizer (records EKF path even without smc_controller running)
    viz_node = Node(
        package='tb3_smc_tracker',
        executable='trajectory_visualizer',
        name='trajectory_visualizer',
        output='screen',
        parameters=[
            smc_params,
            {'use_sim_time': use_sim_time}
        ]
    )

    # 5. RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'smc_tracking.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    return LaunchDescription([
        declare_params,
        declare_sim_time,
        scan_filter_node,
        delayed_rf2o,
        ekf_node,
        viz_node,
        rviz_node,
    ])