import os
import subprocess
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def ensure_rf2o_installed():
    """Download and install/build rf2o_laser_odometry if not found in the ROS 2 environment."""
    try:
        get_package_share_directory('rf2o_laser_odometry')
    except PackageNotFoundError:
        print('[debug_localization] rf2o_laser_odometry not found. Installing automatically...')
        res = subprocess.run(
            ['sudo', 'apt-get', 'install', '-y', 'ros-humble-rf2o-laser-odometry'],
            check=False
        )
        if res.returncode != 0:
            ws_src = os.path.expanduser('~/robust_nonlinear_controller/src')
            rf2o_dir = os.path.join(ws_src, 'rf2o_laser_odometry')
            if not os.path.exists(rf2o_dir):
                subprocess.run(
                    [
                        'git', 'clone', '--branch', 'ros2',
                        'https://github.com/MAPIRlab/rf2o_laser_odometry.git',
                        rf2o_dir
                    ],
                    check=True
                )
            subprocess.run(
                ['colcon', 'build', '--packages-select', 'rf2o_laser_odometry'],
                cwd=os.path.dirname(ws_src),
                check=True
            )


def generate_launch_description():
    ensure_rf2o_installed()
    pkg_share = get_package_share_directory('tb3_smc_tracker')

    smc_params = LaunchConfiguration('params_file')

    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_share, 'config', 'smc_params.yaml'),
        description='Path to parameter YAML file'
    )

    # 1. Extended Kalman Filter (publishes map -> odom and /odometry/filtered)
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(pkg_share, 'config', 'ekf.yaml'),
            {'use_sim_time': False}
        ]
    )

    # 2. 2D LiDAR Odometry (rf2o) at 5 Hz (TurtleBot3 Burger LDS-01/02 scan rate)
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic': '/odom_rf2o',
            'publish_tf': False,
            'base_frame_id': 'base_footprint',
            'odom_frame_id': 'odom',
            'init_pose_from_topic': '',
            'freq': 5.0,
            'use_sim_time': False,
        }]
    )

    # Delay rf2o by 2.0 s so /scan and static TF (base_footprint -> base_scan) are discovered over DDS
    delayed_rf2o = TimerAction(period=2.0, actions=[rf2o_node])

    # 3. Trajectory Visualizer (draws blue EKF path /smc/estimated_path in RViz2)
    viz_node = Node(
        package='tb3_smc_tracker',
        executable='trajectory_visualizer',
        name='trajectory_visualizer',
        output='screen',
        parameters=[smc_params, {'use_sim_time': False}]
    )

    # 4. RViz2 visualization
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'smc_tracking.rviz')],
        parameters=[{'use_sim_time': False}],
        output='screen'
    )

    return LaunchDescription([
        declare_params,
        ekf_node,
        delayed_rf2o,
        viz_node,
        rviz_node,
    ])