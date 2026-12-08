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
        print('[real_robot] rf2o_laser_odometry not found. Installing automatically...')
        res = subprocess.run(
            ['sudo', 'apt-get', 'install', '-y', 'ros-humble-rf2o-laser-odometry'],
            check=False
        )
        if res.returncode != 0:
            ws_src = os.path.expanduser('~/robust_nonlinear_controller/src')
            rf2o_dir = os.path.join(ws_src, 'rf2o_laser_odometry')
            if not os.path.exists(rf2o_dir):
                subprocess.run(
                    ['git', 'clone', '--branch', 'ros2',
                     'https://github.com/MAPIRlab/rf2o_laser_odometry.git', rf2o_dir],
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
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_share, 'config', 'smc_params.yaml'),
        description='Path to SMC parameter YAML file'
    )
    declare_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock'
    )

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
            'use_sim_time': use_sim_time,
        }]
    )

    delayed_rf2o = TimerAction(period=2.0, actions=[rf2o_node])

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

    smc_node = Node(
        package='tb3_smc_tracker',
        executable='smc_controller',
        name='smc_controller',
        output='screen',
        parameters=[smc_params, {'use_sim_time': use_sim_time}]
    )

    viz_node = Node(
        package='tb3_smc_tracker',
        executable='trajectory_visualizer',
        name='trajectory_visualizer',
        output='screen',
        parameters=[smc_params, {'use_sim_time': use_sim_time}]
    )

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
        delayed_rf2o,
        ekf_node,
        smc_node,
        viz_node,
        rviz_node,
    ])