import os
import subprocess
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    tb3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')

    smc_params = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    world_file = os.path.join(pkg_share, 'worlds', 'smc_arena.world')
    urdf_file = os.path.join(tb3_gazebo_share, 'urdf', 'turtlebot3_burger.urdf')
    sdf_file = os.path.join(tb3_gazebo_share, 'models', 'turtlebot3_burger', 'model.sdf')

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_share, 'config', 'smc_params.yaml'),
        description='Path to parameter YAML file'
    )
    declare_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Set to true for Gazebo simulation, false for real TurtleBot3 robot'
    )

    # --- SIMULATION MODE (use_sim_time:=true) ---
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file}.items(),
        condition=IfCondition(use_sim_time)
    )

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': True, 'robot_description': robot_desc}],
        condition=IfCondition(use_sim_time)
    )

    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'burger',
            '-file', sdf_file,
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.01',
            '-Y', '0.0',
            '-timeout', '120.0'
        ],
        output='screen',
        condition=IfCondition(use_sim_time)
    )

    delayed_spawn = TimerAction(period=4.0, actions=[spawn_entity_node])

    ekf_sim = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(pkg_share, 'config', 'ekf.yaml'), {'use_sim_time': True}],
        condition=IfCondition(use_sim_time)
    )

    rf2o_sim = Node(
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
            'use_sim_time': True,
        }],
        condition=IfCondition(use_sim_time)
    )

    delayed_ekf_sim = TimerAction(period=6.0, actions=[ekf_sim])
    delayed_rf2o_sim = TimerAction(period=8.0, actions=[rf2o_sim])

    # --- REAL ROBOT MODE (use_sim_time:=false, requires turtlebot3_bringup running on Pi) ---
    ekf_real = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(pkg_share, 'config', 'ekf.yaml'), {'use_sim_time': False}],
        condition=UnlessCondition(use_sim_time)
    )

    rf2o_real = Node(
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
        }],
        condition=UnlessCondition(use_sim_time)
    )

    delayed_rf2o_real = TimerAction(period=2.0, actions=[rf2o_real])

    # --- VISUALIZATION (BOTH MODES) ---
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
        gazebo_launch,
        rsp_node,
        delayed_spawn,
        delayed_ekf_sim,
        delayed_rf2o_sim,
        ekf_real,
        delayed_rf2o_real,
        viz_node,
        rviz_node,
    ])