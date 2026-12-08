import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('tb3_smc_tracker')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    tb3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')

    smc_params = LaunchConfiguration('params_file')
    world_file = os.path.join(pkg_share, 'worlds', 'smc_arena.world')
    urdf_file = os.path.join(tb3_gazebo_share, 'urdf', 'turtlebot3_burger.urdf')
    sdf_file = os.path.join(tb3_gazebo_share, 'models', 'turtlebot3_burger', 'model.sdf')

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_share, 'config', 'smc_params.yaml'),
        description='Path to the SMC parameter YAML file'
    )

    # 1. Gazebo server and client
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file}.items()
    )

    # 2. Robot State Publisher (publishes static TF tree including base_scan)
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot_desc
        }]
    )

    # 3. Spawn TurtleBot3 Burger at (0, 0, 0), parallel to the offset trajectory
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
        output='screen'
    )

    # Wait 4.0 s for gzserver under WSL to initialize /spawn_entity
    delayed_spawn = TimerAction(
        period=4.0,
        actions=[spawn_entity_node]
    )

    # 4. Sanitize /scan into /scan_clean (clamps Inf rays to 3.49 m)
    scan_filter_node = Node(
        package='tb3_smc_tracker',
        executable='scan_filter',
        name='scan_filter',
        output='screen',
        parameters=[
            smc_params,
            {'use_sim_time': True}
        ]
    )

    # 5. 2D LiDAR Odometry (rf2o) at 5 Hz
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
            'use_sim_time': True,
        }]
    )

    # Start rf2o after robot spawn (6.0 s) so base_footprint -> base_scan TF exists
    delayed_rf2o = TimerAction(
        period=6.0,
        actions=[rf2o_node]
    )

    # 6. Extended Kalman Filter
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(pkg_share, 'config', 'ekf.yaml'),
            {'use_sim_time': True}
        ]
    )

    # 7. Sliding Mode Controller
    smc_node = Node(
        package='tb3_smc_tracker',
        executable='smc_controller',
        name='smc_controller',
        output='screen',
        parameters=[
            smc_params,
            {'use_sim_time': True}
        ]
    )

    # 8. Trajectory Visualizer
    viz_node = Node(
        package='tb3_smc_tracker',
        executable='trajectory_visualizer',
        name='trajectory_visualizer',
        output='screen',
        parameters=[
            smc_params,
            {'use_sim_time': True}
        ]
    )

    # 9. RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'smc_tracking.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        declare_params,
        gazebo_launch,
        rsp_node,
        delayed_spawn,
        scan_filter_node,
        delayed_rf2o,
        ekf_node,
        smc_node,
        viz_node,
        rviz_node,
    ])