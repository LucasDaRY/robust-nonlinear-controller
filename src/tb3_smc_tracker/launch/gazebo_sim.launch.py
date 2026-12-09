import os
import subprocess
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def ensure_rf2o_installed():
    """Install or build rf2o_laser_odometry if not available in the ROS 2 environment."""
    try:
        get_package_share_directory('rf2o_laser_odometry')
    except PackageNotFoundError:
        print('[gazebo_sim] rf2o_laser_odometry not found. Installing automatically...')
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
    os.environ.setdefault('TURTLEBOT3_MODEL', 'burger')

    pkg_share = get_package_share_directory('tb3_smc_tracker')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    tb3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')

    smc_params = LaunchConfiguration('params_file', default=os.path.join(pkg_share, 'config', 'smc_params.yaml'))
    use_rviz = LaunchConfiguration('use_rviz', default='true')

    world_file = os.path.join(pkg_share, 'worlds', 'smc_arena.world')
    urdf_file = os.path.join(tb3_gazebo_share, 'urdf', 'turtlebot3_burger.urdf')
    sdf_file = os.path.join(tb3_gazebo_share, 'models', 'turtlebot3_burger', 'model.sdf')
    tb3_models_dir = os.path.join(tb3_gazebo_share, 'models')

    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    new_model_path = f'{tb3_models_dir}:{existing_model_path}' if existing_model_path else tb3_models_dir

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    set_model_path = SetEnvironmentVariable(name='GAZEBO_MODEL_PATH', value=new_model_path)

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file}.items()
    )

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'use_sim_time': True, 'robot_description': robot_desc}],
        output='screen'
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
        output='screen'
    )

    delayed_spawn = TimerAction(period=4.0, actions=[spawn_entity_node])

    node_tf_rf2o = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_odom_rf2o',
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.0',
            '--yaw', '3.14159265', '--pitch', '0.0', '--roll', '0.0',
            '--frame-id', 'odom', '--child-frame-id', 'odom_rf2o'
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    node_rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic': '/odom_rf2o',
            'publish_tf': False,
            'base_frame_id': 'base_footprint',
            'odom_frame_id': 'odom_rf2o',
            'init_pose_from_topic': '',
            'freq': 10.0,
            'use_sim_time': True,
        }],
        output='screen',
    )

    ekf_config_path = os.path.join(pkg_share, 'config', 'ekf.yaml')
    node_ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config_path, {'use_sim_time': True}],
        output='screen',
    )

    delayed_localization = TimerAction(period=6.0, actions=[node_rf2o, node_ekf])

    # Enable modeled external disturbance in Gazebo simulation
    node_smc = Node(
        package='tb3_smc_tracker',
        executable='smc_controller',
        name='smc_controller',
        parameters=[smc_params, {'use_sim_time': True, 'sim_disturbance.enabled': True}],
        output='screen',
    )

    node_viz = Node(
        package='tb3_smc_tracker',
        executable='trajectory_visualizer',
        name='trajectory_visualizer',
        parameters=[smc_params, {'use_sim_time': True}],
        output='screen',
    )

    rviz_config_file = os.path.join(pkg_share, 'rviz', 'smc_tracking.rviz')
    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    return LaunchDescription([
        set_model_path,
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg_share, 'config', 'smc_params.yaml')),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        gazebo_launch,
        rsp_node,
        delayed_spawn,
        node_tf_rf2o,
        delayed_localization,
        node_smc,
        node_viz,
        node_rviz,
    ])