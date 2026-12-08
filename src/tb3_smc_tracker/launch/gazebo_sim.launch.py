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
        description='Chemin vers le fichier YAML des paramètres SMC'
    )

    # 1. Serveur et client Gazebo avec l'arène LiDAR
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file}.items()
    )

    # 2. Robot State Publisher (URDF TurtleBot3 Burger)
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

    # 3. Spawn du TurtleBot3 Burger à (0, 0, 0), parallèle à la trajectoire décalée de 10 cm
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

    # Laisse 4 s à gzserver sous WSL pour initialiser le service /spawn_entity
    delayed_spawn = TimerAction(
        period=4.0,
        actions=[spawn_entity_node]
    )

    # 4. Odométrie LiDAR 2D (rf2o)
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
            'freq': 10.0,
            'use_sim_time': True,
        }]
    )

    # 5. Repère fixe map -> odom
    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_broadcaster',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        parameters=[{'use_sim_time': True}]
    )

    # 6. Filtre de Kalman Étendu (rf2o + encodeurs + IMU)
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

    # 7. Contrôleur SMC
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

    # 8. Visualiseur (Trajectoire désirée + Estimée robot + Vérité terrain Gazebo)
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
        rf2o_node,
        static_tf_node,
        ekf_node,
        smc_node,
        viz_node,
        rviz_node,
    ])