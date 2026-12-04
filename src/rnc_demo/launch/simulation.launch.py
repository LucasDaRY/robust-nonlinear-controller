import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    turtlebot3_gazebo = get_package_share_directory("turtlebot3_gazebo")
    gazebo_ros = get_package_share_directory("gazebo_ros")
    rnc_demo = get_package_share_directory("rnc_demo")

    model = os.environ.get("TURTLEBOT3_MODEL", "burger")
    os.environ.setdefault("TURTLEBOT3_MODEL", model)
    urdf_path = os.path.join(
        turtlebot3_gazebo, "models", f"turtlebot3_{model}", "model.sdf"
    )
    
    # Use a world with walls for LiDAR SLAM
    world = os.path.join(rnc_demo, "worlds", "custom_room.world")
    smc_config = os.path.join(rnc_demo, "config", "smc_params.yaml")
    recovery_config = os.path.join(rnc_demo, "config", "recovery_params.yaml")
    rviz_config_path = os.path.join(rnc_demo, "rviz", "trajectory.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time")
    enable_recovery = LaunchConfiguration("enable_recovery")
    recovery_params = LaunchConfiguration("recovery_config")
    mola_forward_odom = LaunchConfiguration("mola_forward_odom")
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")
    z_pose = LaunchConfiguration("z_pose")
    yaw_pose = LaunchConfiguration("yaw_pose")
    use_rviz = LaunchConfiguration("use_rviz")
    use_project_rviz = LaunchConfiguration("use_project_rviz")
    use_mola_gui = LaunchConfiguration("use_mola_gui")

    set_env_gazebo = SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", "")

    def _force_x11_for_mola_gui(context):
        if context.launch_configurations.get("use_mola_gui", "false").lower() in (
            "true",
            "1",
        ):
            os.environ.pop("WAYLAND_DISPLAY", None)
            os.environ["XDG_SESSION_TYPE"] = "x11"
        return []

    mola_gui_env = [OpaqueFunction(function=_force_x11_for_mola_gui)]

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, "launch", "gzserver.launch.py")
        ),
        launch_arguments={
            "world": world,
            "extra_gazebo_args": "-s libgazebo_ros_factory.so",
        }.items(),
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, "launch", "gzclient.launch.py")
        )
    )

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(turtlebot3_gazebo, "launch", "robot_state_publisher.launch.py")
        ),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    spawn_cmd = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", model,
            "-file", urdf_path,
            "-x", x_pose,
            "-y", y_pose,
            "-z", z_pose,
            "-Y", yaw_pose,
        ],
        output="screen",
    )

    delayed_spawn_cmd = TimerAction(
        period=5.0,
        actions=[spawn_cmd]
    )

    rviz2_cmd = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_path],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(use_project_rviz),
        output="screen",
    )
    delayed_rviz_cmd = TimerAction(period=6.0, actions=[rviz2_cmd])

    mola_slam_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rnc_demo, "launch", "mola_slam.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_rviz": use_rviz,
            "use_mola_gui": use_mola_gui,
            "forward_ros_tf_odom_to_mola": mola_forward_odom,
        }.items(),
    )

    odom_node = Node(
        package="rnc_demo",
        executable="odom_node",
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
        condition=UnlessCondition(enable_recovery),
    )
    trajectory_node = Node(
        package="rnc_demo",
        executable="trajectory_node",
        parameters=[smc_config, {"use_sim_time": use_sim_time}],
        output="screen",
    )
    smc_node_normal = Node(
        package="rnc_demo",
        executable="smc_node",
        parameters=[smc_config, {"use_sim_time": use_sim_time}],
        output="screen",
        condition=UnlessCondition(enable_recovery),
    )
    smc_node_recovery = Node(
        package="rnc_demo",
        executable="smc_node",
        parameters=[
            smc_config,
            {
                "use_sim_time": use_sim_time,
                "cmd_vel_topic": "/cmd_vel_smc",
            },
        ],
        output="screen",
        condition=IfCondition(enable_recovery),
    )
    recovery_supervisor = Node(
        package="rnc_demo",
        executable="recovery_supervisor",
        parameters=[recovery_params, {"use_sim_time": use_sim_time}],
        output="screen",
        condition=IfCondition(enable_recovery),
    )

    delayed_nodes_cmd = TimerAction(
        period=8.0,
        actions=[
            odom_node,
            trajectory_node,
            smc_node_normal,
            smc_node_recovery,
            recovery_supervisor,
        ]
    )

    return LaunchDescription(
        [
            set_env_gazebo,
            DeclareLaunchArgument("use_sim_time", default_value="true", description="Use Gazebo clock"),
            DeclareLaunchArgument("x_pose", default_value="0.0", description="Burger spawn position on x"),
            DeclareLaunchArgument("y_pose", default_value="0.0", description="Burger spawn position on y"),
            DeclareLaunchArgument("z_pose", default_value="0.01", description="Burger spawn height"),
            DeclareLaunchArgument("yaw_pose", default_value="0.0", description="Burger spawn orientation"),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="false",
                description="Open MOLA's own RViz",
            ),
            DeclareLaunchArgument(
                "use_project_rviz",
                default_value="false",
                description="Open the project RViz with the MOLA local map",
            ),
            DeclareLaunchArgument(
                "use_mola_gui",
                default_value="false",
                description="Open MOLA's native GUI",
            ),
            DeclareLaunchArgument(
                "enable_recovery",
                default_value="false",
                description="Use the displacement recovery supervisor",
            ),
            DeclareLaunchArgument(
                "recovery_config",
                default_value=recovery_config,
                description="Recovery supervisor parameters",
            ),
            DeclareLaunchArgument(
                "mola_forward_odom",
                default_value="true",
                description="Feed wheel odometry from /tf to MOLA",
            ),
            *mola_gui_env,
            gzserver_cmd,
            gzclient_cmd,
            robot_state_publisher_cmd,
            delayed_spawn_cmd,
            delayed_rviz_cmd,
            mola_slam_cmd,
            delayed_nodes_cmd,
        ]
    )