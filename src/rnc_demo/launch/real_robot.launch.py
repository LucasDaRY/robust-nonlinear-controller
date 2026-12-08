import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rnc_demo = get_package_share_directory("rnc_demo")

    smc_config = os.path.join(rnc_demo, "config", "smc_params.yaml")
    recovery_config = os.path.join(
        rnc_demo, "config", "recovery_mola_params.yaml"
    )
    rviz_config_path = os.path.join(rnc_demo, "rviz", "trajectory.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time")
    enable_recovery = LaunchConfiguration("enable_recovery")
    recovery_params = LaunchConfiguration("recovery_config")
    mola_forward_odom = LaunchConfiguration("mola_forward_odom")
    start_delay = LaunchConfiguration("start_delay")

    mola_slam_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rnc_demo, "launch", "mola_slam.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "forward_ros_tf_odom_to_mola": mola_forward_odom,
        }.items(),
    )

    rviz2_cmd = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_path],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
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

    delayed_tracking_cmd = TimerAction(
        period=start_delay,
        actions=[
            trajectory_node,
            smc_node_normal,
            smc_node_recovery,
            recovery_supervisor,
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use the simulation clock",
            ),
            DeclareLaunchArgument(
                "enable_recovery",
                default_value="true",
                description="Use MOLA local relocalization recovery",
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
            DeclareLaunchArgument(
                "start_delay",
                default_value="5.0",
                description=(
                    "Seconds to wait before starting trajectory tracking, "
                    "so MOLA builds an initial local map from lidar + odometry"
                ),
            ),
            mola_slam_cmd,
            rviz2_cmd,
            odom_node,
            delayed_tracking_cmd,
        ]
    )
