import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    mola_lo = get_package_share_directory("mola_lidar_odometry")
    mola_pipeline = os.path.join(
        get_package_share_directory("rnc_demo"), "config", "mola_lidar2d_points.yaml"
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")
    use_mola_gui = LaunchConfiguration("use_mola_gui")
    publish_local_map = LaunchConfiguration("publish_local_map")
    enforce_planar_motion = LaunchConfiguration("enforce_planar_motion")
    forward_ros_tf_odom_to_mola = LaunchConfiguration("forward_ros_tf_odom_to_mola")
    imu_topic_name = LaunchConfiguration("imu_topic_name")
    use_imu_for_lio = LaunchConfiguration("use_imu_for_lio")

    # MOLA's launch splices the raw value of use_imu_for_lio into a
    # PythonExpression, so it must be a Python bool literal: normalize
    # any common truthy/falsy casing (true/True/1/yes...) before passing it.
    use_imu_for_lio_python = PythonExpression([
        "'True' if '", use_imu_for_lio,
        "'.strip().lower() in ('true', '1', 'yes', 'on') else 'False'",
    ])

    disable_mola_footprint_tf = SetEnvironmentVariable("MOLA_TF_FOOTPRINT_LINK", "")

    mola_slam_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mola_lo, "ros2-launchs", "ros2-lidar-odometry.launch.py")
        ),
        launch_arguments={
            "lidar_topic_name": "/scan",
            "lidar_topic_type": "LaserScan",
            "mola_lo_pipeline": mola_pipeline,
            "ignore_lidar_pose_from_tf": "False",
            "publish_localization_following_rep105": "True",
            "forward_ros_tf_odom_to_mola": forward_ros_tf_odom_to_mola,
            "imu_topic_name": imu_topic_name,
            "use_imu_for_lio": use_imu_for_lio_python,
            "publish_local_map": publish_local_map,
            "enforce_planar_motion": enforce_planar_motion,
            "mola_tf_base_link": "base_link",
            "use_sim_time": use_sim_time,
            "use_rviz": use_rviz,
            "use_mola_gui": use_mola_gui,
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time", default_value="false", description="Use the simulation clock"
            ),
            DeclareLaunchArgument(
                "use_rviz", default_value="false", description="Start MOLA's RViz"
            ),
            DeclareLaunchArgument(
                "use_mola_gui", default_value="false", description="Start the MOLA GUI"
            ),
            DeclareLaunchArgument(
                "publish_local_map",
                default_value="true",
                description="Publish the MOLA local map",
            ),
            DeclareLaunchArgument(
                "enforce_planar_motion",
                default_value="true",
                description="Constrain the state estimator to planar motion",
            ),
            DeclareLaunchArgument(
                "forward_ros_tf_odom_to_mola",
                default_value="true",
                description="Feed the wheel odometry from /tf to MOLA",
            ),
            DeclareLaunchArgument(
                "imu_topic_name",
                default_value="/imu",
                description="sensor_msgs/Imu topic fed to MOLA (gyro deskew, gravity prior)",
            ),
            DeclareLaunchArgument(
                "use_imu_for_lio",
                default_value="true",
                description="Enable MOLA LIO mode (IMU-based scan deskew). "
                            "Set to false if the robot publishes no IMU",
            ),
            disable_mola_footprint_tf,
            mola_slam_cmd,
        ]
    )
