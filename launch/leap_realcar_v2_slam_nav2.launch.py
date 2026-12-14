import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("linear_mpc_controller")
    ekf_yaml = os.path.join(pkg_share, "config", "leap_ekf_v2.yaml")
    slam_yaml = os.path.join(pkg_share, "config", "leap_slam_toolbox_v2.yaml")
    nav2_yaml = os.path.join(pkg_share, "config", "leap_realcar_v2_nav2_slam.yaml")
    fastdds_xml = os.path.join(pkg_share, "config", "fastdds_udp_only.xml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    linear_sign = LaunchConfiguration("linear_sign")
    angular_sign = LaunchConfiguration("angular_sign")
    gyro_scale_factor = LaunchConfiguration("gyro_scale_factor")

    return LaunchDescription([
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", fastdds_xml),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("linear_sign", default_value="1.0"),
        DeclareLaunchArgument("angular_sign", default_value="1.0"),
        DeclareLaunchArgument("gyro_scale_factor", default_value="0.9941"),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="static_tf_base_to_imu",
            arguments=["0", "0", "0.03", "0", "0", "0", "base_link", "imu_link"],
            parameters=[{"use_sim_time": use_sim_time}],
        ),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="static_tf_base_to_laser",
            arguments=["-0.0227", "0.000062", "0.0637", "0", "0", "0", "base_link", "laser_frame"],
            parameters=[{"use_sim_time": use_sim_time}],
        ),

        Node(
            package="linear_mpc_controller",
            executable="imu_bias_node",
            name="imu_bias_node",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "calibration_duration_s": 2.0,
                "gyro_scale_factor": ParameterValue(gyro_scale_factor, value_type=float),
            }],
        ),

        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[ekf_yaml, {"use_sim_time": use_sim_time}],
        ),

        Node(
            package="linear_mpc_controller",
            executable="safety_mux_node",
            name="safety_mux_node",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "cmd_in_topic": "/cmd_vel_nav",
                "cmd_out_topic": "/cmd_vel",
                "odom_topic": "/odometry/filtered",
                "scan_topic": "/scan",
                "v_max": 0.25,
                "omega_max": 1.2,
                "a_max": 0.6,
                "alpha_max": 2.5,
                "min_obstacle_dist_m": 0.14,
                "front_half_angle_rad": 0.38,
                "linear_sign": linear_sign,
                "angular_sign": angular_sign,
            }],
        ),

        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[slam_yaml, {"use_sim_time": use_sim_time}],
        ),

        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[nav2_yaml, {"use_sim_time": use_sim_time}],
            remappings=[("cmd_vel", "/cmd_vel_nav")],
        ),

        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[nav2_yaml, {"use_sim_time": use_sim_time}],
        ),

        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[nav2_yaml, {"use_sim_time": use_sim_time}],
            remappings=[("cmd_vel", "/cmd_vel_nav")],
        ),

        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[nav2_yaml, {"use_sim_time": use_sim_time}],
        ),

        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": True,
                "bond_timeout": 0.0,
                "node_names": [
                    "controller_server",
                    "planner_server",
                    "behavior_server",
                    "bt_navigator",
                ],
            }],
        ),
    ])
