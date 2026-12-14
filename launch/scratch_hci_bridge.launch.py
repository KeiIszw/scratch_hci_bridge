"""関節タイムラインと安全停止のパラメータを公開する。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            *[DeclareLaunchArgument(name, default_value=str(default)) for name, default in (
                ("client_lease_sec", 2.0), ("max_dispatch_delay_sec", 1.0), ("ground_timeout_sec", 0.5),
                ("ground_slow_distance_m", 0.2), ("ground_slow_speed_deg_s", 1.0),
                ("arm_ground_slow_speed_deg_s", 2.0), ("bucket_ground_slow_speed_deg_s", 4.0),
                *[ (f"{a}_serial_arrival_tolerance_deg", v) for a, v in
                   (("swing", 1.5), ("boom", 2.5), ("arm", 5.5), ("bucket", 5.5))],
                ("serial_arrival_speed_deg_s", 2.0), ("serial_arrival_timeout_sec", 10.0),
                ("swing_load_stall_lead_deg", 2.5),
                ("boom_load_stall_lead_deg", 2.5),
                ("arm_load_stall_lead_deg", 8.5),
                ("bucket_load_stall_lead_deg", 8.5),
                ("swing_load_stall_window_sec", 1.5),
                ("boom_load_stall_window_sec", 1.5),
                ("arm_load_stall_window_sec", 1.5),
                ("bucket_load_stall_window_sec", 1.5),
                ("stall_motion_deg", 0.5),
                ("motion_timeout_sec", 240.0),
                ("ground_stall_sec", 0.5), ("ground_stall_epsilon_deg", 0.1))],
            DeclareLaunchArgument("ground_topic_prefix", default_value="/TB20e_0/ground"),
            DeclareLaunchArgument("excavator", default_value="tb20e"),
            DeclareLaunchArgument("publish_hz", default_value="50.0"),
            DeclareLaunchArgument("http_host", default_value="0.0.0.0"),
            DeclareLaunchArgument("http_port", default_value="8899"),
            DeclareLaunchArgument("drive_linear_scale", default_value="1.0"),
            DeclareLaunchArgument("drive_angular_scale", default_value="1.0"),
            DeclareLaunchArgument(
                "trajectory_action",
                default_value="/tb20e_controller/follow_joint_trajectory",
            ),
            DeclareLaunchArgument("joint_state_topic", default_value="/joint_states"),
            *[
                DeclareLaunchArgument(f"{joint}_default_speed_deg_s", default_value="0.0")
                for joint in ("swing", "boom", "arm", "bucket")
            ],
            DeclareLaunchArgument("trajectory_duration_sec", default_value="3.0"),
            DeclareLaunchArgument("joint_state_timeout_sec", default_value="0.5"),
            DeclareLaunchArgument(
                "trajectory_stopped_velocity_deg_s", default_value="2.0"
            ),
            DeclareLaunchArgument(
                "trajectory_goal_response_timeout_sec", default_value="5.0"
            ),
            DeclareLaunchArgument(
                "trajectory_result_timeout_margin_sec", default_value="35.0"
            ),
            DeclareLaunchArgument(
                "trajectory_shutdown_cancel_timeout_sec", default_value="2.0"
            ),
            DeclareLaunchArgument(
                "unity_position_output_enabled", default_value="false"
            ),
            DeclareLaunchArgument(
                "unity_position_command_prefix", default_value="/TB20e"
            ),
            DeclareLaunchArgument(
                "direct_joint_command_prefix", default_value="/TB20e"
            ),
            DeclareLaunchArgument("active_axis_mask_topic", default_value=""),
            DeclareLaunchArgument("catch_up_axes_in_mask", default_value="true"),
            DeclareLaunchArgument("swing_unity_position_sign", default_value="-1.0"),
            DeclareLaunchArgument("boom_unity_position_sign", default_value="1.0"),
            DeclareLaunchArgument("arm_unity_position_sign", default_value="1.0"),
            DeclareLaunchArgument("bucket_unity_position_sign", default_value="1.0"),
            DeclareLaunchArgument("boom_down_load_stall_enabled", default_value="false"),
            DeclareLaunchArgument("tilt_stop_enabled", default_value="true"),
            DeclareLaunchArgument("tilt_stop_deg", default_value="5.0"),
            DeclareLaunchArgument("tilt_stop_hold_sec", default_value="0.2"),
            DeclareLaunchArgument("tilt_stop_recovery_margin_deg", default_value="1.0"),
            DeclareLaunchArgument(
                "tilt_roll_topic", default_value="/TB20e_0/current_body_roll_angle"
            ),
            DeclareLaunchArgument(
                "tilt_pitch_topic", default_value="/TB20e_0/current_body_pitch_angle"
            ),
            Node(
                package="scratch_hci_bridge",
                executable="scratch_hci_bridge",
                name="scratch_hci_bridge",
                output="screen",
                parameters=[
                    {
                        **{name: ParameterValue(LaunchConfiguration(name), value_type=float)
                           for name in ("client_lease_sec", "max_dispatch_delay_sec", "ground_timeout_sec",
                                        "ground_slow_distance_m", "ground_slow_speed_deg_s",
                                        "arm_ground_slow_speed_deg_s", "bucket_ground_slow_speed_deg_s",
                                        "swing_load_stall_lead_deg",
                                        "boom_load_stall_lead_deg",
                                        "arm_load_stall_lead_deg",
                                        "bucket_load_stall_lead_deg",
                                        "swing_load_stall_window_sec",
                                        "boom_load_stall_window_sec",
                                        "arm_load_stall_window_sec",
                                        "bucket_load_stall_window_sec",
                                        "stall_motion_deg",
                                        "motion_timeout_sec",
                                        "ground_stall_sec", "ground_stall_epsilon_deg",
                                        "swing_serial_arrival_tolerance_deg", "boom_serial_arrival_tolerance_deg",
                                        "arm_serial_arrival_tolerance_deg", "bucket_serial_arrival_tolerance_deg",
                                        "serial_arrival_speed_deg_s", "serial_arrival_timeout_sec")},
                        "ground_topic_prefix": LaunchConfiguration("ground_topic_prefix"),
                        "excavator": LaunchConfiguration("excavator"),
                        "publish_hz": ParameterValue(
                            LaunchConfiguration("publish_hz"), value_type=float
                        ),
                        "http_host": LaunchConfiguration("http_host"),
                        "http_port": ParameterValue(
                            LaunchConfiguration("http_port"), value_type=int
                        ),
                        "drive_linear_scale": ParameterValue(
                            LaunchConfiguration("drive_linear_scale"), value_type=float
                        ),
                        "drive_angular_scale": ParameterValue(
                            LaunchConfiguration("drive_angular_scale"), value_type=float
                        ),
                        "trajectory_action": LaunchConfiguration("trajectory_action"),
                        "joint_state_topic": LaunchConfiguration("joint_state_topic"),
                        **{
                            f"{joint}_default_speed_deg_s": ParameterValue(
                                LaunchConfiguration(f"{joint}_default_speed_deg_s"),
                                value_type=float,
                            )
                            for joint in ("swing", "boom", "arm", "bucket")
                        },
                        "trajectory_duration_sec": ParameterValue(
                            LaunchConfiguration("trajectory_duration_sec"),
                            value_type=float,
                        ),
                        "joint_state_timeout_sec": ParameterValue(
                            LaunchConfiguration("joint_state_timeout_sec"),
                            value_type=float,
                        ),
                        "trajectory_stopped_velocity_deg_s": ParameterValue(
                            LaunchConfiguration(
                                "trajectory_stopped_velocity_deg_s"
                            ),
                            value_type=float,
                        ),
                        "trajectory_goal_response_timeout_sec": ParameterValue(
                            LaunchConfiguration(
                                "trajectory_goal_response_timeout_sec"
                            ),
                            value_type=float,
                        ),
                        "trajectory_result_timeout_margin_sec": ParameterValue(
                            LaunchConfiguration(
                                "trajectory_result_timeout_margin_sec"
                            ),
                            value_type=float,
                        ),
                        "trajectory_shutdown_cancel_timeout_sec": ParameterValue(
                            LaunchConfiguration(
                                "trajectory_shutdown_cancel_timeout_sec"
                            ),
                            value_type=float,
                        ),
                        "unity_position_output_enabled": ParameterValue(
                            LaunchConfiguration("unity_position_output_enabled"),
                            value_type=bool,
                        ),
                        "unity_position_command_prefix": LaunchConfiguration(
                            "unity_position_command_prefix"
                        ),
                        "direct_joint_command_prefix": LaunchConfiguration(
                            "direct_joint_command_prefix"
                        ),
                        "active_axis_mask_topic": LaunchConfiguration(
                            "active_axis_mask_topic"
                        ),
                        "catch_up_axes_in_mask": ParameterValue(
                            LaunchConfiguration("catch_up_axes_in_mask"), value_type=bool
                        ),
                        "swing_unity_position_sign": ParameterValue(
                            LaunchConfiguration("swing_unity_position_sign"),
                            value_type=float,
                        ),
                        "boom_unity_position_sign": ParameterValue(
                            LaunchConfiguration("boom_unity_position_sign"),
                            value_type=float,
                        ),
                        "arm_unity_position_sign": ParameterValue(
                            LaunchConfiguration("arm_unity_position_sign"),
                            value_type=float,
                        ),
                        "bucket_unity_position_sign": ParameterValue(
                            LaunchConfiguration("bucket_unity_position_sign"),
                            value_type=float,
                        ),
                        "boom_down_load_stall_enabled": ParameterValue(
                            LaunchConfiguration("boom_down_load_stall_enabled"),
                            value_type=bool,
                        ),
                        "tilt_stop_enabled": ParameterValue(
                            LaunchConfiguration("tilt_stop_enabled"),
                            value_type=bool,
                        ),
                        "tilt_stop_deg": ParameterValue(
                            LaunchConfiguration("tilt_stop_deg"),
                            value_type=float,
                        ),
                        "tilt_stop_hold_sec": ParameterValue(
                            LaunchConfiguration("tilt_stop_hold_sec"),
                            value_type=float,
                        ),
                        "tilt_stop_recovery_margin_deg": ParameterValue(
                            LaunchConfiguration("tilt_stop_recovery_margin_deg"),
                            value_type=float,
                        ),
                        "tilt_roll_topic": LaunchConfiguration("tilt_roll_topic"),
                        "tilt_pitch_topic": LaunchConfiguration("tilt_pitch_topic"),
                    }
                ],
            ),
        ]
    )
