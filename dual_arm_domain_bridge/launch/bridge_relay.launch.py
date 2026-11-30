# Plan B one-click startup of the entire bridge layer: transparent endpoint relay
# Contents = uplink bridge (required) + transparent endpoint relay (downlink)
#
# Usage:
#   ros2 launch dual_arm_domain_bridge bridge_relay.launch.py
#   ros2 launch dual_arm_domain_bridge bridge_relay.launch.py host_domain:=10 arm_a_domain:=20 arm_b_domain:=30
#
# Notes:
#   - Both programs explicitly specify domains using set_domain_id() (positional CLI arguments),
#     ignoring the terminal's ROS_DOMAIN_ID environment variable — change domain IDs only through these arguments

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    host_domain = LaunchConfiguration("host_domain")
    arm_a_domain = LaunchConfiguration("arm_a_domain")
    arm_b_domain = LaunchConfiguration("arm_b_domain")

    return LaunchDescription([
        DeclareLaunchArgument(
            "host_domain", default_value="10",
            description="主機(brain/move_group/RViz)所在 domain"),
        DeclareLaunchArgument(
            "arm_a_domain", default_value="20",
            description="A 臂(RA610-1476, big_)原廠系統所在 domain"),
        DeclareLaunchArgument(
            "arm_b_domain", default_value="30",
            description="B 臂(RA605-710, small_)原廠系統所在 domain"),

        # Uplink bridge: /joint_states from D_armA/D_armB → prefix and merge → D_host /joint_states
        Node(
            package="dual_arm_domain_bridge",
            executable="joint_state_uplink_bridge",
            name="joint_state_uplink_bridge",
            output="screen",
            arguments=[host_domain, arm_a_domain, arm_b_domain],
        ),

        # Downlink (option C): transparent relay of five endpoints — native RViz Execute/Stop available; failure semantics match direct connection
        Node(
            package="dual_arm_domain_bridge",
            executable="trajectory_downlink_endpoint_relay",
            name="trajectory_downlink_endpoint_relay",
            output="screen",
            arguments=[host_domain, arm_a_domain, arm_b_domain],
        ),
    ])
