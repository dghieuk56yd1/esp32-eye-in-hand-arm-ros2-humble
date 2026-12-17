"""Wrist USB camera (usb_cam)."""
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare("arm_bringup"), "config", "camera.yaml"])
    return LaunchDescription([
        Node(package="usb_cam", executable="usb_cam_node_exe", name="wrist_camera",
             parameters=[params],
             remappings=[("image_raw", "/camera/image_raw"),
                         ("camera_info", "/camera/camera_info")],
             output="screen"),
    ])
