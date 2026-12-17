"""Everything: robot driver + MoveIt (move_group, servo, RViz) + camera + YOLO/ByteTrack + IBVS."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include(pkg, name, args=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(pkg), "launch", name])),
        launch_arguments=(args or {}).items())


def generate_launch_description():
    use_mock = LaunchConfiguration("use_mock_hardware")
    serial_port = LaunchConfiguration("serial_port")

    vision_params = PathJoinSubstitution([FindPackageShare("arm_vision"), "config", "vision.yaml"])
    ibvs_params = PathJoinSubstitution([FindPackageShare("arm_ibvs"), "config", "ibvs.yaml"])

    return LaunchDescription([
        DeclareLaunchArgument("use_mock_hardware", default_value="false"),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"),
        _include("arm_bringup", "robot.launch.py",
                 {"use_mock_hardware": use_mock, "serial_port": serial_port}),
        _include("arm_moveit_config", "moveit.launch.py"),
        _include("arm_bringup", "camera.launch.py"),
        Node(package="arm_vision", executable="yolo_tracker", parameters=[vision_params],
             output="screen"),
        # give MoveIt Servo a few seconds to come up before the state machine starts
        TimerAction(period=5.0, actions=[
            Node(package="arm_ibvs", executable="ibvs_node", parameters=[ibvs_params],
                 output="screen")]),
    ])
