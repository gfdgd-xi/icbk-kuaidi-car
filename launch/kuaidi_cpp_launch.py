from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    action_robot = Node(
        package="kuaidi_cpp",
        executable="robot"
    )
    action_xiadan = Node(
        package="kuaidi_cpp",
        executable="xiadan"
    )
    launch_description = LaunchDescription(
        [action_robot, action_xiadan]
    )
    return launch_description