from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    action_robot = Node(
        package="kuaidi_cpp",
        executable="robot",
        parameters=[
            {
                "publish_time": 50
            }
        ]
    )
    action_xiadan = Node(
        package="kuaidi_cpp",
        executable="xiadan",
        parameters=[
            {
                "linear_speed": 20.0,
                "angular_speed": 0.6
            }
        ]
    )
    launch_description = LaunchDescription(
        [action_robot, action_xiadan]
    )
    return launch_description
