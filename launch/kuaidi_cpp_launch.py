from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = PathJoinSubstitution([
        FindPackageShare('kuaidi_cpp'), 'rviz', 'kuaidi.rviz'
    ])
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
                "linear_speed": 2.0,
                "angular_speed": 5.0
            }
        ]
    )
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
    )
    launch_description = LaunchDescription(
        [DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Whether to start RViz2',
        ), action_robot, action_xiadan, rviz2_node]
    )
    return launch_description
