from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        Node(
            package='changmin_gap_follow',                 # 패키지 이름
            executable='changmin_gap_follow_node',         # CMake add_executable 이름
            name='gap_follow_node',
            output='screen'
        )

    ])

