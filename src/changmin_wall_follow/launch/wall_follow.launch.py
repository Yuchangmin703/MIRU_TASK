from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        Node(
            package='changmin_wall_follow',   # 패키지 이름
            executable='changmin_wall_follow_node',  # CMake add_executable 이름
            name='wall_follow_node',
            output='screen'
        )

    ])

