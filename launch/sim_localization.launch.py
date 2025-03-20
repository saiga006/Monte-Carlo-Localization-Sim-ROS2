from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='amr_project_amr_t04',
            executable='particle_filter',
            name='particle_filter',
            output='screen'
        )
    ])