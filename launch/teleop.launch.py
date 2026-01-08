from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get config file path
    # CHANGE 'your_package_name' to your actual package name
    config = os.path.join(
        get_package_share_directory('geomagic_doosan_teleop'),
        'config',
        'teleop_config.yaml'
    )

    return LaunchDescription([
        Node(
            package='geomagic_doosan_teleop',
            executable='teleop_node',
            name='geomagic_doosan_bridge',
            parameters=[config],
            output='screen'
        )
    ])