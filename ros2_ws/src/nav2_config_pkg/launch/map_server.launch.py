from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    map_file = os.path.join(
        get_package_share_directory('nav2_config_pkg'),
        'maps',
        'room_map.yaml'
    )

    # Map server lifecycle node
    map_server_node = LifecycleNode(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_file,
            'frame_id': 'map',
            'topic_name': '/map',
            'always_send_full_map': True
        }]
    )

    # Lifecycle manager node to autostart the map_server
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'node_names': ['map_server'],
            'autostart': True
        }]
    )

    return LaunchDescription([
        map_server_node,
        lifecycle_manager_node
    ])
