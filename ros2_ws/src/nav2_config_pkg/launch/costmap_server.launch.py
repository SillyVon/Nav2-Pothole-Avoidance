from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_dir = get_package_share_directory('nav2_config_pkg')
    params_file = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')

    print(f"LOADING PARAMS FROM: {params_file}")  # debuggg

    return LaunchDescription([


        Node(
            package='nav2_costmap_2d',
            executable='nav2_costmap_2d',
            name='local_costmap',
            namespace='local_costmap',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
             remappings=[
                ('costmap', '/local_costmap/costmap'),
                ('costmap_updates', '/local_costmap/costmap_updates'),
            ]
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_costmap',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': ['local_costmap/costmap']
            }],
        ),
    ])
