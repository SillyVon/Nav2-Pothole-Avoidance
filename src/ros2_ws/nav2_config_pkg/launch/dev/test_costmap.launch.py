from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    params_file = '/home/jetsonlab/yazan/ros2_workspace/src/navigation2/nav2_bringup/bringup/params/nav2_params.yaml'
    map_file = '/home/jetsonlab/maps/room_map.yaml'

    return LaunchDescription([

        # AMCL for localization
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
        ),

        # Local costmap server ONLY
        Node(
            package='nav2_costmap_2d',
            executable='costmap_server',
            name='local_costmap',              # node name must match YAML
            namespace='local_costmap',         # namespace must match YAML
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
        ),

        # Lifecycle manager to activate map + costmap
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_test',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': ['amcl','local_costmap']
            }],
        ),
    ])
