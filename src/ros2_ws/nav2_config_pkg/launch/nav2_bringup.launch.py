from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_dir = get_package_share_directory('nav2_config_pkg')
    params_file = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')

    # Nodes definition

    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[params_file]
    )

    planner_server_node = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file]
    )

    controller_server_node = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[params_file]
    )

    bt_xml = os.path.join(pkg_dir, 'config', 'navigate_w_recovery.xml')

    bt_navigator_node = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params_file, {'default_bt_xml_filename': bt_xml}]
    )

    recoveries_server_node = Node(
        package='nav2_recoveries',
        executable='recoveries_server',
        name='recoveries_server',
        output='screen',
        parameters=[params_file]
    )

    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': [
                'amcl',
                'planner_server',
                'controller_server',
                'bt_navigator',
                'recoveries_server'
            ]
        }]
    )

    return LaunchDescription([
        #TimerAction(period=0.0, actions=[amcl_node]),
        TimerAction(period=6.0, actions=[planner_server_node]),
        TimerAction(period=10.0, actions=[controller_server_node]),
        TimerAction(period=15.0, actions=[bt_navigator_node]),
        TimerAction(period=18.0, actions=[recoveries_server_node]),
        TimerAction(period=20.0, actions=[lifecycle_manager_node])
    ])