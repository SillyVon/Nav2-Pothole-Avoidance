from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=['/home/jetsonlab/yazan/ros2_workspace/src/nav2_config_pkg/config/slam_toolbox.yaml'
            ],
        )
    ])