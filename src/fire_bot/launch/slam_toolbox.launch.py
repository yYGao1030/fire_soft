from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 加载参数文件
    config_file = os.path.join(
        get_package_share_directory('fire_bot'),
        'config',
        'slam_toolbox.yaml'
    )

    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[config_file],
        remappings=[
            ('/scan', '/scan'),
        ]
    )

    return LaunchDescription([slam_toolbox_node])
