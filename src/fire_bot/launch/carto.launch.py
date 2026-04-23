from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 使用本地配置目录，包含所有需要的 lua 文件
    config_dir = os.path.expanduser("~/cartographer_config")
    
    return LaunchDescription([
        Node(
            package="cartographer_ros",
            executable="cartographer_node",
            output="screen",
            arguments=[
                "-configuration_directory", config_dir,
                "-configuration_basename", "carto_2d.lua"
            ],
            remappings=[
                ("scan", "/scan"),
                ("imu", "/imu/data"),
                ("odom", "/odom"),
            ]
        ),

        Node(
            package="cartographer_ros",
            executable="cartographer_occupancy_grid_node",
            output="screen",
        )
    ])