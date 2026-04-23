from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    bot_pkg = get_package_share_directory("fire_bot")
    lidar_pkg = get_package_share_directory("rplidar_ros")

    return LaunchDescription([

        IncludeLaunchDescription(os.path.join(bot_pkg, "launch", "static_tf.launch.py")),
        
        IncludeLaunchDescription(os.path.join(lidar_pkg, "launch", "rplidar_c1_launch.py")),
        
        IncludeLaunchDescription(os.path.join(bot_pkg, "launch", "carto.launch.py")),
    ])