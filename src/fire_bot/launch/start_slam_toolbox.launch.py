from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    bot_pkg = get_package_share_directory("fire_bot")
    lidar_pkg = get_package_share_directory("rplidar_ros")

    return LaunchDescription([
        # 1. 静态TF
        IncludeLaunchDescription(
            os.path.join(bot_pkg, "launch", "static_tf.launch.py")
        ),

        # 2. 激光雷达
        IncludeLaunchDescription(
            os.path.join(lidar_pkg, "launch", "rplidar_c1_launch.py")
        ),

        # 3. 串口节点 (发布odom和imu)
        IncludeLaunchDescription(
            os.path.join(bot_pkg, "launch", "uart.launch.py")
        ),

        # 4. SLAM Toolbox
        IncludeLaunchDescription(
            os.path.join(bot_pkg, "launch", "slam_toolbox.launch.py")
        ),
    ])
