"""
完整导航系统启动文件
包含: GMapping SLAM + Ego-Planner 路径规划
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    bot_pkg = get_package_share_directory("fire_bot")
    lidar_pkg = get_package_share_directory("rplidar_ros")
    ego_pkg = get_package_share_directory("ego_planner")

    return LaunchDescription([
        # 1. 静态TF (laser, imu_link)
        IncludeLaunchDescription(
            os.path.join(bot_pkg, "launch", "static_tf.launch.py")
        ),

        # 2. 激光雷达
        IncludeLaunchDescription(
            os.path.join(lidar_pkg, "launch", "rplidar_c1_launch.py")
        ),

        # 3. 串口节点 (发布 odom 和 imu)
        IncludeLaunchDescription(
            os.path.join(bot_pkg, "launch", "uart.launch.py")
        ),

        # 4. GMapping SLAM (构建地图)
        IncludeLaunchDescription(
            os.path.join(bot_pkg, "launch", "gmapping.launch.py")
        ),

        # 5. Ego-Planner (路径规划)
        IncludeLaunchDescription(
            os.path.join(ego_pkg, "launch", "ego_planner.launch.py")
        ),
    ])
