from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # GMapping 参数
    gmapping_params = {
        # 激光雷达设置
        "maxUrange": 8.0,          # 激光最大可用范围
        "maxRange": 12.0,          # 激光最大范围
        "minimumScore": 50,        # 最小匹配分数

        # 地图设置
        "delta": 0.05,             # 地图分辨率 (米/像素)
        "xmin": -10.0,
        "ymin": -10.0,
        "xmax": 10.0,
        "ymax": 10.0,

        # 运动模型参数
        "linearUpdate": 0.2,       # 移动0.2米更新一次
        "angularUpdate": 0.1,      # 旋转0.1弧度更新一次
        "temporalUpdate": 0.5,     # 时间更新间隔

        # 粒子滤波参数
        "particles": 80,           # 粒子数量
        "minimumScore": 50,        # 最小匹配分数

        # 坐标系设置
        "map_frame": "map",
        "odom_frame": "odom",
        "base_frame": "base_footprint",

        # 话题设置
        "scan_topic": "/scan",
    }

    gmapping_node = Node(
        package="slam_gmapping",
        executable="slam_gmapping",
        output="screen",
        parameters=[gmapping_params],
        remappings=[
            ("scan", "/scan"),
        ]
    )

    return LaunchDescription([gmapping_node])
