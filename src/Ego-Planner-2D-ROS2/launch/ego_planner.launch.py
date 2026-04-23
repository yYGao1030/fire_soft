from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory("ego_planner")
    param_path = os.path.join(pkg, "param", "ego_planner.yaml")

    ego_node = Node(
        package="ego_planner",
        executable="motion_plan",
        output="screen",
        parameters=[param_path],
        remappings=[
            # 如果你的小车使用不同的话题名，在这里映射
            # ("/cmd_vel", "/your_robot/cmd_vel"),
        ]
    )

    return LaunchDescription([ego_node])
