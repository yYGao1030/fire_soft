from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    uart_node = Node(
        package="fire_bot",
        executable="uart_node",
        output="screen",
    )

    return LaunchDescription([uart_node])
