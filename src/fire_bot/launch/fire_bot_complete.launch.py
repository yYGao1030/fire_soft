"""
灭火车完整系统启动文件 (Python视觉版)
整合：奥比中光Pro相机 + YOLOv8火焰检测(Python) + 状态机控制 + Ego-Planner导航
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource, XMLLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def _find_script_path(script_name='yolo_fire_detector.py'):
    """动态查找 Python 脚本路径（安装路径优先，后备源码路径）"""
    for env_var in ['COLCON_PREFIX_PATH', 'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH']:
        prefixes = os.environ.get(env_var, '')
        if not prefixes:
            continue
        for prefix in prefixes.split(':'):
            prefix = prefix.strip()
            if not prefix:
                continue
            installed = os.path.join(prefix, 'lib', 'fire_bot', script_name)
            if os.path.exists(installed):
                return installed
    return f'/home/gyy/car_ws/src/fire_bot/scrips/{script_name}'


def generate_launch_description():
    enable_camera = LaunchConfiguration('enable_camera', default='true')
    camera_name = LaunchConfiguration('camera_name', default='camera')
    script_path = _find_script_path()

    # 1. 启动奥比中光Pro相机
    astra_pro_launch = IncludeLaunchDescription(
        XMLLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('astra_camera'),
                'launch',
                'astra_pro.launch.xml'
            ])
        ]),
        launch_arguments={
            'camera_name': camera_name,
            'color_width': '640',
            'color_height': '480',
            'color_fps': '30',
            'depth_width': '640',
            'depth_height': '480',
            'depth_fps': '30',
            'enable_color': 'true',
            'enable_depth': 'true',
            'enable_point_cloud': 'true',
            'use_uvc_camera': 'true',
            'uvc_camera_format': 'mjpeg',
            'uvc_vendor_id': '0x2bc5',
            'uvc_product_id': '0x0501',
            'publish_tf': 'true',
            'tf_publish_rate': '10.0',
        }.items(),
        condition=IfCondition(enable_camera),
    )

    # 2. 启动YOLOv8火焰检测 (Python/ultralytics 版本)
    yolo_detector = ExecuteProcess(
        cmd=[
            'bash', '-c',
            'source /opt/ros/humble/setup.bash && '
            'source ~/miniforge3/etc/profile.d/conda.sh && '
            'conda activate yolov8_fire && '
            f'python3 -u {script_path}'
        ],
        output='screen',
        condition=IfCondition(enable_camera),
    )

    # 3. 启动灭火车状态机控制器
    fire_bot_controller_node = Node(
        package='fire_bot', executable='fire_bot_controller_node',
        name='fire_bot_controller', output='screen',
        parameters=[{
            'goal_tolerance': 0.1,
            'linear_speed': 0.3,
            'angular_speed': 0.5,
            'camera_frame': 'camera_color_optical_frame',
            'depth_frame': 'camera_depth_optical_frame',
            'map_frame': 'map',
            'approach_distance': 1.5,
            'extinguish_distance': 0.8,
            'search_timeout': 30.0,
            'max_fire_lost_count': 10,
        }],
    )

    # 4. 启动Ego-Planner导航
    ego_planner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ego_planner'),
                'launch',
                'ego_planner.launch.py'
            ])
        ]),
        launch_arguments={
            'point_cloud_topic': '/camera/depth_registered/points',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('enable_camera', default_value='true'),
        DeclareLaunchArgument('camera_name', default_value='camera'),

        LogInfo(msg='========================================'),
        LogInfo(msg='灭火车完整系统启动 - Python视觉版'),
        LogInfo(msg='Astra Pro + YOLOv8(Python) + 状态机 + Ego-Planner'),
        LogInfo(msg='========================================'),

        # 奥比中光Pro相机
        astra_pro_launch,

        # 火焰检测
        yolo_detector,

        # 状态机控制器
        fire_bot_controller_node,

        # 导航规划
        ego_planner_launch,
    ])
