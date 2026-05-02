"""
自主无人消防灭火系统 - 完整启动文件 (Python视觉版)
整合：思岚C1雷达、YOLOv8火焰检测(Python)、状态机控制、灭火执行
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
    script_path = _find_script_path()

    # 1. 启动思岚C1雷达
    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('rplidar_ros'), 'launch', 'rplidar_c1_launch.py'])
        ]),
        launch_arguments={
            'serial_port': '/dev/ttyUSB0',
            'serial_baudrate': '460800',
            'frame_id': 'laser',
            'inverted': 'false',
            'angle_compensate': 'true',
        }.items()
    )

    # 2. 启动静态 TF
    static_tf_laser = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='static_tf_laser',
        arguments=['0', '0', '0.15', '0', '0', '0', 'base_link', 'laser'],
    )

    # 3. 启动小车基础节点（STM32通信 + 灭火控制）
    # 注意: 端口不能与雷达冲突 (/dev/ttyUSB0 通常留给雷达)
    uart_node = Node(
        package='fire_bot', executable='uart_node',
        name='uart_node', output='screen',
        parameters=[{'port': '/dev/ttyUSB1', 'baudrate': 115200}],
    )

    # 4. 启动EKF融合
    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('fire_bot'), 'launch', 'ekf.launch.py'])
        ])
    )

    # 5. 启动SLAM建图
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('fire_bot'), 'launch', 'slam_toolbox.launch.py'])
        ])
    )

    # 6. 启动Ego-Planner导航
    ego_planner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('ego_planner'), 'launch', 'ego_planner.launch.py'])
        ])
    )

    # 7. 启动相机（条件启动）
    camera_node = Node(
        package='v4l2_camera', executable='v4l2_camera_node',
        name='camera',
        parameters=[{
            'video_device': '/dev/video0',
            'image_size': [640, 480],
            'camera_frame_id': 'camera_link',
        }],
        remappings=[('/image_raw', '/camera/image_raw')],
        condition=IfCondition(enable_camera),
    )

    # 8. 启动YOLOv8火焰检测 (Python/ultralytics 版本)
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

    # 9. 启动灭火车状态机控制器（核心）
    fire_bot_controller_node = Node(
        package='fire_bot', executable='fire_bot_controller_node',
        name='fire_bot_controller', output='screen',
        parameters=[{
            'goal_tolerance': 0.1,
            'linear_speed': 0.3,
            'angular_speed': 0.5,
            'approach_distance': 1.5,
            'extinguish_distance': 0.8,
            'search_timeout': 30.0,
            'max_fire_lost_count': 10,
            'camera_frame': 'camera_link',
            'map_frame': 'map',
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('enable_camera', default_value='true'),

        LogInfo(msg='========================================'),
        LogInfo(msg='自主无人消防灭火系统启动 - Python视觉版'),
        LogInfo(msg='========================================'),

        # TF
        static_tf_laser,

        # 底层硬件
        rplidar_launch,
        uart_node,

        # 定位与建图
        ekf_launch,
        slam_launch,

        # 导航规划
        ego_planner_launch,

        # 视觉检测（可选）
        camera_node,
        yolo_detector,

        # 状态机控制（核心）
        fire_bot_controller_node,
    ])
