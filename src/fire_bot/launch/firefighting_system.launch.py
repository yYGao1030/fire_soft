"""
自主消防灭火系统 - 完整启动文件 (Python视觉版)
使用：SLAMToolbox + Nav2 + YOLOv8火焰检测 + 状态机控制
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

    # ==================== 1. TF 变换 ====================
    static_tf_laser = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='static_tf_laser',
        arguments=['0', '0', '0.15', '0', '0', '0', 'base_link', 'laser'],
    )
    static_tf_camera = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='static_tf_camera',
        arguments=['0.1', '0', '0.1', '0', '0', '0', 'base_link', 'camera_link'],
        condition=IfCondition(enable_camera),
    )

    # ==================== 2. 硬件驱动 ====================
    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('rplidar_ros'), 'launch', 'rplidar_c1_launch.py'])
        ]),
        launch_arguments={
            'serial_port': '/dev/ttyUSB0',
            'serial_baudrate': '460800',
            'frame_id': 'laser',
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_rplidar', default='true'))
    )
    # STM32 串口通信 - 使用 /dev/ttyUSB1 避免与雷达冲突
    uart_node = Node(
        package='fire_bot', executable='uart_node',
        name='uart_node', output='screen',
        parameters=[{'port': '/dev/ttyUSB1', 'baudrate': 115200}],
    )

    # ==================== 3. EKF 姿态融合 ====================
    ekf_node = Node(
        package='robot_localization', executable='ekf_node',
        name='ekf_filter_node', output='screen',
        parameters=[PathJoinSubstitution([FindPackageShare('fire_bot'), 'config', 'ekf.yaml'])],
        remappings=[('/odometry/filtered', '/odom')],
    )

    # ==================== 4. SLAM Toolbox 建图 ====================
    slam_toolbox_node = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', output='screen',
        parameters=[PathJoinSubstitution([FindPackageShare('fire_bot'), 'config', 'slam_toolbox.yaml'])],
        remappings=[('/scan', '/scan')],
    )

    # ==================== 5. Nav2 导航 ====================
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])
        ]),
        launch_arguments={
            'params_file': PathJoinSubstitution([FindPackageShare('fire_bot'), 'config', 'nav2_params.yaml']),
        }.items()
    )

    # ==================== 6. 相机 (USB相机) ====================
    camera_node = Node(
        package='v4l2_camera', executable='v4l2_camera_node',
        name='camera',
        parameters=[{
            'video_device': '/dev/video0',
            'image_size': [640, 480],
            'camera_frame_id': 'camera_link',
            'pixel_format': 'yuyv',
        }],
        remappings=[
            ('/image_raw', '/camera/image_raw'),
            ('/camera_info', '/camera/camera_info'),
        ],
        condition=IfCondition(enable_camera),
    )

    # ==================== 7. YOLOv8 火焰检测 (Python/ultralytics 版本) ====================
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

    # ==================== 8. 灭火车状态机控制器 ====================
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

    # ==================== 9. RViz 可视化 ====================
    rviz_node = Node(
        package='rviz2', executable='rviz2',
        name='rviz2',
        arguments=['-d', PathJoinSubstitution([FindPackageShare('fire_bot'), 'rviz', 'fire_bot.rviz'])],
        output='screen',
    )

    return LaunchDescription([
        # 参数声明
        DeclareLaunchArgument('enable_camera', default_value='true'),
        DeclareLaunchArgument('use_rplidar', default_value='true'),

        LogInfo(msg='========================================'),
        LogInfo(msg='灭火系统启动 - SLAMToolbox + Nav2 + YOLOv8(Python)'),
        LogInfo(msg='========================================'),

        # TF
        static_tf_laser,
        static_tf_camera,

        # 硬件
        rplidar_launch,
        uart_node,

        # 定位与建图
        ekf_node,
        slam_toolbox_node,

        # 导航
        nav2_launch,

        # 视觉检测
        camera_node,
        yolo_detector,

        # 状态机控制
        fire_bot_controller_node,

        # 可视化
        rviz_node,
    ])
