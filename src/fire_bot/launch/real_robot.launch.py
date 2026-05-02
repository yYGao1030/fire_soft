"""
灭火车实车启动文件
架构：SLAMToolbox(建图) + Ego-Planner(规划) + YOLOv8(检测) + 状态机(控制)
相机：奥比中光 Astra Pro (RGB-D 深度相机)
视觉环境：conda yolov8_fire
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

import os

def generate_static_tf(x, y, z, roll, pitch, yaw, parent, child):
    """生成静态 TF 发布者（使用 ExecuteProcess 确保可靠性）"""
    return ExecuteProcess(
        cmd=['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
             str(x), str(y), str(z),
             str(roll), str(pitch), str(yaw),
             parent, child],
        name=f'static_tf_{child}',
        output='screen',
    )


def _find_script_path(script_name='yolo_fire_detector.py'):
    """动态查找 Python 脚本路径（安装路径优先，后备源码路径）"""
    # 遍历所有可能的前缀路径环境变量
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
    # 后备：源码路径
    return f'/home/gyy/car_ws/src/fire_bot/scrips/{script_name}'


def generate_launch_description():
    enable_camera = LaunchConfiguration('enable_camera', default='true')

    # 动态查找检测脚本路径
    script_path = _find_script_path()

    # ========== 1. TF 变换 ==========
    # base_footprint: base_link 在地面的投影 (z=0)
    static_tf_footprint = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_footprint',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_footprint'],
    )

    static_tf_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_laser',
        arguments=['0', '0', '0.15', '0', '0', '0', 'base_link', 'laser'],
    )

    static_tf_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_camera',
        arguments=['0.1', '0', '0.1', '0', '0', '0', 'base_link', 'camera_link'],
    )

    static_tf_camera_color = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_camera_color',
        arguments=['0', '0', '0', '0', '0', '0', 'camera_link', 'camera_color_optical_frame'],
        condition=IfCondition(enable_camera),
    )

    static_tf_camera_depth = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_camera_depth',
        arguments=['0', '0', '0', '0', '0', '0', 'camera_link', 'camera_depth_optical_frame'],
        condition=IfCondition(enable_camera),
    )

    # ========== 2. 硬件驱动 ==========
    # 思岚C1雷达
    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('rplidar_ros'),
                'launch',
                'rplidar_c1_launch.py'
            ])
        ]),
        launch_arguments={
            'serial_port': '/dev/ttyUSB0',
            'serial_baudrate': '460800',
            'frame_id': 'laser',
        }.items(),
    )

    # STM32 串口通信 (底盘+IMU+灭火控制)
    # 注意: 端口不能与雷达冲突 (/dev/ttyUSB0 通常留给雷达)
    uart_node = Node(
        package='fire_bot',
        executable='uart_node',
        name='uart_node',
        output='screen',
        parameters=[{'port': '/dev/ttyUSB1', 'baudrate': 115200}],
    )

    # ========== 3. EKF 姿态融合 ==========
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[PathJoinSubstitution([
            FindPackageShare('fire_bot'), 'config', 'ekf.yaml'
        ])],
        remappings=[('/odometry/filtered', '/odom')],
    )

    # ========== 4. SLAM Toolbox 建图 ==========
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[PathJoinSubstitution([
            FindPackageShare('fire_bot'), 'config', 'slam_toolbox.yaml'
        ])],
        remappings=[('/scan', '/scan')],
    )

    # ========== 5. Ego-Planner 导航规划 ==========
    ego_planner_node = Node(
        package='ego_planner',
        executable='motion_plan',
        name='ego_planner',
        output='screen',
        parameters=[PathJoinSubstitution([
            FindPackageShare('ego_planner'), 'param', 'ego_planner.yaml'
        ])],
    )

    # ========== 6. 奥比中光 Astra Pro 深度相机 ==========
    # 注意：简化参数配置，避免参数声明冲突
    astra_camera_node = Node(
        package='astra_camera',
        executable='astra_camera_node',
        name='camera',
        output='screen',
        parameters=[{
            'camera_name': 'camera',
            'color_width': 640,
            'color_height': 480,
            'color_fps': 30,
            'depth_width': 640,
            'depth_height': 480,
            'depth_fps': 30,
            'enable_color': True,
            'enable_depth': True,
            'enable_point_cloud': False,  # 禁用点云，减少参数冲突
            'publish_tf': False,  # 禁用相机TF发布，使用静态变换
        }],
        condition=IfCondition(enable_camera),
    )

    # ========== 7. YOLOv8 火焰检测 (在 yolov8_fire conda 环境中运行) ==========
    yolo_detector = ExecuteProcess(
        cmd=[
            'bash', '-c',
            f'source /opt/ros/humble/setup.bash && '
            'source ~/miniforge3/etc/profile.d/conda.sh && '
            'conda activate yolov8_fire && '
            f'python3 -u {script_path}'
        ],
        output='screen',
        condition=IfCondition(enable_camera),
    )

    # ========== 8. 灭火车状态机控制器 ==========
    fire_bot_controller = Node(
        package='fire_bot',
        executable='fire_bot_controller_node',
        name='fire_bot_controller',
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
        output='screen',
    )

    # ========== 9. RViz 可视化 ==========
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
    )

    return LaunchDescription([
        # 参数声明
        DeclareLaunchArgument('enable_camera', default_value='true'),

        LogInfo(msg='========================================'),
        LogInfo(msg='灭火车实车系统启动'),
        LogInfo(msg='SLAMToolbox + Ego-Planner + YOLOv8 + 状态机'),
        LogInfo(msg='相机: 奥比中光 Astra Pro (RGB-D)'),
        LogInfo(msg='视觉环境: yolov8_fire (conda)'),
        LogInfo(msg='========================================'),

        # TF
        static_tf_footprint,  # base_footprint (必需，EKF/SLAM 依赖此帧)
        static_tf_laser,
        static_tf_camera,
        static_tf_camera_color,
        static_tf_camera_depth,

        # 硬件
        rplidar_launch,
        uart_node,

        # 定位与建图
        ekf_node,
        slam_toolbox_node,

        # 导航规划
        ego_planner_node,

        # 视觉检测（奥比中光 + YOLO）
        astra_camera_node,
        yolo_detector,

        # 状态机控制
        fire_bot_controller,

        # 可视化
        rviz_node,
    ])
