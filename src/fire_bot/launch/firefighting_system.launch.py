"""
消防灭火完整系统启动文件
整合：思岚C1雷达、YOLOv8火焰检测、Ego-Planner导航
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 参数声明
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    # 1. 启动思岚C1雷达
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
            'inverted': 'false',
            'angle_compensate': 'true',
        }.items()
    )
    
    # 2. 启动静态 TF（雷达到base_link）
    static_tf_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_laser',
        arguments=['0', '0', '0.15', '0', '0', '0', 'base_link', 'laser'],
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    # 3. 启动相机（USB相机示例）
    camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='camera',
        parameters=[{
            'video_device': '/dev/video0',
            'image_size': [640, 480],
            'camera_frame_id': 'camera_link',
        }],
        remappings=[
            ('/image_raw', '/camera/image_raw'),
        ],
        condition=None  # 如果没有相机，可以注释掉
    )
    
    # 4. 启动YOLOv8火焰检测 (C++ 版本)
    fire_detector_node = Node(
        package='fire_bot',
        executable='yolo_fire_detector_node',
        name='yolo_fire_detector_cpp',
        parameters=[{
            'model_path': '/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx',  # 修改为你的模型路径
            'conf_threshold': 0.5,
            'nms_threshold': 0.4,
            'input_width': 640,
            'input_height': 640,
            'fire_class_id': 0,  # 火焰类别的ID
            'camera_topic': '/camera/image_raw',
            'camera_info_topic': '/camera/camera_info',
            'use_cuda': False,  # 如果有NVIDIA显卡，设为True
        }],
        condition=None  # 如果没有相机，可以注释掉
    )
    
    # 5. 启动小车基础节点（STM32通信）
    uart_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('fire_bot'),
                'launch',
                'uart.launch.py'
            ])
        ])
    )
    
    # 6. 启动EKF融合（如果有IMU）
    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('fire_bot'),
                'launch',
                'ekf.launch.py'
            ])
        ]),
        condition=None  # 可选
    )
    
    # 7. 启动SLAM（建图）
    # 使用 slam_toolbox 或 GMapping
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('fire_bot'),
                'launch',
                'slam_toolbox.launch.py'
            ])
        ])
    )
    
    # 8. 启动Ego-Planner导航
    ego_planner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ego_planner'),
                'launch',
                'ego_planner.launch.py'
            ])
        ])
    )
    
    # 9. 启动RViz2（带配置文件）
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('fire_bot'),
            'config',
            'firefighting.rviz'
        ])],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=None  # 可选
    )
    
    return LaunchDescription([
        # 参数
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),
        
        # TF
        static_tf_laser,
        
        # 传感器
        rplidar_launch,
        # camera_node,  # 如果有相机，取消注释
        
        # 检测
        # fire_detector_node,  # 如果有相机和YOLO，取消注释
        
        # 小车控制
        uart_launch,
        
        # 定位与建图
        # ekf_launch,  # 可选
        slam_launch,
        
        # 导航规划
        ego_planner_launch,
        
        # 可视化
        # rviz_node,  # 可选
    ])
