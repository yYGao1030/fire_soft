"""
自主无人消防灭火系统 - 完整启动文件
整合：思岚C1雷达、YOLOv8火焰检测、状态机控制、灭火执行
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 参数声明
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    enable_camera = LaunchConfiguration('enable_camera', default='true')
    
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
    
    # 2. 启动静态 TF
    static_tf_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_laser',
        arguments=['0', '0', '0.15', '0', '0', '0', 'base_link', 'laser'],
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    # 3. 启动小车基础节点（STM32通信 + 灭火控制）
    uart_node = Node(
        package='fire_bot',
        executable='uart_node',
        name='uart_node',
        parameters=[{
            'serial_port': '/dev/ttyUSB1',
            'baudrate': 115200,
        }]
    )
    
    # 4. 启动EKF融合
    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('fire_bot'),
                'launch',
                'ekf.launch.py'
            ])
        ])
    )
    
    # 5. 启动SLAM建图
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('fire_bot'),
                'launch',
                'slam_toolbox.launch.py'
            ])
        ])
    )
    
    # 6. 启动Ego-Planner导航
    ego_planner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ego_planner'),
                'launch',
                'ego_planner.launch.py'
            ])
        ])
    )
    
    # 7. 启动相机（条件启动）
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
        condition=None
    )
    
    # 8. 启动YOLOv8火焰检测
    yolo_detector_node = Node(
        package='fire_bot',
        executable='yolo_fire_detector_node',
        name='yolo_fire_detector',
        parameters=[{
            'model_path': '/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx',
            'conf_threshold': 0.5,
            'nms_threshold': 0.4,
            'input_width': 640,
            'input_height': 640,
            'fire_class_id': 0,
            'camera_topic': '/camera/image_raw',
            'camera_info_topic': '/camera/camera_info',
            'use_cuda': False,
        }]
    )
    
    # 9. 启动灭火车状态机控制器（核心）
    fire_bot_controller_node = Node(
        package='fire_bot',
        executable='fire_bot_controller_node',
        name='fire_bot_controller',
        parameters=[{
            'goal_tolerance': 0.1,
            'linear_speed': 0.3,
            'angular_speed': 0.5,
            'approach_distance': 1.5,      # 接近距离1.5米
            'extinguish_distance': 0.8,     # 灭火距离0.8米
            'search_timeout': 30.0,         # 搜索超时30秒
            'max_fire_lost_count': 10,      # 火焰丢失最大计数
            'camera_frame': 'camera_link',
            'map_frame': 'map',
        }]
    )
    
    return LaunchDescription([
        # 参数声明
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),
        DeclareLaunchArgument(
            'enable_camera',
            default_value='true',
            description='Enable camera and fire detection'
        ),
        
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
        yolo_detector_node,
        
        # 状态机控制（核心）
        fire_bot_controller_node,
    ])
