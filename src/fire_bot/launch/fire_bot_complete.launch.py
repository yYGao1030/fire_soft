"""
灭火车完整系统启动文件
整合：奥比中光Pro相机 + YOLOv8火焰检测 + 状态机控制 + Ego-Planner导航
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource, XMLLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 参数声明
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    model_path = LaunchConfiguration('model_path', default='/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx')
    camera_name = LaunchConfiguration('camera_name', default='camera')
    
    # 1. 启动奥比中光Pro相机
    astra_pro_launch = IncludeLaunchDescription(
        XMLLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('astra_camera'),
                'launch',
                'astra_pro.launch.xml'
            ])
        ]),
        launch_arguments=[
            ('camera_name', camera_name),
            ('color_width', '640'),
            ('color_height', '480'),
            ('color_fps', '30'),
            ('depth_width', '640'),
            ('depth_height', '480'),
            ('depth_fps', '30'),
            ('enable_color', 'true'),
            ('enable_depth', 'true'),
            ('enable_point_cloud', 'true'),
            ('use_uvc_camera', 'true'),
            ('uvc_camera_format', 'mjpeg'),
            ('publish_tf', 'true'),
        ]
    )
    
    # 2. 启动YOLOv8火焰检测 (C++ 版本) - 订阅奥比中光Pro彩色图像
    fire_detector_node = Node(
        package='fire_bot',
        executable='yolo_fire_detector_node',
        name='yolo_fire_detector',
        parameters=[{
            'model_path': model_path,
            'conf_threshold': 0.5,
            'nms_threshold': 0.4,
            'input_width': 640,
            'input_height': 640,
            'fire_class_id': 0,  # 0为火焰类别
            'camera_topic': '/camera/color/image_raw',  # 奥比中光Pro彩色图像话题
            'depth_topic': '/camera/depth/image_raw',   # 深度图像话题
            'camera_info_topic': '/camera/color/camera_info',
            'use_cuda': False,
            'use_depth': True,  # 使用深度相机测距
            'fire_real_width': 0.3,  # 火焰实际宽度（米）
            'publish_visualization': True,
            'camera_frame': 'camera_color_optical_frame',
        }],
        output='screen'
    )
    
    # 3. 启动灭火车状态机控制器
    fire_bot_controller_node = Node(
        package='fire_bot',
        executable='fire_bot_controller_node',
        name='fire_bot_controller',
        parameters=[{
            'goal_tolerance': 0.1,
            'linear_speed': 0.3,
            'angular_speed': 0.5,
            'camera_frame': 'camera_color_optical_frame',  # 奥比中光Pro彩色相机坐标系
            'depth_frame': 'camera_depth_optical_frame',   # 深度相机坐标系
            'map_frame': 'map',
            'approach_distance': 1.5,  # 接近距离
            'extinguish_distance': 0.8,  # 灭火距离
            'search_timeout': 30.0,  # 搜索超时
            'max_fire_lost_count': 10,  # 最大丢失计数
        }],
        output='screen'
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
        launch_arguments=[
            ('point_cloud_topic', '/camera/depth_registered/points'),  # 使用奥比中光Pro点云
        ]
    )
    
    return LaunchDescription([
        # 参数
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('model_path', default_value='/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx'),
        DeclareLaunchArgument('camera_name', default_value='camera'),
        
        # 奥比中光Pro相机
        astra_pro_launch,
        
        # 火焰检测
        fire_detector_node,
        
        # 状态机控制器
        fire_bot_controller_node,
        
        # 导航规划
        ego_planner_launch,
    ])
