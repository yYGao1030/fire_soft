"""
灭火车系统启动文件 - 奥比中光Astra Pro相机版本
整合：Astra Pro深度相机 + YOLOv8火焰检测 + Ego-Planner导航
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
    
    # ========================================
    # 1. 启动奥比中光Astra Pro相机
    # ========================================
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
            # 彩色图像配置
            ('color_width', '640'),
            ('color_height', '480'),
            ('color_fps', '30'),
            ('enable_color', 'true'),
            # 深度图像配置
            ('depth_width', '640'),
            ('depth_height', '480'),
            ('depth_fps', '30'),
            ('enable_depth', 'true'),
            # 点云配置
            ('enable_point_cloud', 'true'),
            ('enable_colored_point_cloud', 'false'),
            # UVC相机配置
            ('use_uvc_camera', 'true'),
            ('uvc_camera_format', 'mjpeg'),
            ('uvc_vendor_id', '0x2bc5'),
            ('uvc_product_id', '0x0501'),
            # TF发布
            ('publish_tf', 'true'),
            ('tf_publish_rate', '10.0'),
        ]
    )
    
    # ========================================
    # 2. 启动YOLOv8火焰检测 (C++ 版本)
    # ========================================
    # 注意：使用奥比中光Pro的彩色图像和深度图像
    fire_detector_node = Node(
        package='fire_bot',
        executable='yolo_fire_detector_node',
        name='yolo_fire_detector',
        parameters=[{
            # 模型配置
            'model_path': model_path,
            'conf_threshold': 0.5,
            'nms_threshold': 0.4,
            'input_width': 640,
            'input_height': 640,
            'fire_class_id': 0,  # 0为火焰类别
            
            # 奥比中光Pro相机话题
            'camera_topic': '/camera/color/image_raw',
            'depth_topic': '/camera/depth/image_raw',
            'camera_info_topic': '/camera/color/camera_info',
            
            # 深度相机配置
            'use_depth': True,  # 启用深度相机测距
            'fire_real_width': 0.3,  # 火焰实际宽度（米）
            
            # 坐标系配置
            'camera_frame': 'camera_color_optical_frame',
            
            # 其他配置
            'use_cuda': False,
            'publish_visualization': True,
        }],
        output='screen',
        remappings=[
            ('/camera/color/image_raw', '/camera/color/image_raw'),
            ('/camera/depth/image_raw', '/camera/depth/image_raw'),
        ]
    )
    
    # ========================================
    # 3. 启动灭火车状态机控制器
    # ========================================
    fire_bot_controller_node = Node(
        package='fire_bot',
        executable='fire_bot_controller_node',
        name='fire_bot_controller',
        parameters=[{
            # 导航参数
            'goal_tolerance': 0.1,
            'linear_speed': 0.3,
            'angular_speed': 0.5,
            
            # 奥比中光Pro坐标系
            'camera_frame': 'camera_color_optical_frame',
            'depth_frame': 'camera_depth_optical_frame',
            'map_frame': 'map',
            
            # 灭火参数
            'approach_distance': 1.5,  # 接近距离（米）
            'extinguish_distance': 0.8,  # 灭火距离（米）
            'search_timeout': 30.0,  # 搜索超时（秒）
            'max_fire_lost_count': 10,  # 最大丢失计数
        }],
        output='screen'
    )
    
    # ========================================
    # 4. 启动Ego-Planner导航
    # ========================================
    # 使用奥比中光Pro的点云数据作为障碍物输入
    ego_planner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ego_planner'),
                'launch',
                'ego_planner.launch.py'
            ])
        ]),
        launch_arguments=[
            ('point_cloud_topic', '/camera/depth_registered/points'),  # 奥比中光Pro点云
            ('use_sim_time', use_sim_time),
        ]
    )
    
    # ========================================
    # 5. 静态TF变换（如果需要）
    # ========================================
    # 相机安装位置（相对于底盘）
    # 根据实际安装位置调整
    camera_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_base_tf',
        arguments=[
            '0.15',   # x: 相机在底盘前方15cm
            '0.0',    # y: 居中
            '0.3',    # z: 离地30cm
            '0',      # roll
            '0',      # pitch
            '0',      # yaw
            'base_link',
            'camera_link'
        ]
    )
    
    return LaunchDescription([
        # 参数声明
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('model_path', 
                             default_value='/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx'),
        DeclareLaunchArgument('camera_name', default_value='camera'),
        
        # 1. 奥比中光Pro相机
        astra_pro_launch,
        
        # 2. TF变换
        camera_tf_node,
        
        # 3. 火焰检测
        fire_detector_node,
        
        # 4. 状态机控制器
        fire_bot_controller_node,
        
        # 5. 导航规划
        ego_planner_launch,
    ])
