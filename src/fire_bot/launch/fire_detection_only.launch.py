"""
火焰检测单独测试启动文件
仅启动奥比中光Astra Pro相机和YOLOv8火焰检测节点
用于测试火焰检测功能
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import XMLLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 参数
    model_path = LaunchConfiguration('model_path', 
                                     default='/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx')
    camera_name = LaunchConfiguration('camera_name', default='camera')
    
    # 1. 启动奥比中光Astra Pro相机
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
            ('publish_tf', 'true'),
        ]
    )
    
    # 2. 启动YOLOv8火焰检测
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
            'fire_class_id': 0,
            'camera_topic': '/camera/color/image_raw',
            'depth_topic': '/camera/depth/image_raw',
            'camera_info_topic': '/camera/color/camera_info',
            'use_depth': True,
            'fire_real_width': 0.3,
            'camera_frame': 'camera_color_optical_frame',
            'use_cuda': False,
            'publish_visualization': True,
        }],
        output='screen'
    )
    
    # 3. RViz可视化
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('fire_bot'),
            'rviz',
            'fire_detection.rviz'
        ])],
        output='screen'
    )
    
    return LaunchDescription([
        DeclareLaunchArgument('model_path', 
                             default_value='/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx'),
        DeclareLaunchArgument('camera_name', default_value='camera'),
        
        astra_pro_launch,
        fire_detector_node,
        # rviz_node,  # 取消注释以启动RViz
    ])
