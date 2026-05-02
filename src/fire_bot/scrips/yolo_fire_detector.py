#!/usr/bin/env python3
"""
YOLOv8 火焰检测节点 (Python版，使用 ultralytics API)
运行在 yolov8_fire conda 环境中
订阅: /camera/color/image_raw (奥比中光彩色图)
发布: /fire_detection/fire_position, /fire_detection/distance, /fire_detection/has_target
       /fire_detection/visualization (可选)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float32, Bool
import cv2
import numpy as np
import threading
import os
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from ultralytics import YOLO


class YoloFireDetector(Node):
    def __init__(self):
        super().__init__('yolo_fire_detector')

        # 声明参数（自动查找模型路径：先试安装路径，再试源码路径）
        default_model = self._find_model_path()
        self.declare_parameter('model_path', default_model)
        self.declare_parameter('conf_threshold', 0.25)
        self.declare_parameter('camera_topic', '/camera/color/image_raw')
        self.declare_parameter('publish_visualization', True)
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('use_depth', True)  # 奥比中光有深度，直接用！

        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        self.conf_threshold = self.get_parameter('conf_threshold').get_parameter_value().double_value
        camera_topic = self.get_parameter('camera_topic').get_parameter_value().string_value
        self.publish_vis = self.get_parameter('publish_visualization').get_parameter_value().bool_value
        depth_topic = self.get_parameter('depth_topic').get_parameter_value().string_value
        self.use_depth = self.get_parameter('use_depth').get_parameter_value().bool_value

        # 加载 YOLOv8 模型 (ultralytics API，支持 .pt 和 .onnx)
        self.get_logger().info(f'加载模型: {model_path}')
        try:
            self.model = YOLO(model_path)
            self.get_logger().info('✅ YOLOv8 模型加载成功')
        except Exception as e:
            self.get_logger().error(f'❌ 模型加载失败: {e}')
            raise

        self.bridge = CvBridge()
        self.latest_depth = None
        self.depth_lock = threading.Lock()

        # 订阅彩色图像
        self.image_sub = self.create_subscription(
            Image, camera_topic, self.image_callback, 10
        )

        # 订阅深度图像（奥比中光 Pro 提供）
        if self.use_depth:
            self.depth_sub = self.create_subscription(
                Image, depth_topic, self.depth_callback, 10
            )

        # 发布检测结果
        self.fire_position_pub = self.create_publisher(
            PointStamped, '/fire_detection/fire_position', 10
        )
        self.distance_pub = self.create_publisher(
            Float32, '/fire_detection/distance', 10
        )
        self.has_target_pub = self.create_publisher(
            Bool, '/fire_detection/has_target', 10
        )
        self.visualization_pub = self.create_publisher(
            Image, '/fire_detection/visualization', 10
        )

        self.get_logger().info('📷 YOLOv8 火焰检测节点已启动 (ultralytics)')
        self.get_logger().info(f'   订阅彩色图: {camera_topic}')
        if self.use_depth:
            self.get_logger().info(f'   订阅深度图: {depth_topic}')
            self.get_logger().info('   ✅ 使用真实深度测距（奥比中光）')

    def _find_model_path(self):
        """自动查找模型文件：优先使用安装路径，再试源码路径"""
        # 方法1：通过 ament index 查找安装路径（colcon install 后）
        try:
            share_dir = get_package_share_directory('fire_bot')
            install_path = os.path.join(share_dir, 'models', 'best.pt')
            if os.path.exists(install_path):
                return install_path
        except Exception:
            pass
        # 方法2：源码路径
        for candidate in [
            '/home/gyy/car_ws/src/fire_bot/models/best.pt',
            '/home/gyy/car_ws/src/fire_bot/models/best.torchscript',
        ]:
            if os.path.exists(candidate):
                return candidate
        # 默认返回（会在加载时报错并提示）
        return '/home/gyy/car_ws/src/fire_bot/models/best.pt'

    def depth_callback(self, msg):
        """缓存最新的深度图像"""
        try:
            depth_cv = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            with self.depth_lock:
                self.latest_depth = depth_cv
        except Exception as e:
            self.get_logger().debug(f'深度图转换失败: {e}')

    def image_callback(self, msg):
        """彩色图像回调，执行 YOLOv8 推理"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'图像转换失败: {e}')
            return

        # YOLOv8 推理
        results = self.model.predict(
            source=cv_image,
            conf=self.conf_threshold,
            verbose=False,
            device='cpu'  # 如果有 GPU 可以改 'cuda:0'
        )

        has_target = False
        fire_x, fire_y = 0.0, 0.0
        distance = 5.0  # 默认距离

        if results and len(results) > 0:
            boxes = results[0].boxes
            if len(boxes) > 0:
                # 取置信度最高的检测框
                best_idx = boxes.conf.argmax().item()
                box = boxes[best_idx]
                conf = box.conf.item()

                # 获取边界框坐标 (xyxy格式)
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                cx = int((x1 + x2) / 2.0)
                cy = int((y1 + y2) / 2.0)

                # 使用深度图像获取真实距离
                if self.use_depth:
                    distance = self.get_depth_at(cx, cy)
                    if distance <= 0:
                        distance = 5.0  # 深度无效时用默认值

                has_target = True
                fire_x = float(cx)
                fire_y = float(cy)

                # 绘制检测结果
                if self.publish_vis:
                    cv2.rectangle(cv_image, (int(x1), int(y1)), (int(x2), int(y2)),
                                  (0, 0, 255), 2)
                    cv2.circle(cv_image, (cx, cy), 5, (0, 255, 0), -1)
                    label = f'Fire {conf:.2f} {distance:.2f}m'
                    cv2.putText(cv_image, label, (int(x1), int(y1) - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

                self.get_logger().debug(
                    f'检测到火焰: 中心({cx},{cy}) 距离:{distance:.2f}m 置信度:{conf:.2f}'
                )

        # 发布结果
        if has_target:
            pos_msg = PointStamped()
            pos_msg.header = msg.header
            pos_msg.point.x = fire_x
            pos_msg.point.y = fire_y
            pos_msg.point.z = 0.0
            self.fire_position_pub.publish(pos_msg)

            dist_msg = Float32()
            dist_msg.data = distance
            self.distance_pub.publish(dist_msg)

        status_msg = Bool()
        status_msg.data = has_target
        self.has_target_pub.publish(status_msg)

        # 发布可视化
        if self.publish_vis:
            vis_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')
            vis_msg.header = msg.header
            self.visualization_pub.publish(vis_msg)

    def get_depth_at(self, x, y):
        """获取图像坐标 (x,y) 处的深度值（米）"""
        with self.depth_lock:
            if self.latest_depth is None:
                return -1.0

            h, w = self.latest_depth.shape[:2]
            x = int(np.clip(x, 0, w - 1))
            y = int(np.clip(y, 0, h - 1))

            # 取周围小区域的深度中值，更鲁棒
            x1 = max(0, x - 2)
            x2 = min(w, x + 3)
            y1 = max(0, y - 2)
            y2 = min(h, y + 3)

            region = self.latest_depth[y1:y2, x1:x2]
            valid_depths = region[region > 0]

            if len(valid_depths) > 0:
                depth = float(np.median(valid_depths))
                # 奥比中光深度单位通常是毫米，需要转米
                if depth > 100:
                    depth = depth / 1000.0
                return depth
            return -1.0


def main(args=None):
    rclpy.init(args=args)
    node = YoloFireDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
