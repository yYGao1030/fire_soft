# YOLOv8 火焰检测 + Ego-Planner 导航系统

## 系统架构

```
┌─────────────────────────────────────────────────────────────┐
│                      传感器层                                │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐      │
│  │  思岚C1雷达   │  │  USB相机     │  │   STM32      │      │
│  │  (/scan)     │  │ (/camera)    │  │  (/odom)     │      │
│  └──────┬───────┘  └──────┬───────┘  └──────┬───────┘      │
└─────────┼────────────────┼────────────────┼────────────────┘
          │                │                │
          ▼                ▼                ▼
┌─────────────────────────────────────────────────────────────┐
│                    检测与规划层                              │
│  ┌─────────────────────────────────────────────────────┐   │
│  │  yolo_fire_detector_node (C++)                     │   │
│  │  ├── 订阅 /camera/image_raw                        │   │
│  │  ├── YOLOv8 ONNX 推理                              │   │
│  │  └── 发布 /detected_obstacles (火焰位置)           │   │
│  └─────────────────────────────────────────────────────┘   │
│  ┌─────────────────────────────────────────────────────┐   │
│  │  Ego-Planner                                        │   │
│  │  ├── 订阅 /scan (雷达障碍物)                        │   │
│  │  ├── 订阅 /detected_obstacles (火焰)                │   │
│  │  ├── 订阅 /odom (机器人位姿)                        │   │
│  │  ├── 轨迹规划与避障                                 │   │
│  │  └── 发布 /cmd_vel (速度控制)                       │   │
│  └─────────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────────┘
```

## 快速开始

### 1. 导出 YOLOv8 模型

在你的训练环境中（有 ultralytics 的环境）：

```bash
cd /home/gyy/car_ws/src/fire_bot/scripts
python3 export_yolo_onnx.py --weights /path/to/your/best.pt --output fire_detection.onnx
```

### 2. 复制模型到小车

```bash
# 在主机上
scp /path/to/fire_detection.onnx gyy@小车IP:/home/gyy/car_ws/src/fire_bot/models/
```

### 3. 编译

```bash
ssh gyy@小车IP
cd /home/gyy/car_ws
colcon build --packages-select fire_bot ego_planner
source install/setup.bash
```

### 4. 启动系统

```bash
# 启动完整系统
ros2 launch fire_bot firefighting_system.launch.py

# 或者单独启动各个组件

# 终端1: 雷达
ros2 launch rplidar_ros rplidar_c1_launch.py

# 终端2: 相机
ros2 run v4l2_camera v4l2_camera_node

# 终端3: 火焰检测
ros2 run fire_bot yolo_fire_detector_node --ros-args \
    -p model_path:=/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx \
    -p conf_threshold:=0.5

# 终端4: Ego-Planner
ros2 launch ego_planner ego_planner.launch.py

# 终端5: RViz2
rviz2
```

### 5. 操作步骤

1. **设置起点**：RViz2 中使用 "2D Pose Estimate" 点击机器人当前位置
2. **设置目标**：使用 "2D Nav Goal" 点击火源方向（大致位置）
3. **触发规划**：
   ```bash
   ros2 topic pub /trigger_plan std_msgs/Bool "{data: true}"
   ```
4. **自动执行**：
   - Ego-Planner 会自动规划路径
   - 检测到火焰时，自动添加为障碍物并重新规划
   - 发布 `/cmd_vel` 控制小车移动

## 参数配置

### YOLO 检测参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `model_path` | - | ONNX 模型路径 |
| `conf_threshold` | 0.5 | 置信度阈值 |
| `nms_threshold` | 0.4 | NMS 阈值 |
| `input_width` | 640 | 模型输入宽度 |
| `input_height` | 640 | 模型输入高度 |
| `fire_class_id` | 0 | 火焰类别 ID |
| `use_cuda` | false | 是否使用 CUDA |

### Ego-Planner 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `max_vel` | 0.5 | 最大线速度 (m/s) |
| `max_acc` | 1.0 | 最大加速度 (m/s²) |
| `robot_radius` | 0.3 | 机器人半径 (m) |
| `lookahead_distance` | 0.5 | 前视距离 (m) |
| `enable_tracking` | true | 启用轨迹跟踪 |

## 话题列表

### 订阅

| 话题 | 类型 | 说明 |
|------|------|------|
| `/camera/image_raw` | sensor_msgs/Image | 相机图像 |
| `/camera/camera_info` | sensor_msgs/CameraInfo | 相机内参 |
| `/scan` | sensor_msgs/LaserScan | 激光雷达数据 |
| `/odom` | nav_msgs/Odometry | 里程计数据 |
| `/goal_pose` | geometry_msgs/PoseStamped | 目标点 |
| `/clicked_point` | geometry_msgs/PointStamped | RViz 点击点 |
| `/trigger_plan` | std_msgs/Bool | 触发规划 |

### 发布

| 话题 | 类型 | 说明 |
|------|------|------|
| `/detected_obstacles` | sensor_msgs/PointCloud2 | 检测到的火焰位置 |
| `/fire_detection/visualization` | sensor_msgs/Image | 检测结果可视化 |
| `/cmd_vel` | geometry_msgs/Twist | 速度控制指令 |
| `/visual_global_path` | nav_msgs/Path | 全局路径可视化 |
| `/visual_local_trajectory` | nav_msgs/Path | 局部轨迹可视化 |
| `/visual_obstacles` | sensor_msgs/PointCloud2 | 障碍物可视化 |

## 故障排除

### 模型加载失败

```bash
# 检查模型文件是否存在
ls -la /home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx

# 检查 OpenCV 版本（需要 4.5+）
python3 -c "import cv2; print(cv2.__version__)"
```

### 相机无法打开

```bash
# 检查相机设备
ls /dev/video*

# 测试相机
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:="/dev/video0"
```

### 雷达无数据

```bash
# 检查串口
ls /dev/ttyUSB*
sudo chmod 666 /dev/ttyUSB0

# 测试雷达
ros2 launch rplidar_ros rplidar_c1_launch.py
ros2 topic echo /scan
```

## 性能优化

### 使用 CUDA 加速（如果有 NVIDIA 显卡）

```bash
ros2 run fire_bot yolo_fire_detector_node --ros-args -p use_cuda:=true
```

### 降低输入分辨率（提高 FPS）

```bash
ros2 run fire_bot yolo_fire_detector_node --ros-args \
    -p input_width:=320 \
    -p input_height:=320
```

### 调整检测频率

在 `yolo_fire_detector_node.cpp` 中修改图像订阅的 QoS 或添加节流逻辑。

## 训练自己的模型

1. 准备数据集（火焰图像 + 标注）
2. 使用 YOLOv8 训练：
   ```bash
   yolo detect train data=fire.yaml model=yolov8n.pt epochs=100 imgsz=640
   ```
3. 导出 ONNX：
   ```bash
   yolo export model=best.pt format=onnx imgsz=640
   ```

## 许可证

MIT License
