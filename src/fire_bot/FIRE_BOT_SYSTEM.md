# 无人灭火车系统架构

## 系统概述

本系统是一个基于**奥比中光Astra Pro深度相机**、YOLOv8火焰检测和Ego-Planner导航的自主灭火机器人系统。

## 硬件配置

### 深度相机: 奥比中光 Astra Pro
- **彩色图像**: 640x480 @ 30fps
- **深度图像**: 640x480 @ 30fps
- **点云数据**: 已配准的彩色点云
- **ROS驱动**: `astra_camera` 包
- **坐标系**: 
  - 彩色: `camera_color_optical_frame`
  - 深度: `camera_depth_optical_frame`

## 核心组件

### 1. YOLOv8火焰检测节点 (`yolo_fire_detector_node`)

**功能：**
- 使用ONNX模型进行实时火焰检测
- 类别0为火焰
- 输出火焰的图像位置和3D世界坐标
- 计算火焰距离（基于相机内参和火焰实际宽度）

**输入：**
- `/camera/color/image_raw` - 奥比中光Pro彩色图像
- `/camera/depth/image_raw` - 奥比中光Pro深度图像
- `/camera/color/camera_info` - 彩色相机内参

**输出：**
- `/detected_obstacles` (PointCloud2) - 火焰位置（供Ego-Planner使用）
- `/fire_target_position` (PointStamped) - 最近火焰目标位置
- `/fire_distance` (Float32) - 火焰距离
- `/fire_detection/visualization` (Image) - 检测结果可视化
- `/fire_detection/markers` (MarkerArray) - RViz可视化标记

**参数：**
```yaml
model_path: "/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx"
conf_threshold: 0.5          # 置信度阈值
nms_threshold: 0.4           # NMS阈值
input_width: 640             # 模型输入宽度
input_height: 640            # 模型输入高度
fire_class_id: 0             # 火焰类别ID
fire_real_width: 0.3         # 火焰实际宽度（米）
use_depth: true              # 使用深度相机测距
depth_topic: "/camera/depth/image_raw"
camera_frame: "camera_color_optical_frame"
use_cuda: false              # 是否使用CUDA
```

### 2. 灭火车状态机控制器 (`fire_bot_controller_node`)

**功能：**
- 管理灭火车状态转换
- 协调检测、导航、灭火流程
- 与Ego-Planner集成进行路径规划

**状态定义：**
```cpp
enum class FireBotState {
    IDLE = 0,           // 空闲状态
    SEARCHING = 1,      // 搜索火焰
    APPROACHING = 2,    // 接近火焰
    AIMING = 3,         // 瞄准火焰
    EXTINGUISHING = 4,  // 灭火中
    RETURNING = 5,      // 返回起点
    EMERGENCY = 6       // 紧急状态
};
```

**输入：**
- `/odom` - 里程计数据
- `/fire_target_position` - 火焰目标位置
- `/fire_distance` - 火焰距离
- `/detected_obstacles` - 检测到的障碍物
- `/fire_bot/trigger` - 启动/停止触发信号

**输出：**
- `/cmd_vel` - 速度控制指令
- `/goal_pose` - 导航目标点
- `/trigger_plan` - 触发规划信号
- `/fire_bot/state` - 当前状态
- `/fire_bot/extinguish` - 灭火控制信号
- `/fire_bot/visualization` - 状态可视化

**参数：**
```yaml
approach_distance: 1.5       # 接近距离（米）
extinguish_distance: 0.8    # 灭火距离（米）
search_timeout: 30.0         # 搜索超时时间（秒）
max_fire_lost_count: 10      # 最大火焰丢失计数
goal_tolerance: 0.1          # 目标到达容差
linear_speed: 0.3            # 线速度
angular_speed: 0.5           # 角速度
```

### 3. Ego-Planner导航节点

**功能：**
- 接收全局路径和障碍物信息
- 实时轨迹规划与避障
- 发布速度控制指令

**输入：**
- `/scan` - 激光雷达数据
- `/detected_obstacles` - 检测到的火焰/障碍物
- `/odom` - 里程计数据
- `/goal_pose` - 目标点
- `/trigger_plan` - 触发规划

**输出：**
- `/cmd_vel` - 速度控制
- `/visual_global_path` - 全局路径可视化
- `/visual_local_trajectory` - 局部轨迹可视化

## 状态转换流程

```
┌─────┐    触发信号     ┌───────────┐
│ IDLE│ ─────────────> │ SEARCHING │
└─────┘                └─────┬─────┘
    ▲                        │
    │                        │ 检测到火焰
    │                        ▼
    │    火焰丢失/超时    ┌───────────┐
    │ <───────────────── │APPROACHING│
    │                    └─────┬─────┘
    │                        │ 到达灭火距离
    │                        ▼
    │                    ┌───────────┐
    │                    │  AIMING   │
    │                    └─────┬─────┘
    │                        │ 瞄准完成
    │                        ▼
    │                    ┌───────────┐
    │    火焰消失/扑灭   │EXTINGUISHING
    │ <───────────────── └─────┬─────┘
    │                        │
    │                        ▼
    │                    ┌───────────┐
    └─────────────────── │ RETURNING │
        到达起点         └───────────┘
```

## 编译步骤

```bash
cd /home/gyy/car_ws

# 安装依赖
rosdep install --from-paths src --ignore-src -r -y

# 编译
colcon build --packages-select fire_bot ego_planner

#  source环境
source install/setup.bash
```

## 使用方法

### 1. 导出YOLOv8模型为ONNX

```bash
# 在训练环境（有ultralytics）中
yolo export model=best.pt format=onnx imgsz=640

# 复制到小车
cp best.onnx /home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx
```

### 2. 启动完整系统

```bash
# ========================================
# 方式1：启动所有组件（奥比中光Pro版本）
# ========================================
ros2 launch fire_bot fire_bot_astra_pro.launch.py

# ========================================
# 方式2：仅测试火焰检测（奥比中光Pro）
# ========================================
ros2 launch fire_bot fire_detection_only.launch.py

# ========================================
# 方式3：分步启动
# ========================================
# 终端1：奥比中光Pro相机
ros2 launch astra_camera astra_pro.launch.xml

# 终端2：火焰检测（使用深度相机）
ros2 run fire_bot yolo_fire_detector_node --ros-args \
    -p model_path:=/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx \
    -p camera_topic:="/camera/color/image_raw" \
    -p depth_topic:="/camera/depth/image_raw" \
    -p use_depth:=true

# 终端3：状态机控制器
ros2 run fire_bot fire_bot_controller_node --ros-args \
    -p camera_frame:="camera_color_optical_frame"

# 终端4：Ego-Planner（使用点云）
ros2 launch ego_planner ego_planner.launch.py
```

### 3. 操作流程

```bash
# 1. 在RViz中设置起点（2D Pose Estimate）
# 2. 触发开始搜索
ros2 topic pub /fire_bot/trigger std_msgs/Bool "{data: true}"

# 3. 系统会自动：
#    - 旋转搜索火焰
#    - 检测到火焰后接近
#    - 到达灭火距离开始灭火
#    - 火焰消失后返回起点

# 4. 紧急停止
ros2 topic pub /fire_bot/trigger std_msgs/Bool "{data: false}"
```

## 话题列表

### 订阅的话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/camera/image_raw` | sensor_msgs/Image | 相机图像 |
| `/camera/camera_info` | sensor_msgs/CameraInfo | 相机内参 |
| `/scan` | sensor_msgs/LaserScan | 激光雷达数据 |
| `/odom` | nav_msgs/Odometry | 里程计数据 |
| `/fire_bot/trigger` | std_msgs/Bool | 启动/停止触发 |

### 发布的话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/detected_obstacles` | sensor_msgs/PointCloud2 | 火焰位置（障碍物） |
| `/fire_target_position` | geometry_msgs/PointStamped | 火焰目标位置 |
| `/fire_distance` | std_msgs/Float32 | 火焰距离 |
| `/fire_bot/state` | std_msgs/Int32 | 当前状态 |
| `/fire_bot/extinguish` | std_msgs/Bool | 灭火控制 |
| `/cmd_vel` | geometry_msgs/Twist | 速度控制 |

## 坐标系说明

- `camera_link`: 相机坐标系，火焰检测输出的位置基于此坐标系
- `base_link`: 机器人本体坐标系
- `laser`: 激光雷达坐标系
- `odom`: 里程计坐标系
- `map`: 地图坐标系

## 注意事项

1. **模型路径**：确保ONNX模型路径正确
2. **相机标定**：使用前进行相机内参标定以提高距离估计精度
3. **火焰宽度**：根据实际火焰大小调整`fire_real_width`参数
4. **安全距离**：根据实际情况调整`approach_distance`和`extinguish_distance`
5. **TF变换**：确保相机到地图的TF变换正确发布

## 故障排除

### 模型加载失败
```bash
# 检查模型文件是否存在
ls -la /home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx

# 检查OpenCV版本
python3 -c "import cv2; print(cv2.__version__)"
```

### 相机无法打开
```bash
# 检查相机设备
ls /dev/video*

# 测试相机
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:="/dev/video0"
```

### 没有检测到火焰
- 检查置信度阈值是否过高
- 检查模型是否正确导出（类别0应为火焰）
- 检查相机图像是否正常

### 无法规划路径
- 检查雷达数据是否正常
- 检查TF变换是否正确
- 在RViz中检查障碍物显示
