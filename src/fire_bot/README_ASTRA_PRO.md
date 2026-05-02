# 奥比中光 Astra Pro 相机集成指南

## 硬件信息

- **型号**: 奥比中光 Astra Pro
- **彩色图像**: 640x480 @ 30fps (MJPEG)
- **深度图像**: 640x480 @ 30fps
- **深度范围**: 0.6m - 8m
- **接口**: USB 3.0
- **ROS驱动**: `astra_camera` 包

## 系统架构

```
┌─────────────────────────────────────────────────────────┐
│              奥比中光 Astra Pro 深度相机                  │
├─────────────────────────────────────────────────────────┤
│  彩色图像          深度图像           点云数据            │
│  /camera/color    /camera/depth    /camera/depth        │
│  /image_raw       /image_raw       /color/points        │
│       │                │                  │              │
│       └────────────────┴──────────────────┘              │
│                          │                               │
│                          ▼                               │
│              ┌─────────────────────┐                     │
│              │   YOLOv8火焰检测     │                     │
│              │  (使用深度测距)      │                     │
│              └──────────┬──────────┘                     │
│                         │                                │
│              ┌──────────┴───────────┐                    │
│              ▼                      ▼                    │
│    ┌──────────────────┐  ┌──────────────────┐           │
│    │ 火焰目标位置      │  │ 障碍物点云        │           │
│    │ (相机坐标系)      │  │ (Ego-Planner)    │           │
│    └────────┬─────────┘  └────────┬─────────┘           │
└─────────────┼─────────────────────┼─────────────────────┘
              │                     │
              ▼                     ▼
    ┌──────────────────────────────────────┐
    │        灭火车状态机控制器             │
    │    (fire_bot_controller_node)        │
    └──────────────────────────────────────┘
```

## 坐标系说明

| 坐标系名称 | 说明 |
|-----------|------|
| `camera_link` | 相机底座坐标系 |
| `camera_color_optical_frame` | 彩色相机光学坐标系 (Z轴向前) |
| `camera_depth_optical_frame` | 深度相机光学坐标系 (Z轴向前) |
| `base_link` | 机器人底盘坐标系 |
| `map` | 地图坐标系 |

## 启动命令

### 1. 完整系统启动（推荐）

```bash
# 启动完整灭火车系统（含Astra Pro相机）
ros2 launch fire_bot fire_bot_astra_pro.launch.py
```

### 2. 仅测试火焰检测

```bash
# 只启动相机和火焰检测节点，用于测试
ros2 launch fire_bot fire_detection_only.launch.py
```

### 3. 单独启动相机

```bash
# 单独启动Astra Pro相机
ros2 launch astra_camera astra_pro.launch.xml
```

## 话题列表

### 输入话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/camera/color/image_raw` | sensor_msgs/Image | 彩色图像 |
| `/camera/depth/image_raw` | sensor_msgs/Image | 深度图像 (16UC1, 单位mm) |
| `/camera/color/camera_info` | sensor_msgs/CameraInfo | 彩色相机内参 |
| `/camera/depth/camera_info` | sensor_msgs/CameraInfo | 深度相机内参 |

### 输出话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/fire_target_position` | geometry_msgs/PointStamped | 火焰目标位置（相机坐标系） |
| `/fire_distance` | std_msgs/Float32 | 火焰距离（米） |
| `/detected_obstacles` | sensor_msgs/PointCloud2 | 火焰位置点云（供Ego-Planner） |
| `/fire_detection/visualization` | sensor_msgs/Image | 检测结果可视化 |
| `/fire_detection/markers` | visualization_msgs/MarkerArray | RViz标记 |

## 参数配置

### YOLO火焰检测参数

```yaml
# 在 launch/fire_bot_astra_pro.launch.py 中配置

# 模型配置
model_path: "/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx"
conf_threshold: 0.5          # 置信度阈值
nms_threshold: 0.4           # NMS阈值
fire_class_id: 0             # 火焰类别ID

# 深度相机配置
use_depth: true              # 启用深度相机测距
depth_topic: "/camera/depth/image_raw"
camera_frame: "camera_color_optical_frame"

# 火焰尺寸（用于备用测距）
fire_real_width: 0.3         # 火焰实际宽度（米）
```

### 相机参数

```yaml
# 彩色图像
image_width: 640
image_height: 480
fps: 30
format: mjpeg

# 深度图像
depth_width: 640
depth_height: 480
depth_fps: 30

# 内参（自动从camera_info获取）
camera_matrix:
  fx: ~  # 自动获取
cy: ~  # 自动获取
```

## 深度测距原理

1. **优先使用深度图像**: 在火焰检测框中心点获取深度值
2. **备用方案**: 如果深度无效，使用基于火焰宽度的三角测量

```cpp
// 深度值获取流程
if (use_depth && has_depth_image) {
    // 1. 将检测框中心映射到深度图像坐标
    depth_x = pixel_x * (depth_width / color_width)
    depth_y = pixel_y * (depth_height / color_height)
    
    // 2. 获取深度值 (16UC1格式，单位mm)
    depth_mm = depth_image.at<uint16_t>(depth_y, depth_x)
    distance = depth_mm / 1000.0  // 转换为米
    
    // 3. 验证深度值有效性
    if (distance > 0.1 && distance < 10.0) {
        use_depth_value = true
    }
}

// 备用：基于宽度的距离估计
if (!use_depth_value) {
    distance = (focal_length * real_width) / pixel_width
}
```

## 常见问题

### 1. 相机无法识别

```bash
# 检查USB连接
lsusb | grep -i orbbec
# 应该显示: 2bc5:0501

# 检查设备权限
sudo cp /home/gyy/car_ws/src/astra_camera/scripts/56-orbbec-usb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### 2. 深度图像异常

- 确保相机前方0.6m-8m范围内有物体
- 避免强光直射（红外深度相机会受阳光干扰）
- 检查深度图像话题: `ros2 topic hz /camera/depth/image_raw`

### 3. TF变换错误

```bash
# 检查TF树
ros2 run tf2_tools view_frames.py

# 检查相机坐标系
ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
```

## 编译说明

```bash
cd /home/gyy/car_ws

# 编译所有包
colcon build --packages-select fire_bot astra_camera astra_camera_msgs ego_planner

# 仅编译fire_bot
colcon build --packages-select fire_bot

#  source环境
source install/setup.bash
```

## 测试流程

1. **启动相机**
   ```bash
   ros2 launch astra_camera astra_pro.launch.xml
   ```

2. **查看图像**
   ```bash
   ros2 run rqt_image_view rqt_image_view
   # 选择 /camera/color/image_raw
   ```

3. **启动火焰检测**
   ```bash
   ros2 launch fire_bot fire_detection_only.launch.py
   ```

4. **查看检测结果**
   ```bash
   ros2 topic echo /fire_target_position
   ros2 topic echo /fire_distance
   ```

## 参考资料

- [奥比中光ROS2驱动](https://github.com/orbbec/ros2_astra_camera)
- [Astra Pro产品页面](https://www.orbbec.com/products/astra-pro/)
