# 无人灭火车系统 - 奥比中光Astra Pro集成完成

## 完成内容总结

### 1. 核心代码文件

| 文件 | 说明 | 状态 |
|------|------|------|
| `src/yolo_fire_detector_node.cpp` | YOLOv8火焰检测（C++ ONNX） | 已更新支持深度相机 |
| `src/fire_bot_state_machine.cpp` | 状态机控制器 | 已更新支持Astra Pro坐标系 |
| `include/fire_bot/fire_bot_state_machine.h` | 状态机头文件 | 已添加depth_frame_ |
| `include/fire_bot/fire_detection_types.h` | 数据结构定义 | 已完成 |

### 2. 启动文件

| 文件 | 说明 |
|------|------|
| `launch/fire_bot_astra_pro.launch.py` | **主启动文件** - 完整系统（奥比中光Pro版本） |
| `launch/fire_detection_only.launch.py` | 仅火焰检测测试 |
| `launch/fire_bot_complete.launch.py` | 通用版本启动文件 |

### 3. 文档

| 文件 | 说明 |
|------|------|
| `README_ASTRA_PRO.md` | 奥比中光Pro相机集成指南 |
| `FIRE_BOT_SYSTEM.md` | 系统架构文档 |

## 奥比中光Pro集成特性

### 深度相机支持
- **彩色图像**: `/camera/color/image_raw` (640x480@30fps)
- **深度图像**: `/camera/depth/image_raw` (640x480@30fps)
- **点云数据**: `/camera/depth_registered/points`

### 智能测距
1. **优先使用深度值**: 在火焰检测框中心直接获取深度
2. **备用方案**: 深度无效时使用基于火焰宽度的三角测量

```cpp
// 深度值获取 (16UC1格式，单位mm)
uint16_t depth_mm = depth_image.at<uint16_t>(y, x);
float distance = depth_mm / 1000.0f;  // 转换为米
```

### 坐标系配置
```yaml
camera_frame: "camera_color_optical_frame"  # 彩色相机坐标系
depth_frame: "camera_depth_optical_frame"   # 深度相机坐标系
```

## 编译命令

```bash
cd /home/gyy/car_ws

# 编译所有相关包
colcon build --packages-select fire_bot astra_camera astra_camera_msgs ego_planner

# 或者只编译fire_bot
colcon build --packages-select fire_bot

# source环境
source install/setup.bash
```

## 启动命令

```bash
# 1. 完整系统启动（推荐）
ros2 launch fire_bot fire_bot_astra_pro.launch.py

# 2. 仅测试火焰检测
ros2 launch fire_bot fire_detection_only.launch.py

# 3. 触发灭火任务
ros2 topic pub /fire_bot/trigger std_msgs/Bool "{data: true}"
```

## 系统架构

```
奥比中光Astra Pro
├── 彩色图像 ──────┐
├── 深度图像 ──────┼──▶ YOLOv8火焰检测 ──▶ 火焰位置+距离
└── 点云数据 ──────┘           │
                               ▼
                    ┌──────────────────────┐
                    │   灭火车状态机控制器  │
                    │  SEARCHING           │
                    │  APPROACHING         │
                    │  AIMING              │
                    │  EXTINGUISHING       │
                    │  RETURNING           │
                    └──────────┬───────────┘
                               ▼
                    ┌──────────────────────┐
                    │   Ego-Planner导航     │
                    │  (使用点云避障)       │
                    └──────────────────────┘
```

## 关键参数

### 火焰检测参数
```yaml
model_path: "/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx"
conf_threshold: 0.5
fire_class_id: 0              # 0为火焰类别
use_depth: true               # 启用深度相机
depth_topic: "/camera/depth/image_raw"
fire_real_width: 0.3          # 火焰实际宽度（米）
```

### 状态机参数
```yaml
approach_distance: 1.5        # 接近距离（米）
extinguish_distance: 0.8     # 灭火距离（米）
search_timeout: 30.0          # 搜索超时（秒）
camera_frame: "camera_color_optical_frame"
```

## 下一步操作

1. **准备模型文件**: 将训练好的YOLOv8 ONNX模型放到:
   ```
   /home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx
   ```

2. **编译代码**:
   ```bash
   cd /home/gyy/car_ws
   colcon build --packages-select fire_bot
   source install/setup.bash
   ```

3. **连接相机**: 确保奥比中光Pro相机通过USB3.0连接到电脑

4. **测试运行**:
   ```bash
   # 测试火焰检测
   ros2 launch fire_bot fire_detection_only.launch.py
   
   # 查看检测结果
   ros2 topic echo /fire_distance
   ros2 topic echo /fire_target_position
   ```

5. **完整系统测试**:
   ```bash
   ros2 launch fire_bot fire_bot_astra_pro.launch.py
   ```

## 注意事项

1. **深度范围**: 奥比中光Pro有效深度范围0.6m-8m
2. **光照影响**: 红外深度相机避免强光直射
3. **USB带宽**: 确保使用USB3.0接口
4. **模型格式**: ONNX模型需使用opset 11+导出

---

**系统状态**: 已完成奥比中光Astra Pro相机集成，可以编译测试！
