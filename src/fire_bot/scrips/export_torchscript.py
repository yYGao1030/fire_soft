#!/usr/bin/env python3
"""
将 YOLOv8 best.pt 导出为 TorchScript 格式，供 C++ LibTorch 加载
在 yolov8_fire conda 环境中运行
"""

import sys
sys.path.insert(0, '/home/gyy/miniforge3/envs/yolov8_fire/lib/python3.10/site-packages')

from ultralytics import YOLO
import torch

# 加载训练好的模型
model = YOLO('/home/gyy/car_ws/src/fire_bot/models/best.pt')

# 导出为 TorchScript
output_path = '/home/gyy/car_ws/src/fire_bot/models/best.torchscript.pt'
print(f"正在导出 TorchScript 模型到: {output_path}")

# 方法1：通过 ultralytics API 导出（推荐）
success = model.export(format='torchscript', opset=12)
print(f"导出成功: {success}")

# 方法2：手动导出（如果上面失败）
try:
    # 加载 PyTorch 模型
    ckpt = torch.load('/home/gyy/car_ws/src/fire_bot/models/best.pt', map_location='cpu')
    if 'model' in ckpt:
        m = ckpt['model'].float().fuse().eval()
    else:
        m = model.model.float().eval()

    # 创建示例输入
    dummy_input = torch.randn(1, 3, 640, 640)

    # 导出
    traced_script_module = torch.jit.trace(m, dummy_input)
    traced_script_module.save(output_path)
    print(f"✅ 手动导出成功: {output_path}")
except Exception as e:
    print(f"导出失败: {e}")
    sys.exit(1)

print("✅ TorchScript 模型导出完成！")
print(f"   路径: {output_path}")
print("   现在可以编译 C++ 检测节点了。")
