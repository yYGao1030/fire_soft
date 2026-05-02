#!/usr/bin/env python3
"""
YOLOv8 模型转换: PyTorch (.pt) -> ONNX (.onnx)
"""

import torch
from ultralytics import YOLO
import sys
import os

def convert_pt_to_onnx(pt_path, img_size=640):
    print("=" * 60)
    print("YOLOv8 模型转换: PyTorch -> ONNX")
    print("=" * 60)
    
    if not os.path.exists(pt_path):
        print(f"错误: 模型文件不存在: {pt_path}")
        return False
    
    print(f"[1/4] 加载 PyTorch 模型: {pt_path}")
    try:
        model = YOLO(pt_path)
        print(f"模型加载成功")
        print(f"  - 类别数: {len(model.names)}")
        print(f"  - 类别: {model.names}")
    except Exception as e:
        print(f"模型加载失败: {e}")
        return False
    
    print(f"[2/4] 导出为 ONNX 格式...")
    try:
        model.export(format='onnx', imgsz=img_size, opset=12, simplify=True)
        print(f"ONNX 导出成功")
    except Exception as e:
        print(f"ONNX 导出失败: {e}")
        return False
    
    output_onnx = pt_path.replace('.pt', '.onnx')
    if os.path.exists(output_onnx):
        size_mb = os.path.getsize(output_onnx) / (1024 * 1024)
        print(f"[3/4] 转换完成:")
        print(f"  - 输入: {pt_path}")
        print(f"  - 输出: {output_onnx}")
        print(f"  - 大小: {size_mb:.2f} MB")
        
        print(f"[4/4] 验证 ONNX 模型...")
        try:
            onnx_model = torch.onnx.load(output_onnx)
            torch.onnx.checker.check_model(onnx_model)
            print(f"ONNX 模型验证通过")
        except Exception as e:
            print(f"ONNX 验证警告: {e}")
        
        print("转换成功!")
        return True
    else:
        print(f"错误: ONNX 文件未生成")
        return False

if __name__ == "__main__":
    model_dir = "/home/gyy/car_ws/src/fire_bot/models"
    pt_model = os.path.join(model_dir, "best.pt")
    success = convert_pt_to_onnx(pt_model, img_size=640)
    
    if success:
        print("下一步: 更新C++代码中的模型路径并重新编译")
    else:
        sys.exit(1)
