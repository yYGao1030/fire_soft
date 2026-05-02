#!/usr/bin/env python3
"""
将 YOLOv8 模型导出为 OpenCV DNN 兼容的 ONNX 格式
解决 OpenCV 4.5.4 DNN 模块不支持某些算子的的问题
"""

from ultralytics import YOLO
import torch


def export_for_opencv(model_path, output_path):
    """
    导出为 OpenCV DNN 兼容格式
    - 使用 opset 11 (OpenCV 4.5.4 支持较好)
    - 简化模型 (simplify)
    """
    print(f"加载模型: {model_path}")
    model = YOLO(model_path)

    print("导出 ONNX (opset=11, simplify=True)...")
    success = model.export(
        format='onnx',
        opset=11,           # OpenCV 4.5.4 对 opset 11 支持最好
        simplify=True,        # 简化计算图
        dynamic=False,       # 固定输入尺寸
        imgsz=640,          # YOLOv8 标准输入
    )

    import shutil
    src = model_path.replace('.pt', '.onnx')
    if src != output_path:
        shutil.copy(src, output_path)
        print(f"✅ 模型已导出到: {output_path}")
    else:
        print(f"✅ 模型已导出到: {src}")


if __name__ == '__main__':
    import sys
    model_path = '/home/gyy/car_ws/src/fire_bot/models/best.pt'
    output_path = '/home/gyy/car_ws/src/fire_bot/models/best_opencv.onnx'
    export_for_opencv(model_path, output_path)
