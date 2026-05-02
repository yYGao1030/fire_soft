import torch
import onnx
import onnxruntime as ort
import numpy as np
from ultralytics import YOLO

# ===================== 【只改这两个路径】 =====================
PT_MODEL_PATH = "best.pt"    # 你的.pt模型
ONNX_MODEL_PATH = "best.onnx"# 你的.onnx模型
# =================================================================

# ===================== 固定输入尺寸 YOLO 必须是 640*640 =====================
INPUT_SHAPE = (1, 3, 640, 640)  # 这里绝对不能改！！！
# ============================================================================

# 1. 检查 ONNX 模型结构
print("🔍 检查 ONNX 模型...")
model_onnx = onnx.load(ONNX_MODEL_PATH)
onnx.checker.check_model(model_onnx)
print("✅ ONNX 模型正常！\n")

# 2. 正确加载 YOLO 模型（彻底解决 dict / eval 报错）
print("🔍 加载 PyTorch 模型...")
model = YOLO(PT_MODEL_PATH).model
model.eval()
print("✅ PyTorch 模型加载成功！\n")

# 3. 构造相同输入，两边推理
print("🔍 开始推理对比...")
x = np.random.randn(*INPUT_SHAPE).astype(np.float32)

# PyTorch 推理
with torch.no_grad():
    torch_out = model(torch.from_numpy(x))[0].numpy()

# ONNX 推理
sess = ort.InferenceSession(ONNX_MODEL_PATH)
input_name = sess.get_inputs()[0].name
onnx_out = sess.run(None, {input_name: x})[0]

# 4. 对比精度（核心验证）
max_error = np.max(np.abs(torch_out - onnx_out))
print(f"\n📊 最大误差：{max_error:.8f}")

if max_error < 1e-3:
    print("\n🎉【成功】你的 ONNX 模型完全正确！可以直接部署！")
else:
    print("\n⚠️ 存在精度误差，需要检查导出方式")