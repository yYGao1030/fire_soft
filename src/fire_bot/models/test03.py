import torch
import onnx
import onnxruntime as ort
import numpy as np
from ultralytics import YOLO

# -------------------------- 配置 --------------------------
PT_MODEL_PATH = "best.pt"
ONNX_MODEL_PATH = "best.onnx"
INPUT_SHAPE = (1, 3, 640, 640)
# ---------------------------------------------------------

# 1. 校验ONNX结构
print("🔍 校验 ONNX 模型结构...")
onnx_model = onnx.load(ONNX_MODEL_PATH)
onnx.checker.check_model(onnx_model)
print("✅ ONNX 结构合法\n")

# 2. 加载原生PyTorch模型
pt_model = YOLO(PT_MODEL_PATH).model
pt_model.eval()

# 3. 构造相同输入
rand_input = np.random.randn(*INPUT_SHAPE).astype(np.float32)
torch_input = torch.from_numpy(rand_input)

# 4. 双模型推理
with torch.no_grad():
    pt_output = pt_model(torch_input)[0].cpu().numpy()

ort_sess = ort.InferenceSession(ONNX_MODEL_PATH)
input_name = ort_sess.get_inputs()[0].name
onnx_output = ort_sess.run(None, {input_name: rand_input})[0]

# 5. 计算误差指标
abs_diff = np.abs(pt_output - onnx_output)
max_diff = np.max(abs_diff)
mean_diff = np.mean(abs_diff)

# 6. 表格形式输出对比
print("="*70)
print(f"{'指标':<20}{'PyTorch(.pt)':<20}{'ONNX':<20}{'误差情况'}")
print("="*70)
print(f"{'输出Shape':<20}{str(pt_output.shape):<20}{str(onnx_output.shape):<20}{'一致' if pt_output.shape==onnx_output.shape else '不一致'}")
print(f"{'最大绝对误差':<20}{'-':<20}{'-':<20}{max_diff:.8f}")
print(f"{'平均绝对误差':<20}{'-':<20}{'-':<20}{mean_diff:.8f}")
print("="*70)

# 7. 综合判定
print("\n📌 模型转换判定：")
if max_diff < 0.005:
    print("✅ 合格：误差在正常浮点损耗范围内，ONNX 可直接部署")
elif max_diff < 0.01:
    print("⚠️  轻微误差：不影响检测效果，可酌情使用")
else:
    print("❌ 严重偏差：导出异常，需要重新调整导出参数")