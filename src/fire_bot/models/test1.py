import onnxruntime as ort
import numpy as np

# 创建推理会话
sess = ort.InferenceSession("best.onnx")

# 查看模型输入信息（自动获取输入名、形状、类型）
input_info = sess.get_inputs()[0]
input_name = input_info.name
input_shape = input_info.shape

print(f"输入名称: {input_name}")
print(f"输入形状: {input_shape}")

# 构造随机输入（和模型输入形状一致）
# 如果形状有动态维度，例如 batch 为 None，手动改成 1
dummy_input = np.random.randn(1, 3, 224, 224).astype(np.float32)  # 按你的模型改

# 推理
output = sess.run(None, {input_name: dummy_input})

print("✅ ONNX 模型推理成功！")
print("输出结果形状：", output[0].shape)