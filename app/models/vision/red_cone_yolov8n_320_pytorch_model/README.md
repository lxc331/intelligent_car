# PyTorch 红色锥桶避障模型

该目录保存沙盘 `red_cone` 检测器的 Ultralytics PyTorch 最佳训练权重，用于
复训、继续微调和重新导出 OpenVINO。

## 文件

- `best.pt`：60 轮训练后的最佳验证权重。
- 输入尺寸：320x320。
- 类别：`0: red_cone`。
- SHA-256：`3BA2F23D5CDB4511311092FB76651E4C6E02A290FD94597E5D85BFA49F3B834E`

## 使用

```python
from ultralytics import YOLO

model = YOLO("best.pt")
results = model.predict(source="frame.jpg", imgsz=320, conf=0.25)
```

App 的实际避障推理仍默认使用同级目录中的 INT8 OpenVINO 模型；该 PyTorch
权重主要用于训练和导出，不替代部署模型。

训练数据集、验证结果和训练脚本体积较大，保存在本机
`.work/sandbox_model_training_20261130/`，不随仓库提交。模型沿用
Ultralytics AGPL-3.0 许可要求。
