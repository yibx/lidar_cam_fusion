# 模型目录

默认读取 `weights/yolov8n.engine`（与 `config/fusion.json` 的 `camera.engine_path` 对应）。

导出：

```bash
yolo export model=yolov8n.pt format=engine device=0
```

约束：

- engine 必须与目标机的 TensorRT 版本、GPU 架构匹配，换板卡需重新导出；
- 引擎的输入、输出张量必须是 FP32，且为静态形状（程序启动时拒绝动态 shape）；
- 输入尺寸与 `camera.input_width/height` 一致；
- 类别顺序必须与 `camera.class_names` 一致，自定义模型请同步替换。

本工程不提供 engine 缺失时的替代检测，缺失即启动失败（`camera.engine_path` 打不开时
`CameraInfer::init` 返回错误，进程退出）。
