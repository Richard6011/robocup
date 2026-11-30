# 02. 视觉与 RKNN：从道路像素到 mask

## 1. 实际问题

白色场地、矮沿和道路同色，直接用颜色阈值很容易把路面、侧沿和支路粘在一起。项目选择道路**语义分割**：模型为每个像素给出“道路/非道路”倾向，再由几何层决定哪一段是主车道。目标检测只给框，适合障碍物；分割保留道路形状，适合中心线和路口。

## 2. 直观区分

- **目标检测**：输出 `(bbox, class, score)`，回答“物体在哪里”。仓库 `vision/obstacle/detect.py` 使用它。
- **语义分割**：输出像素级 mask，回答“哪些像素属于道路”。`RoadSegmenter` 的第二个输出 `proto` 与每个候选的 mask coefficient 合成 mask。
- **实例分割**：还要区分同类的不同实例；当前道路控制只需要合并后的道路区域，不把它当作多个道路实例。

## 3. 前置知识

张量 layout（NHWC/CHW）、sigmoid、阈值、NMS（非极大值抑制）、矩阵乘法、量化和 NPU context。先掌握数组 shape，再读后处理，避免把模型输出直接当作控制量。

## 4. 当前推理流程

### 4.1 输入

[`segment.py:15-27`](../../navigation/road_follow/segment.py) 的 `letterbox`：

1. 按 `ratio=min(640/H,640/W)` 缩放原图。
2. 放入 640×640、灰色 114 的画布，返回 `ratio/left/top`，方便还原 mask。
3. BGR 转 RGB。RKNN 路径保留 `NHWC uint8`；ONNX 路径转 `NCHW float32` 并除以 255（`:217-237`）。

### 4.2 模型加载边界

[`RoadSegmenter._load`](../../navigation/road_follow/segment.py)（行 187） 根据后缀选择：

- `.rknn`：`RKNNLite.load_rknn` + `init_runtime(core_mask=...)`，或可选的原生 C 后端。
- 其他后缀：`onnxruntime` 的 CPU provider。

仓库提供 `models/road_yolo11n_seg.rknn`，但入口默认参数仍指向不存在的 `road_yolo11n_seg_v7.rknn`；运行前必须检查实际文件。**[未知]** 训练机上的原始权重、ONNX 导出命令、RKNN-Toolkit2 量化配置和校准集不在仓库中。

### 4.3 输出与后处理

[`decode_road_mask`](../../navigation/road_follow/segment.py)（行 67-168） 的真实步骤：

1. `pred` 调整为候选行，读取 `xywh`、置信度和 coefficient。
2. 若置信度不在 `[0,1]`，先 sigmoid；若框坐标不超过 1.5，则乘 640。
3. 置信度过滤，再把 `xywh` 转 `xyxy`。
4. 正确 NMS 传入 `[x,y,width,height]`；`correct_nms=False` 保留旧基线对照。
5. 将 `coeffs @ proto.reshape(channels,-1)` 过 sigmoid，得到每个实例的 mask。
6. 640×640 放大、按 box 裁剪、合并为布尔画布。
7. 去掉 letterbox 灰边，最近邻缩放回原图，返回 `uint8` 的 0/255 mask。

因此控制层收到的不是类别框，也不是概率图，而是原图大小的二值道路 mask。`SegmentBuffers` 只复用临时内存，最终返回的 mask 仍需具备独立所有权。

## 5. RK3588、NPU 和线程

**[已验证]** 代码只直接调用 RKNN Runtime Lite/原生 backend，并用 `core_mask` 选择 NPU context；CPU 负责 OpenCV、NumPy 后处理、BEV 和控制。关于 RK3588 内部 GPU/NPU 调度的更细硬件事实，需以板卡/Runtime 文档为准，不能从本仓库推导。

默认入口在 `__main__.py:534-651`：RKNN 且未指定单核时默认两个 `OrderedSegmentStream` context，绑定 `(2,4)`；每个 worker 一次只处理一帧，按采集顺序消费。实验参数 `--npu-contexts 3` 才使用 `(1,2,4)`。这解释了“多 context”不是共享一个可写 session：`parallel_segment.py:27-100` 为每个 context 建立独立 `RoadSegmenter`、线程和缓冲。

性能实验记录在 [`experiments/seg_fps/README.md`](../../experiments/seg_fps/README.md) 和结果文件中。结果可证明某次冻结录像/板端实验的吞吐与时效，不能直接证明所有相机、场地和车辆动作均通过。

## 6. 数据与关键参数

| 参数/变量 | 位置 | 含义与单位 |
| --- | --- | --- |
| `size=640` | `segment.py:15` | 模型输入边长，像素 |
| `conf_thres=0.45` | `segment.py:75` / `RoadSegmenter` | 候选置信度阈值 |
| `iou_thres=0.5` | `decode_road_mask` 默认 | NMS IoU 阈值 |
| `correct_nms` | `__main__.py:457` | 是否使用正确的左上角+宽高框格式 |
| `core_mask` | `RoadSegmenter` / `--npu-core-mask` | 单 context 位掩码；不是物理核名称字符串 |
| `reuse_buffers` | `--fps-opt` | 是否复用后处理临时数组 |
| `captured_s` | `SegmentedFrame` | 相机采集单调时间，用于时效和旧帧淘汰 |

## 7. 运行时与性能瓶颈

单帧大致分为：采集/复制、letterbox、NPU inference、NMS+mask 合成、BEV warp、中心线/路口几何。开启 `RoadSegmenter.measure` 时，`last_timings` 会记录 `pre_ms/rknn_ms/post_ms`。不能只看 NPU 时间：如果 CPU 后处理、线程争用或队列年龄超过 200 ms，控制层仍会停车或丢弃结果。

容易出错的位置：

- NHWC/CHW、RGB/BGR 混用会使 mask 看似“有结果”但位置错误。
- 原型 `proto` 的 NHWC/CHW 方向由 `_orient_heads` 判断，需用实际输出 shape 验证。
- NMS 的 box 宽高格式改变的是结果正确性，不是单纯性能开关。
- `OrderedSegmentStream.invalidate()` 在转弯后增加 source 代次，旧帧即使完成也不能污染 EMA。

## 8. 如何调试

1. 在 `letterbox` 记录 `ratio,left,top`，用一张合成框确认反变换。
2. 在 `decode_road_mask` 记录候选数、保留数、`proto.shape`、mask 非零像素。
3. 用 `--preview` 或离线回放查看 mask，而不是直接调 `steering_gain`。
4. 比较 `SegmentedFrame.sequence/source/captured_s/finished_s`，定位队列老化或乱序。
5. 对照 `experiments/seg_fps` 的逐帧回归，区分模型变化和后处理变化。

## 9. 验证理解

- `navigation/road_follow/tests/test_fps_optimizations.py`：缓冲、顺序、source 代次。
- `experiments/seg_fps/tests/test_frames.py`、`test_scheduler.py`：回放帧与调度。
- 使用合成 `pred/proto` 测试 NMS 和 mask，不需要模型或 NPU。
- 检查 `models/` 文件存在性；不要在本轮下载新模型或运行板端推理。

## 10. 练习题

1. 为什么 `letterbox` 必须返回 `left/top`？不还原会出现什么几何错误？
2. `pred`、`proto`、`coeffs @ proto` 的 shape 分别是什么语义？
3. 为什么一个 `RoadSegmenter` 不能被多个 worker 同时复用可写 buffer？
4. 设计一个只比较 NMS 正确性、不混入 NPU 性能的回归实验。
5. 仓库哪些文件能证明“RKNN 转换前的训练流程”？如果找不到，应该如何标注？

## 代码阅读路线

`segment.py:15-27` → `RoadSegmenter.mask:217-256` → `decode_road_mask:67-168` → `pipeline.command_from_mask_with_diagnostics:90-152`。每个断点观察 `shape/dtype/非零像素/时间戳`，最后再进入 BEV；不要跳过后处理直接阅读控制公式。
