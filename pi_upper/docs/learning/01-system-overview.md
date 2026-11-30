# 01. 系统总览：先建立一张可运行的地图

## 1. 这个技术要解决什么实际问题？

机器人必须在 3.2 m × 4.4 m 的赛道中只靠视觉完成巡逻、隧道、涵洞识别和避障。软件要同时处理高频图像、几何控制、有限动作和任务记忆。分层的目的，是让每层只回答一个问题：视觉“看到了什么”，导航“下一条边是什么”，控制“现在发什么速度”，UART“如何安全送到下位机”。

**[已验证]** 最新规则的上下位机要求和任务约束见 `../../../1789106353320933.pdf`；仓库的当前运行参数见 [`config/nav_camera.yaml`](../../config/nav_camera.yaml) 与 [`config/nav_topology.yaml`](../../config/nav_topology.yaml)。

## 2. 直观例子：一帧道路如何变成“左转”

1. 相机给出 BGR 帧。
2. `RoadSegmenter` 将道路区域变成二值 mask。
3. `Ipm` 把透视图变成米制 BEV，中心线点变为 `(X,Y)`。
4. `command_from_centerline` 在 `lookahead_m` 处取一个点，计算 `(v, ω)`。
5. 如果 `JunctionTracker` 和拓扑状态机确认正在交接，则状态机暂时接管，发 STOP/定距/转弯动作。
6. 否则 Python 写入 `uart_vel` 的标准输入；C++ 会话层周期性发送二进制 `CMD_VEL`。

这解释了一个关键边界：**图像坐标和任务节点都不是电机命令；只有控制状态机和 UART 会话共同决定下位机看到的指令。**

## 3. 前置知识

- Python 包、`PYTHONPATH` 和 `python -m`。
- CMake target、静态库与可执行文件。
- 图像数组的 `H×W×C`、dtype 和颜色通道。
- 平面图中的节点/边，以及有限状态机的状态、事件和转移。
- m/s、rad/s、米制坐标与单调时间。

## 4. 系统架构

图源：[architecture.mmd](diagrams/architecture.mmd)。

可编辑源文件：[architecture.mmd](diagrams/architecture.mmd)。当前实现的职责如下：

| 层 | 当前代码 | 输入 | 输出 |
| --- | --- | --- | --- |
| 采集 | `cv2.VideoCapture`、`parallel_segment.py` | UVC 相机 | BGR 帧、采集时间 |
| 感知 | `segment.py`、`vision/obstacle` | BGR 帧 | 道路 mask、障碍检测 |
| 几何 | `vision/ipm_proto`、`pipeline.py` | mask + 配置 | BEV、中心线、路口读数 |
| 局部控制 | `control.py`、`junction_turn.py`、`backup.py` | 几何量、ODOM、状态 | `VelocityCommand` 或动作文本 |
| 任务层 | `agent/route_agent.py`、`topo_proto/graph.py` | 节点确认、障碍事件 | `FollowEdge`/`StartBackup`/`MissionComplete` |
| 链路 | `uart/app/vel_main.cpp`、`uart/link` | 文本指令、串口字节 | 二进制帧、遥测和结果 |
| 调试 | `gui/`、录像与日志 | 摄像头/识别服务 | 预览、参数、离线证据 |

早期规划稿 [`docs/architecture/overview.md`](../architecture/overview.md) 描述 C++/Qt 单体和独立线程；当前主链路并非该架构。阅读规划稿可以学习目标设计，不能当作当前调用图。

## 5. 端到端数据流

图源：[data-flow.mmd](diagrams/data-flow.mmd)。

更细的输入输出说明在 [02 视觉](02-vision-rknn.md)、[03 几何](03-camera-geometry-bev.md) 和 [04 控制](04-control.md)。

## 6. 当前启动模式与安全边界

**[已验证]** 入口参数在 [`__main__.py`](../../navigation/road_follow/__main__.py)（行 448-521）：

- 不加 `--drive`：理论上只采集/推理/输出诊断，不启动 UART。
- `--drive`：启动 `uart_vel`，会请求 ARM；本轮不执行。
- `--turn-at-junction`、`--turn-at-rfid`、`--backup-on-obstacle` 是互斥的局部模式组合，参数检查在 `:601-609`。
- `--frames N` 适合离线有限帧运行，但仍会打开相机；无相机时使用测试和回放模块更安全。
- `experiments/seg_fps/` 的回放入口不打开相机或 UART，是优先学习工具。

仓库入口的模型默认路径与实际文件不一致；离线学习时不要直接复制默认值，应显式检查 `models/`。

## 7. 运行过程中发生什么？

`_run` 先检查参数、加载 YAML、预热模型，再创建 `CenterlineSmoother`、路口追踪器、状态对象和可选 UART 桥。主循环在 `__main__.py:900-959` 完成一帧感知与局部控制；`996-1478` 处理出发区、障碍、涵洞、到点和拓扑交接；退出路径再发送停车/释放。

## 8. 出错现象与定位顺序

1. **没有 mask**：先看 `RoadSegmenter.mask` 的输入尺寸/模型路径，再看 `decode_road_mask` 的置信度与 NMS。
2. **BEV 方向反了**：检查 `nav_camera.yaml` 和 `Ipm` 坐标方向，不要先调转向增益。
3. **直道左右摆**：记录 `centerline_points`、`near_x_m`、预瞄点和 `omega`，再看 EMA 与 `x_bias_m`。
4. **路口过早转**：检查 `JunctionTracker` 的稳定帧、侧向开口和前方检测带，而不是只看画面。
5. **动作未完成**：看 `uart_vel` 的 ACK/`*_DONE`，区分 Python 状态机故障和 STM32 未回执。

## 9. 如何验证理解？

- 用 `vision/ipm_proto/tests/` 验证坐标、中心线和路口分类。
- 用 `navigation/road_follow/tests/` 验证动作互斥、重捕获和路口交接。
- 用 `agent/tests/` 验证边覆盖、封边和重新规划。
- 用 `uart/tests/` + CTest 验证帧、CRC、会话和假传输。
- 使用 [动手实验](labs.md) 记录输入、预期、实际输出和结论。

## 10. 练习题

1. 找出 `RoadSegmenter.mask` 的输出 shape、dtype 和取值范围。
2. 从 `__main__.py:900` 开始，列出一个 `mask` 被消费的三个函数。
3. 解释为什么 `CMD_VEL` 和 `MOTION_ACTION` 不能同时控制底盘。
4. 给出 `turn_at_junction` 模式下“确认到点”至少需要的两类证据。
5. 画出当前主链与规划稿的两个差异，并为每个差异写一个验证实验。

## 代码阅读路线

先读 [`__main__.py`](../../navigation/road_follow/__main__.py)（行 448-589） 了解入口，再读 [`pipeline.py`](../../navigation/road_follow/pipeline.py)（行 90-170） 和 [`control.py`](../../navigation/road_follow/control.py)（行 299-337），最后跟到 [`uart_vel`](../../uart/app/vel_main.cpp)（行 267-340）。每一步都记录“输入类型、输出类型、状态是否改变”。完整路线见 [code-reading.md](code-reading.md)。
