# pi_upper 机器人技术学习系统

这套资料把真实仓库当作教材：先沿调用链建立系统图，再学习模型部署、相机几何、控制、拓扑和 UART，最后用离线实验和测试形成自己的排查能力。**Markdown 是知识源，`site/` 只是离线导航与自测入口，不维护第二份长篇正文。**

## 怎样打开

在资源管理器中双击仓库根目录的 [打开学习.html](../../打开学习.html)，即可在浏览器进入学习门户，不需要启动服务或联网。入口使用相对路径，整个仓库移动到其他文件夹后仍然有效。

也可以直接打开 [site/index.html](site/index.html)。如果以前保存的链接打不开，请从仓库当前所在位置重新打开，并更新收藏夹。章节正文为 Markdown，建议用 VS Code 的 Markdown 预览阅读。

## 先回答三个问题

**机器人要解决什么问题？** 依据最新规则 [`1789106353320933.pdf`](../../../1789106353320933.pdf)，机器人从出发区出发，巡逻 12 个点，通过隧道，识别沿线涵洞目标，遇到障碍封边重规划，最终回到出发区。纯视觉、无碰撞和正确播报会影响得分；仓库代码能证明软件接口和离线逻辑，不能单凭代码证明比赛得分或实车验收。

**一帧图像怎样变成运动？** 相机帧 → YOLO11n-seg 道路 mask → IPM/BEV → 路宽先验中心线 → EMA 平滑 → Pure Pursuit `(v, ω)` → Python 状态机仲裁 → `uart_vel` 文本桥 → C++ `Session` → `55 AA | TYPE | LENGTH | PAYLOAD | CRC8` → 外部 STM32 执行。主循环证据在 [`__main__.py`](../../navigation/road_follow/__main__.py)（行 900）；算法入口见 [`pipeline.py`](../../navigation/road_follow/pipeline.py)（行 90）。

**当前实现和规划稿有什么区别？** 当前主链路是 Python + C++ UART/舵机工具 + 独立 PySide6 GUI；`docs/architecture/overview.md` 是早期 C++/Qt 单体规划稿。两者都保留，阅读时以 [审计报告](00-audit.md) 的证据标签为准。

## 学习地图

```mermaid
flowchart LR
  A[系统总览] --> B[视觉与 RKNN]
  B --> C[相机几何 / BEV / IPM]
  C --> D[中心线与 Pure Pursuit]
  D --> E[拓扑与状态机]
  E --> F[UART / C++ / STM32 边界]
  F --> G[调试、实验与改进]
```

| 阶段 | 阅读 | 通过标准 |
| --- | --- | --- |
| 1 看懂系统 | [01 系统总览](01-system-overview.md)、[代码阅读路线](code-reading.md) | 能画出一帧到速度指令的链路，并说出每个模块的输入/输出 |
| 2 看懂工程 | [07 工程组织与调试](07-engineering-debugging.md) | 能独立运行离线测试，知道 Python/C++/GUI 的进程边界 |
| 3 理解视觉部署 | [02 视觉与 RKNN](02-vision-rknn.md) | 能解释 640×640、NHWC/RGB、mask 后处理和 NPU context |
| 4 理解几何控制 | [03 BEV/IPM](03-camera-geometry-bev.md)、[04 控制](04-control.md) | 能用单位和符号推导一个预瞄点的 `(v, ω)` |
| 5 理解任务执行 | [05 拓扑与状态机](05-topology-state-machine.md)、[06 UART](06-uart-cpp-stm32.md) | 能追踪一次路口交接与一次动作 ACK |
| 6 能排查与改小功能 | [实验清单](labs.md)、[调试手册](07-engineering-debugging.md) | 能用回放/单测验证参数变化，不靠肉眼猜测 |
| 7 提出有证据的改进 | [时间线与证据](08-evidence-timeline.md)、[练习题](exercises.md) | 能区分事实、推断、未知，并写出可复现实验方案 |

## 图解源文件

所有图使用 Mermaid 文本保存，可在 GitHub、Mermaid Live 或支持 Mermaid 的编辑器中打开：

- [系统架构](diagrams/architecture.mmd)
- [端到端数据流](diagrams/data-flow.mmd)
- [视觉推理与 BEV](diagrams/vision-bev.mmd)
- [导航状态机](diagrams/state-machine.mmd)
- [UART 时序与帧](diagrams/uart-sequence.mmd)
- [关键函数调用](diagrams/call-chain.mmd)

## 章节入口

1. [01 系统总览](01-system-overview.md)：任务、模块、数据流和代码阅读起点。
2. [02 视觉与 AI 推理](02-vision-rknn.md)：输入输出、mask 后处理、模型部署边界和性能实验。
3. [03 相机几何、BEV 与 IPM](03-camera-geometry-bev.md)：坐标系、单应、中心线和时间平滑。
4. [04 视觉循迹与运动控制](04-control.md)：Pure Pursuit、速度限制、状态机仲裁和安全停车。
5. [05 拓扑导航与状态机](05-topology-state-machine.md)：节点/边、Dijkstra、覆盖规划、到点交接和障碍封边。
6. [06 UART、C++ 与 STM32](06-uart-cpp-stm32.md)：协议帧、会话、文本桥和外部固件边界。
7. [07 工程组织与调试](07-engineering-debugging.md)：线程/进程、GUI、日志、断点和问题排查。
8. [08 技术演进与证据时间线](08-evidence-timeline.md)：Git 线索、实验结果和不可推断事项。

配套材料：[代码阅读路线](code-reading.md) · [关键概念速查](quick-reference.md) · [自测题](exercises.md) · [动手实验](labs.md) · [Marp 幻灯片](slides.md) · [离线学习门户](site/index.html)

## 运行边界

本资料中的命令优先使用离线测试、合成 mask、冻结录像或 fake transport。真实相机、UART、PWM 和车辆命令只作为“待实车验证”记录，不在文档构建或本轮验证中执行。入口的 `--drive` 会打开 UART，任何 ARM/速度/动作命令都应在实体安全流程下单独进行。

## 证据规范

- **事实**：同时给出路径、类/函数和必要行号，例如 `segment.py:67-168`。
- **推断**：说明推断依据与需要补测的变量。
- **未知**：明确指出缺少 STM32 工程、训练流水线、标定或实测日志。
- **历史**：规划稿、实验 A/B、基线和当前主链路分开叙述；提交信息只作为线索。
