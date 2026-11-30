# 00. 仓库审计与证据边界

> 这是一份“先审计、后学习”的资产清单。文档中的结论使用三种标签：
> **[已验证]** 可由当前源码、配置、测试或提交记录直接定位；**[推断]** 根据实现行为推导，仍需实车或外部工程确认；**[未知]** 当前仓库没有证据。

## 审计快照

- **[已验证]** Git 工作区在审计时无未提交修改；分支为 `codex/full-task-baseline-20261016_125936`，HEAD 为 `860d701`，上游同名分支存在。最近的基线提交说明该快照没有执行车辆、相机、UART 或舵机动作。
- **[已验证]** 顶层构建是 CMake/C++17，当前构建目标包含 `uart_proto`、`uart_link`、`uart_vel`、`uart_turn`、`uart_speak`、`uart_rfid_speak`、`servo_math`、`servo`、`servo_app`、`servo_cli` 和 `mission_core`；见 [CMakeLists.txt](../../CMakeLists.txt)、[uart/CMakeLists.txt](../../uart/CMakeLists.txt)、[servo/CMakeLists.txt](../../servo/CMakeLists.txt) 与 [mission/CMakeLists.txt](../../mission/CMakeLists.txt)。
- **[已验证]** 导航入口是 Python 包 `road_follow`，主函数位于 [`navigation/road_follow/__main__.py`](../../navigation/road_follow/__main__.py)（行 448）。它在同一进程编排相机、道路分割、BEV、中心线、状态机，并通过子进程启动 C++ `uart_vel`（同文件 :639-704）。
- **[已验证]** 道路模型文件 `models/road_yolo11n_seg.rknn` 已在仓库中；入口参数的默认值仍写成 `models/road_yolo11n_seg_v7.rknn`（`:451`），而基线命令显式传入前者。这是必须保留的配置冲突，不能靠文档掩盖。
- **[已验证]** `vision/ipm_proto/` 是 Python IPM/BEV 原型与测试；`navigation/road_follow/pipeline.py` 把它接入当前循迹主链路。
- **[已验证]** UART 线协议的上位机实现拆成纯协议 `uart/proto/` 与会话/串口 `uart/link/`；`uart/app/vel_main.cpp` 是 Python 与会话层之间的文本桥。
- **[已验证]** `mission/mission_coordinator.cpp` 是独立 C++ 任务协调器接口；当前 Python `road_follow` 主链路没有调用它。它应作为独立实现/设计对照阅读。
- **[已验证]** `gui/` 是 PySide6 调试工具，摄像头采集和识别服务客户端在 GUI 进程内；它没有接管 `road_follow` 的实时控制闭环。
- **[已验证]** 仓库包含道路、障碍物、刀具和人脸识别代码，也包含离线录制/帧率实验；训练代码、ONNX 导出脚本、RKNN 转换脚本和 STM32 固件不在本仓库。
- **[已验证]** 根目录外的最新规则文件是 [`1789106353320933.pdf`](../../../1789106353320933.pdf)。仓库内 `杭州侦察机器人.pdf` 是旧资料，学习资料以根目录 PDF 为规则依据，并把旧 PDF 仅作为历史附件。

## 资产清单

| 资产 | 当前职责 | 学习入口 | 证据/边界 |
| --- | --- | --- | --- |
| `navigation/road_follow/` | 道路分割、BEV、视觉控制、路口/巡检点/障碍状态机、录像 | [02](02-vision-rknn.md)、[03](03-camera-geometry-bev.md)、[04](04-control.md)、[05](05-topology-state-machine.md) | 主链路已接入；是否完成实车验收由日志/基线明确区分 |
| `vision/ipm_proto/` | 单应、中心线、路宽先验、时间平滑、路口几何 | [03](03-camera-geometry-bev.md) | 有离线单测；参数精度需实车标定 |
| `models/` + `config/*.yaml` | RKNN 权重与运行参数 | [02](02-vision-rknn.md) | 训练/转换过程缺失；权重只说明文件存在 |
| `agent/` + `navigation/topo_proto/` | 拓扑图、Dijkstra、道路覆盖、遇障封边重规划 | [05](05-topology-state-machine.md) | Agent 与 `road_follow` 有调用；全任务闭环仍需按状态覆盖验证 |
| `uart/proto/` | CRC、帧、消息字段逐字节编解码 | [06](06-uart-cpp-stm32.md) | C++ 单测可离线运行；外部固件为协议权威 |
| `uart/link/` + `uart/app/` | termios、会话、速度/动作桥 | [06](06-uart-cpp-stm32.md) | 本仓库无 STM32 代码，物理电平和固件实现未知 |
| `gui/` | 双摄像头预览、V4L2 调参、识别客户端 | [07](07-engineering-debugging.md) | 调试工具，不是导航控制入口 |
| `experiments/seg_fps/` | 冻结录像上的性能/正确性 A/B | [02](02-vision-rknn.md)、[08](08-evidence-timeline.md) | 结果是离线/板端实验，不等同实车验收 |
| `docs/superpowers/`、`docs/reference/` | 规划稿、协议稿、专题记录 | 本审计与各章“历史/边界” | 部分文档描述的是设计阶段，需对照源码 |

## 关键调用链（当前 Python 主链）

```text
road_follow.main
  → OrderedSegmentStream/ RoadSegmenter.mask
  → decode_road_mask
  → BevProjector.project / Ipm.warp_to_bev
  → extract_centerline_with_width_prior
  → CenterlineSmoother.update
  → command_from_centerline (Pure Pursuit)
  → step_route_arrival / JunctionTurn / Backup / CulvertRuntime
  → write_velocity
  → uart_vel (stdin 文本)
  → Session::SetVelocity / RequestMotionAction
  → 55 AA 二进制帧
  → STM32（外部工程）
```

**[已验证]** 主循环中的相机读取、mask、BEV、控制调用位于 `__main__.py:900-959`；拓扑/到点/障碍接管位于 `:996-1478`。这条链是学习时的第一条“从一帧追到指令”路线。

## 文档冲突与修订策略

1. **总体架构冲突**：`docs/architecture/overview.md` 标题为“规划”，描述 C++/Qt 单体、独立采集/推理线程；当前源码却由 Python `road_follow` 直接编排，GUI 为独立 PySide6 工具。学习资料把前者标记为规划稿，把后者标为当前实现。
2. **模型默认路径冲突**：入口默认 `road_yolo11n_seg_v7.rknn`，仓库实际文件与基线命令是 `road_yolo11n_seg.rknn`。文档不修改应用逻辑，只要求运行时显式 `--model` 或先确认文件。
3. **协议权威边界**：上位机的 `uart/proto/msg.h` 注释引用外部固件 `UART_PROTOCOL.md/UART_MESSAGES.md`。本仓库只能证明上位机编码和测试，不能证明 STM32 端具体电机控制实现。
4. **规划与实装边界**：`agent/coverage` 已实现道路覆盖算法，`mission/` 和部分 `docs/superpowers/specs/` 仍包含独立设计；不能把设计稿中的“应有”写成主链路已经使用。
5. **链接缺口**：旧文档仍引用 `docs/reference/navigation/topology-rfid-navigation.md`、`vision-odom-junction-turn.md` 等当前树中不存在的文件。本学习目录提供相应主题，但不伪造旧文件。

## 证据缺口

- **[未知]** STM32 固件源代码、真实引脚/电机闭环、看门狗策略和 `UART_PROTOCOL.md` 的当前版本未在仓库中。
- **[未知]** 相机畸变参数、四点地面标定结果、真实曝光/采集延迟和车体旋转中心测量值。
- **[未知]** 训练集、训练超参数、ONNX 导出日志、RKNN 量化误差和模型精度指标。
- **[未知]** 最新全任务是否完成实车验收。基线明确“没有新车辆验收”，离线测试不能替代这一结论。
- **[未知]** 规则 PDF 中图 6/7 的现场障碍具体位置与当前 `nav_topology.yaml` 的 `tunnel` 标记是否完全一致。

## 安全审计结论

本轮只新增 `docs/learning/` 文档、Mermaid 源图和离线学习门户，不修改 Python/C++、模型、配置或协议；验证命令只使用离线单元测试、解析和静态链接检查。任何带 `--drive`、真实 `/dev/tty*`、ARM、PWM 或摄像头打开的命令都不作为本轮验证。

## 本轮离线验证记录

- **通过**：Markdown 相对链接检查（仓库内链接均可解析）；`vision/ipm_proto/tests` 27 项通过。
- **已有测试与当前配置不一致**：`navigation/topo_proto/tests` 8 项中 1 项失败（测试仍期望 `handoff_progress_m=0.55`，当前 YAML 为 `0.68`）；`agent/tests` 18 项中 1 项失败（测试期望覆盖长度 `29.81 m`，当前配置实际计算 `29.52 m`）。本轮不修改配置或测试。
- **环境限制/已有失败**：`navigation/road_follow/tests` 共 511 项，3 项失败、26 项因当前 Python 环境缺少 `threadpoolctl` 报错、3 项跳过；两个备份失败与基线文档记录的 `-0.08` 期望/`-0.05` 实现不一致相同，另有 Windows 路径断言差异。没有把这些结果写成新回归结论。
- **未完成**：CMake 配置在当前 Windows shell 因找不到 `cl` 编译器停止，未运行 C++ CTest；这不是代码修复依据。
