# 07. Python、C++、GUI 与工程化调试

## 1. 这个技术要解决什么实际问题？

机器人问题通常跨边界：Python 认为“已发送”，C++ 可能因未 ARM 拒绝，STM32 可能没有回执，GUI 可能只显示旧帧。工程化阅读的目标是把“现象”拆成可观察的接口、时间戳和状态，而不是在一个大循环里盲改参数。

## 2. 语言和目录分工

| 技术 | 实际位置 | 适合解决 | 代价/边界 |
| --- | --- | --- | --- |
| Python | `navigation/`、`vision/`、`agent/` | 快速迭代视觉、几何、状态机、回放 | 解释器调度、NPU/串口需明确时效与进程边界 |
| C++17/CMake | `uart/`、`servo/`、`mission/` | 协议字节、termios、PWM、可测试会话 | 构建/链接复杂，接口需保持稳定 |
| PySide6 | `gui/` | 预览、V4L2 调参、识别服务和手工校准 | GUI 线程不是实时控制线程 |
| YAML/JSON | `config/` | 参数与代码分离、可复现实验 | 代码默认值与配置可能漂移，必须做校验 |
| Markdown/Mermaid | `docs/` | 设计、实验、学习和历史证据 | 设计稿不自动代表实现 |

## 3. 真实进程/线程边界

### 3.1 Python 主进程

`road_follow` 主循环在一个 Python 线程中按帧更新几何和状态；`OrderedSegmentStream` 为每个 NPU context 建立一个 `ThreadPoolExecutor(max_workers=1)`。相机帧会复制后交给 worker，结果按采集序消费，source 代次防止转弯后的旧帧回流。

### 3.2 UART 子进程

Python 启动 `uart_vel` 子进程，以 stdin 写入速度/动作文本，以 stdout 消费遥测/动作事件。C++ `Session::Poll()` 在桥进程中负责读写串口。这个边界意味着：

- Python 崩溃时 C++ 的 `Shutdown` 是否被执行，取决于进程退出路径；
- C++ 日志和 Python 日志必须用事件/时间对齐；
- 不能把 Python 函数返回视为 STM32 已执行。

### 3.3 GUI 线程

`gui/main_window.py` 的 `CameraCaptureThread(QThread)` 每个物理相机一个采集线程，用 Qt signal 把最新帧送到主窗口；UI 只做显示、控件和识别客户端，不把 `road_follow` 的控制状态直接搬进 Qt。`gui/main.py:16-25` 是入口。

## 4. 配置与代码的关系

配置加载并不统一：`nav_camera.yaml` 由 `road_follow` 读取，`nav_topology.yaml` 由 `load_topology` 读取，C++ 舵机从 `config/servo.yaml` 读取，模型路径还由 CLI 参数覆盖。调试时记录：

```text
代码 commit + 配置文件 hash/内容 + 模型文件名/sha256 + 命令行参数
```

如果只保存一段日志而不保存配置，无法解释同一录像为什么产生不同中心线。

## 5. 统一代码阅读方法

对每个函数回答五件事：

1. **入口**：谁调用它、何时调用？
2. **契约**：参数 shape、单位、所有权、可空性？
3. **状态**：是否修改对象/队列/缓存？
4. **失败**：返回零速、异常、`fault` 还是重试？
5. **证据**：哪个测试或日志能验证？

推荐从 [代码阅读路线](code-reading.md) 的五条业务链开始，不要先读 4000 行 `__main__.py`。

## 6. 日志与断点

### 6.1 视觉链

断点：`RoadSegmenter.mask`、`pipeline.command_from_mask_with_diagnostics`、`control.command_from_centerline`。

观察：`frame.shape`、mask 非零像素、BEV shape、中心线点数、`near_x_m`、预瞄点、`VelocityCommand.reason`。

### 6.2 状态链

断点：`step_route_arrival`、`handoff_arrival`、`RouteAgent.node_reached`、`step_obstacle_route`。

观察：`phase`、`from_node/to_node`、`current_edge`、`progress.s_m`、`arrival_policy.mode`、`blocked_edges`。

### 6.3 UART 链

断点：`write_velocity`、`vel_main.cpp` 的输入解析、`Session::SetVelocity`、`PumpCommand`、`OnAck/OnMotionResult`。

观察：`link_state`、`remote_state`、`motion_mode`、`boot_id`、`pending_request_type`、`last_cmd_ms`、请求完成码。

## 7. 问题现象 → 原因 → 排查顺序 → 验证

| 现象 | 可能原因 | 排查顺序 | 验证方式 |
| --- | --- | --- | --- |
| 全黑 mask | 模型路径/输入 layout/阈值 | 文件存在→letterbox→输出 shape→置信度 | 合成 head 或冻结录像 |
| BEV 左右反 | H/主点/坐标符号 | 地面点闭环→画四角→查 `x_min` | `test_pipeline.py` + 合成点 |
| 直道蛇形 | EMA/预瞄/增益/车体偏置 | 先看中心线→再看预瞄→最后调增益 | 同一录像 A/B |
| 路口提前交接 | 侧向锁存过早/检测带参数 | 看 `JunctionRead`→`forward_band_ratio`→ODOM | `test_junction_turn.py` |
| 转弯后立即误判旧路 | 旧 stream 结果/EMA 未清 | 查 source/sequence→`invalidate`→smoother | 重捕获单测 |
| 障碍不封边 | 框未在当前边/稳定帧不足 | `filter_current_edge`→judge→progress | obstacle tests |
| UART 无速度 | 未 ARM/请求过期/动作占用 | `HELLO_INFO`→ARM ACK→motion_mode | fake Session/CTest |
| 动作超时 | ACK 拒绝、链路丢失、固件未回执 | ACK→`MOTION_RESULT`→boot_id | fake transport；实车另测 |
| GUI 有画面但导航没画面 | 两个独立进程/设备映射 | 识别/导航 role source→设备节点 | GUI tests + 配置 |

## 8. 调试原则

- 一次只改变一个参数，保留录像、配置和日志。
- 把“离线回放通过”“软件单测通过”“板端无硬件验证”“实车验证”写成不同结论。
- 先找最早出现的错误状态，后续停车往往只是安全反应。
- 不用提交标题单独证明“优化成功”；结合实验结果、测试和输入条件。
- 任何涉及 `--drive`、PWM、ARM 或真实串口的命令先转为 fake/回放测试。

## 9. 验证理解

安全的基础验证命令（只编译/单测，不打开真实设备）：

```bash
python -m unittest discover -s vision/ipm_proto/tests -p "test_*.py"
python -m unittest discover -s navigation/topo_proto/tests -p "test_*.py"
python -m unittest discover -s agent/tests -p "test_*.py"
cmake -S . -B build-learning -DBUILD_TESTS=ON
cmake --build build-learning -j
ctest --test-dir build-learning --output-on-failure
```

运行前确认当前 Python 环境有 NumPy/OpenCV/PyYAML；若依赖缺失，记录为环境限制，不要为了文档安装大型模型或驱动。

## 10. 练习题

1. 选择“速度没发出去”现象，分别从 Python、C++、STM32 三个边界写出可观察证据。
2. 为什么 GUI 的 `frame_ready` 不等于导航控制链拿到同一帧？
3. 写一个最小日志 schema，使每个 `(v,ω)` 都能追溯到 frame sequence 和 config。
4. 设计一次只改变 `smooth_alpha` 的回放实验，定义一个不依赖肉眼的指标。
5. 找出一个规划稿与源码冲突，写出“保留历史 + 标记当前实现”的文档修订方式。
