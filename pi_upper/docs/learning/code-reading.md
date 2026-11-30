# 代码阅读路线：从真实入口建立调用链

这份表把“先看什么、传什么、哪里下断点、如何验证”固定下来。路径均相对仓库根目录 `pi_upper/`。

## 路线 A：相机 → 分割 → BEV → 速度

| 顺序 | 文件/入口 | 重点输入/输出 | 断点和观察 | 验证 |
| --- | --- | --- | --- | --- |
| 1 | `navigation/road_follow/__main__.py:448-589` `main/_run` | CLI、YAML、模型、context、相机 | `args.model`、`args.npu_contexts`、`cfg` | `--help`/参数互斥（不加 `--drive`） |
| 2 | `navigation/road_follow/parallel_segment.py:27-83` | capture → `SegmentedFrame` | sequence/source/captured_s | `test_fps_optimizations.py` |
| 3 | `navigation/road_follow/segment.py:217-256` | BGR → mask | ratio/left/top、pred/proto shape、timings | `test_segment.py`、合成 head |
| 4 | `navigation/road_follow/pipeline.py:90-152` | mask → diagnostics | `bev_mask`、prior/raw/output points | `test_pipeline.py` |
| 5 | `vision/ipm_proto/prior.py:110-176` | BEV mask → 米制中心线 | 路宽 seed、preferred x、点数 | `test_prior_temporal.py` |
| 6 | `vision/ipm_proto/temporal.py:22-44` | 当前点 + 上帧点 → EMA | `alpha`、匹配 Y、空输入清理 | `test_prior_temporal.py` |
| 7 | `navigation/road_follow/control.py:299-337` | points + road_pixels → `(v,ω)` | target、x_bias、reason、limit | `test_control.py` |

**工程封装 vs 算法**：`parallel_segment`、buffer、stream invalidate 是并发/资源封装；`decode_road_mask`、IPM、路宽先验、Pure Pursuit 是算法；`main` 负责编排和安全门。

## 路线 B：中心线 → 路口 → 定距/转弯

1. `junction.py:61-150`：`JunctionRead` 是观测，不是动作；记录 `kind/left/right/forward/junction_y_m/forward_band_ratio`。
2. `JunctionTracker.update`：同类连续 `hold` 帧才更新显示；检查分类抖动。
3. `road_follow/__main__.py:941-959`：corner 时切换到正前方窄带。
4. `arrival_policy.py`：按目标角色和有向边选择 `visual_end`/`visual_odom`。
5. `junction_turn.py`：`step_*` 推进 `follow/approach/align/heading_hold/arrived`。
6. `departure.py:151-192`：到点后调用 Agent，决定 straight/left/right/backup。
7. `_velocity_for_departure` 与 `write_velocity`：状态机输出转为文本动作。

**关键变量**：`progress.s_m`（沿边进度）、`edge_length_m`、`handoff_progress_m`、`turn_forward_m`、`reacquire_frames`。**失败定位**：先确认触发证据，再确认动作 ACK，最后确认新道路重捕获。

## 路线 C：拓扑 → Agent → 障碍封边

1. `config/nav_topology.yaml`：节点、角色、边长、tunnel、arrival override。
2. `navigation/topo_proto/graph.py:107-225`：YAML → `TopologyGraph` → Dijkstra。
3. `agent/coverage/planner.py:32-205`：剩余边、连接块、奇点匹配、Hierholzer。
4. `agent/route_agent.py:58-234`：事件契约和 `AgentState`。
5. `vision/obstacle/detect.py`：框和 score；`blockage.py`：跨帧判定。
6. `navigation/road_follow/obstacle_edge.py`：当前边过滤；`obstacle_route.py`：回退状态。
7. `__main__.py:1046-1229`：障碍确认后 `obstacle_confirmed`、倒车完成后 `backup_done`。

**验证方法**：用小图和 fake progress 触发 `OBSTACLE_CONFIRMED`，断言 `blocked_edges` 增加、原边不会再次 dispatch、倒车失败进入 fault。

## 路线 D：Python → uart_vel → C++ Session

1. `__main__.py:683-704`：Popen、stdin/stdout、监视线程。
2. `__main__.py` 中 `write_velocity`：文本格式和失败返回。
3. `uart/app/vel_main.cpp:267-350`：文本解析、有限动作、语音/锚定事件。
4. `uart/link/sess.cpp:45-161`：Start、Send、ACK、boot_id/结果。
5. `uart/link/sess.cpp:301-321`：20 ms 节拍和 200 ms 目标有效期。
6. `uart/proto/frame.cpp:7-116`：帧装配、CRC、逐字节状态机。
7. `uart/proto/codec.cpp`：字段长度、有限浮点、端序。

**边界提醒**：stdout 的 `TURN_DONE` 只能说明 C++ 收到了 `MOTION_RESULT`；是否物理转到目标角度需要外部固件和实测日志。

## 路线 E：GUI 与识别服务

1. `gui/main.py:16-25`：Qt 入口和样式。
2. `gui/main_window.py:54-109`：每个相机一个 QThread，帧通过 signal 发到 UI。
3. `gui/main_window.py:148-205`：逻辑角色到物理设备映射，`recognition_frame/navigation_frame`。
4. `gui/face_client.py`、`knife_client.py`：独立识别服务调用。
5. `vision/arcface-lite/server.py`、`vision/knife/service.py`：服务端边界。

**不要混淆**：GUI 看到的最新帧是调试显示路径；导航主链的相机和分割队列有自己的时间戳与 source。

## 断点检查清单

- 每个帧：`sequence/source/captured_s/finished_s`。
- 每个几何阶段：`shape/dtype/nonzero/points/units`。
- 每个状态机：`phase/before→after/reason`。
- 每个 UART 请求：`request_type/serial/boot_id/ACK/result`。
- 每次实验：commit、配置、模型 sha256、命令、输入范围、输出指标。
